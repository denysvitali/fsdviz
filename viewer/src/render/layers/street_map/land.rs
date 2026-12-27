//! Scan convert ground cover on the land grid: open meadow, then paved
//! lots around buildings, then the mapped classes, all in linear RGB. Alpha
//! holds how built up the neighbourhood is. `kinds` weighs the materials.
use super::super::rounded_byte;
use super::raster::{self, Segment};
use super::walks::Piece;
use super::{Class, Grid, Vec2, MAX_WORK, RIM};
use crate::analysis::geometry::smoothstep;
use crate::scenery::mvt::ground::{Areas, Patch, Surface};
use std::cell::Cell;
use std::ops::Range;

/// The grid spans the same square as the road distance (street_map.rs).
pub const SIZE: usize = 512;
/// Levels of ground.wgsl. Neither has a sidewalk nor a gravel shoulder, but
/// at the higher one a kerb the car measured makes a sidewalk.
const BARE: u8 = 60;
const EDGED: u8 = 79;
/// Unclassified open land, also beyond the grid (ground.wgsl `MEADOW`).
const MEADOW: [u8; 3] = [54, 80, 33];
const LOT: [u8; 3] = [47, 45, 42];

/// Vegetation, paving, asphalt and water. Gravel and sand have none.
type Kind = [u8; 4];
const GREEN: Kind = [255, 0, 0, 0];
const PAVED: Kind = [0, 255, 0, 0];
const TAR: Kind = [0, 0, 255, 0];
const WET: Kind = [0, 0, 0, 255];
const LOOSE: Kind = [0; 4];

fn style(surface: Surface) -> ([u8; 3], Kind) {
    use Surface::*;
    match surface {
        Residential | Campus | Commercial | Industrial => (LOT, PAVED),
        Railway => ([58, 74, 34], GREEN),
        Field => ([98, 94, 45], GREEN),
        Meadow => ([62, 88, 34], GREEN),
        Wood => ([31, 49, 23], GREEN),
        Scrub => ([48, 66, 31], GREEN),
        Grass => ([49, 84, 30], GREEN),
        Cemetery => ([54, 78, 38], GREEN),
        Sand => ([142, 119, 82], LOOSE),
        Rock => ([98, 96, 92], LOOSE),
        Wetland => ([46, 70, 41], GREEN),
        Asphalt | Carriageway => ([40, 42, 45], TAR),
        Hard | Paving | Sidewalk | TrafficIsland => ([62, 60, 56], PAVED),
        Pitch => ([42, 92, 36], GREEN),
        CourtGreen => ([23, 48, 26], GREEN),
        CourtRed => ([92, 29, 17], LOOSE),
        CourtWhite => ([183, 183, 173], LOOSE),
        Playground => ([128, 92, 60], LOOSE),
        Water => ([5, 15, 19], WET),
        Ballast => ([40, 35, 30], LOOSE),
    }
}

/// What a traced polygon leaves on the grid.
#[derive(Clone, Copy)]
enum Brush {
    Cover([u8; 3], Kind, i16),
    Zone(u8),
    Roof,
}

// Four scanlines per pixel, with fractional horizontal coverage. Store
// only the intersections, keeping the upload and texture size unchanged.
const SAMPLES: usize = 4;
const ROWS: usize = SIZE * SAMPLES;
const UNIT: i16 = 256 / SAMPLES as i16;

fn scanline(y: f32) -> usize {
    (y * SAMPLES as f32 - 0.5).ceil().clamp(0., ROWS as f32) as usize
}

// A span contributes its full weight until the opposite edge. Split
// each change between two adjacent columns according to its position.
fn edge(delta: &mut [i16], x: f32, weight: i16) {
    let i = x as usize;
    let tail = weight.signum() * i16::from(rounded_byte(x.fract() * f32::from(weight.abs())));
    delta[i] += weight - tail;
    delta[i + 1] += tail;
}

fn blend(dst: &mut [u8], src: &[u8], alpha: u16) {
    for (d, &s) in dst.iter_mut().zip(src) {
        *d = ((u32::from(s) * u32::from(alpha) + u32::from(*d) * u32::from(256 - alpha) + 128) >> 8) as u8;
    }
}

/// Mean over `2 * reach + 1` cells along the rows, then along the columns.
fn box_blur(field: &mut Vec<u8>, size: usize, reach: usize) {
    let side = 2 * reach + 1;
    // As exact as a division for up to 16 cells, and in 16 bits.
    debug_assert!(side <= 16);
    let share = (1 << 16) / side as u32 + 1;
    let mean = |sum: u16| ((u32::from(sum) * share) >> 16) as u8;
    // A row with its ends drawn out.
    let mut line = vec![0; size + 2 * reach];
    let mut sums = vec![0u16; size];
    for row in field.chunks_exact_mut(size) {
        line[..reach].fill(row[0]);
        line[reach..reach + size].copy_from_slice(row);
        line[reach + size..].fill(row[size - 1]);
        sums.fill(0);
        for k in 0..side {
            for (sum, &v) in sums.iter_mut().zip(&line[k..]) { *sum += u16::from(v); }
        }
        for (v, &sum) in row.iter_mut().zip(&sums) { *v = mean(sum); }
    }
    let last = field.len() / size - 1;
    let row = |y: usize| y.min(last) * size..(y.min(last) + 1) * size;
    let mut out = vec![0; field.len()];
    sums.fill(0);
    for k in 0..side {
        for (sum, &v) in sums.iter_mut().zip(&field[row(k.saturating_sub(reach))]) { *sum += u16::from(v); }
    }
    for (y, out) in out.chunks_exact_mut(size).enumerate() {
        for (v, &sum) in out.iter_mut().zip(&sums) { *v = mean(sum); }
        let (gone, next) = (&field[row(y.saturating_sub(reach))], &field[row(y + reach + 1)]);
        for ((sum, &gone), &next) in sums.iter_mut().zip(gone).zip(next) { *sum = *sum + u16::from(next) - u16::from(gone); }
    }
    *field = out;
}

/// Coarse cells for the neighbourhood, in land cells.
pub(super) const BLOCK: usize = 4;
const BLOCKS: usize = SIZE / BLOCK;

/// Forecourts are this near a building, metres.
const HOME: f32 = 60.;

/// The highest level within `reach` blocks. Growing steps cover that without
/// a gap, as long as none is longer than what is already covered.
fn spread(field: &mut Vec<u8>, reach: usize) {
    for _ in 0..2 {
        for row in field.chunks_exact_mut(BLOCKS) {
            let mut grown = 0;
            while grown < reach {
                let step = (grown + 1).min(reach - grown);
                let mut old = [0; BLOCKS];
                old.copy_from_slice(row);
                for (x, v) in row.iter_mut().enumerate() {
                    *v = (*v).max(old[x.saturating_sub(step)]).max(old[(x + step).min(BLOCKS - 1)]);
                }
                grown += step;
            }
        }
        *field = (0..BLOCKS * BLOCKS).map(|i| field[i % BLOCKS * BLOCKS + i / BLOCKS]).collect();
    }
}

/// Whether the bounds of a patch meet the grid. Most of a tile is off it.
fn on_grid(areas: &Areas, patch: &Patch, project: impl Fn(Vec2) -> Vec2) -> bool {
    let points = areas.rings[patch.rings.clone()].iter().flat_map(|r| &areas.points[r.clone()]);
    let (lo, hi) = points.fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), &p| (lo.min(p.into()), hi.max(p.into())));
    if lo.x > hi.x { return false; }
    let corners = [lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)].map(project);
    let (low, high) = corners.iter().fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), &p| (lo.min(p), hi.max(p)));
    low.cmplt(Vec2::splat(SIZE as f32 + 1.)).all() && high.cmpgt(Vec2::splat(-1.)).all()
}

/// The block before the middle of a cell, and how far it is from there to the
/// next.
fn between(cell: usize) -> (usize, f32) {
    let p = ((cell as f32 + 0.5) / BLOCK as f32 - 0.5).clamp(0., BLOCKS as f32 - 1.001);
    (p as usize, p.fract())
}

/// A row of blocks at the cells between their middles.
fn fine(blocks: &[f32; BLOCKS]) -> [f32; SIZE] {
    let share: [f32; BLOCK] = std::array::from_fn(|k| (k as f32 + 0.5) / BLOCK as f32);
    let mut out = [0f32; SIZE];
    for (cells, pair) in out[BLOCK / 2..].as_chunks_mut::<BLOCK>().0.iter_mut().zip(blocks.windows(2)) {
        for (out, u) in cells.iter_mut().zip(share) { *out = pair[0] * (1. - u) + pair[1] * u; }
    }
    for x in (0..BLOCK / 2).chain(SIZE - BLOCK / 2..SIZE) {
        let (i, u) = between(x);
        out[x] = blocks[i] * (1. - u) + blocks[i + 1] * u;
    }
    out
}

/// How built up a block is, from its softened share of roofs and its zone.
fn level(dense: f32, zone: f32) -> f32 {
    smoothstep(dense + 0.3 * zone, 0.03, 0.2)
}

fn means(fine: &[u8]) -> Vec<u8> {
    fine.chunks_exact(SIZE * BLOCK).flat_map(|rows| {
        let mut sums = [0u32; BLOCKS];
        for row in rows.chunks_exact(SIZE) {
            for (sum, cells) in sums.iter_mut().zip(row.as_chunks::<BLOCK>().0) {
                *sum += cells.iter().map(|&v| u32::from(v)).sum::<u32>();
            }
        }
        sums.map(|s| (s / (BLOCK * BLOCK) as u32) as u8)
    }).collect()
}

/// Block means softened over about 30 m.
fn neighbourhood(grid: Grid, mut mean: Vec<u8>) -> Vec<u8> {
    for _ in 0..2 {
        box_blur(&mut mean, BLOCKS, grid.in_blocks(11.));
    }
    mean
}

/// The two textures of the land grid.
#[derive(Default)]
pub struct Land {
    pub cover: Vec<[u8; 4]>,
    pub kinds: Vec<Kind>,
}

// Both grids share their cells.
const _: () = assert!(SIZE == super::SIZE);

impl Land {
    /// A local street centreline can stop in an open forecourt. Its rounded
    /// raster cap is no evidence of a raised sidewalk across the entrance.
    pub(super) fn street_ends(&mut self, grid: Grid, segments: &[Segment], roads: &[u8], work: &mut usize) {
        for s in segments {
            if s.structure || s.class > Class::Unclassified || !s.ends.contains(&true) { continue; }
            for (end, a, b) in [(s.ends[0], s.a, s.b), (s.ends[1], s.b, s.a)] {
                if !end { continue; }
                let Some(dir) = (a - b).try_normalize() else { continue };
                // Probe just beyond the blunt cap (half / 1.6). A split
                // way, tile seam or junction still has road there.
                let probe = grid.place(a + dir * (0.85 * s.half));
                if !probe.cmpge(Vec2::ZERO).all() || !probe.cmplt(Vec2::splat(SIZE as f32)).all() { continue; }
                if roads[probe.y as usize * SIZE + probe.x as usize] >= 128 { continue; }
                let apron = Segment { a, b: a + dir * s.half, ends: [false; 2], ..*s };
                raster::visit(grid, &apron, 0..SIZE, work, |_| true, |i, past, _| {
                    let town = smoothstep(f32::from(self.cover[i][3]) / 255., 0.32, 0.52);
                    let weight = town * (1. - smoothstep(past, 2.1, 4.));
                    if weight > 0. {
                        let alpha = (weight * 256.) as u16;
                        blend(&mut self.cover[i][..3], &style(Surface::Asphalt).0, alpha);
                        blend(&mut self.kinds[i], &TAR, alpha);
                    }
                });
            }
        }
    }

    /// Motorways and trunk roads have a shoulder and a verge, never a
    /// sidewalk, however dense the town. `roads` is the distance to any
    /// road: a street beside the highway keeps its own. The trace that
    /// forecourts need stays.
    pub(super) fn open_highways(&mut self, grid: Grid, highways: &[Segment], roads: &[u8], work: &mut usize) {
        for s in highways {
            raster::visit(grid, s, 0..SIZE, work, |_| true, |i, past, _| {
                let nearest = RIM * (1. - f32::from(roads[i]) * (2. / 255.));
                if past <= nearest + 0.5 || nearest > RIM - 0.1 {
                    self.cover[i][3] = self.cover[i][3].min(1);
                }
            });
        }
    }
}

pub(super) struct Painter {
    grid: Grid,
    pub land: Land,
    // Signed subpixel coverage. Opposite sides of a boundary cancel.
    edges: Vec<i16>,
    roofs: Vec<u8>,
    zones: Vec<u8>,
    /// Built-up and zoned levels per block, once softened.
    blocks: [Vec<u8>; 2],
    /// The least town level per block: a trace around every building, for
    /// its forecourt (ground.wgsl).
    least: Vec<u8>,
    rows: Vec<Vec<f32>>,
    /// How coverage changes along a row, all 0 in between.
    delta: Vec<i16>,
    crossings: usize,
    work: usize,
}

const MAX_CROSSINGS: usize = 2 * SIZE * SIZE;

/// Zones and roofs first, then [`Painter::settle`], then the cover.
impl Painter {
    /// Reuses the buffers of `land`.
    pub fn new(grid: Grid, mut land: Land) -> Self {
        let [r, g, b] = MEADOW;
        for (pixels, value) in [(&mut land.cover, [r, g, b, 0]), (&mut land.kinds, GREEN)] {
            pixels.clear();
            pixels.resize(SIZE * SIZE, value);
        }
        Self {
            grid, land, edges: vec![], roofs: vec![0; SIZE * SIZE], zones: vec![0; SIZE * SIZE], blocks: Default::default(), least: vec![],
            rows: vec![vec![]; ROWS], delta: vec![0; SIZE + 2], crossings: MAX_CROSSINGS, work: MAX_WORK,
        }
    }

    pub fn zones(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        for patch in &areas.patches {
            if let Some(level) = patch.surface.zone().filter(|_| on_grid(areas, patch, &project)) {
                self.trace(&areas.points, &areas.rings[patch.rings.clone()], &project, Brush::Zone((level * 255.) as u8));
            }
        }
    }

    /// A service road crossing a paved lot can be a parking aisle. In a
    /// commercial block the bays can be far from any roof, where shade()
    /// still has meadow. Explicit ground cover wins in the next pass.
    pub fn aisles(&mut self, segments: &[Segment], roads: &[u8], work: &mut usize) {
        for s in segments.iter().filter(|s| s.class == Class::Restricted && !s.structure) {
            self.forecourt(s, roads, work);
        }
        let commercial = (Surface::Commercial.zone().unwrap() * 255.) as u8;
        let (zones, kinds) = (&self.zones, Cell::from_mut(&mut self.land.kinds[..]).as_slice_of_cells());
        // Nothing else changes.
        let open = |i: usize| zones[i] >= commercial || kinds[i].get()[1] > 0;
        for s in segments.iter().filter(|s| s.class == Class::Service && !s.structure) {
            raster::visit(self.grid, s, 0..SIZE, work, open, |i, past, _| {
                let nearest = RIM * (1. - f32::from(roads[i]) * (2. / 255.));
                if nearest < RIM && past > nearest + 0.5 { return; }
                let mut kind = kinds[i].get();
                if zones[i] >= commercial {
                    // Allow one car length for perpendicular bays. The
                    // distance grid saturates at RIM, before the bay ends.
                    let alpha = ((1. - smoothstep(past, 5., 7.)) * 256.) as u16;
                    blend(&mut self.land.cover[i][..3], &LOT, alpha);
                    blend(&mut kind, &TAR, alpha);
                } else {
                    // Preserve the lot colour and any grass at its edge.
                    let [_, paving, asphalt, _] = &mut kind;
                    *asphalt = asphalt.saturating_add(*paving);
                    *paving = 0;
                }
                kinds[i].set(kind);
            });
        }
    }

    /// Join a close building to its shared drive. The softened roofs show
    /// where a short apron can reach one. Leave the road distance alone.
    /// As with parking aisles, explicit land cover is still to come.
    fn forecourt(&mut self, street: &Segment, roads: &[u8], work: &mut usize) {
        let grid = self.grid;
        let beyond = street.half + RIM;
        let along = (street.b - street.a).normalize_or_zero();
        let roof = |at| {
            let p = grid.place(at);
            if p.min_element() < 0. || p.max_element() >= SIZE as f32 { return 0.; }
            f32::from(self.roofs[p.y as usize * SIZE + p.x as usize]) / 255.
        };
        raster::visit(grid, street, 0..SIZE, work, |_| true, |i, past, t| {
            // Cover the strip *under* this half of the mapped street too.
            // A narrower measured lane can expose it beside the asphalt.
            if past > RIM + grid.step || !(0. ..=1.).contains(&t) { return; }
            let nearest = RIM * (1. - f32::from(roads[i]) * (2. / 255.));
            if past > nearest + 0.5 && nearest < RIM { return; }
            let kind = &mut self.land.kinds[i];
            if kind[0] == 0 { return; }
            let lane = street.a.lerp(street.b, t);
            let out = (raster::middle(grid, i % SIZE, i / SIZE) - lane).normalize_or_zero();
            let at = lane + out * beyond;
            let mut strength = roof(at);
            // A car-length opening between two garages shares their apron.
            // Look along this side of the drive, never across the street.
            if strength < 0.34 {
                for back in [1.5, 3., 4.5] {
                    let a = roof(at - back * along);
                    if a > strength { strength = strength.max(a.min(roof(at + (6. - back) * along))); }
                }
            }
            if strength <= 0.09 { return; }
            let share = smoothstep(strength, 0.09, 0.34) * (1. - smoothstep(past, RIM, RIM + grid.step));
            let alpha = (256. * share) as u16;
            blend(&mut self.land.cover[i][..3], &LOT, alpha);
            blend(kind, &PAVED, alpha);
        });
    }

    /// Lays the sidewalks of `rows` along the streets that have them.
    pub fn sidewalks(&mut self, rows: Range<usize>, pieces: &[Piece], roads: &[u8], work: &mut usize) {
        for cover in &mut self.land.cover[rows.start * SIZE..rows.end * SIZE] {
            cover[3] = cover[3].min(EDGED);
        }
        let grid = self.grid;
        // Nobody asks for the middle of a road (ground.wgsl `walked`).
        let inside = ((1. + 3. * grid.step / RIM) * 127.5).min(255.) as u8;
        let levels = Cell::from_mut(&mut self.land.cover[..]).as_slice_of_cells();
        let tell = |i: usize, level: u8| { let [r, g, b, _] = levels[i].get(); levels[i].set([r, g, b, level]); };
        // One street's sidewalk goes on across the mouth of the next.
        for laid in [false, true] {
            let open = |i: usize| roads[i] < inside && if laid { levels[i].get()[3] < 255 } else { levels[i].get()[3] > BARE };
            for Piece { road, sides } in pieces.iter().filter(|p| p.sides.iter().any(|s| if laid { s.width != [0.; 2] } else { s.never })) {
                let along = road.b - road.a;
                raster::visit(grid, road, rows.clone(), work, open, |i, past, t| {
                    // Wide streets go on well past the mapped edge. In a corner
                    // the rounded kerb is nearer than either street's own.
                    // Past the end of a piece the next one tells.
                    let nearest = RIM * (1. - f32::from(roads[i]) * (2. / 255.));
                    let corner = if (0. ..=1.).contains(&t) { raster::ROUNDED } else { 0. };
                    if past > nearest + corner + 0.1 && nearest < RIM - 0.1 { return; }
                    let p = raster::middle(grid, i % SIZE, i / SIZE) - road.a;
                    let side = &sides[usize::from(along.perp_dot(p) < 0.)];
                    if !laid {
                        if side.never { tell(i, BARE); }
                        return;
                    }
                    let width = side.width[0] + (side.width[1] - side.width[0]) * t.clamp(0., 1.);
                    if width > 0. { tell(i, levels[i].get()[3].max(EDGED + (width * f32::from(255 - EDGED)) as u8)); }
                });
            }
        }
    }

    #[cfg(test)]
    pub fn cover(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        self.fill(areas, project, |s| s.zone().is_none() && s != Surface::Ballast);
    }

    /// Land cover other than open water and ballast. Painted across both tile
    /// sources before water so one provider's park or wood never buries the
    /// other's river.
    pub fn cover_land(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        self.fill(areas, project, |s| s.zone().is_none() && !matches!(s, Surface::Water | Surface::Ballast));
    }

    /// Open water from all sources, painted over general land cover and below
    /// surveyed street surfaces.
    pub fn water(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        self.fill(areas, project, |s| s == Surface::Water);
    }

    /// Regional surveyed street polygons (Lugano/OSM area:highway), painted
    /// after general land cover and water.
    pub fn surfaces(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        self.fill(areas, project, |s| s >= Surface::Hard);
    }

    /// The ballast of railway tracks, once all maps have painted their cover:
    /// a second one of the same railway land would bury it.
    pub fn tracks(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        self.fill(areas, project, |s| s == Surface::Ballast);
    }

    fn fill(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2, chosen: impl Fn(Surface) -> bool) {
        for patch in areas.patches.iter().filter(|p| chosen(p.surface) && on_grid(areas, p, &project)) {
            let (colour, kind) = style(patch.surface);
            let side = match patch.surface {
                Surface::Carriageway => 1,
                Surface::Sidewalk | Surface::TrafficIsland => -1,
                _ => 0,
            };
            self.trace(&areas.points, &areas.rings[patch.rings.clone()], &project, Brush::Cover(colour, kind, side));
        }
    }

    /// Swiss roads and paths share a class. Only move an existing street
    /// edge, never promote a detached path or paved yard to a street. The
    /// coarse grid cannot resolve a sidewalk. Measured edges still win later.
    pub fn adjust_edges(&self, roads: &mut [u8]) {
        let shift = 0.75 * 127.5 / RIM;
        for (road, &edge) in roads.iter_mut().zip(&self.edges) {
            if edge == 0 { continue; }
            let old = f32::from(*road);
            let weight = (1. - (old - 127.5).abs() / 64.).max(0.);
            let change = f32::from(edge.clamp(-256, 256)) / 256. * shift;
            *road = rounded_byte(old + weight * change);
        }
    }

    /// How much was traced so far, in scanlines crossed.
    pub fn traced(&self) -> usize {
        MAX_CROSSINGS - self.crossings
    }

    pub fn roof(&mut self, points: &[[f32; 2]], rings: &[Range<usize>], project: impl Fn(Vec2) -> Vec2) {
        self.trace(points, rings, &project, Brush::Roof);
    }

    /// Turns roofs and zones into paved lots and the built-up level, with
    /// soft contact shading along the walls. Cover gets a budget of its own.
    #[cfg(test)]
    pub fn settle(&mut self) {
        self.survey();
        for times in 0.. { if !self.soften(times) { break; } }
        self.shade(0..SIZE);
    }

    pub fn survey(&mut self) {
        (self.crossings, self.work) = (MAX_CROSSINGS, MAX_WORK);
        self.least = means(&self.roofs);
        self.blocks = [self.least.clone(), means(&self.zones)].map(|mean| neighbourhood(self.grid, mean));
        spread(&mut self.least, self.grid.in_blocks(HOME));
    }

    /// Blurs the roofs along both sides, done `times` before. In the end
    /// about 3 m each way, or the least a coarser grid can do. True if that
    /// takes another time.
    pub fn soften(&mut self, times: usize) -> bool {
        let reach = (1.5 / self.grid.step).round().max(1.) as usize;
        box_blur(&mut self.roofs, SIZE, reach);
        self.grid.step < 1. && times == 0
    }

    /// The cover is still open country: call it before any is painted.
    pub fn shade(&mut self, rows: Range<usize>) {
        // Meadow with a share of lot, and how dark it is by the roofs near it.
        let lots: [([u8; 3], Kind); 257] = std::array::from_fn(|alpha| {
            let (mut colour, mut kind) = (MEADOW, GREEN);
            blend(&mut colour, &LOT, alpha as u16);
            blend(&mut kind, &PAVED, alpha as u16);
            (colour, kind)
        });
        let shades: [f32; 256] = std::array::from_fn(|near| {
            let near = near as f32 / 255.;
            1. - 0.24 * smoothstep(near, 0.05, 0.6) - 0.26 * smoothstep(near, 0.34, 0.55)
        });
        for y in rows {
            let (j, v) = between(y);
            let [dense, zone] = [0, 1].map(|k| {
                let row = |j: usize| &self.blocks[k][j * BLOCKS..(j + 1) * BLOCKS];
                let mut line = [0f32; BLOCKS];
                for ((out, &a), &b) in line.iter_mut().zip(row(j)).zip(row(j + 1)) {
                    *out = (f32::from(a) * (1. - v) + f32::from(b) * v) / 255.;
                }
                line
            });
            let cells = y * SIZE..(y + 1) * SIZE;
            let near = &self.roofs.as_chunks::<SIZE>().0[y];
            let least = &self.least[y / BLOCK * BLOCKS..][..BLOCKS];
            // Open country is already painted.
            if near.iter().chain(least).all(|&v| v == 0) && dense.iter().chain(&zone).all(|&v| v == 0.) { continue; }
            let [dense, zone] = [&dense, &zone].map(fine);
            let (mut paved, mut town) = ([0f32; SIZE], [0f32; SIZE]);
            for x in 0..SIZE {
                // Gardens fill a suburb. Commercial blocks and old towns are
                // paved from wall to wall.
                // `max` is a call in WebAssembly.
                let zoned = if zone[x] > 0.45 { zone[x] - 0.45 } else { 0. };
                let lot = f32::from(near[x]) / 255. + 1.35 * dense[x] + 0.72 * zoned;
                paved[x] = smoothstep(lot, 0.33, 0.50) * 256.;
                town[x] = level(dense[x], zone[x]) * 255.;
            }
            for (x, (cover, kinds)) in self.land.cover[cells.clone()].iter_mut().zip(&mut self.land.kinds[cells]).enumerate() {
                let (colour, kind) = lots[paved[x] as usize];
                let dark = shades[usize::from(near[x])];
                let [r, g, b] = if dark < 1. { colour.map(|c| (f32::from(c) * dark) as u8) } else { colour };
                *cover = [r, g, b, (town[x] as u8).max(least[x / BLOCK].min(1))];
                *kinds = kind;
            }
        }
    }

    fn trace(&mut self, points: &[[f32; 2]], rings: &[Range<usize>], project: &impl Fn(Vec2) -> Vec2, brush: Brush) {
        if self.crossings == 0 || self.work == 0 { return; }
        let (mut low, mut high) = (ROWS, 0);
        for ring in rings {
            let points = &points[ring.clone()];
            let Some(&last) = points.last() else { continue };
            let mut a = project(Vec2::from(last));
            for &point in points {
                let b = project(Vec2::from(point));
                let [start, end] = if a.y < b.y { [a.y, b.y] } else { [b.y, a.y] }.map(scanline);
                if start < end {
                    if end - start > self.crossings {
                        self.crossings = 0;
                        self.rows.iter_mut().for_each(Vec::clear);
                        return;
                    }
                    self.crossings -= end - start;
                    low = low.min(start);
                    high = high.max(end);
                    let slope = (b.x - a.x) / (b.y - a.y);
                    for y in start..end {
                        let dy = (y as f32 + 0.5) / SAMPLES as f32 - a.y;
                        self.rows[y].push((a.x + dy * slope).clamp(0., SIZE as f32));
                    }
                }
                a = b;
            }
        }
        for y in low / SAMPLES..high.div_ceil(SAMPLES) {
            self.fill_row(y, brush);
        }
    }

    fn fill_row(&mut self, y: usize, brush: Brush) {
        let delta = &mut self.delta;
        let (mut left, mut right) = (SIZE, 0);
        for row in &mut self.rows[y * SAMPLES..(y + 1) * SAMPLES] {
            // Even-odd fill across all rings preserves courtyards and islands.
            if row.len() > 1 { row.sort_unstable_by(f32::total_cmp); }
            for span in row.as_chunks::<2>().0 {
                if span[0] >= span[1] { continue; }
                left = left.min(span[0] as usize);
                right = right.max(span[1].ceil() as usize);
                edge(delta, span[0], UNIT);
                edge(delta, span[1], -UNIT);
            }
            row.clear();
        }
        if left >= right { return; }
        let steps = &mut delta[left..(right + 2).min(SIZE + 2)];
        let width = right - left;
        let enough = width <= self.work;
        self.work = if enough { self.work - width } else { 0 };
        let mut alpha = 0;
        let mut from = 0;
        while enough && from < width {
            // Within a large area nothing changes for long.
            alpha += steps[from];
            let to = (from + 1..width).find(|&i| steps[i] != 0).unwrap_or(width);
            let cells = y * SIZE + left + from..y * SIZE + left + to;
            from = to;
            let alpha = alpha as u16;
            if let Brush::Cover(_, _, side) = brush {
                if side != 0 && self.grid.step < 1. {
                    if self.edges.is_empty() { self.edges.resize(SIZE * SIZE, 0); }
                    for value in &mut self.edges[cells.clone()] {
                        *value = value.saturating_add(side * alpha as i16);
                    }
                }
            }
            match brush {
                Brush::Cover(colour, kind, _) if alpha == 256 => {
                    self.land.cover[cells.clone()].iter_mut().for_each(|c| c[..3].copy_from_slice(&colour));
                    self.land.kinds[cells].fill(kind);
                }
                Brush::Cover(colour, kind, _) => {
                    self.land.cover[cells.clone()].iter_mut().for_each(|c| blend(&mut c[..3], &colour, alpha));
                    self.land.kinds[cells].iter_mut().for_each(|k| blend(k, &kind, alpha));
                }
                Brush::Zone(level) => self.zones[cells].iter_mut().for_each(|z| blend(std::slice::from_mut(z), &[level], alpha)),
                Brush::Roof => self.roofs[cells].iter_mut().for_each(|r| blend(std::slice::from_mut(r), &[255], alpha)),
            }
        }
        steps.fill(0);
    }
}

#[cfg(test)]
mod tests;
