//! Scan convert ground cover on the land grid: open meadow, then paved
//! lots around buildings, then the mapped classes, all in linear RGB. Alpha
//! holds how built up the neighbourhood is. `kinds` weighs the materials.
use super::super::rounded_byte;
use super::raster::{self, Segment};
use super::walks::Piece;
use super::{Class, Grid, Vec2, MAX_WORK, RIM};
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
        Asphalt => ([40, 42, 45], TAR),
        Paving => ([62, 60, 56], PAVED),
        Pitch => ([42, 92, 36], GREEN),
        Playground => ([128, 92, 60], LOOSE),
        Water => ([5, 15, 19], WET),
        Ballast => ([40, 35, 30], LOOSE),
    }
}

/// What a traced polygon leaves on the grid.
#[derive(Clone, Copy)]
enum Brush {
    Cover([u8; 3], Kind),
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

fn ease(low: f32, high: f32, v: f32) -> f32 {
    let t = ((v - low) / (high - low)).clamp(0., 1.);
    t * t * (3. - 2. * t)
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
    ease(0.03, 0.2, dense + 0.3 * zone)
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
                    let town = ease(0.32, 0.52, f32::from(self.cover[i][3]) / 255.);
                    let weight = town * (1. - ease(2.1, 4., past));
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
            grid, land, roofs: vec![0; SIZE * SIZE], zones: vec![0; SIZE * SIZE], blocks: Default::default(), least: vec![],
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
                    let alpha = ((1. - ease(5., 7., past)) * 256.) as u16;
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
            let share = ease(0.09, 0.34, strength) * (1. - ease(RIM, RIM + grid.step, past));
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

    pub fn cover(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        self.fill(areas, project, |s| s.zone().is_none() && s != Surface::Ballast);
    }

    /// The ballast of railway tracks, once all maps have painted their cover:
    /// a second one of the same railway land would bury it.
    pub fn tracks(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        self.fill(areas, project, |s| s == Surface::Ballast);
    }

    fn fill(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2, chosen: impl Fn(Surface) -> bool) {
        for patch in areas.patches.iter().filter(|p| chosen(p.surface) && on_grid(areas, p, &project)) {
            let (colour, kind) = style(patch.surface);
            self.trace(&areas.points, &areas.rings[patch.rings.clone()], &project, Brush::Cover(colour, kind));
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
            1. - 0.24 * ease(0.05, 0.6, near) - 0.26 * ease(0.34, 0.55, near)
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
                paved[x] = ease(0.33, 0.50, lot) * 256.;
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
            match brush {
                Brush::Cover(colour, kind) if alpha == 256 => {
                    self.land.cover[cells.clone()].iter_mut().for_each(|c| c[..3].copy_from_slice(&colour));
                    self.land.kinds[cells].fill(kind);
                }
                Brush::Cover(colour, kind) => {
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
mod tests {
    use super::*;
    use crate::render::layers::street_map::{NEAR, STEP};

    fn square(low: f32, high: f32) -> Vec<[f32; 2]> {
        vec![[low, low], [high, low], [high, high], [low, high]]
    }

    fn areas(points: Vec<[f32; 2]>, surface: Surface) -> Areas {
        let rings: Vec<_> = (0..points.len().div_ceil(4)).map(|i| i * 4..((i + 1) * 4).min(points.len())).collect();
        Areas { points, patches: vec![Patch::new(0..rings.len(), surface)], rings, tracks: vec![] }
    }

    #[test]
    fn diagonal_and_flat_borders_have_fractional_coverage() {
        let areas = areas(vec![[0., 0.25], [4., 0.25], [0., 4.25]], Surface::Water);
        let mut painter = Painter::new(NEAR, Land::default());
        painter.cover(&areas, |p| p);
        let land = painter.land;
        let water = |i: usize| land.kinds[i][3];
        assert_eq!([1, SIZE + 1, SIZE + 2, SIZE + 3, SIZE + 4].map(water), [191, 255, 183, 8, 0]);
        assert_eq!(land.cover[SIZE + 1][..3], style(Surface::Water).0);
    }

    /// Its light comes from the sky it mirrors (`water_lit`).
    #[test]
    fn water_is_darker_than_any_land() {
        let light = |s: Surface| style(s).0.iter().map(|&v| u32::from(v)).sum::<u32>();
        let land = [Surface::Railway, Surface::Wood, Surface::Scrub, Surface::Asphalt, Surface::Paving, Surface::Ballast];
        assert!(land.into_iter().all(|s| light(s) > 2 * light(Surface::Water)));
    }

    #[test]
    fn clipped_lake_leaves_island_and_outside_unpainted() {
        let mut points = square(-3., 9.);
        points.extend(square(3., 6.));
        let areas = areas(points, Surface::Water);
        let mut painter = Painter::new(NEAR, Land::default());
        painter.cover(&areas, |p| p);
        let land = painter.land;
        assert_eq!([0, 4 * SIZE + 5, 4 * SIZE + 6, 9].map(|i| land.kinds[i]), [WET, GREEN, WET, GREEN]);
        let mut limited = Painter::new(NEAR, land);
        limited.crossings = 1;
        limited.cover(&areas, |p| p);
        assert!(limited.land.kinds.iter().all(|&k| k == GREEN));
    }

    #[test]
    fn farms_keep_their_meadow_and_town_blocks_are_paved() {
        let paint = |step: usize, zone: Option<Surface>| {
            let mut painter = Painter::new(NEAR, Land::default());
            if let Some(zone) = zone {
                painter.zones(&areas(square(0., SIZE as f32), zone), |p| p);
            }
            for i in (0..SIZE).step_by(step) {
                for j in (0..SIZE).step_by(step) {
                    let (x, y) = (i as f32, j as f32);
                    painter.roof(&[[x, y], [x + 14., y], [x + 14., y + 14.], [x, y + 14.]], std::slice::from_ref(&(0..4)), |p| p);
                }
            }
            painter.settle();
            painter.land
        };
        // Midway between four houses near the centre of the grid.
        let between = |step: usize| {
            let k = SIZE / 2 / step * step + 14 + (step - 14) / 2;
            k * SIZE + k
        };
        let farm = paint(256, None);
        assert_eq!(farm.kinds[between(256)], GREEN);
        assert!(farm.cover[between(256)][3] < 20);
        let suburb = paint(40, Some(Surface::Residential));
        assert!(suburb.kinds[between(40)][0] > 200 && suburb.cover[between(40)][3] > 200);
        let centre = paint(20, Some(Surface::Commercial));
        assert!(centre.kinds[between(20)][1] > 230);
    }

    #[test]
    fn a_lone_house_leaves_a_trace_of_town_without_paving() {
        let mut painter = Painter::new(NEAR, Land::default());
        let (a, b) = (SIZE as f32 / 2., SIZE as f32 / 2. + 14.);
        painter.roof(&[[a, a], [b, a], [b, b], [a, b]], std::slice::from_ref(&(0..4)), |p| p);
        painter.settle();
        let at = |metres: usize| (SIZE / 2 + 7) * SIZE + SIZE / 2 + 14 + metres * 4 / 3;
        assert_eq!([20, 40, 55, 75].map(|m| painter.land.cover[at(m)][3]), [1, 1, 1, 0]);
        assert!([20, 40, 55].iter().all(|&m| painter.land.kinds[at(m)] == GREEN));
    }

    #[test]
    fn parking_aisles_open_onto_paving_but_leave_grass_and_the_next_street_alone() {
        let aisle = Segment { a: Vec2::new(-30., 0.), b: Vec2::new(30., 0.), half: 2.1, ends: [false; 2], structure: false, class: Class::Service };
        let shift = Vec2::new(0., 9.);
        let street = Segment { a: aisle.a + shift, b: aisle.b + shift, class: Class::Residential, ..aisle };
        let segments = [aisle, street];
        let mut roads = vec![0; SIZE * SIZE];
        raster::draw(&segments, &mut roads, &mut { MAX_WORK });
        let at = |row| (SIZE / 2 + row) * SIZE + SIZE / 2;
        let mut painter = Painter::new(NEAR, Land::default());
        painter.land.kinds.fill(PAVED);
        painter.land.kinds[at(4)] = GREEN;
        painter.aisles(&segments, &roads, &mut { MAX_WORK });
        assert_eq!([3, 4, 5, 7, 9].map(|row| painter.land.kinds[at(row)]), [TAR, GREEN, TAR, PAVED, PAVED]);

        painter.zones(&areas(square(0., SIZE as f32), Surface::Commercial), |p| p);
        let bay = at(0) - 9 * SIZE;
        painter.land.kinds[bay] = GREEN;
        painter.aisles(&segments, &roads, &mut { MAX_WORK });
        assert_eq!(painter.land.kinds[bay], TAR);
        assert_eq!(painter.land.kinds[at(4)], TAR);
        assert_eq!(painter.land.kinds[at(7)], PAVED);
        painter.cover(&areas(square(0., SIZE as f32), Surface::Grass), |p| p);
        assert_eq!(painter.land.kinds[at(4)], GREEN);
    }

    #[test]
    fn only_close_roofs_reach_their_shared_drive_and_mapped_grass_still_wins() {
        let lane = Segment { a: Vec2::new(-50., 0.), b: Vec2::new(50., 0.), half: 2.5, ends: [false; 2], structure: false, class: Class::Restricted };
        let mut roads = vec![0; SIZE * SIZE];
        raster::draw(&[lane], &mut roads, &mut { MAX_WORK });
        let mut painter = Painter::new(NEAR, Land::default());
        for edge in [5., -21.] {
            let roof = [[-6., edge], [6., edge], [6., edge + 8.], [-6., edge + 8.]];
            painter.roof(&roof, std::slice::from_ref(&(0..roof.len())), |p| NEAR.place(p));
        }
        painter.settle();
        let sample = |x, y| NEAR.index(y) * SIZE + NEAR.index(x);
        let yard = sample(0., 3.);
        assert_eq!(painter.land.kinds[yard], GREEN);
        painter.aisles(&[lane], &roads, &mut { MAX_WORK });
        assert_eq!(painter.land.kinds[yard], PAVED);
        assert_eq!(painter.land.kinds[sample(0., 1.)], PAVED);
        assert_eq!(painter.land.kinds[sample(0., -1.)], GREEN);
        assert_eq!(painter.land.kinds[sample(0., -3.)], GREEN);
        assert_eq!(painter.land.kinds[sample(15., 3.)], GREEN);
        painter.cover(&areas(square(0., SIZE as f32), Surface::Grass), |p| p);
        assert_eq!(painter.land.kinds[yard], GREEN);
    }

    #[test]
    fn join_close_garages_but_leave_the_garden_between_houses() {
        let lane = Segment { a: Vec2::new(-50., 0.), b: Vec2::new(50., 0.), half: 2.5, ends: [false; 2], structure: false, class: Class::Restricted };
        let mut roads = vec![0; SIZE * SIZE];
        raster::draw(&[lane], &mut roads, &mut { MAX_WORK });
        let mut painter = Painter::new(NEAR, Land::default());
        for x in [-17., 0., 24.] {
            let roof = [[x - 6., 5.], [x + 6., 5.], [x + 6., 13.], [x - 6., 13.]];
            painter.roof(&roof, std::slice::from_ref(&(0..roof.len())), |p| NEAR.place(p));
        }
        painter.settle();
        let sample = |x, y| NEAR.index(y) * SIZE + NEAR.index(x);
        let gate = sample(-8.5, 3.);
        let hold = [sample(12., 3.), sample(-8.5, -3.)];
        let before = hold.map(|i| painter.land.kinds[i]);
        assert!(painter.land.kinds[gate][0] > 200 && before.iter().all(|kind| kind[0] > 200));
        painter.aisles(&[lane], &roads, &mut { MAX_WORK });
        assert_eq!(painter.land.kinds[gate], PAVED);
        assert_eq!(hold.map(|i| painter.land.kinds[i]), before);
        painter.cover(&areas(square(0., SIZE as f32), Surface::Grass), |p| p);
        assert_eq!(painter.land.kinds[gate], GREEN);
    }

    #[test]
    fn opens_only_unconnected_local_street_ends_in_town() {
        let street = Segment { a: Vec2::new(-30., 0.), b: Vec2::ZERO, half: 3., ends: [true; 2], structure: false, class: Class::Residential };
        let draw = |segments: &[Segment], town| {
            let mut land = Land { cover: vec![[0, 0, 0, town]; SIZE * SIZE], kinds: vec![GREEN; SIZE * SIZE] };
            let mut roads = vec![0; SIZE * SIZE];
            raster::draw(segments, &mut roads, &mut { MAX_WORK });
            land.street_ends(NEAR, segments, &roads, &mut { MAX_WORK });
            let at = |x: isize, y: usize| land.kinds[(SIZE / 2 + y) * SIZE + (SIZE as isize / 2 + x) as usize];
            [at(4, 0), at(0, 5), at(-20, 5)]
        };
        assert_eq!(draw(&[street], 255), [TAR, TAR, GREEN]);
        assert_eq!(draw(&[street], 0), [GREEN; 3]);
        let split = Segment { a: Vec2::ZERO, b: -street.a, ..street };
        let crossing = Segment { a: street.a.perp(), b: -street.a.perp(), ..street };
        for other in [split, crossing] {
            assert_eq!(draw(&[street, other], 255), [GREEN; 3]);
        }
    }

    #[test]
    fn highways_lose_their_sidewalk_and_the_street_beside_keeps_it() {
        let mut land = Land { cover: vec![[0, 0, 0, 255]; SIZE * SIZE], kinds: vec![] };
        let road = |y: f32, half| Segment { a: Vec2::new(-90., y), b: Vec2::new(90., y), half, ends: [true; 2], structure: false, class: crate::scenery::details::Class::Residential };
        let (motorway, street) = (road(0., 5.6), road(16., 3.));
        let mut roads = vec![0; SIZE * SIZE];
        raster::draw(&[motorway, street], &mut roads, &mut { MAX_WORK });
        land.open_highways(NEAR, &[motorway], &roads, &mut { MAX_WORK });
        let town = |y: f32| land.cover[((y / 0.75) as usize + SIZE / 2) * SIZE + SIZE / 2][3];
        assert_eq!([0., 6.5, 8., 12., 16., 20.].map(town), [1, 1, 1, 255, 255, 255]);
    }

    #[test]
    fn a_level_spreads_as_far_as_asked_and_no_further() {
        for reach in [1, 4, 10, 20] {
            let mut field = vec![0; BLOCKS * BLOCKS];
            (field[60 * BLOCKS + 50], field[3]) = (9, 7);
            spread(&mut field, reach);
            for (i, &v) in field.iter().enumerate() {
                let (x, y) = (i % BLOCKS, i / BLOCKS);
                let within = |a: usize, b: usize| x.abs_diff(a) <= reach && y.abs_diff(b) <= reach;
                assert_eq!(v, if within(50, 60) { 9 } else if within(3, 0) { 7 } else { 0 }, "{x} {y} {reach}");
            }
        }
    }

    #[test]
    fn a_sidewalk_tapers_away_and_takes_the_corner() {
        use super::super::walks::Beside;
        let street = |a: [f32; 2], b: [f32; 2]| Segment { a: a.into(), b: b.into(), half: 3., ends: [true; 2], structure: false, class: Class::Residential };
        let none = Beside { width: [0.; 2], never: true };
        let along = |width: [f32; 2]| Beside { width, never: false };
        // Along the north until 4 m past the middle, and none along the south.
        let pieces = [
            Piece { road: street([-180., 0.], [0., 0.]), sides: [along([1.; 2]), none] },
            Piece { road: street([0., 0.], [4., 0.]), sides: [along([1., 0.]), none] },
            Piece { road: street([4., 0.], [180., 0.]), sides: [along([0.; 2]), none] },
            Piece { road: street([-60., 180.], [-60., 0.]), sides: [along([1.; 2]); 2] },
        ];
        let mut roads = vec![0; SIZE * SIZE];
        raster::draw(&pieces.map(|p| p.road), &mut roads, &mut { MAX_WORK });
        let mut painter = Painter::new(NEAR, Land { cover: vec![], kinds: vec![] });
        painter.land.cover.fill([0, 0, 0, 200]);
        for rows in [0..200, 200..SIZE] { painter.sidewalks(rows, &pieces, &roads, &mut { MAX_WORK }); }
        let at = |x: f32, y: f32| painter.land.cover[((y / STEP) as isize + SIZE as isize / 2) as usize * SIZE + ((x / STEP) as isize + SIZE as isize / 2) as usize][3];
        assert_eq!([-100., -30., -2., 7., 90.].map(|x| at(x, 4.)), [255, 255, 255, EDGED, EDGED]);
        assert!((130..220).contains(&at(2., 4.)), "{}", at(2., 4.));
        assert_eq!([-100., 90.].map(|x| at(x, -4.)), [BARE; 2]);
        for i in 0..40 {
            let (x, y) = (-56.5 + 0.25 * (i % 7) as f32, 3.5 + 0.25 * (i / 7) as f32);
            assert_eq!(at(x, y), 255, "{x} {y}");
        }
    }

    #[test]
    fn only_patches_that_meet_the_grid_are_traced() {
        let meets = |low, high| {
            let areas = areas(square(low, high), Surface::Water);
            on_grid(&areas, &areas.patches[0], |p| p)
        };
        assert!(meets(-900., 900.) && meets(-9., 3.) && meets(500., 900.));
        assert!(!meets(-90., -5.) && !meets(520., 900.));
    }

    #[test]
    fn blur_is_the_mean_along_the_rows_then_the_columns() {
        // As an exact division rounds it.
        let rough: Vec<u8> = (0..32 * 32).map(|i| (i * i * 37 % 256) as u8).collect();
        for reach in [1, 2, 4, 7] {
            let mean = |field: &[u8], step: usize, x: usize, first: usize| {
                let sum: usize = (0..2 * reach + 1).map(|k| usize::from(field[first + (x + k).saturating_sub(reach).min(31) * step])).sum();
                (sum / (2 * reach + 1)) as u8
            };
            let rows: Vec<u8> = (0..32 * 32).map(|i| mean(&rough, 1, i % 32, i / 32 * 32)).collect();
            let both: Vec<u8> = (0..32 * 32).map(|i| mean(&rows, 32, i / 32, i % 32)).collect();
            let mut soft = rough.clone();
            box_blur(&mut soft, 32, reach);
            assert!(soft == both, "{reach}");
        }
    }
}
