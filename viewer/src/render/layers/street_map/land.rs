//! Scan convert ground cover on the land grid: open meadow, then paved
//! lots around buildings, then the mapped classes, all in linear RGB. Alpha
//! holds how built up the neighbourhood is. `kinds` weighs the materials.
use super::raster::{self, Segment};
use super::{Class, Vec2, MAX_WORK, RIM, STEP};
use crate::scenery::mvt::ground::{Areas, Surface};
use std::ops::Range;

/// The grid spans the same square as the road distance (street_map.rs).
pub const SIZE: usize = 512;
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
        Field => ([98, 94, 45], GREEN),
        Meadow => ([62, 88, 34], GREEN),
        Wood => ([31, 49, 23], GREEN),
        Scrub => ([48, 66, 31], GREEN),
        Grass => ([49, 84, 30], GREEN),
        Cemetery => ([54, 78, 38], GREEN),
        Sand => ([142, 119, 82], LOOSE),
        Rock => ([98, 96, 92], LOOSE),
        Wetland => ([46, 70, 41], GREEN),
        Rail => ([78, 71, 64], LOOSE),
        Asphalt => ([40, 42, 45], TAR),
        Paving => ([90, 86, 78], PAVED),
        Pitch => ([42, 92, 36], GREEN),
        Playground => ([128, 92, 60], LOOSE),
        Water => ([18, 52, 74], WET),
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
    let tail = (x.fract() * f32::from(weight)).round() as i16;
    delta[i] += weight - tail;
    delta[i + 1] += tail;
}

fn blend(dst: &mut [u8], src: &[u8], alpha: u16) {
    for (d, &s) in dst.iter_mut().zip(src) {
        *d = ((u32::from(s) * u32::from(alpha) + u32::from(*d) * u32::from(256 - alpha) + 128) >> 8) as u8;
    }
}

/// Mean over `2 * reach + 1` cells along rows, then transposed: twice
/// blurs both axes and restores the layout.
fn box_blur(field: &mut Vec<u8>, size: usize, reach: usize) {
    let side = 2 * reach + 1;
    let mut out = vec![0; size * size];
    for (y, row) in field.chunks_exact(size).enumerate() {
        let at = |x: isize| u32::from(row[x.clamp(0, size as isize - 1) as usize]);
        let mut sum: u32 = (0..side).map(|k| at(k as isize - reach as isize)).sum();
        for x in 0..size {
            out[x * size + y] = (sum / side as u32) as u8;
            sum = sum + at((x + reach + 1) as isize) - at(x as isize - reach as isize);
        }
    }
    *field = out;
}

fn ease(low: f32, high: f32, v: f32) -> f32 {
    let t = ((v - low) / (high - low)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// Coarse cells for the neighbourhood, in land cells.
const BLOCK: usize = 4;
const BLOCKS: usize = SIZE / BLOCK;

/// Block means softened over about 30 m.
fn neighbourhood(fine: &[u8]) -> Vec<u8> {
    let mut sums = vec![0u32; BLOCKS * BLOCKS];
    for (i, &v) in fine.iter().enumerate() {
        sums[i / SIZE / BLOCK * BLOCKS + i % SIZE / BLOCK] += u32::from(v);
    }
    let mut mean: Vec<u8> = sums.into_iter().map(|s| (s / (BLOCK * BLOCK) as u32) as u8).collect();
    for _ in 0..4 {
        box_blur(&mut mean, BLOCKS, 4);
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
    pub(super) fn street_ends(&mut self, segments: &[Segment], roads: &[u8], work: &mut usize) {
        for s in segments {
            if s.structure || s.class > Class::Unclassified || !s.ends.contains(&true) { continue; }
            for (end, a, b) in [(s.ends[0], s.a, s.b), (s.ends[1], s.b, s.a)] {
                if !end { continue; }
                let Some(dir) = (a - b).try_normalize() else { continue };
                // Probe just beyond the blunt cap (half / 1.6). A split
                // way, tile seam or junction still has road there.
                let probe = (a + dir * (0.85 * s.half)) / STEP + Vec2::splat(SIZE as f32 * 0.5);
                if !probe.cmpge(Vec2::ZERO).all() || !probe.cmplt(Vec2::splat(SIZE as f32)).all() { continue; }
                if roads[probe.y as usize * SIZE + probe.x as usize] >= 128 { continue; }
                let apron = Segment { a, b: a + dir * s.half, ends: [false; 2], ..*s };
                raster::visit(&apron, work, |i, near| {
                    let town = ease(0.32, 0.52, f32::from(self.cover[i][3]) / 255.);
                    let weight = town * (1. - ease(2.1, 4., near.d));
                    if weight > 0. {
                        let alpha = (weight * 256.) as u16;
                        blend(&mut self.cover[i][..3], &style(Surface::Asphalt).0, alpha);
                        blend(&mut self.kinds[i], &TAR, alpha);
                    }
                });
            }
        }
    }

    /// Streets up to tertiary meet front gardens directly. A sidewalk needs
    /// paved ground beside them, or a kerb the car measured (ground.wgsl).
    pub(super) fn garden_streets(&mut self, segments: &[Segment], roads: &[u8], work: &mut usize) {
        const EDGED: f32 = 0.31 * 255.;
        for s in segments.iter().filter(|s| s.class <= Class::Tertiary) {
            raster::visit(s, work, |i, near| {
                let nearest = RIM * (1. - f32::from(roads[i]) * (2. / 255.));
                if near.d > nearest + 0.5 { return; }
                let green = f32::from(self.kinds[i][0]) / 255.;
                let town = f32::from(self.cover[i][3]);
                self.cover[i][3] = (town + (town.min(EDGED) - town) * green) as u8;
            });
        }
    }

    /// Motorways and trunk roads have a shoulder and a verge, never a
    /// sidewalk, however dense the town. `roads` is the distance to any
    /// road: a street beside the highway keeps its own.
    pub(super) fn open_highways(&mut self, highways: &[Segment], roads: &[u8], work: &mut usize) {
        for s in highways {
            raster::visit(s, work, |i, near| {
                let nearest = RIM * (1. - f32::from(roads[i]) * (2. / 255.));
                if near.d <= nearest + 0.5 || nearest > RIM - 0.1 {
                    self.cover[i][3] = 0;
                }
            });
        }
    }
}

pub(super) struct Painter {
    pub land: Land,
    roofs: Vec<u8>,
    zones: Vec<u8>,
    /// Built-up and zoned levels per block, once softened.
    blocks: [Vec<u8>; 2],
    rows: Vec<Vec<f32>>,
    crossings: usize,
    work: usize,
}

const MAX_CROSSINGS: usize = 2 * SIZE * SIZE;

/// Zones and roofs first, then [`Painter::settle`], then the cover.
impl Painter {
    /// Reuses the buffers of `land`.
    pub fn new(mut land: Land) -> Self {
        let [r, g, b] = MEADOW;
        for (pixels, value) in [(&mut land.cover, [r, g, b, 0]), (&mut land.kinds, GREEN)] {
            pixels.clear();
            pixels.resize(SIZE * SIZE, value);
        }
        Self {
            land, roofs: vec![0; SIZE * SIZE], zones: vec![0; SIZE * SIZE], blocks: Default::default(),
            rows: vec![vec![]; ROWS], crossings: MAX_CROSSINGS, work: MAX_WORK,
        }
    }

    pub fn zones(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        for patch in &areas.patches {
            if let Some(level) = patch.surface.zone() {
                self.trace(&areas.points, &areas.rings[patch.rings.clone()], &project, Brush::Zone((level * 255.) as u8));
            }
        }
    }

    /// A service road crossing a paved lot can be a parking aisle. In a
    /// commercial block the bays can be far from any roof, where shade()
    /// still has meadow. Explicit ground cover wins in the next pass.
    pub fn aisles(&mut self, segments: &[Segment], roads: &[u8], work: &mut usize) {
        let commercial = (Surface::Commercial.zone().unwrap() * 255.) as u8;
        for s in segments.iter().filter(|s| s.class == Class::Service && !s.structure) {
            raster::visit(s, work, |i, near| {
                let nearest = RIM * (1. - f32::from(roads[i]) * (2. / 255.));
                if nearest < RIM && near.d > nearest + 0.5 { return; }
                let kind = &mut self.land.kinds[i];
                if self.zones[i] >= commercial {
                    // Allow one car length for perpendicular bays. The
                    // distance grid saturates at RIM, before the bay ends.
                    let alpha = ((1. - ease(5., 7., near.d)) * 256.) as u16;
                    blend(&mut self.land.cover[i][..3], &LOT, alpha);
                    blend(kind, &TAR, alpha);
                } else {
                    // Preserve the lot colour and any grass at its edge.
                    let [_, paving, asphalt, _] = kind;
                    *asphalt = asphalt.saturating_add(*paving);
                    *paving = 0;
                }
            });
        }
    }

    pub fn cover(&mut self, areas: &Areas, project: impl Fn(Vec2) -> Vec2) {
        for patch in areas.patches.iter().filter(|p| p.surface.zone().is_none()) {
            let (colour, kind) = style(patch.surface);
            self.trace(&areas.points, &areas.rings[patch.rings.clone()], &project, Brush::Cover(colour, kind));
        }
    }

    pub fn roof(&mut self, points: &[[f32; 2]], rings: &[Range<usize>], project: impl Fn(Vec2) -> Vec2) {
        self.trace(points, rings, &project, Brush::Roof);
    }

    /// Turns roofs and zones into paved lots and the built-up level, with
    /// soft contact shading along the walls. Cover gets a budget of its own.
    #[cfg(test)]
    pub fn settle(&mut self) {
        self.soften();
        self.shade(0..SIZE);
    }

    pub fn soften(&mut self) {
        (self.crossings, self.work) = (MAX_CROSSINGS, MAX_WORK);
        self.blocks = [neighbourhood(&self.roofs), neighbourhood(&self.zones)];
        for _ in 0..4 {
            box_blur(&mut self.roofs, SIZE, 2);
        }
    }

    pub fn shade(&mut self, rows: Range<usize>) {
        let axis = |v: usize| {
            let p = ((v as f32 + 0.5) / BLOCK as f32 - 0.5).clamp(0., BLOCKS as f32 - 1.001);
            (p as usize, p.fract())
        };
        for y in rows {
            let (j, v) = axis(y);
            let [dense, zone] = [0, 1].map(|k| {
                let row = |j: usize| &self.blocks[k][j * BLOCKS..(j + 1) * BLOCKS];
                let mut line = [0f32; BLOCKS];
                for ((out, &a), &b) in line.iter_mut().zip(row(j)).zip(row(j + 1)) {
                    *out = (f32::from(a) * (1. - v) + f32::from(b) * v) / 255.;
                }
                line
            });
            let cells = y * SIZE..(y + 1) * SIZE;
            let near = &self.roofs[cells.clone()];
            // Open country is already painted.
            if near.iter().all(|&v| v == 0) && dense.iter().chain(&zone).all(|&v| v == 0.) { continue; }
            for (x, (cover, kinds)) in self.land.cover[cells.clone()].iter_mut().zip(&mut self.land.kinds[cells]).enumerate() {
                let (i, u) = axis(x);
                let [dense, zone] = [&dense, &zone].map(|line| line[i] * (1. - u) + line[i + 1] * u);
                let near = f32::from(near[x]) / 255.;
                // Gardens fill a suburb. Commercial blocks and old towns are
                // paved from wall to wall.
                let lot = ease(0.33, 0.50, near + 1.35 * dense + 0.72 * (zone - 0.45).max(0.));
                if lot > 0. {
                    let alpha = (lot * 256.) as u16;
                    blend(&mut cover[..3], &LOT, alpha);
                    blend(kinds, &PAVED, alpha);
                }
                if near > 0.05 {
                    let shade = 1. - 0.24 * ease(0.05, 0.6, near) - 0.26 * ease(0.34, 0.55, near);
                    for c in &mut cover[..3] {
                        *c = (f32::from(*c) * shade) as u8;
                    }
                }
                cover[3] = (ease(0.03, 0.2, dense + 0.3 * zone) * 255.) as u8;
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
                let start = scanline(a.y.min(b.y));
                let end = scanline(a.y.max(b.y));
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
        let mut delta = [0i16; SIZE + 2];
        let (mut left, mut right) = (SIZE, 0);
        for row in &mut self.rows[y * SAMPLES..(y + 1) * SAMPLES] {
            // Even-odd fill across all rings preserves courtyards and islands.
            row.sort_unstable_by(f32::total_cmp);
            for span in row.chunks_exact(2) {
                if span[0] >= span[1] { continue; }
                left = left.min(span[0] as usize);
                right = right.max(span[1].ceil() as usize);
                edge(&mut delta, span[0], UNIT);
                edge(&mut delta, span[1], -UNIT);
            }
            row.clear();
        }
        if left >= right { return; }
        let width = right - left;
        if width > self.work {
            self.work = 0;
            return;
        }
        self.work -= width;
        let mut alpha = 0i16;
        for (i, step) in (y * SIZE + left..).zip(&delta[left..right]) {
            alpha += step;
            let alpha = alpha as u16;
            match brush {
                Brush::Cover(colour, kind) => {
                    blend(&mut self.land.cover[i][..3], &colour, alpha);
                    blend(&mut self.land.kinds[i], &kind, alpha);
                }
                Brush::Zone(level) => blend(&mut self.zones[i..=i], &[level], alpha),
                Brush::Roof => blend(&mut self.roofs[i..=i], &[255], alpha),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenery::mvt::ground::Patch;

    fn square(low: f32, high: f32) -> Vec<[f32; 2]> {
        vec![[low, low], [high, low], [high, high], [low, high]]
    }

    fn areas(points: Vec<[f32; 2]>, surface: Surface) -> Areas {
        let rings: Vec<_> = (0..points.len().div_ceil(4)).map(|i| i * 4..((i + 1) * 4).min(points.len())).collect();
        Areas { points, patches: vec![Patch { rings: 0..rings.len(), surface }], rings }
    }

    #[test]
    fn diagonal_and_flat_borders_have_fractional_coverage() {
        let areas = areas(vec![[0., 0.25], [4., 0.25], [0., 4.25]], Surface::Water);
        let mut painter = Painter::new(Land::default());
        painter.cover(&areas, |p| p);
        let land = painter.land;
        let water = |i: usize| land.kinds[i][3];
        assert_eq!([1, SIZE + 1, SIZE + 2, SIZE + 3, SIZE + 4].map(water), [191, 255, 183, 8, 0]);
        assert_eq!(land.cover[SIZE + 1][..3], style(Surface::Water).0);
    }

    #[test]
    fn clipped_lake_leaves_island_and_outside_unpainted() {
        let mut points = square(-3., 9.);
        points.extend(square(3., 6.));
        let areas = areas(points, Surface::Water);
        let mut painter = Painter::new(Land::default());
        painter.cover(&areas, |p| p);
        let land = painter.land;
        assert_eq!([0, 4 * SIZE + 5, 4 * SIZE + 6, 9].map(|i| land.kinds[i]), [WET, GREEN, WET, GREEN]);
        let mut limited = Painter::new(land);
        limited.crossings = 1;
        limited.cover(&areas, |p| p);
        assert!(limited.land.kinds.iter().all(|&k| k == GREEN));
    }

    #[test]
    fn farms_keep_their_meadow_and_town_blocks_are_paved() {
        let paint = |step: usize, zone: Option<Surface>| {
            let mut painter = Painter::new(Land::default());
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
    fn parking_aisles_open_onto_paving_but_leave_grass_and_the_next_street_alone() {
        let aisle = Segment { a: Vec2::new(-30., 0.), b: Vec2::new(30., 0.), half: 2.1, ends: [false; 2], structure: false, class: Class::Service };
        let shift = Vec2::new(0., 9.);
        let street = Segment { a: aisle.a + shift, b: aisle.b + shift, class: Class::Residential, ..aisle };
        let segments = [aisle, street];
        let mut roads = vec![0; SIZE * SIZE];
        raster::draw(&segments, &mut roads, &mut { MAX_WORK });
        let at = |row| (SIZE / 2 + row) * SIZE + SIZE / 2;
        let mut painter = Painter::new(Land::default());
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
    fn opens_only_unconnected_local_street_ends_in_town() {
        let street = Segment { a: Vec2::new(-30., 0.), b: Vec2::ZERO, half: 3., ends: [true; 2], structure: false, class: Class::Residential };
        let draw = |segments: &[Segment], town| {
            let mut land = Land { cover: vec![[0, 0, 0, town]; SIZE * SIZE], kinds: vec![GREEN; SIZE * SIZE] };
            let mut roads = vec![0; SIZE * SIZE];
            raster::draw(segments, &mut roads, &mut { MAX_WORK });
            land.street_ends(segments, &roads, &mut { MAX_WORK });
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
        land.open_highways(&[motorway], &roads, &mut { MAX_WORK });
        let town = |y: f32| land.cover[((y / 0.75) as usize + SIZE / 2) * SIZE + SIZE / 2][3];
        assert_eq!([0., 6.5, 8., 12., 16., 20.].map(town), [0, 0, 0, 255, 255, 255]);
    }

    #[test]
    fn a_street_between_gardens_has_no_sidewalk_until_the_ground_is_paved() {
        let street = |y: f32, class| Segment { a: Vec2::new(-90., y), b: Vec2::new(90., y), half: 3., ends: [true; 2], structure: false, class };
        let segments = [street(0., Class::Residential), street(30., Class::Secondary)];
        let mut roads = vec![0; SIZE * SIZE];
        raster::draw(&segments, &mut roads, &mut { MAX_WORK });
        let beside = |kind, y: f32| {
            let mut land = Land { cover: vec![[0, 0, 0, 255]; SIZE * SIZE], kinds: vec![kind; SIZE * SIZE] };
            land.garden_streets(&segments, &roads, &mut { MAX_WORK });
            land.cover[((y / 0.75) as usize + SIZE / 2) * SIZE + SIZE / 2][3]
        };
        // Below ground.wgsl's sidewalk, above its gravel shoulder.
        assert!((0.3..0.32).contains(&(f32::from(beside(GREEN, 4.)) / 255.)));
        assert_eq!([beside(PAVED, 4.), beside(GREEN, 34.), beside(GREEN, 15.)], [255; 3]);
    }

    #[test]
    fn blur_keeps_an_even_field_and_its_layout() {
        let mut even = vec![90; 32 * 32];
        box_blur(&mut even, 32, 3);
        assert!(even.iter().all(|&v| v == 90));
        let mut line = vec![0; 32 * 32];
        line[5 * 32..6 * 32].fill(200);
        box_blur(&mut line, 32, 1);
        box_blur(&mut line, 32, 1);
        assert!(line[5 * 32 + 9] > 60 && line[9 * 32 + 5] == 0);
    }
}
