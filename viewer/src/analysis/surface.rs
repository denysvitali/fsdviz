//! Road surface layers.
//!
//! Each of the four slots holds one averaged scan encoded for the ground
//! shader, in that scan's own frame: slots 0/1 are the front pair (blend
//! `front`), 2/3 the rear pair (`rear_blend`, shown when `rear_weight` > 0,
//! over 6–12 m behind the car). The renderer uploads [`Layer::data`]
//! ([`WIDTH`] × [`HEIGHT`] RGBA8, linear filtering) when [`Layer::version`]
//! changes and sets the slot's transform uniform from [`Layer::transform`]
//! (c, s, dx, dz: scene x, z → scan x', z' = x·c + z·s + dx, z·c − x·s + dz;
//! texel = (x', z') · 3 + (col, row)). Texel channels:
//! - R: edge intensity (channel 38 band, curbs from 32, gutter from 19),
//! - G: profile × 17 (0–3 road, 4–5 paving, 6+ verge, 8.05+ beyond the
//!   town sidewalk), sampled as `g · 15` in the shader,
//! - B, A: elevation slopes, `(v·255 − 128) / 500`.
//!
//! Fast rendering keeps the collapsed profile per texel in
//! [`Layer::profile`] for the CPU road view (`road_view`) instead of the
//! plateau tables. Full detail keeps [`Layer::mask`] for the relief mesh.
//! Fast Live draws the measured R/G channels directly on a GPU grid.
use super::markings::line_style;
use super::meadow::clearance;
use super::pose::{relative, PoseSample};
use super::relief::{Plateaus, Specks, BANK_ROWS};
use super::terrain::{js_round, smoothstep, COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use crate::log::{BevPoints, Track};

/// Channel 107 at or above this is confident non-drivable ground.
pub const CERTAIN: u8 = 200;

/// Whether scene (`x`, `z`) lies over the relief bank (the scan plus the
/// 36 m bank beyond it): the floor there is covered.
pub fn within_scan(x: f64, z: f64) -> bool {
    x.abs() < COL / SCALE && z > -ROW / SCALE && z < (BANK_ROWS as f64 - ROW) / SCALE
}

// DenseEdges is a band of confidence around a boundary; its first nonzero
// texel can be a metre inside the lane. Where the inverse drivable mask
// resolves that boundary, use its midpoint for the curb and drop the
// redundant band. Keep dividers between two paved surfaces.
fn divider(area: &[u8], i: usize, edge: f64) -> f64 {
    if edge < 19.0 || !(3 * WIDTH..COUNT - 3 * WIDTH).contains(&i) {
        return 0.0;
    }
    let x = i % WIDTH;
    if !(3..WIDTH - 3).contains(&x) {
        return 0.0;
    }
    // A one-metre ring in the scan frame, including diagonals.
    let w = WIDTH;
    let nearby = [i, i - 3, i + 3, i - 3 * w, i + 3 * w, i - 2 * w - 2, i - 2 * w + 2, i + 2 * w - 2, i + 2 * w + 2]
        .iter()
        .map(|&k| area[k])
        .max()
        .unwrap();
    edge * (1.0 - smoothstep(nearby as f64, 60.0, 120.0))
}

// Two chamfer sweeps approximate the distance (raster pixels) to the
// nearest zero cell, without wrapping across rows.
fn distance(d: &mut [f32]) {
    // All entries start at 0 or 100. Their minima are finite, and taking
    // the smaller diagonal first needs only one double-precision addition.
    let lesser = |a: f32, b: f32| if a < b { a } else { b };
    let step = |row: &mut [f32; WIDTH], other: &[f32; WIDTH], back: bool| {
        // The three neighbours across the row boundary are independent
        // of the horizontal sweep. Process them together for vectorisation.
        let update = |at: &mut f32, straight: f32, diagonal: f32| {
            *at = lesser(*at, lesser(straight + 1., (f64::from(diagonal) + 1.414) as f32));
        };
        update(&mut row[0], other[0], other[1]);
        for x in 1..WIDTH - 1 {
            update(&mut row[x], other[x], lesser(other[x - 1], other[x + 1]));
        }
        update(&mut row[WIDTH - 1], other[WIDTH - 1], other[WIDTH - 2]);
        let mut last = 100.;
        for i in 0..WIDTH {
            let x = if back { WIDTH - 1 - i } else { i };
            if row[x] > last + 1. { row[x] = last + 1.; }
            last = row[x];
        }
    };
    let rows = d.as_chunks_mut::<WIDTH>().0;
    for i in 1..HEIGHT {
        let (before, after) = rows.split_at_mut(i);
        step(&mut after[0], &before[i - 1], false);
    }
    for i in (1..HEIGHT).rev() {
        let (before, after) = rows.split_at_mut(i);
        step(&mut before[i - 1], &after[0], true);
    }
}

/// Road extent from edge bands alone (older logs without channel 107).
/// Closes small breaks by expanding the bands by 1 m, floods from evidence
/// of road (the car, vehicles, paint), then undoes the expansion: the
/// result is a profile depth per texel, 0 on the road.
struct RoadMask {
    barriers: Vec<f32>,
    depth: Vec<f32>,
    queue: Vec<u32>,
}

impl Default for RoadMask {
    fn default() -> Self {
        Self { barriers: vec![0.0; COUNT], depth: vec![0.0; COUNT], queue: vec![0; COUNT] }
    }
}

impl RoadMask {
    fn run(&mut self, data: &[u8], tracks: &[Track], points: Option<(&BevPoints, usize)>) -> &[f32] {
        for (b, &v) in self.barriers.iter_mut().zip(data) {
            *b = if v >= 20 { 0.0 } else { 100.0 };
        }
        distance(&mut self.barriers);
        self.depth.fill(100.0);
        let mut n = 0;
        let visit = |m: &mut Self, i: usize, n: &mut usize| {
            if m.depth[i] == 0.0 || m.barriers[i] < 3.0 || m.barriers[i] > 42.0 {
                return;
            }
            m.depth[i] = 0.0;
            m.queue[*n] = i as u32;
            *n += 1;
        };
        let anchor = |m: &mut Self, x: f64, y: f64, n: &mut usize| {
            let (i, j) = (js_round(ROW - SCALE * x), js_round(COL - SCALE * y));
            if i >= 0.0 && i < HEIGHT as f64 && j >= 0.0 && j < WIDTH as f64 {
                visit(m, i as usize * WIDTH + j as usize, n);
            }
        };
        anchor(self, 0.0, 0.0, &mut n);
        for t in tracks.iter().filter(|t| t.kind != 7) {
            anchor(self, t.x as f64, t.y as f64, &mut n);
        }
        if let Some((bev, i)) = points {
            for g in bev.packets.items(i).iter().filter(|g| line_style(g.kind).is_some()) {
                for p in bev.points(g).iter().step_by(16) {
                    anchor(self, p.x as f64 / 100.0, p.y as f64 / 100.0, &mut n);
                }
            }
        }
        let mut cursor = 0;
        while cursor < n {
            let i = self.queue[cursor] as usize;
            cursor += 1;
            if i >= WIDTH {
                visit(self, i - WIDTH, &mut n);
            }
            if i + WIDTH < COUNT {
                visit(self, i + WIDTH, &mut n);
            }
            if !i.is_multiple_of(WIDTH) {
                visit(self, i - 1, &mut n);
            }
            if !(i + 1).is_multiple_of(WIDTH) {
                visit(self, i + 1, &mut n);
            }
        }
        if n == 0 {
            self.depth.fill(0.0);
        } else {
            distance(&mut self.depth);
        }
        &self.depth
    }
}

/// One registered surface slot.
pub struct Layer {
    /// RGBA8 texture data (see the module docs).
    pub data: Vec<u8>,
    /// Plateau tables for the relief mesh (full detail).
    pub mask: Option<Plateaus>,
    /// Collapsed profile per texel (Fast rendering's road view).
    pub profile: Vec<f32>,
    /// (c, s, dx, dz) from the current car frame into the scan's.
    pub transform: [f64; 4],
    /// Bumped by every [`Surface::update`] of this slot.
    pub version: u32,
    area: Option<Vec<u8>>,
}

impl Layer {
    fn new(fast: bool, grid: bool) -> Self {
        Layer {
            data: vec![0; COUNT * 4],
            mask: (!fast).then(Plateaus::default),
            profile: vec![0.0; if fast && !grid { COUNT } else { 0 }],
            transform: [1.0, 0.0, 0.0, 0.0],
            version: 0,
            area: None,
        }
    }

    /// Texture data alone (lane_road.rs `flat`).
    pub fn coverage() -> Self {
        Layer::new(true, true)
    }

    /// Grass support at scene (`x`, `z`) (see `meadow::clearance`).
    pub fn cover(&self, x: f64, z: f64, margin: usize) -> f64 {
        let [c, s, dx, dz] = self.transform;
        self.area.as_deref().map_or(0.0, |a| clearance(a, x * c + z * s + dx, z * c - x * s + dz, margin))
    }
}

/// The four surface slots, their blend state and reused scratch buffers.
pub struct Surface {
    pub fast: bool,
    pub layers: [Layer; 4],
    /// Blend within the front pair (slot 0 → 1).
    pub front: f64,
    /// Blend within the rear pair (slot 2 → 3).
    pub rear_blend: f64,
    /// 1 while the rear pair shows.
    pub rear_weight: f64,
    mask: RoadMask,
    specks: Specks,
    broad: Vec<f32>,
    smooth: Vec<f32>,
    ridges: Vec<f32>,
    elevations: Vec<f32>,
    beyond: Vec<f32>,
    sure: Vec<f32>,
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

impl Surface {
    pub fn new(fast: bool) -> Self {
        Self::for_scene(fast, false)
    }

    pub fn for_scene(fast: bool, live: bool) -> Self {
        let grid = fast && live;
        Surface {
            fast,
            layers: std::array::from_fn(|_| Layer::new(fast, grid)),
            front: 0.0,
            rear_blend: 0.0,
            rear_weight: 0.0,
            mask: RoadMask::default(),
            specks: Specks::default(),
            broad: vec![0.0; if fast { 0 } else { COUNT }],
            smooth: vec![0.0; COUNT],
            ridges: vec![0.0; COUNT],
            elevations: vec![0.0; if grid { 0 } else { COUNT }],
            beyond: vec![0.0; COUNT],
            sure: vec![0.0; COUNT],
        }
    }

    /// Registers `slot`'s scan (taken at `scan`) to the current pose.
    pub fn align(&mut self, slot: usize, current: Option<&PoseSample>, scan: Option<&PoseSample>) {
        let r = relative(current, scan);
        self.layers[slot].transform = [r.c, r.s, r.dx, r.dz];
    }

    pub fn blend(&mut self, front: f64, behind: f64, weight: f64) {
        self.rear_blend = behind;
        self.rear_weight = weight;
        self.front = front;
    }

    /// Grass support at scene (`x`, `z`) across the blended slots.
    pub fn cover(&self, x: f64, z: f64, margin: usize) -> f64 {
        let l = &self.layers;
        let back = || lerp(l[2].cover(x, z, margin), l[3].cover(x, z, margin), self.rear_blend);
        if self.rear_weight != 0.0 && z >= 12.0 {
            return back();
        }
        let front = lerp(l[0].cover(x, z, margin), l[1].cover(x, z, margin), self.front);
        if self.rear_weight == 0.0 || z <= 6.0 {
            return front;
        }
        lerp(front, back(), smoothstep(z, 6.0, 12.0))
    }

    /// Encodes an averaged scan into `slot`: `data` is channel 38 (with
    /// footprints stamped), `area` channel 107 when the scan has it (the
    /// measured broad mask is preferred; older logs only have edge bands,
    /// then `tracks` and the scan's paint `points` seed the road flood).
    pub fn update(
        &mut self,
        slot: usize,
        data: &[u8],
        tracks: &[Track],
        points: Option<(&BevPoints, usize)>,
        area: Option<&[u8]>,
    ) {
        let fast = self.fast;
        let layer = &mut self.layers[slot];
        match area {
            Some(a) => layer.area.get_or_insert_with(|| vec![0; COUNT]).copy_from_slice(&a[..COUNT]),
            None => layer.area = None,
        }
        let depths = if area.is_none() { Some(self.mask.run(data, tracks, points)) } else { None };
        for row in (0..COUNT).step_by(WIDTH) {
            for i in row + 1..row + WIDTH - 1 {
                self.smooth[i] = (data[i - 1] as f32 + 2.0 * data[i] as f32 + data[i + 1] as f32) * 0.25;
                if let (Some(a), false) = (area, fast) {
                    self.broad[i] = (a[i - 1] as f32 + 2.0 * a[i] as f32 + a[i + 1] as f32) * 0.25;
                }
            }
        }
        // Averaged channel 107 often stays below 240 well past the curb, so
        // the profile can't measure a sidewalk width. Distance from the
        // curb (raster pixels) raises it to 8 at 2.7 m and 15 at 6.6 m.
        if let Some(a) = area {
            for ((b, s), &v) in self.beyond.iter_mut().zip(&mut self.sure).zip(&a[..COUNT]) {
                *b = if v >= 120 { 100.0 } else { 0.0 };
                *s = if v >= CERTAIN { 0.0 } else { 100.0 };
            }
            distance(&mut self.beyond);
            distance(&mut self.sure);
        }
        let sm = &self.smooth;
        for i in 0..COUNT {
            let band = if !(WIDTH..COUNT - WIDTH).contains(&i) {
                0.0
            } else {
                (sm[i - WIDTH] as f64 + sm[i] as f64 * 2.0 + sm[i + WIDTH] as f64) * 0.25
            };
            self.ridges[i] = match area {
                Some(a) => divider(a, i, band),
                None => band,
            } as f32;
        }
        if area.is_some() {
            self.specks.drop(&mut self.ridges);
        }
        let out = &mut layer.data;
        for i in 0..COUNT {
            let value = self.ridges[i] as f64;
            // Channel 107 ranges 0–240; the rise (profile 4) centres at 120.
            let mut depth = match (area, depths) {
                (Some(a), _) => a[i] as f64 / 30.0,
                (None, Some(d)) => d[i] as f64,
                (None, None) => unreachable!(),
            };
            if area.is_some() && !fast && (WIDTH..COUNT - WIDTH).contains(&i) {
                let b = &self.broad;
                depth = (b[i - WIDTH] as f64 + 2.0 * b[i] as f64 + b[i + WIDTH] as f64) / 120.0;
            }
            // Middling patches (car parks, forecourts, gravel) more than
            // 1.5 m from confident non-drivable ground carry no curb: the
            // drivable side stays plain road, the rest goes straight to the
            // forecourt or lawn beyond the sidewalk.
            let loose = if area.is_some() { smoothstep(self.sure[i] as f64, SCALE, 2.0 * SCALE) } else { 0.0 };
            if loose != 0.0 {
                let road = depth.min(1.8);
                let patch = road + (8.4 - road) * smoothstep(depth, 3.4, 4.6);
                depth += (patch - depth) * loose;
            }
            if !self.elevations.is_empty() {
                self.elevations[i] = (0.12 * smoothstep(value, 32.0, 52.0).max(smoothstep(depth, 3.3, 4.7))) as f32;
            }
            if area.is_some() && self.beyond[i] != 0.0 && loose < 1.0 {
                depth = depth.max(3.2 + 1.8 * self.beyond[i] as f64 / SCALE * (1.0 - loose));
            }
            if !layer.profile.is_empty() {
                layer.profile[i] = depth.max(7f64.min(value * 0.105)) as f32;
            }
            // The profile is non-negative. A saturating conversion rounds
            // the biased value down and clamps distant shoulders to 255.
            out[4 * i] = (value + 0.5) as u8;
            out[4 * i + 1] = (depth * 17.0 + 0.5) as u8;
        }
        let e = &self.elevations;
        if !e.is_empty() {
            for i in WIDTH + 1..COUNT - WIDTH - 1 {
                out[4 * i + 2] = (128.5 + (e[i - 1] as f64 - e[i + 1] as f64) * 750.0) as u8;
                out[4 * i + 3] = (128.5 + (e[i - WIDTH] as f64 - e[i + WIDTH] as f64) * 750.0) as u8;
            }
        }
        if let Some(m) = &mut layer.mask {
            m.update(out);
        }
        layer.version = layer.version.wrapping_add(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn separate_row_sweeps_match_all_four_neighbours_at_once() {
        let mut grid = vec![100_f32; COUNT];
        for i in [0, WIDTH + 1, COUNT / 2, COUNT - WIDTH - 1, COUNT - 1] { grid[i] = 0.; }
        for y in 20..140 { grid[y * WIDTH + 27 + y / 3] = 0.; }
        let mut reference = grid.clone();
        for _ in 0..2 {
            for i in WIDTH..COUNT {
                let x = i % WIDTH;
                let at = |k| f64::from(reference[k]);
                let mut best = at(i).min(at(i - WIDTH) + 1.);
                if x > 0 { best = best.min(at(i - 1) + 1.).min(at(i - WIDTH - 1) + 1.414); }
                if x + 1 < WIDTH { best = best.min(at(i - WIDTH + 1) + 1.414); }
                reference[i] = best as f32;
            }
            reference.reverse();
        }
        distance(&mut grid);
        assert!(grid == reference);
    }

    #[test]
    fn live_grid_matches_the_edges_and_height_of_the_recorded_surfaces() {
        let (a, b) = cross_section();
        for area in [None, Some(a.as_slice())] {
            let mut grid = Surface::for_scene(true, true);
            let mut full = Surface::new(true);
            grid.update(0, &b, &[], None, area);
            full.update(0, &b, &[], None, area);
            assert!(grid.elevations.is_empty() && grid.layers[0].profile.is_empty());
            for (p, q) in grid.layers[0].data.chunks_exact(4).zip(full.layers[0].data.chunks_exact(4)) {
                assert_eq!(p[..2], q[..2]);
            }
        }
    }

    fn cross_section() -> (Vec<u8>, Vec<u8>) {
        // Beside the car, three samples per metre.
        let mut area = vec![0u8; COUNT];
        let mut edges = vec![0u8; COUNT];
        let c = COL as usize;
        for y in 0..HEIGHT {
            let center = y * WIDTH + c;
            area[center..center + 8].copy_from_slice(&[0, 0, 0, 0, 3, 45, 167, 233]);
            area[center + 8..(y + 1) * WIDTH].fill(240);
            edges[center..center + 8].copy_from_slice(&[0, 0, 0, 13, 84, 158, 141, 58]);
            // A separate narrow divider with pavement on both sides.
            edges[center - 13..center - 10].copy_from_slice(&[70, 145, 70]);
        }
        (area, edges)
    }

    #[test]
    fn places_a_curb_at_the_drivable_boundary_without_a_second_ridge() {
        for fast in [false, true] {
            let mut ground = Surface::new(fast);
            let (area, edges) = cross_section();
            let i = js_round(ROW) as usize * WIDTH + COL as usize;
            let raised = |g: &Surface, x: isize| {
                let k = (i as isize + x) as usize;
                let l = &g.layers[0];
                if fast {
                    l.profile[k] >= 4.0
                } else {
                    l.data[k * 4] >= 42 || l.data[k * 4 + 1] >= 4 * 17
                }
            };
            ground.update(0, &edges, &[], None, Some(&area));
            for j in 0..11 {
                assert_eq!(raised(&ground, j), j >= 6, "fast={fast} j={j}");
            }
            assert!(raised(&ground, -4 * SCALE as isize), "fast={fast}");
            // A capture without the broad mask still uses the edge evidence.
            ground.update(0, &edges, &[], None, None);
            assert!(raised(&ground, 5), "fast={fast}");
        }
    }

    #[test]
    fn softens_steps_only_in_the_shaded_terrain_and_clears_between_scans() {
        let mut ground = Surface::new(false);
        let i = WIDTH * 150 + 100;
        let mut area = vec![0u8; COUNT];
        let edges = vec![0u8; COUNT];
        area[i] = 240;
        ground.update(0, &edges, &[], None, Some(&area));
        let depth = |g: &Surface, k: usize| g.layers[0].data[k * 4 + 1];
        assert!(depth(&ground, i) > depth(&ground, i + 1));
        assert_eq!(depth(&ground, i + 1), depth(&ground, i + WIDTH));
        assert!(depth(&ground, i + 1) > 0);
        assert_eq!(depth(&ground, i + 2), 0);
        area.fill(0);
        ground.update(0, &edges, &[], None, Some(&area));
        assert_eq!(depth(&ground, i), 0);
    }

    #[test]
    fn draws_an_unsure_patch_far_from_confident_ground_as_forecourt() {
        let mut ground = Surface::new(false);
        let mut area = vec![0u8; COUNT];
        let edges = vec![0u8; COUNT];
        // A 10 m car park patch of middling values (130–160) in open asphalt.
        let c = (WIDTH * 150 + 120) as isize;
        for y in -15..=15isize {
            for x in -15..=15isize {
                area[(c + y * WIDTH as isize + x) as usize] = 130 + ((x * 7 + y * 3) & 31) as u8;
            }
        }
        ground.update(0, &edges, &[], None, Some(&area));
        let depth = |x: isize| ground.layers[0].data[(c + x) as usize * 4 + 1] as f64 / 17.0;
        for x in [-8, 0, 8] {
            assert!(depth(x) > 8.05, "inside {x}: {}", depth(x));
        }
        for x in [-22, 22] {
            assert!(depth(x) < 2.0, "outside {x}: {}", depth(x));
        }
    }

    #[test]
    fn covers_the_floor_only_over_the_scan_and_blends_grass_support() {
        assert!(within_scan(0.0, 0.0));
        assert!(!within_scan(80.0, 0.0));
        let mut ground = Surface::new(true);
        let grass = vec![240u8; COUNT];
        let asphalt = vec![0u8; COUNT];
        ground.update(0, &asphalt, &[], None, Some(&grass));
        ground.update(1, &asphalt, &[], None, Some(&asphalt));
        assert!(ground.cover(0.0, -20.0, 6) > 0.9);
        ground.blend(1.0, 0.0, 0.0);
        assert_eq!(ground.cover(0.0, -20.0, 6), 0.0);
    }
}
