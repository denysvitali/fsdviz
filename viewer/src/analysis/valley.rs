//! Countryside beyond the scan: the drive's sparse corridor and the hill
//! lattice around it.
use super::route::{route_index, Pose, Timed};
use super::terrain::smoothstep;
use super::terrain_window::terrain_window;

/// Lattice pitch in metres; `CELLS` cells, `STRIDE` vertices per row, on a
/// fixed east/-north grid. The outer 64 m are already hidden by the
/// panorama when the window advances, including on a diagonal.
pub const PITCH: f64 = 8.0;
pub const CELLS: usize = 136;
pub const STRIDE: usize = CELLS + 1;
pub const REACH: f64 = CELLS as f64 * PITCH / 2.0;

/// One uninterrupted pose run, sampled every 12 m in scene x (east) and
/// z (-north). `end` is infinite while the run is open.
#[derive(Clone, Debug, PartialEq)]
pub struct CorridorSection {
    pub time: f64,
    pub end: f64,
    pub path: Vec<[f64; 2]>,
}

impl Timed for CorridorSection {
    fn time(&self) -> f64 {
        self.time
    }
}

/// Samples by distance, not packet rate, so the sparse line stays small
/// even when a recording spends minutes stationary at one intersection.
#[derive(Clone, Debug, Default)]
pub struct Corridor {
    sections: Vec<CorridorSection>,
    next: usize,
    /// Time of the first pose, to notice a different pose track.
    first: Option<f64>,
}

impl Corridor {
    /// Catches up with a growing pose track (a shorter or different one
    /// starts over) and returns the section at `time`.
    pub fn update<P: Pose>(&mut self, route: &[P], time: f64) -> Option<&CorridorSection> {
        let first = route.first().map(|p| p.time());
        if route.len() < self.next || first != self.first {
            *self = Corridor { first, ..Corridor::default() };
        }
        for p in &route[self.next..] {
            if self.sections.is_empty() || p.gap() {
                if let Some(prev) = self.sections.last_mut() {
                    prev.end = p.time();
                }
                self.sections.push(CorridorSection { time: p.time(), end: f64::INFINITY, path: vec![] });
            }
            let path = &mut self.sections.last_mut().unwrap().path;
            let (x, z) = (p.east(), -p.north());
            if path.last().is_none_or(|l| (x - l[0]).powi(2) + (z - l[1]).powi(2) >= 144.0) {
                path.push([x, z]);
            }
        }
        self.next = route.len();
        route_index(&self.sections, time).map(|i| &self.sections[i])
    }

    pub fn sections(&self) -> &[CorridorSection] {
        &self.sections
    }
}

/// three.js `Color.set(hex)`: sRGB to linear.
fn linear(hex: u32) -> [f64; 3] {
    [16, 8, 0].map(|s| {
        let c = ((hex >> s) & 255) as f64 / 255.0;
        if c < 0.04045 {
            c * 0.0773993808
        } else {
            (c * 0.9478672986 + 0.0521327014).powf(2.4)
        }
    })
}

/// The hill lattice around a centre: heights (metres, weighted down
/// beside the whole drive, even around hairpins, and flat inside the 110 m
/// front of the registered scan) and linear RGB tints per vertex.
#[derive(Clone, Debug)]
pub struct Countryside {
    clearance: Vec<f32>,
    pub heights: Vec<f32>,
    pub tints: Vec<f32>,
    /// (path length, first point, centre) of the last build.
    last: Option<(usize, [f64; 2], f64, f64)>,
}

impl Default for Countryside {
    fn default() -> Self {
        let n = STRIDE * STRIDE;
        Countryside { clearance: vec![0.0; n], heights: vec![0.0; n], tints: vec![0.0; n * 3], last: None }
    }
}

impl Countryside {
    /// Rebuilds around scene centre (cx, cz), reusing the heights and
    /// tints that a whole-cell move keeps when the path is unchanged.
    pub fn build(&mut self, cx: f64, cz: f64, path: &[[f64; 2]]) {
        let id = (path.len(), path.first().copied().unwrap_or_default());
        let keep = match self.last {
            Some((n, p0, lx, lz)) if (n, p0) == id => terrain_window(STRIDE, (cx - lx) / PITCH, (cz - lz) / PITCH),
            _ => None,
        };
        if let Some(k) = keep {
            k.shift(&mut self.heights, 1);
            k.shift(&mut self.tints, 3);
        }
        self.last = Some((id.0, id.1, cx, cz));
        let (ox, oz) = (cx - REACH, cz - REACH);
        const FAR: f64 = 220.0;
        self.clearance.fill((FAR * FAR) as f32);
        for &[px, pz] in path {
            let (x, z) = (px - ox, pz - oz);
            if x < -FAR || z < -FAR || x > 2.0 * REACH + FAR || z > 2.0 * REACH + FAR {
                continue;
            }
            let left = ((x - FAR) / PITCH).ceil().max(0.0) as usize;
            let right = ((x + FAR) / PITCH).floor().min(CELLS as f64) as usize;
            let top = ((z - FAR) / PITCH).ceil().max(0.0) as usize;
            let bottom = ((z + FAR) / PITCH).floor().min(CELLS as f64) as usize;
            for j in top..=bottom {
                let dz = (j as f64 * PITCH - z).powi(2);
                for i in left..=right {
                    let k = j * STRIDE + i;
                    let d = ((i as f64 * PITCH - x).powi(2) + dz) as f32;
                    self.clearance[k] = self.clearance[k].min(d);
                }
            }
        }
        let (green, gold) = (linear(0x658146), linear(0xcbb468));
        for j in 0..=CELLS {
            for i in 0..=CELLS {
                if keep.is_some_and(|k| i >= k.left && i < k.right && j >= k.top && j < k.bottom) {
                    continue;
                }
                let (x, z, k) = (ox + i as f64 * PITCH, oz + j as f64 * PITCH, j * STRIDE + i);
                let a = (0.021 * x + 0.013 * z + 1.5 * (z * 0.02).sin()).sin();
                let b = (0.026 * z - 0.012 * x + 0.7 * (x * 0.018).sin()).cos();
                let ridge = (0.55 * a + 0.45 * b) * 0.5 + 0.5;
                let roll = 2.3 * (x * 0.046).sin() * (z * 0.053).cos() + 0.65 * (x * 0.106 + z * 0.081).cos();
                let distance = (self.clearance[k] as f64).sqrt();
                self.heights[k] = ((2.0 + 15.0 * ridge * ridge + roll) * smoothstep(distance, 142.0, FAR) - 0.085) as f32;
                let t = smoothstep(0.42 * b - 0.32 * a + roll * 0.11, -0.6, 1.0);
                for c in 0..3 {
                    self.tints[k * 3 + c] = (green[c] + (gold[c] - green[c]) * t) as f32;
                }
            }
        }
    }

    /// Ground height for a farmhouse at scene (x, z) relative to the centre,
    /// on the same vertices as the mesh; `None` near the drive (150 m), at
    /// the lattice edge or on a slope steeper than 2.2 m per cell.
    pub fn foundation(&self, x: f64, z: f64) -> Option<f64> {
        let i = ((x + REACH) / PITCH + 0.5).floor();
        let j = ((z + REACH) / PITCH + 0.5).floor();
        let top = (CELLS - 2) as f64;
        if !(2.0..=top).contains(&i) || !(2.0..=top).contains(&j) {
            return None;
        }
        let k = i as usize + j as usize * STRIDE;
        if (self.clearance[k] as f64) < 150.0 * 150.0 {
            return None;
        }
        let h = [self.heights[k - STRIDE], self.heights[k + STRIDE], self.heights[k - 1], self.heights[k + 1]];
        let (low, high) = h.iter().fold((f32::INFINITY, f32::NEG_INFINITY), |(l, m), &v| (l.min(v), m.max(v)));
        if high - low > 2.2 {
            return None;
        }
        Some((low as f64 + high as f64) * 0.5)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::{test_pose, PoseSample};

    #[test]
    fn uses_separate_countryside_for_discontinuous_pose_runs_across_appends_and_seeks() {
        let mut path = Corridor::default();
        let mut poses: Vec<PoseSample> = [0.0, 2.0, 13.0].iter().enumerate().map(|(t, &e)| test_pose(t as f64, e, 6.0, 0.0, false)).collect();
        let first = path.update(&poses, 0.5).unwrap().clone();
        assert_eq!(first.path, vec![[0.0, -6.0], [13.0, -6.0]]);
        poses.push(test_pose(8.0, 100.0, 6.0, 0.0, true));
        assert_eq!(path.update(&poses, 8.0).unwrap().path, vec![[100.0, -6.0]]);
        assert_eq!(path.sections()[0].end, 8.0);
        assert_eq!(path.update(&poses, 2.0).unwrap().time, 0.0);
        assert_eq!(path.update(&poses[3..], 8.0).unwrap().path, vec![[100.0, -6.0]]);
        assert_eq!(path.sections().len(), 1);
    }

    #[test]
    fn keeps_scenery_out_of_the_entire_scan_and_places_the_same_slopes_after_a_tile_change() {
        let mut grid = Countryside::default();
        let path = [[0.0, 0.0], [256.0, -64.0]];
        grid.build(0.0, 0.0, &path);
        let mid = (grid.heights.len() - 1) / 2;
        for [x, z] in path {
            for offset in [-120.0, 0.0, 120.0] {
                let k = mid as f64 + (x + offset) / 8.0 + STRIDE as f64 * z / 8.0;
                assert!(grid.heights[k as usize] < 0.0);
                assert!(grid.foundation(x, z + offset).is_none());
            }
        }
        let hill = grid.heights[mid + 39 * STRIDE];
        assert!(hill > 0.0);
        grid.build(64.0, -64.0, &path);
        assert_eq!(grid.heights[mid - 8 + 47 * STRIDE], hill);
    }

    #[test]
    fn reuses_terrain_across_diagonal_moves_with_the_same_results_as_a_fresh_build() {
        let path = [[64.0, 0.0], [180.0, 80.0]];
        let mut cache = Countryside::default();
        cache.build(0.0, 0.0, &path);
        for (x, z) in [(64.0, -64.0), (-64.0, 64.0), (128.0, 128.0), (2048.0, 0.0)] {
            cache.build(x, z, &path);
            let mut fresh = Countryside::default();
            fresh.build(x, z, &path);
            assert_eq!(cache.heights, fresh.heights);
            assert_eq!(cache.tints, fresh.tints);
        }
    }
}
