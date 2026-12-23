//! Trace dense roadside returns around a corner. Longitudinal bins alone
//! lose the outside face just as the car turns to look straight at it.
//! Work in the packet frame, once per scan. No map or vehicle heading
//! assumption, and no completion through parked cars or missing data.
use super::{EdgePoint, ObsPoint};
use glam::Vec2;

/// The metre-spaced samples of filled areas cannot support a perimeter.
/// Allow a little over a metre between supported ends, never a driveway.
const SUPPORT: f32 = 0.68;
const STEP: f32 = 1.34;
const GRID: usize = 48;
const NONE: usize = usize::MAX;

#[derive(Clone, Copy)]
struct Sample {
    at: Vec2,
    height: f32,
    cell: usize,
    next: usize,
}

struct Grid {
    heads: Vec<usize>,
    samples: Vec<Sample>,
}

impl Grid {
    fn new() -> Self {
        Self { heads: vec![NONE; GRID * GRID], samples: vec![] }
    }

    fn insert(&mut self, mut p: Sample) {
        p.next = std::mem::replace(&mut self.heads[p.cell], self.samples.len());
        self.samples.push(p);
    }

    fn nearby(&self, a: Sample, radius: f32, mut visit: impl FnMut(usize, f32)) {
        for row in [a.cell - GRID, a.cell, a.cell + GRID] {
            for &head in &self.heads[row - 1..=row + 1] {
                let mut j = head;
                while let Some(b) = self.samples.get(j) {
                    let d = a.at.distance_squared(b.at);
                    if d <= radius * radius { visit(j, d); }
                    j = b.next;
                }
            }
        }
    }

    fn perimeter(points: &[ObsPoint]) -> Self {
        let mut grid = Grid::new();
        for p in points {
            let at = Vec2::new(-p.y, -p.x);
            if !(-0.18..=1.95).contains(&p.z) || !(-28. ..=16.).contains(&at.y) || !(1.2..28.).contains(&at.length()) { continue; }
            // The radius above leaves an empty border around the grid.
            let [x, y] = (at / STEP + (GRID / 2) as f32).to_array();
            let cell = y as usize * GRID + x as usize;
            // Bound the work even for a packet full of coincident points.
            let mut j = grid.heads[cell];
            while j != NONE && at.distance_squared(grid.samples[j].at) >= 0.12 * 0.12 { j = grid.samples[j].next; }
            if j == NONE { grid.insert(Sample { at, height: p.z, cell, next: NONE }); }
        }
        let mut dense = Grid::new();
        for &a in &grid.samples {
            let mut n = 0;
            grid.nearby(a, SUPPORT, |_, _| n += 1);
            if n >= 3 { dense.insert(a); }
        }
        dense
    }

    /// Breadth first, so the last node is a far end. A second sweep from
    /// that end leaves a chain down the main branch of the component.
    fn sweep(&self, parents: &mut [usize], start: usize, queue: &mut Vec<usize>) {
        queue.clear();
        queue.push(start);
        parents[start] = start;
        let mut cursor = 0;
        while cursor < queue.len() {
            let i = queue[cursor];
            cursor += 1;
            self.nearby(self.samples[i], STEP, |j, _| {
                if parents[j] == NONE {
                    parents[j] = i;
                    queue.push(j);
                }
            });
        }
    }

    fn smoothed(&self, p: Sample) -> EdgePoint {
        let mut centre = Vec2::ZERO;
        let (mut h, mut weight) = (0., 0.);
        self.nearby(p, STEP, |j, d| {
            let q = self.samples[j];
            let w = 1. - d / (STEP * STEP);
            weight += w;
            centre += w * q.at;
            h += w * q.height;
        });
        centre /= weight;
        EdgePoint { x: centre.x.into(), z: centre.y.into(), h: (h / weight).clamp(0.10, 1.85).into() }
    }
}

pub(super) fn contours(points: &[ObsPoint]) -> Vec<Vec<EdgePoint>> {
    let grid = Grid::perimeter(points);
    let mut seen = vec![NONE; grid.samples.len()];
    let mut parents = seen.clone();
    let mut runs = vec![];
    let mut queue = vec![];
    for i in 0..grid.samples.len() {
        if seen[i] != NONE { continue; }
        grid.sweep(&mut seen, i, &mut queue);
        if queue.len() < 17 { continue; }
        let start = *queue.last().unwrap();
        grid.sweep(&mut parents, start, &mut queue);
        let mut end = *queue.last().unwrap();
        let mut line = vec![grid.samples[end]];
        while end != start {
            end = parents[end];
            line.push(grid.samples[end]);
        }
        let length = line.windows(2).map(|w| w[0].at.distance(w[1].at)).sum::<f32>();
        if length < 5.8 || length * 2.4 > queue.len() as f32 { continue; }
        // Two kerbs can pass within a metre in plan, at quite different
        // heights. Split after smoothing so that a noisy single return
        // cannot cut through a continuous wall.
        let points: Vec<_> = line.into_iter().map(|p| grid.smoothed(p)).collect();
        for part in points.chunk_by(|a, b| (a.h - b.h).abs() < 0.9) {
            let length = part.windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].z - w[0].z)).sum::<f64>();
            // A short spur beyond a jump has the support of the other
            // face in the component count above. Require an independent
            // run before it can carve another kerb into the ground.
            let minimum = if part.len() == points.len() { 5.35 } else { 7.5 };
            if length >= minimum { runs.push(part.to_vec()); }
        }
    }
    runs
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(x: f32, z: f32, h: f32) -> ObsPoint {
        ObsPoint { x: -z, y: -x, z: h, color: 0 }
    }

    #[test]
    fn around_a_bend_at_any_heading() {
        for turn in [0., 0.7, -1.1, std::f32::consts::PI] {
            let arc: Vec<_> = (0..=60).map(|i| {
                let a = i as f32 * 0.04 + turn;
                point(6. * a.sin(), -6. * a.cos(), 1.4)
            }).collect();
            let runs = contours(&arc);
            assert_eq!(runs.len(), 1);
            assert!(runs[0].len() > 10);
            for p in &runs[0] {
                assert!((p.x.hypot(p.z) - 6.).abs() < 0.15 && (p.h - 1.4).abs() < 0.01);
            }
        }
    }

    #[test]
    fn a_driveway_separates_two_faces_and_an_isolated_pole_stays_out() {
        let mut points: Vec<_> = (-48..=48).filter(|i: &i32| i.abs() > 8)
            .map(|i| point(i as f32 * 0.25, -10., if i < 0 { 1.5 } else { 0.12 })).collect();
        points.extend([point(0., -10., 1.6); 200]);
        let runs = contours(&points);
        assert_eq!(runs.len(), 2);
        for line in runs {
            assert!(line.iter().all(|p| p.x < -2. && p.h > 1.4) || line.iter().all(|p| p.x > 2. && p.h < 0.2));
        }
    }

    #[test]
    fn neighbouring_faces_at_different_heights_are_not_one_wrapping_wall() {
        let mut points: Vec<_> = (0..=41).map(|i| point(i as f32 * 0.25 - 11., -7., 1.55)).collect();
        points.extend((0..=40).map(|i| point(i as f32 * 0.25 + 0.45, -7., 0.12)));
        let runs = contours(&points);
        assert_eq!(runs.len(), 2);
        for run in runs {
            assert!(run.iter().all(|p| p.h < 0.3) || run.iter().all(|p| p.h > 1.38));
        }
    }

    #[test]
    fn a_short_return_after_a_height_jump_cannot_cut_a_second_road() {
        let mut points: Vec<_> = (0..=41).map(|i| point(i as f32 * 0.25 - 11., -7., 1.55)).collect();
        points.extend((0..=26).map(|i| point(i as f32 * 0.25 + 0.45, -7., 0.12)));
        let runs = contours(&points);
        assert_eq!(runs.len(), 1);
        assert!(runs[0].iter().all(|p| p.h > 1.38));
    }

    #[test]
    fn sparse_volumes_noise_and_short_faces_do_not_make_walls() {
        let mut points: Vec<_> = (0..30).flat_map(|i| (0..20).map(move |j| point(i as f32, j as f32, 1.2))).collect();
        points.extend((0..40).map(|j| point(-2., -4. - j as f32 * 0.12, 1.5)));
        points.extend([point(f32::NAN, 0., 1.4), point(3., 0., f32::NAN), point(f32::INFINITY, 0., 1.5)]);
        assert!(contours(&points).is_empty());
    }
}
