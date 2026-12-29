//! A terrain sample can be the top of a retaining wall or the ground over
//! a portal. Keep short ridges out of both the profile and its terrain mesh.
use super::Profile;
use map_core::Ground;

/// Two consecutive samples of the same carriageway, with a rise in metres.
pub(super) struct Run {
    pub a: usize,
    pub b: usize,
    pub limit: f64,
}

impl Profile {
    /// Project onto a maximum slope along each piece. A junction is a
    /// shared sample, so the limit continues across changes of lane count,
    /// ramp splits and OSM way boundaries. Don't fill a clearance cut or
    /// pull a tunnel entrance up. Prefer retaining the high abutment where
    /// possible, leaving a little freedom on short bridge-to-tunnel links.
    pub(super) fn limit_grades(&self, heights: &mut [f64]) {
        for turn in 0..160 {
            let mut worst = 0f64;
            let mut adjust = |&Run { a, b, limit }: &Run| {
                let (lo, hi) = if heights[a] < heights[b] { (a, b) } else { (b, a) };
                let excess = heights[hi] - heights[lo] - limit;
                if excess < 1e-5 { return; }
                let high = &self.samples[hi];
                let up = if self.cuts[lo] > 0.4 || self.samples[lo].portal {
                    0.
                } else if high.head.is_some_and(|(p, _)| p == high.at) && !high.portal {
                    0.9
                } else {
                    0.5
                };
                worst = worst.max(excess);
                heights[lo] += up * excess;
                heights[hi] -= (1. - up) * excess;
            };
            if turn % 2 == 0 { self.runs.iter().for_each(&mut adjust); } else { self.runs.iter().rev().for_each(&mut adjust); }
            if worst < 1e-4 { break; }
        }
    }

    /// The lateral fit can still leave a steep triangle between two good
    /// samples, especially where an underpass approaches a bridge end.
    /// Correct the rise without changing the mean level. Include the
    /// intervening triangles, on each cut's own floor.
    pub(super) fn fit_grades(&self, ground: &mut Ground, levels: &[f64], mine: impl Fn(usize) -> bool) {
        let mut grades = vec![];
        for &Run { a, b, .. } in &self.runs {
            if !mine(a) || !mine(b) { continue; }
            let (start, end) = (self.samples[a].at, self.samples[b].at);
            let n = (start.distance(end) / 2.).ceil().max(1.) as usize;
            let rise = (levels[b] - levels[a]) / n as f64;
            let mut prev = ground.corners(start);
            for i in 1..=n {
                let next = ground.corners(start.lerp(end, i as f64 / n as f64));
                if let Some(grade) = Fit::grade(prev, next, rise) { grades.push(grade); }
                prev = next;
            }
        }
        if grades.is_empty() { return; }
        // A corner beyond the centreline can carry a different road.
        // Preserve that road's fitted height, leaving individual corners
        // free to move when a diagonal motorway cuts across a triangle.
        let mut touched = vec![false; ground.heights.len()];
        for grade in &grades {
            for (i, w) in grade.weights {
                if w.abs() > 0.001 { touched[i] = true; }
            }
        }
        let mut anchors = vec![];
        for (i, s) in self.samples.iter().enumerate() {
            if s.highway || !mine(i) { continue; }
            let corners = ground.corners(s.at);
            if corners.iter().any(|&(k, _)| touched[k]) {
                anchors.push(Fit::level(corners, ground.at(s.at)));
            }
        }
        for turn in 0..16 {
            let mut fit = |constraint: &Fit| constraint.fit(ground);
            if turn % 2 == 0 { grades.iter().for_each(&mut fit); } else { grades.iter().rev().for_each(&mut fit); }
            anchors.iter().for_each(&mut fit);
        }
    }
}

/// A height on a triangle, or the difference of two interpolated heights.
struct Fit {
    weights: [(usize, f64); 6],
    norm2: f64,
    target: f64,
}

impl Fit {
    fn level(b: [(usize, f64); 3], target: f64) -> Self {
        let mut weights = [(0, 0.); 6];
        weights[..3].copy_from_slice(&b);
        Self { weights, norm2: b.iter().map(|(_, w)| w * w).sum(), target }
    }

    fn grade(a: [(usize, f64); 3], b: [(usize, f64); 3], rise: f64) -> Option<Self> {
        // Combine shared corners before computing the squared norm.
        let mut weights = [(0, 0.); 6];
        weights[..3].copy_from_slice(&b);
        for (j, (i, w)) in a.into_iter().enumerate() {
            let k = b.iter().position(|&(n, _)| n == i).unwrap_or(3 + j);
            weights[k] = (i, weights[k].1 - w);
        }
        let norm2 = weights.iter().map(|(_, w)| w * w).sum();
        // Almost coincident samples or a segment clamped to the grid rim.
        (norm2 > 0.003).then_some(Self { weights, norm2, target: rise })
    }

    fn fit(&self, ground: &mut Ground) {
        let actual: f64 = self.weights.iter().map(|&(i, w)| w * ground.heights[i]).sum();
        let error = self.target - actual;
        if error.abs() < 0.01 { return; }
        // Damped least movement of the corners. Limit a single step where
        // the road just grazes a triangle at a sharp bend.
        let step = (0.7 * error / self.norm2).clamp(-1.5, 1.5);
        for (i, w) in self.weights { ground.heights[i] += w * step; }
    }
}
