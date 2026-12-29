//! A terrain sample can be the top of a retaining wall or the ground over
//! a portal. Keep short ridges out of both the profile and its terrain mesh.
use super::Profile;
use crate::graph::{Arm, Network};
use map_core::{Ground, P};

/// Maximum rise across a carriageway per metre.
const CROSSFALL: f64 = 0.075;

fn floor(ground: &Ground, p: P) -> Option<usize> {
    ground.cuts.iter().enumerate().filter(|(_, c)| c.contains(p))
        .min_by(|(_, a), (_, b)| a.at(ground, p).total_cmp(&b.at(ground, p))).map(|(i, _)| i)
}

/// Two consecutive samples of the same carriageway, with a rise in metres.
pub(super) struct Run {
    pub a: usize,
    pub b: usize,
    pub limit: f64,
}

impl Profile {
    /// A ramp may share a lane with the main road long before their
    /// common node. Walk out along both arms until the pavements part.
    /// Limit the rise between the two profiles before choosing which
    /// roads need their own terrain. Never put a wall down a shared lane.
    pub(super) fn shared_pavement(&mut self, net: &Network, arms: &[&Arm]) {
        let highway = |arm: &Arm| matches!(crate::tags::kind(&net.roads[arm.road].class), "motorway" | "trunk");
        let step = |arm: &Arm, k: usize| {
            let line = &self.roads[arm.road];
            let at = |j: usize| line[if arm.start { j } else { line.len() - 1 - j }];
            let i = at(k);
            (i, (self.samples[i].at - self.samples[at(k - 1)].at).normalize_or_zero())
        };
        for (k, &left) in arms.iter().enumerate() {
            if !highway(left) { continue; }
            for &right in &arms[..k] {
                if !highway(right) || left.away.dot(right.away) <= 0. { continue; }
                let width = (net.roads[left.road].width + net.roads[right.road].width) / 2.;
                let (mut i, mut j) = (1, 1);
                while i < self.roads[left.road].len() && j < self.roads[right.road].len() {
                    let (a, u) = step(left, i);
                    let (b, v) = step(right, j);
                    if a == b || u.dot(v) <= 0. { break; }
                    let along = (u + v).normalize();
                    let delta = self.samples[a].at - self.samples[b].at;
                    if delta.perp_dot(along).abs() > width { break; }
                    self.spans.push(Run { a, b, limit: CROSSFALL * self.apart(a, b) });
                    // Advance the arm that is behind, or both at a tie.
                    let offset = delta.dot(along);
                    if offset <= 0. { i += 1; }
                    if offset >= 0. { j += 1; }
                }
            }
        }
    }

    /// Only the ends of a span touch the ground. Keep this constraint
    /// separate from the runs that also have to shape the terrain mesh.
    pub fn span(&mut self, from: u64, to: u64, limit: f64) {
        if let (Some(a), Some(b)) = (self.node(from), self.node(to)) {
            self.spans.push(Run { a, b, limit });
        }
    }

    /// Project onto a maximum slope along each piece. A junction is a
    /// shared sample, so the limit continues across changes of lane count,
    /// ramp splits and OSM way boundaries. Don't fill a clearance cut or
    /// pull a tunnel entrance up. Prefer retaining the high abutment where
    /// possible, leaving a little freedom on short bridge-to-tunnel links.
    pub(super) fn limit_grades(&self, heights: &mut [f64]) {
        // Sharing the correction between neighbours can leave a long
        // climb too steep even after many passes. Finish by propagating
        // the reachable height from the low end. Each pass then carries
        // the bound at least one edge farther, even through a fork.
        const BALANCE_PASSES: usize = 160;
        for turn in 0..BALANCE_PASSES + self.samples.len() {
            let mut worst = 0f64;
            let mut adjust = |&Run { a, b, limit }: &Run| {
                let (lo, hi) = if heights[a] < heights[b] { (a, b) } else { (b, a) };
                let excess = heights[hi] - heights[lo] - limit;
                if excess < 1e-5 { return; }
                let high = &self.samples[hi];
                let up = if turn >= BALANCE_PASSES || self.cuts[lo] > 0.4 || self.samples[lo].portal {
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
            let pairs = self.runs.iter().chain(&self.spans);
            if turn % 2 == 0 { pairs.for_each(&mut adjust); } else { pairs.rev().for_each(&mut adjust); }
            if worst < 1e-4 { break; }
        }
    }

    /// Apply the grade limits to the finished triangles, after the cut
    /// mouths borrow their shared corners from the surrounding terrain.
    /// The road profile alone cannot constrain a triangle between samples,
    /// or a triangle carrying an outside lane on a diagonal carriageway.
    pub(super) fn fit_grades(&self, ground: &mut Ground, levels: &[f64]) {
        if self.runs.is_empty() { return; }
        let mut mesh = Mesh::default();
        for &Run { a, b, .. } in &self.runs {
            let (start, end) = (&self.samples[a], &self.samples[b]);
            let Some(along) = (end.at - start.at).try_normalize() else { continue };
            let across = along.perp() * start.half.min(end.half) * 0.66;
            let n = (start.at.distance(end.at) / (0.5 * start.metre)).ceil().max(1.) as usize;
            for side in [0., -1., 1.] {
                let mut last = None;
                for j in 0..=n {
                    let p = start.at.lerp(end.at, j as f64 / n as f64) + across * side;
                    let cut = floor(ground, p);
                    let triangle = ground.corners(p);
                    let key = (cut, triangle[0].0);
                    if j != n && last == Some(key) { continue; }
                    last = Some(key);
                    let ids = triangle.map(|(i, _)| mesh.vertex(ground, cut, i));
                    if side == 0. && (j == 0 || j == n) {
                        let level = levels[if j == 0 { a } else { b }];
                        mesh.anchors.push(Constraint::new(ids, triangle.map(|(_, w)| w), level));
                    }
                    // The second and third corners are a grid step from
                    // the first along x and y, both positive or both
                    // negative. Only the absolute rise matters here.
                    let grade = if start.highway || end.highway { 0.09 } else { 0.15 };
                    for (axis, slope) in [(along, grade), (along.perp(), CROSSFALL)] {
                        let rise = slope * ground.step / start.metre;
                        mesh.slopes.push(Constraint::new(ids, [-axis.x - axis.y, axis.x, axis.y], rise));
                    }
                }
            }
        }
        // Side-by-side abutments may differ by only a few centimetres.
        // Preserve their relative rise while fitting the ground triangles
        // or the deck solver has to steepen the entire connected viaduct.
        for &Run { a, b, limit } in &self.spans {
            let [first, last] = [a, b].map(|i| {
                let p = self.samples[i].at;
                let cut = floor(ground, p);
                let triangle = ground.corners(p);
                let ids = triangle.map(|(i, _)| mesh.vertex(ground, cut, i));
                Constraint::new(ids, triangle.map(|(_, w)| w), 0.)
            });
            mesh.spans.push((first, last, limit));
        }
        mesh.fit(ground);
    }
}

/// A cut can share some corners with the ground and have its own heights
/// at others. Give each independent height one variable across all roads.
#[derive(Default)]
struct Mesh {
    vertices: std::collections::HashMap<(Option<usize>, usize), usize>,
    heights: Vec<f64>,
    anchors: Vec<Constraint>,
    slopes: Vec<Constraint>,
    spans: Vec<(Constraint, Constraint, f64)>,
}

impl Mesh {
    fn vertex(&mut self, ground: &Ground, cut: Option<usize>, i: usize) -> usize {
        let layer = cut.filter(|&k| ground.cuts[k].heights.contains_key(&i));
        *self.vertices.entry((layer, i)).or_insert_with(|| {
            self.heights.push(layer.map_or(ground.heights[i], |k| ground.cuts[k].heights[&i]));
            self.heights.len() - 1
        })
    }

    fn fit(mut self, ground: &mut Ground) {
        // Start near the smoothed profiles, especially at portals and
        // abutments where a single high bank can bias the mean height.
        // Then allow movement along the road to meet the slope limits.
        for turn in 0..48 {
            let mut worst = 0f64;
            if turn < 12 {
                for anchor in &self.anchors {
                    let error = anchor.target - anchor.value(&self.heights);
                    worst = worst.max(error.abs());
                    anchor.move_by(&mut self.heights, 0.7 * error);
                }
            }
            let mut limit = |s: &Constraint| {
                let rise = s.value(&self.heights);
                let change = rise.clamp(-s.target, s.target) - rise;
                worst = worst.max(change.abs());
                if change.abs() > 0.002 { s.move_by(&mut self.heights, change); }
            };
            if turn % 2 == 0 { self.slopes.iter().for_each(&mut limit); } else { self.slopes.iter().rev().for_each(&mut limit); }
            for (a, b, limit) in &self.spans {
                let h = b.value(&self.heights) - a.value(&self.heights);
                let change = h - h.clamp(-*limit, *limit);
                if change.abs() < 0.002 { continue; }
                a.move_by(&mut self.heights, change / 2.);
                b.move_by(&mut self.heights, -change / 2.);
                worst = worst.max(change.abs());
            }
            if worst < 0.003 { break; }
        }
        for ((layer, i), k) in self.vertices {
            match layer {
                Some(j) => *ground.cuts[j].heights.get_mut(&i).unwrap() = self.heights[k],
                None => ground.heights[i] = self.heights[k],
            }
        }
    }
}

/// A height or a directional rise expressed in the three corner heights.
struct Constraint {
    ids: [usize; 3],
    weights: [f64; 3],
    norm2: f64,
    target: f64,
}

impl Constraint {
    fn new(ids: [usize; 3], weights: [f64; 3], target: f64) -> Self {
        Self { ids, weights, target, norm2: weights.iter().map(|w| w * w).sum() }
    }

    fn value(&self, heights: &[f64]) -> f64 {
        (0..3).map(|i| heights[self.ids[i]] * self.weights[i]).sum()
    }

    // Least movement of the corners. Gradient weights sum to zero,
    // so correcting a slope preserves the mean level of the triangle.
    fn move_by(&self, heights: &mut [f64], change: f64) {
        let step = (change / self.norm2).clamp(-1.5, 1.5);
        for i in 0..3 { heights[self.ids[i]] += self.weights[i] * step; }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Evidence, Feature, Geometry, Id, Kind};

    fn way(id: u64, class: &str, width: &str, nodes: Vec<(u64, P)>) -> Feature {
        Feature {
            id: Id::new(Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped,
            tags: [("highway".into(), class.into()), ("width".into(), width.into()), ("oneway".into(), "yes".into())].into(),
            geometry: Geometry::Line(nodes),
        }
    }

    #[test]
    fn a_ramp_climbs_to_the_shared_lane_before_the_junction() {
        let mut inputs = fixture::town();
        inputs.features = vec![
            way(1, "motorway", "7", vec![(1, P::new(-160., 0.)), (2, P::ZERO)]),
            way(2, "motorway_link", "3.5", vec![(3, P::new(-160., -14.)), (2, P::ZERO)]),
        ];
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
        // Both arms on this hillside individually satisfy their grade.
        // The ramp is still a metre lower where they share a lane.
        let mut levels: Vec<_> = profile.samples.iter().map(|s| 400. + s.at.y / 2.).collect();
        profile.limit_grades(&mut levels);
        let near = |line: &[usize]| {
            let distance = |i: usize| (profile.samples[i].at.x + 24.).abs();
            levels[*line.iter().min_by(|&&a, &&b| distance(a).total_cmp(&distance(b))).unwrap()]
        };
        assert!((near(&profile.roads[0]) - near(&profile.roads[1])).abs() < 0.3);
        assert!(levels[profile.node(1).unwrap()] - levels[profile.node(3).unwrap()] > 6.);
    }

    #[test]
    fn a_deep_cut_spreads_its_rise_over_the_full_ramp() {
        let mut inputs = fixture::town();
        let along = P::from_angle(0.68);
        inputs.features.retain(|f| f.is("highway", "motorway"));
        let ramp = &mut inputs.features[0];
        ramp.tags.insert("highway".into(), "motorway_link".into());
        ramp.geometry = Geometry::Line((0..=180).map(|i| (i + 1, along * (i as f64 * 2.))).collect());
        // The road climbs out of an underpass just where the bank rises.
        let t = &mut inputs.terrain;
        for (i, h) in t.heights.iter_mut().enumerate() {
            let p = t.origin + P::new((i % t.columns) as f64, (i / t.columns) as f64) * t.step;
            *h = (400. + 0.2 * (p.dot(along) - 55.).clamp(0., 50.)) as f32;
        }
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let mut profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
        profile.cut(&[(profile.node(1).unwrap(), 0.)], 6., 22.);
        let levels = profile.levels();
        assert!(levels[profile.node(1).unwrap()] < 395.);
        assert!(levels[profile.node(181).unwrap()] > 409.);
        for &Run { a, b, limit } in &profile.runs {
            let rise = (levels[a] - levels[b]).abs();
            assert!(rise <= limit + 0.001, "rise {rise} exceeds {limit}");
        }
    }
}
