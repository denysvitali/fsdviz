//! A terrain sample can be the top of a retaining wall or the ground over
//! a portal. Keep short ridges out of both the profile and its terrain mesh.
use super::{on_grid, Profile, Sunk};
use crate::graph::{Arm, Network};
use crate::index::{cross, Index};
use map_core::{geom, Cut, Ground, Shape, Structure, P};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Maximum rise across a carriageway per metre.
const CROSSFALL: f64 = 0.075;
/// Outside lane to check as a fraction of the half width.
const TRACK: f64 = 0.66;

/// Reserve the same outside lane for a highway that we fit on the mesh.
/// Otherwise its outermost track can lift a parallel street out of its cut.
fn outside_track(lanes: u32) -> f64 {
    TRACK.max(1. - 1. / f64::from(lanes.max(1)))
}

/// Even a short run can clip two triangles between consecutive probes
/// close to a grid corner. Split the sampling intervals at all three
/// families of grid lines and visit the interior of every piece.
fn probes(ground: &Ground, line: [P; 2], n: usize) -> impl Iterator<Item = f64> {
    let mut cuts: Vec<_> = (0..=n).map(|i| i as f64 / n as f64).collect();
    super::grid_crossings(ground, line, |f| cuts.push(f));
    cuts.sort_unstable_by(f64::total_cmp);
    cuts.dedup();
    let inside = (1..cuts.len()).map(move |i| (cuts[i - 1] + cuts[i]) / 2.);
    std::iter::once(0.).chain(inside).chain(std::iter::once(1.))
}

/// Two consecutive samples of the same carriageway, with a rise in metres.
pub(super) struct Run {
    pub a: usize,
    pub b: usize,
    pub limit: f64,
}

impl Profile {
    /// Long ways can continue beyond the terrain grid. There Terrain::at
    /// follows a row or column along the rim, which can drop into a valley
    /// far from the road. Carry the last measured road height out along
    /// each arm so a false drop can't lower the approach inside the tile.
    pub(super) fn extend_approaches(&mut self) {
        let t = &self.terrain;
        let rows = t.heights.len().checked_div(t.columns).unwrap_or(0);
        if t.columns < 2 || rows < 2 { return; }
        let far = t.origin + P::new((t.columns - 1) as f64, (rows - 1) as f64) * t.step;
        let mut missing: Vec<_> = self.samples.iter().map(|s| {
            s.highway && (s.at.cmplt(t.origin).any() || s.at.cmpgt(far).any())
        }).collect();
        let mut queue = VecDeque::new();
        for &Run { a, b, .. } in &self.runs {
            if missing[a] != missing[b] { queue.push_back(if missing[a] { b } else { a }); }
        }
        while let Some(i) = queue.pop_front() {
            for &(j, _) in &self.links[i] {
                if std::mem::take(&mut missing[j]) {
                    self.samples[j].terrain = self.samples[i].terrain;
                    queue.push_back(j);
                }
            }
        }
    }

    /// Mark only the two samples straddling a crossing. A street beside
    /// the portal can be at another height without crossing the tunnel.
    pub(super) fn mark_roofs(&mut self, net: &Network) {
        let mut streets = None;
        for bore in net.roads.iter().filter(|r| r.structure == Structure::Tunnel
            && matches!(crate::tags::kind(&r.class), "motorway" | "trunk")) {
            let index = streets.get_or_insert_with(|| Index::new(net.roads.iter().map(|r| {
                if r.structure == Structure::Ground { &r.line[..] } else { &[] }
            })));
            for w in bore.line.windows(2) {
                for (i, j) in index.segments(geom::bounds(w)) {
                    let road = &net.roads[i];
                    if [road.from, road.to].iter().any(|&n| n == bore.from || n == bore.to) { continue; }
                    let Some((t, _)) = cross([w[0], w[1]], [road.line[j], road.line[j + 1]]) else { continue };
                    for (k, _) in self.around(i, w[0].lerp(w[1], t)) { self.samples[k].on_roof = true; }
                }
            }
        }
    }

    fn hold_down(&self, i: usize) -> bool {
        self.cuts[i] > 0.4 || self.samples[i].portal
    }

    /// A ramp may share a lane with the main road long before their
    /// common node. Walk out along both arms until the pavements part.
    /// Limit the rise between the two profiles before choosing which
    /// roads need their own terrain. Never put a wall down a shared lane.
    pub(super) fn shared_pavement(&mut self, net: &Network, arms: &[&Arm], bank: Option<usize>) {
        let highway = |arm: &Arm| matches!(crate::tags::kind(&net.roads[arm.road].class), "motorway" | "trunk");
        let step = |profile: &Self, arm: &Arm, k: usize| {
            let line = &profile.roads[arm.road];
            let at = |j: usize| line[if arm.start { j } else { line.len() - 1 - j }];
            let i = at(k);
            (i, (profile.samples[i].at - profile.samples[at(k - 1)].at).normalize_or_zero())
        };
        for (k, &left) in arms.iter().enumerate() {
            if !highway(left) { continue; }
            for &right in &arms[..k] {
                if !highway(right) || left.away.dot(right.away) <= 0. { continue; }
                let width = (net.roads[left.road].width + net.roads[right.road].width) / 2.;
                let (mut i, mut j) = (1, 1);
                while i < self.roads[left.road].len() && j < self.roads[right.road].len() {
                    let (a, u) = step(self, left, i);
                    let (b, v) = step(self, right, j);
                    if a == b || u.dot(v) <= 0. { break; }
                    let along = (u + v).normalize();
                    let delta = self.samples[a].at - self.samples[b].at;
                    if delta.perp_dot(along).abs() > width { break; }
                    if let Some(i) = bank {
                        for k in [i, a, b] { self.samples[k].bridge_merge = true; }
                    }
                    self.shared.push(Run { a, b, limit: CROSSFALL * self.apart(a, b) });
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

    /// Where two lanes descend together onto a rising bridge, fitting
    /// the bank alone leaves a sharp dip. Round it on the shared pavement
    /// once the approach and span grades are known. Keep the far bank
    /// fixed and leave room for the ordinary grade and crossfall limits.
    pub(super) fn round_merges(&self, heights: &mut [f64]) -> bool {
        let reach = 2. * super::SMOOTH;
        let mut lifts = BTreeMap::<usize, f64>::new();
        for (near, far) in self.spans.iter().flat_map(|r| [(r.a, r.b), (r.b, r.a)]) {
            let bank = &self.samples[near];
            if !bank.bridge_merge || !bank.mainline || bank.head.is_some() { continue; }
            let [(i, u), (j, v)] = self.links[near][..] else { continue };
            let grade = ((heights[i] - heights[near]) / u).min((heights[j] - heights[near]) / v);
            if grade <= 0. { continue; }
            let span = self.apart(near, far);
            let rise = heights[far] - heights[near];
            // A parabolic lift h changes the grade at the bank by
            // 2h/reach on the approach and h/span on the deck. A fork
            // can reach several banks. Respect the smallest allowance.
            let lift = if span < reach || rise <= 0. { 0. } else {
                ((grade + rise / span) / (2. / reach + 1. / span)).min(rise)
            };
            lifts.entry(near).and_modify(|h| *h = h.min(lift)).or_insert(lift);
        }
        let mut rounded = false;
        for (near, lift) in lifts {
            if lift <= 0. { continue; }
            let approach = self.spread(&[(near, 0.)], reach);
            if approach.keys().any(|&k| {
                let s = &self.samples[k];
                !s.bridge_merge || s.portal || s.underneath || self.cuts[k] > 0.
                    || self.links[k].len() != 2 || k != near && s.pair.is_none()
            }) { continue; }
            for (k, d) in approach {
                heights[k] += lift * (1. - d / reach).powi(2);
            }
            rounded = true;
        }
        rounded
    }

    /// When a motorway forks at a tunnel mouth there is no single
    /// approach for Profile::head to follow. Carry the same terrain
    /// bound back along each arm so the roof cannot lift the fork.
    fn split_portals(&self, heights: &mut [f64]) {
        for (i, s) in self.samples.iter().enumerate() {
            if !s.portal || !s.highway || s.head.is_some() || self.links[i].len() < 2 { continue; }
            for &first in &self.links[i] {
                let (mut a, mut edge, mut distance) = (i, first, 0.);
                let mut arm = vec![];
                loop {
                    let (b, d) = edge;
                    if !self.samples[b].highway || self.samples[b].portal { break; }
                    arm.push((a, b, d));
                    distance += d;
                    if distance >= super::START { break; }
                    let [left, right] = self.links[b][..] else { break };
                    edge = if left.0 == a { right } else { left };
                    a = b;
                }
                let mut level = f64::INFINITY;
                for (a, b, d) in arm.into_iter().rev() {
                    level = level.min(self.samples[b].terrain) + 0.075 * d;
                    heights[a] = heights[a].min(level - self.cuts[a]);
                }
            }
        }
    }

    /// Project onto a maximum slope along each piece. A junction is a
    /// shared sample, so the limit continues across changes of lane count,
    /// ramp splits and OSM way boundaries. Don't fill a clearance cut or
    /// pull a tunnel entrance up. Prefer retaining the high abutment where
    /// possible, leaving a little freedom on short bridge-to-tunnel links.
    pub(super) fn limit_grades(&self, heights: &mut [f64]) {
        self.split_portals(heights);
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
                let up = if turn >= BALANCE_PASSES || self.hold_down(lo) {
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
            let pairs = self.runs.iter().chain(&self.shared).chain(&self.spans);
            if turn % 2 == 0 { pairs.for_each(&mut adjust); } else { pairs.rev().for_each(&mut adjust); }
            if worst < 1e-4 { break; }
        }
    }

    /// A surface street can pass over a tunnel and continue beside
    /// its mouth. Follow the street past the whole cut, including a
    /// sample beyond its bounds so the wall cannot cross the lane.
    fn streets_above(&self, cut: &Cut, sunk: &Sunk) -> Shape {
        self.strips(|i| {
            let s = &self.samples[i];
            let reach = s.half + super::STEP * s.metre;
            !s.highway && sunk.cut[i].is_none() && geom::overlaps(cut.bounds, [s.at - reach, s.at + reach])
        }, |s| s.half)
    }

    /// At a skew abutment the cut for the street below can take in the
    /// outside lane of the motorway. Return it to its own surface before
    /// fitting the grades, keeping the other road's travel paths intact.
    fn reserve_lanes(&self, ground: &mut Ground, sunk: &Sunk) {
        if ground.cuts.is_empty() { return; }
        let portals: BTreeSet<_> = self.samples.iter().enumerate()
            .filter(|(i, s)| s.highway && s.portal && sunk.apart[*i]).filter_map(|(i, _)| sunk.cut[i]).collect();
        let mut layers: BTreeSet<_> = self.samples.iter().enumerate().filter(|(_, s)| s.highway)
            .map(|(i, _)| sunk.cut[i]).collect();
        if !portals.is_empty() { layers.insert(None); }
        let width = |s: &super::Sample| {
            if s.bank { s.half }
            else if s.highway { s.half * outside_track(s.lanes) }
            else { s.half * TRACK }
        };
        let paths = vec![std::cell::OnceCell::new(); sunk.ends.len()];
        for layer in layers {
            let owner = ground.cuts.iter().position(|c| Some(c.id) == layer);
            if layer.is_some() && owner.is_none() { continue; }
            // A strip stops at its last sample. Include the first exposed
            // sample at each mouth or the run between the two strips can
            // fall into the opposite carriageway's cut. Keep room for the
            // 5 cm rim, including at a butt cap leading onto a bridge.
            let claim = self.strips(|i| {
                self.samples[i].highway && (sunk.cut[i] == layer
                    || layer.is_some() && sunk.cut[i].is_none()
                        && self.links[i].iter().any(|&(j, _)| self.samples[j].highway && sunk.cut[j] == layer))
            }, width).buffer(0.1);
            let surface = layer.is_none() && !portals.is_empty();
            if claim.is_empty() && !surface { continue; }
            let bounds = claim.bounds();
            let mut add = vec![];
            for cut in &mut ground.cuts {
                let id = cut.id;
                let portal = surface && portals.contains(&id);
                if Some(id) == layer || !portal && !geom::overlaps(cut.bounds, bounds) { continue; }
                let nearby = Shape(claim.0.iter().filter(|p| geom::overlaps(p.bounds(), cut.bounds)).cloned().collect());
                let nearby = if portal { nearby.or(&self.streets_above(cut, sunk)) } else { nearby };
                if nearby.is_empty() { continue; }
                let own = paths[id].get_or_init(|| self.strips(|i| sunk.cut[i] == Some(id), width));
                let strip = nearby.minus(own);
                let give = cut.shape.and(&strip);
                if give.is_empty() { continue; }
                *cut = Cut::new(id, cut.shape.minus(&strip), std::mem::take(&mut cut.heights));
                add.extend(give.0);
            }
            if add.is_empty() { continue; }
            if let Some(k) = owner {
                let cut = &mut ground.cuts[k];
                *cut = Cut::new(cut.id, cut.shape.or(&Shape(add)), std::mem::take(&mut cut.heights));
            }
        }
        ground.cuts.retain(|c| !c.shape.is_empty());
    }

    /// Apply the grade limits to the finished triangles, after the cut
    /// mouths borrow their shared corners from the surrounding terrain.
    /// The road profile alone cannot constrain a triangle between samples,
    /// or a triangle carrying an outside lane on a diagonal carriageway.
    pub(super) fn fit_grades(&self, ground: &mut Ground, levels: &[f64], sunk: &Sunk) {
        if self.runs.is_empty() { return; }
        self.reserve_lanes(ground, sunk);
        let mut mesh = Mesh::default();
        let mut fitted = Vec::new();
        for &Run { a, b, .. } in &self.runs {
            let (start, end) = (&self.samples[a], &self.samples[b]);
            let Some(along) = (end.at - start.at).try_normalize() else { continue };
            // Reach the outside lane centre even when it lies beyond
            // the usual track. On a flare the mapped through lanes
            // can undercount the toll gates.
            let bank = start.bank && end.bank;
            let half = start.half.min(end.half);
            let lanes = start.lanes.min(end.lanes);
            let outside = outside_track(lanes);
            let lanes = lanes as i32;
            let (tracks, reach) = if bank {
                let fill = (start.half.max(end.half) / (4. * start.metre)).ceil() as i32;
                (fill.max(lanes - 1).max(1), 0.96)
            } else if outside > TRACK && start.highway && end.highway {
                (lanes - 1, outside)
            } else { (1, TRACK) };
            let radius = |s: &super::Sample| if bank { s.half } else { half };
            // Each triangle only needs one pair of directional bounds
            // per run, however many lanes and cross sections visit it.
            fitted.clear();
            let mut trace = |line: [P; 2], centre: bool| {
                let n = (line[0].distance(line[1]) / (0.5 * start.metre)).ceil().max(1.) as usize;
                let mut last = None;
                for t in probes(ground, line, n) {
                    let p = line[0].lerp(line[1], t);
                    if !on_grid(ground, p) { continue; }
                    let triangle = ground.corners(p);
                    let corners = triangle.map(|(i, _)| i);
                    let (cut, repeated) = mesh.follow(ground, p, corners, &mut last);
                    let anchor = centre && (t == 0. || t == 1.);
                    let covered = repeated || fitted.contains(&(cut, corners));
                    if covered && !anchor { continue; }
                    let ids = triangle.map(|(i, _)| mesh.vertex(ground, cut, i));
                    if anchor {
                        let i = if t == 0. { a } else { b };
                        let anchor = Constraint::new(ids, triangle.map(|(_, w)| w), levels[i]);
                        // A steep climb on either branch can lift the whole
                        // shared lane after the profile anchors are released.
                        // Keep its fitted grade as a ceiling up to the fork.
                        if self.hold_down(i) || self.samples[i].bridge_merge { mesh.ceilings.push(mesh.anchors.len()); }
                        mesh.anchors.push(anchor);
                    }
                    if covered { continue; }
                    fitted.push((cut, corners));
                    // The second and third corners are a grid step from
                    // the first along x and y, both positive or both
                    // negative. Only the absolute rise matters here.
                    let grade = if start.highway || end.highway { 0.09 } else { 0.15 };
                    for (axis, slope) in [(along, grade), (along.perp(), CROSSFALL)] {
                        let rise = slope * ground.step / start.metre;
                        mesh.slopes.push(Constraint::new(ids, [-axis.x - axis.y, axis.x, axis.y], rise));
                    }
                }
            };
            for side in std::iter::once(0).chain((1..=tracks).flat_map(|i| [-i, i])) {
                let across = along.perp() * (reach * f64::from(side) / f64::from(tracks));
                trace([start, end].map(|s| s.at + across * radius(s)), side == 0);
            }
            // At a skew bridge end a triangle can enter the lane
            // between two tracks and touch neither. Fit across both
            // ends too, joining any cuts that run parallel to the road.
            for s in [start, end] {
                let side = along.perp() * radius(s) * reach;
                trace([s.at - side, s.at + side], false);
            }
        }
        // Side-by-side abutments may differ by only a few centimetres.
        // Preserve their relative rise while fitting the ground triangles
        // or the deck solver has to steepen the entire connected viaduct.
        for &Run { a, b, limit } in self.shared.iter().chain(&self.spans) {
            if !on_grid(ground, self.samples[a].at) || !on_grid(ground, self.samples[b].at) { continue; }
            let [first, last] = [a, b].map(|i| {
                let p = self.samples[i].at;
                let triangle = ground.corners(p);
                let cut = mesh.surface(ground, p, triangle.map(|(i, _)| i));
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
    ceilings: Vec<usize>,
    slopes: Vec<Constraint>,
    spans: Vec<(Constraint, Constraint, f64)>,
    joins: BTreeSet<[usize; 2]>,
}

type Face = (Option<usize>, [usize; 3]);

impl Mesh {
    /// Tie the corners on both sides of a terrain cut as a probe
    /// crosses it. Return the current layer and whether the probe
    /// stayed on the same triangle.
    fn follow(&mut self, ground: &Ground, p: P, corners: [usize; 3], last: &mut Option<Face>) -> (Option<usize>, bool) {
        let cut = self.surface(ground, p, corners);
        let face = (cut, corners);
        let before = last.replace(face);
        if let Some((other, ids)) = before.filter(|(layer, _)| *layer != cut) {
            self.join(ground, [other, cut], ids.into_iter().chain(corners));
        }
        (cut, before == Some(face))
    }

    // Where two cut rims meet in a lane, either floor can become
    // the lower one during fitting. They must agree there even if
    // the same floor was lower at every probe before fitting.
    fn surface(&mut self, ground: &Ground, p: P, corners: [usize; 3]) -> Option<usize> {
        let mut layers = (0..ground.cuts.len()).filter(|&i| ground.cuts[i].contains(p));
        let first = layers.next()?;
        for other in layers {
            self.join(ground, [Some(first), Some(other)], corners.into_iter());
        }
        Some(first)
    }

    fn vertex(&mut self, ground: &Ground, cut: Option<usize>, i: usize) -> usize {
        let layer = cut.filter(|&k| ground.cuts[k].heights.contains_key(&i));
        *self.vertices.entry((layer, i)).or_insert_with(|| {
            self.heights.push(layer.map_or(ground.heights[i], |k| ground.cuts[k].heights[&i]));
            self.heights.len() - 1
        })
    }

    // A shallow fork can carry a lane through the side of a cut.
    // Match the two floors throughout the triangles at that crossing.
    fn join(&mut self, ground: &Ground, layers: [Option<usize>; 2], corners: impl Iterator<Item = usize>) {
        for i in corners {
            let mut pair = layers.map(|layer| self.vertex(ground, layer, i));
            if pair[0] == pair[1] { continue; }
            pair.sort_unstable();
            self.joins.insert(pair);
        }
    }

    fn fit(mut self, ground: &mut Ground) {
        let mut incident = vec![vec![]; self.heights.len()];
        for (k, s) in self.slopes.iter().enumerate() {
            for i in s.ids { incident[i].push(k); }
        }
        let mut active: Vec<_> = (0..self.slopes.len()).collect();
        let mut next = vec![];
        let mut seen = vec![0; self.heights.len()];
        let mut queued = vec![0; self.slopes.len()];
        // Start near the smoothed profiles, especially at portals and
        // abutments where a single high bank can bias the mean height.
        // After releasing the anchors all remaining constraints admit
        // a common level below the ceilings, so the projections can
        // continue to convergence even on a long, steep approach.
        const ANCHOR_PASSES: usize = 12;
        for turn in 0.. {
            let mut worst = 0f64;
            if turn < ANCHOR_PASSES {
                for anchor in &self.anchors {
                    let error = anchor.target - anchor.value(&self.heights);
                    worst = worst.max(error.abs());
                    anchor.move_by(&mut self.heights, 0.7 * error);
                }
            }
            // A long climb can take many sweeps. Once the anchors are
            // released only slopes touching moved corners need revisiting.
            let mut moved = |i: usize| {
                if turn < ANCHOR_PASSES || seen[i] == turn { return; }
                seen[i] = turn;
                for &k in &incident[i] {
                    if queued[k] == turn { continue; }
                    queued[k] = turn;
                    next.push(k);
                }
            };
            let mut limit = |&k: &usize| {
                let s = &self.slopes[k];
                let rise = s.value(&self.heights);
                let change = rise.clamp(-s.target, s.target) - rise;
                worst = worst.max(change.abs());
                if change.abs() > 0.002 {
                    s.move_by(&mut self.heights, change);
                    s.ids.into_iter().for_each(&mut moved);
                }
            };
            if turn % 2 == 0 { active.iter().for_each(&mut limit); } else { active.iter().rev().for_each(&mut limit); }
            for (a, b, limit) in &self.spans {
                let h = b.value(&self.heights) - a.value(&self.heights);
                let change = h - h.clamp(-*limit, *limit);
                if change.abs() < 0.002 { continue; }
                // Both ends move along the same gradient, including
                // when the two samples share some of their corners.
                let step = (change / (a.norm2 + b.norm2)).clamp(-1.5, 1.5);
                for i in 0..3 {
                    self.heights[a.ids[i]] += step * a.weights[i];
                    self.heights[b.ids[i]] -= step * b.weights[i];
                }
                a.ids.into_iter().chain(b.ids).for_each(&mut moved);
                worst = worst.max(change.abs());
            }
            // Spreading a climb must not fill the cut at its low end.
            for &i in &self.ceilings {
                let anchor = &self.anchors[i];
                let change = anchor.target - anchor.value(&self.heights);
                if change >= -0.002 { continue; }
                anchor.move_by(&mut self.heights, change);
                anchor.ids.into_iter().for_each(&mut moved);
                worst = worst.max(-change);
            }
            for &[a, b] in &self.joins {
                if self.heights[a] == self.heights[b] { continue; }
                worst = worst.max((self.heights[a] - self.heights[b]).abs());
                let h = (self.heights[a] + self.heights[b]) / 2.;
                self.heights[a] = h;
                self.heights[b] = h;
                moved(a);
                moved(b);
            }
            if worst < 0.003 { break; }
            if turn >= ANCHOR_PASSES {
                active.clear();
                std::mem::swap(&mut active, &mut next);
            }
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
    fn a_bend_beyond_the_terrain_grid_cannot_lower_the_approach() {
        let mut inputs = fixture::town();
        let t = &mut inputs.terrain;
        // A level motorway runs north, then bends east beyond the
        // survey. The last surveyed row drops steeply to the east.
        for (i, height) in t.heights.iter_mut().enumerate() {
            let x = t.origin.x + (i % t.columns) as f64 * t.step;
            *height = (405. - 0.5 * (x - 40.).clamp(0., 160.)) as f32;
        }
        let start = P::Y * (inputs.frame.side / 2. - 20.);
        let bend = P::Y * (-t.origin.y + 120.);
        let end = bend + P::X * 300.;
        assert!(t.at(end).unwrap() < 330.);
        let bare = Ground::new(&inputs.frame, t);
        for reverse in [false, true] {
            let mut road = vec![(1, start), (2, bend), (3, end)];
            if reverse { road.reverse(); }
            inputs.features = vec![way(1, "motorway", "7", road)];
            let profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
            let levels = profile.levels();
            assert!((levels[profile.node(1).unwrap()] - 405.).abs() < 0.01);
            assert!((profile.shape(&bare).floor(start) - 405.).abs() < 0.01);
        }
    }

    #[test]
    fn the_grade_beyond_the_mesh_does_not_pull_up_its_rim() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(405.);
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let rim = -ground.origin.y * P::Y;
        let line = vec![(1, rim - 80. * P::Y), (2, rim + 80. * P::Y)];
        inputs.features = vec![way(1, "motorway", "7", line)];
        let profile = Profile::new(&crate::graph::build(&inputs), &inputs, &ground);
        // A continuous profile climbs at 6% after it leaves the mesh.
        // All the anchors on that climb used to land on the same node.
        let levels: Vec<_> = profile.samples.iter().map(|s| 405. + 0.06 * (s.at.y - rim.y).max(0.)).collect();
        let (sunk, _) = profile.sunk(&levels);
        profile.fit_grades(&mut ground, &levels, &sunk);
        assert!((ground.floor(rim) - 405.).abs() < 0.001);
    }

    #[test]
    fn a_climb_after_a_fork_cannot_lift_the_shared_bridge_approach() {
        for side in [-1., 1.] {
            let mut inputs = fixture::town();
            inputs.terrain.heights.fill(400.);
            let mut bridge = way(1, "motorway", "8", vec![(1, -120. * P::X), (2, P::ZERO)]);
            bridge.tags.insert("bridge".into(), "yes".into());
            inputs.features = vec![
                bridge,
                way(2, "motorway", "8", vec![(2, P::ZERO), (3, 160. * P::X)]),
                way(3, "motorway_link", "4", vec![(2, P::ZERO), (4, P::new(160., side * 24.))]),
            ];
            let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
            let profile = Profile::new(&crate::graph::build(&inputs), &inputs, &ground);
            let levels = profile.levels();
            let (sunk, _) = profile.sunk(&levels);
            // The profiles agree at the bank. Farther along, the terrain
            // triangles still carry a hillside above the diverging roads.
            for i in 0..ground.heights.len() {
                let p = ground.node(i);
                ground.heights[i] += 0.5 * (p.x - 40.).clamp(0., 100.);
            }
            profile.fit_grades(&mut ground, &levels, &sunk);
            for line in &profile.roads {
                for &i in line {
                    let p = profile.samples[i].at;
                    if p.x > 24. { continue; }
                    assert!(ground.floor(p) <= levels[i] + 0.003, "approach lifted at {p}");
                }
                for w in line.windows(2) {
                    let [a, b] = [w[0], w[1]].map(|i| profile.samples[i].at);
                    assert!((ground.floor(a) - ground.floor(b)).abs() <= 0.091 * a.distance(b));
                }
            }
        }
    }

    #[test]
    fn a_shared_descent_rounds_onto_a_climbing_bridge() {
        for sign in [-1., 1.] {
            let mut inputs = fixture::town();
            let mut bridge = way(1, "motorway", "8", vec![(2, P::ZERO), (3, 160. * P::X)]);
            bridge.tags.insert("bridge".into(), "yes".into());
            inputs.features = vec![
                bridge,
                way(2, "motorway", "8", vec![(1, -120. * P::X), (2, P::ZERO)]),
                way(3, "motorway_link", "4", vec![(4, P::new(-120., sign * 18.)), (2, P::ZERO)]),
                way(4, "motorway", "8", vec![(3, 160. * P::X), (5, 240. * P::X)]),
            ];
            let bare = Ground::new(&inputs.frame, &inputs.terrain);
            let mut profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
            // Six percent down both arms, then six percent up the deck.
            for s in &mut profile.samples { s.terrain = 400. + 0.06 * s.at.x.abs(); }
            let sharp = profile.levels();
            let [a, b] = [2, 3].map(|n| profile.node(n).unwrap());
            if sign < 0. { profile.span(2, 3, 12.); } else { profile.span(3, 2, 12.); }
            let h = profile.levels();
            assert!(h[a] > sharp[a]);
            assert_eq!(h[b], sharp[b]);
            let grade = (h[b] - h[a]) / profile.apart(a, b);
            for &(k, d) in &profile.links[a] {
                assert!(((h[a] - h[k]) / d - grade).abs() < 0.02);
            }
            for &Run { a, b, limit } in profile.runs.iter().chain(&profile.shared) {
                assert!((h[b] - h[a]).abs() <= limit + 0.0001);
            }
            // A clearance cut in either arm takes priority over rounding.
            let k = profile.links[a][0].0;
            profile.cuts[k] = 0.5;
            let mut guarded = sharp.clone();
            assert!(!profile.round_merges(&mut guarded));
            assert_eq!(guarded, sharp);
            // A lower exit from the same deck also rules out a lift.
            profile.cuts[k] = 0.;
            profile.span(2, 5, 18.);
            guarded[profile.node(5).unwrap()] = sharp[a] - 1.;
            assert!(!profile.round_merges(&mut guarded));
        }
    }

    #[test]
    fn the_outside_lane_clips_a_triangle_near_a_grid_corner() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(400.);
        let side = P::ONE.normalize().perp() * 2. * TRACK;
        let line = [P::new(-1.2, -1.1), P::new(1.2, 1.3)].map(|p| p - side);
        inputs.features = vec![way(1, "motorway_link", "4", vec![(1, line[0]), (2, line[1])])];
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let profile = Profile::new(&crate::graph::build(&inputs), &inputs, &ground);
        let levels = profile.levels();
        let (sunk, _) = profile.sunk(&levels);
        // Seven centimetres of the lane cross this triangle. Neither
        // the centreline nor an evenly spaced probe hits it.
        let (a, b) = (P::new(-0.09, 0.01), P::new(-0.06, 0.04));
        let corner = ground.corners(a)[2].0;
        ground.heights[corner] += 4.;
        let slope = |g: &Ground| (g.floor(a) - g.floor(b)).abs() / a.distance(b);
        assert!(slope(&ground) > 0.3);
        profile.fit_grades(&mut ground, &levels, &sunk);
        assert!(slope(&ground) < 0.1);
    }

    #[test]
    fn a_skew_road_end_catches_a_bank_between_the_tracks() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(400.);
        let along = P::new(0.8, -0.6);
        let end = P::new(1.25, 0.25);
        let mut ramp = way(1, "trunk_link", "7", vec![(1, end - 40. * along), (2, end)]);
        ramp.tags.insert("lanes".into(), "2".into());
        inputs.features = vec![ramp];
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let profile = Profile::new(&crate::graph::build(&inputs), &inputs, &ground);
        let levels = profile.levels();
        let (sunk, _) = profile.sunk(&levels);
        // Only the end of the right lane enters the cell southeast
        // of the origin. Its far corner is on the bank below the road.
        let lane = end - along.perp() * 1.75;
        let far = ground.corners(lane)[1].0;
        ground.heights[far] -= 4.;
        let slope = |g: &Ground, axis| (g.floor(lane) - g.floor(lane - axis * 0.2)).abs() / 0.2;
        assert!(slope(&ground, along) > 0.3);
        profile.fit_grades(&mut ground, &levels, &sunk);
        assert!(slope(&ground, along) < 0.10);
        assert!(slope(&ground, along.perp()) < 0.08);
    }

    #[test]
    fn the_outer_lane_of_a_four_lane_motorway_keeps_its_crossfall() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(400.);
        let mut way = way(1, "motorway", "15", vec![(1, P::new(-40., -5.2)), (2, P::new(40., -5.2))]);
        way.tags.insert("lanes".into(), "4".into());
        inputs.features = vec![way];
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let profile = Profile::new(&crate::graph::build(&inputs), &inputs, &ground);
        let levels = profile.levels();
        let (sunk, _) = profile.sunk(&levels);
        // Only the outside lane reaches the cell north of the origin.
        let lane = P::new(1., -5.2 + 1.5 * 3.75);
        let bank = ground.corners(lane)[2].0;
        ground.heights[bank] += 4.;
        let slope = |g: &Ground| (g.floor(lane) - g.floor(lane - 0.2 * P::Y)).abs() / 0.2;
        assert!(slope(&ground) > 0.3);
        profile.fit_grades(&mut ground, &levels, &sunk);
        assert!(slope(&ground) < 0.08);
    }

    #[test]
    fn raising_a_lane_at_a_shared_cut_rim_leaves_no_lower_lip() {
        let inputs = fixture::town();
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let p = P::new(1., 1.);
        let triangle = ground.corners(p);
        let corners = triangle.map(|(i, _)| i);
        // The opposite cut only reaches this lane with its rim. It
        // starts higher but would become the lower floor during fitting.
        for (id, side, z) in [(0, -1., 400.), (1, 1., 400.1)] {
            let edge = p + P::Y * 0.02;
            let end = edge + P::Y * side * 10.;
            let shape = map_core::Polygon::rectangle([edge.min(end) - P::X, edge.max(end) + P::X]);
            ground.cuts.push(Cut::new(id, shape.into(), corners.map(|i| (i, z)).into()));
        }
        let mut mesh = Mesh::default();
        let cut = mesh.surface(&ground, p, corners);
        let ids = corners.map(|i| mesh.vertex(&ground, cut, i));
        mesh.anchors.push(Constraint::new(ids, triangle.map(|(_, w)| w), 401.));
        mesh.fit(&mut ground);
        assert!(ground.floor(p) > 400.9);
        assert!((ground.cuts[0].at(&ground, p) - ground.cuts[1].at(&ground, p)).abs() < 1e-6);
    }

    #[test]
    fn the_wall_of_a_lower_street_stops_before_the_outer_lane() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(400.);
        inputs.features = vec![
            way(1, "motorway", "10", vec![(1, P::new(-150., 0.)), (2, P::new(150., 0.))]),
            way(2, "secondary", "6", vec![(3, P::new(-110., 6.6)), (4, P::new(110., 6.6))]),
        ];
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let mut profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
        profile.cut(&[(profile.node(3).unwrap(), 0.)], 6., 220.);
        let ground = profile.shape(&bare);
        for x in -50..50 {
            let x = f64::from(x);
            assert!(ground.floor(P::new(x, 3.3)) > 399.);
            assert!(ground.floor(P::new(x, 6.6)) < 395.);
        }
    }

    #[test]
    fn a_four_lane_ramp_leaves_the_parallel_street_in_its_cut() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(405.);
        let mut ramp = way(1, "motorway_link", "15", vec![(1, P::new(-80., 0.)), (2, P::new(80., 0.))]);
        ramp.tags.insert("lanes".into(), "4".into());
        inputs.features = vec![
            ramp,
            way(2, "tertiary", "7", vec![(3, P::new(-75., 9.4)), (4, P::new(75., 9.4))]),
        ];
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let mut profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
        profile.cut(&[(profile.node(3).unwrap(), 0.)], 5., 150.);
        let ground = profile.shape(&bare);
        for x in -50..=50 {
            let lane = P::new(f64::from(x), 1.5 * 3.75);
            let street = P::new(f64::from(x), 9.4);
            assert!(ground.cuts.iter().all(|c| !c.contains(lane)));
            assert!((ground.floor(lane) - 405.).abs() < 0.05);
            assert!((ground.floor(street) - 400.).abs() < 0.05);
        }
    }

    #[test]
    fn the_last_run_before_a_cut_stays_clear_of_the_opposite_carriageway() {
        let mut inputs = fixture::town();
        let road = |id, y, x| {
            let mut r = way(id, "motorway", "11.25", vec![
                (2 * id, P::new(x, y)), (2 * id + 1, P::new(-x, y)),
            ]);
            r.tags.insert("lanes".into(), "3".into());
            r
        };
        inputs.features = vec![road(1, 0., -60.), road(2, 9., 60.)];
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        let profile = Profile::new(&crate::graph::build(&inputs), &inputs, &ground);
        // Only the return carriageway is in a cut west of the origin.
        // East of it both carriageways have their own cuts.
        let cut = profile.samples.iter().map(|s| {
            if s.at.y > 4. { Some(0) } else { (s.at.x >= 0.).then_some(1) }
        }).collect();
        let sunk = Sunk { cut, apart: vec![false; profile.samples.len()], ends: vec![vec![], vec![]] };
        for id in 0..2 {
            let strip = profile.outline(|i| sunk.cut[i] == Some(id));
            ground.cuts.push(Cut::new(id, strip, Default::default()));
        }
        let arm = profile.runs.iter().find(|r| sunk.cut[r.a] != sunk.cut[r.b]).unwrap();
        let p = (profile.samples[arm.a].at + profile.samples[arm.b].at) / 2.;
        assert!(ground.cuts[0].contains(p + P::Y * 3.75));
        profile.reserve_lanes(&mut ground, &sunk);
        assert!(!ground.cuts[0].contains(p + P::Y * 3.75));
        assert!(ground.cuts[0].contains(p + P::Y * (9. - 3.75)));
    }

    #[test]
    fn a_local_street_above_a_skew_motorway_portal_keeps_its_level() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(409.);
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let mouth = P::new(1.8, 0.3);
        let along = P::new(0.8, -0.6);
        let crossing = mouth + along * 10.;
        let mut bore = way(1, "motorway", "8", vec![(1, mouth), (2, mouth + along * 100.)]);
        bore.tags.insert("tunnel".into(), "yes".into());
        let approach = way(2, "motorway", "8", vec![(3, mouth - along * 120.), (1, mouth)]);
        for crosses in [false, true] {
            // A street ending beside the mouth does not cross the roof.
            let start = if crosses { -80. } else { 5. };
            let street = way(3, "residential", "5", vec![
                (4, crossing + along.perp() * start), (5, crossing + along.perp() * 80.),
            ]);
            inputs.features = vec![bore.clone(), approach.clone(), street];
            let mut profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
            // The motorway approaches on a lower terrace. No correction
            // to its profile should be needed to keep the street above it.
            for s in &mut profile.samples {
                if s.highway { s.terrain = 400.; }
            }
            let portal = profile.node(1).unwrap();
            assert_eq!(profile.sunk(&profile.levels()).0.apart[portal], crosses);
            if !crosses { continue; }
            let ground = profile.shape(&bare);
            assert!((ground.floor(mouth) - 400.).abs() < 0.1);
            for offset in [-1.5, 0., 1.5] {
                for i in -5..=5 {
                    let p = crossing + along * offset + along.perp() * f64::from(i);
                    assert!((ground.floor(p) - 409.).abs() < 0.1);
                }
            }
        }
    }

    #[test]
    fn a_highway_portal_leaves_the_lane_of_the_upper_street_open() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(400.);
        let mut bore = way(1, "motorway", "8", vec![(1, P::new(-120., 0.)), (2, P::ZERO)]);
        bore.tags.insert("tunnel".into(), "yes".into());
        inputs.features = vec![
            bore,
            way(2, "motorway", "8", vec![(2, P::ZERO), (3, P::new(150., 0.))]),
            way(3, "primary", "3.4", vec![(4, P::new(-100., 5.3)), (5, P::new(150., 5.3))]),
        ];
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let mut profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
        profile.cut(&[(profile.node(2).unwrap(), 0.)], 6., 45.);
        let ground = profile.shape(&bare);
        for x in 1..=40 {
            let x = f64::from(x);
            assert!(ground.floor(P::new(x, 4.05)) > 399.);
            assert!(ground.floor(P::new(x, 2.6)) < 395.);
        }
    }

    #[test]
    fn a_fork_at_a_tunnel_mouth_uses_the_exposed_approaches() {
        let mut inputs = fixture::town();
        let mut bore = way(1, "motorway", "7", vec![(1, P::new(-100., 0.)), (2, P::ZERO)]);
        bore.tags.insert("tunnel".into(), "yes".into());
        inputs.features = vec![
            bore,
            way(2, "motorway", "7", vec![(2, P::ZERO), (3, P::new(6., 0.))]),
            way(3, "motorway", "7", vec![(3, P::new(6., 0.)), (4, P::new(120., 0.))]),
            way(4, "motorway_link", "4", vec![(2, P::ZERO), (5, P::new(110., 35.))]),
        ];
        let bare = Ground::new(&inputs.frame, &inputs.terrain);
        let mut profile = Profile::new(&crate::graph::build(&inputs), &inputs, &bare);
        // The measured roof extends past a change of way on the main road.
        for s in &mut profile.samples {
            s.terrain = if s.at.x < 12. { 406. } else { 400. };
        }
        let mouth = profile.node(2).unwrap();
        let reachable = 400. + 0.075 * (12. + super::super::STEP);
        assert!(profile.levels()[mouth] <= reachable);
        profile.cut(&[(mouth, 0.)], 2., 20.);
        let levels = profile.levels();
        assert!(levels[mouth] <= reachable - 2.);
        assert!((levels[profile.node(4).unwrap()] - 400.).abs() < 0.01);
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
        let ground = profile.shape(&bare);
        let height = |s| ground.floor(along * s);
        assert!(height(0.) < 395. && height(340.) > 409.);
        for i in 0..600 {
            let s = f64::from(i) * 0.5;
            let slope = 2. * (height(s + 0.5) - height(s)).abs();
            assert!(slope < 0.10, "{s} m up the ramp: {slope}");
        }
    }

    #[test]
    fn a_lane_runs_smoothly_across_the_side_of_a_merging_ramps_cut() {
        let along = P::from_angle(2.28);
        let at = |x: f64, y: f64| along * x + along.perp() * y;
        let mut inputs = fixture::town();
        inputs.features = vec![
            way(1, "motorway", "7", vec![(1, at(-160., 0.)), (2, P::ZERO), (3, at(155., 0.))]),
            way(2, "motorway_link", "3.5", vec![(4, at(-160., -12.)), (5, at(-30., -6.)), (2, P::ZERO)]),
        ];
        // The link comes up from a lower terrace. A ridge at the
        // junction can also put a cut mouth on the through road.
        for ridge in [false, true] {
            let t = &mut inputs.terrain;
            for (i, h) in t.heights.iter_mut().enumerate() {
                let p = t.origin + P::new((i % t.columns) as f64, (i / t.columns) as f64) * t.step;
                let (x, y) = (p.dot(along), p.dot(along.perp()));
                *h = 400. + if ridge {
                    8. * (1. - (x / 40.).abs()).max(0.) + 2. * ((y + 6.) / 8.).clamp(0., 1.)
                } else {
                    6. * ((y + 8.) / 6.).clamp(0., 1.) * ((-x - 22.) / 38.).clamp(0., 1.)
                } as f32;
            }
            let (_, ground) = crate::build(&inputs);
            for k in -500..0 {
                let x = f64::from(k) / 10.;
                let rise = ground.floor(at(x + 0.1, 0.)) - ground.floor(at(x, 0.));
                assert!(rise.abs() < 0.01, "at {x}, ridge {ridge}: {rise}");
            }
        }
    }
}
