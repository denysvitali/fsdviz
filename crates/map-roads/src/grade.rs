//! Ground that roads can be driven on.
//!
//! Heights follow the terrain along each road, smoothed over some 15 m, and
//! are level across it. Influence dies off within a few smoothing lengths, so
//! a node far inside the margin gets the same height in every unit.
use crate::graph::{through, Network};
use crate::tags;
use map_core::{geom, Ground, Inputs, Structure, P};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

/// Smoothing length, applied twice, metres.
const SMOOTH: f64 = 8.;
/// Distance between samples along a road.
const STEP: f64 = 4.;
/// Level ground beside the pavement, about one cell of the grid, and the
/// slope back to the terrain beyond.
const SHOULDER: f64 = 6.5;
const FADE: f64 = 8.;

struct Sample {
    at: P,
    terrain: f64,
    /// Half the pavement, and half the carriageway.
    reach: f64,
    half: f64,
    /// Metres of road it stands for.
    weight: f64,
    /// Who keeps its level where the grid can't do justice to two roads.
    priority: f64,
    /// Neighbours along the same or the continuing road.
    pair: Option<[(usize, f64); 2]>,
    /// A bridge or tunnel begins at a place, in a direction.
    head: Option<(P, P)>,
}

/// Ground roads as samples that share those at junctions.
pub struct Profile {
    samples: Vec<Sample>,
    links: Vec<Vec<(usize, f64)>>,
    /// Samples of each road, along it.
    roads: Vec<Vec<usize>>,
    nodes: BTreeMap<u64, usize>,
    /// How far the ground has to give way for a bridge or tunnel.
    cuts: Vec<f64>,
}

impl Profile {
    pub fn new(net: &Network, inputs: &Inputs, bare: &Ground) -> Self {
        let height = |p: P| inputs.terrain.at(p).unwrap_or_else(|| bare.at(p));
        let mut it = Self { samples: vec![], links: vec![], roads: vec![vec![]; net.roads.len()], nodes: BTreeMap::new(), cuts: vec![] };
        for (i, road) in net.roads.iter().enumerate() {
            if road.structure != Structure::Ground { continue; }
            let half = road.width / 2.;
            let reach = half + road.left.sidewalk.max(road.right.sidewalk);
            let priority = match tags::rank(&road.class) { r if r <= tags::rank("tertiary_link") => 1., r if r <= tags::rank("residential") => 0.4, _ => 0.05 };
            let mut points: Vec<(P, P)> = vec![];
            for w in road.line.windows(2) {
                let n = (w[0].distance(w[1]) / STEP).ceil().max(1.) as usize;
                let along = (w[1] - w[0]).normalize_or_zero();
                points.extend((0..n).map(|k| (w[0].lerp(w[1], k as f64 / n as f64), along)));
            }
            let end = road.line[road.line.len() - 1];
            points.push((end, points[points.len() - 1].1));
            let last = points.len() - 1;
            for (k, &(at, along)) in points.iter().enumerate() {
                let node = match k { 0 => Some(road.from), k if k == last => Some(road.to), _ => None };
                let known = node.and_then(|n| it.nodes.get(&n).copied());
                let id = known.unwrap_or_else(|| {
                    let side = along.perp() * half * 0.6;
                    let terrain = height(at) / 2. + (height(at + side) + height(at - side)) / 4.;
                    it.samples.push(Sample { at, terrain, reach, half, weight: 0., priority, pair: None, head: None });
                    it.links.push(vec![]);
                    it.samples.len() - 1
                });
                if let Some(n) = node { it.nodes.insert(n, id); }
                it.samples[id].half = it.samples[id].half.max(half);
                it.samples[id].reach = it.samples[id].reach.max(reach);
                it.samples[id].priority = it.samples[id].priority.max(priority);
                if let Some(&before) = it.roads[i].last() {
                    let d = it.samples[before].at.distance(at).max(0.01);
                    it.links[before].push((id, d));
                    it.links[id].push((before, d));
                    it.samples[before].weight += d / 2.;
                    it.samples[id].weight += d / 2.;
                }
                it.roads[i].push(id);
            }
            for w in it.roads[i].windows(3) {
                let d = |a: usize, b: usize| it.samples[a].at.distance(it.samples[b].at).max(0.01);
                it.samples[w[1]].pair = Some([(w[0], d(w[0], w[1])), (w[2], d(w[2], w[1]))]);
            }
        }
        for (node, arms) in &net.arms {
            let Some(&id) = it.nodes.get(node) else { continue };
            let ground: Vec<_> = arms.iter().filter(|a| net.roads[a.road].structure == Structure::Ground).collect();
            let known: Vec<_> = ground.iter().map(|a| (a.away, tags::rank(&net.roads[a.road].class))).collect();
            let next = |k: usize| {
                let samples = &it.roads[ground[k].road];
                let n = if ground[k].start { samples[1] } else { samples[samples.len() - 2] };
                (n, it.samples[n].at.distance(it.samples[id].at).max(0.01))
            };
            if let Some((a, b)) = through(&known) {
                it.samples[id].pair = Some([next(a), next(b)]);
            }
            if ground.len() < arms.len() {
                it.head(net, id, &ground[..], arms.iter().find(|a| net.roads[a.road].structure != Structure::Ground).unwrap(), &height);
            }
        }
        it.cuts = vec![0.; it.samples.len()];
        it
    }

    /// Terrain drops off, or rises, just where a bridge or tunnel begins and
    /// the map is a few metres out. Continue the approach instead.
    fn head(&mut self, net: &Network, id: usize, ground: &[&crate::graph::Arm], structure: &crate::graph::Arm, height: &impl Fn(P) -> f64) {
        let at = self.samples[id].at;
        self.samples[id].pair = None;
        if let [arm] = ground {
            let line = net.outward(**arm);
            if geom::length(&line) > 16. {
                let [a, b] = [8., 16.].map(|s| geom::at(&line, s).map_or(0., |q| height(q.0)));
                let level = a + (a - b).clamp(-0.8, 0.8);
                let bridge = net.roads[structure.road].structure == Structure::Bridge;
                let off = level - self.samples[id].terrain;
                if bridge && off > 0.3 || !bridge && off < -0.3 {
                    for &k in &self.roads[arm.road] {
                        let d = self.samples[k].at.distance(at);
                        if d < 8. { self.samples[k].terrain = level + (a - level) * d / 8.; }
                    }
                }
            }
            // Ground beyond the end isn't the road's.
            for &k in &self.roads[arm.road] {
                if self.samples[k].at.distance(at) < 20. { self.samples[k].head = Some((at, -arm.away)); }
            }
        }
    }

    /// Lowers a road around a place given by the samples about it and their
    /// distances. The depth fades out along all roads from there.
    pub fn cut(&mut self, from: &[(usize, f64)], depth: f64, flat: f64) {
        let fade = (depth / 0.07).clamp(20., 70.);
        // Micrometres, as they can be ordered.
        let units = |d: f64| (d * 1e6) as u64;
        let mut queue: BinaryHeap<_> = from.iter().map(|&(id, d)| (Reverse(units(d)), id)).collect();
        let mut seen: BTreeMap<usize, u64> = from.iter().map(|&(id, d)| (id, units(d))).collect();
        while let Some((Reverse(far), id)) = queue.pop() {
            if seen[&id] < far { continue; }
            let t = ((far as f64 / 1e6 - flat) / fade).clamp(0., 1.);
            self.cuts[id] = self.cuts[id].max(depth * (1. - t * t * (3. - 2. * t)));
            if t >= 1. { continue; }
            for &(next, d) in &self.links[id] {
                let far = far + units(d);
                if seen.get(&next).is_none_or(|&s| far < s) {
                    seen.insert(next, far);
                    queue.push((Reverse(far), next));
                }
            }
        }
    }

    /// The two samples of a road that a place lies between. The nearer one
    /// alone could be another in the next unit.
    pub fn around(&self, road: usize, p: P) -> Vec<(usize, f64)> {
        let off = |w: &[usize]| geom::project(&[self.samples[w[0]].at, self.samples[w[1]].at], p).1;
        let pair = self.roads[road].windows(2).min_by(|a, b| off(a).total_cmp(&off(b)));
        pair.into_iter().flatten().map(|&i| (i, self.samples[i].at.distance(p))).collect()
    }

    pub fn node(&self, node: u64) -> Option<usize> {
        self.nodes.get(&node).copied()
    }

    fn levels(&self) -> Vec<f64> {
        let mut out: Vec<f64> = self.samples.iter().zip(&self.cuts).map(|(s, cut)| s.terrain - cut).collect();
        // h - SMOOTH² h'' = terrain along the road, solved by relaxation.
        // Linear slopes stay as they are.
        for _ in 0..2 {
            let goal = out.clone();
            for round in 0..400 {
                let mut change: f64 = 0.;
                let mut step = |i: usize| {
                    let Some([(a, da), (b, db)]) = self.samples[i].pair else { return };
                    let k = 2. * SMOOTH * SMOOTH / (da + db);
                    let h = (goal[i] + k * (out[a] / da + out[b] / db)) / (1. + k * (1. / da + 1. / db));
                    change = change.max((h - out[i]).abs());
                    out[i] = h;
                };
                if round % 2 == 0 { (0..self.samples.len()).for_each(&mut step) } else { (0..self.samples.len()).rev().for_each(&mut step) }
                if change < 1e-6 { break; }
            }
        }
        out
    }

    /// The terrain with roads let into it.
    pub fn shape(&self, bare: &Ground) -> Ground {
        let levels = self.levels();
        let mut ground = bare.clone();
        let n = Ground::NODES;
        // Per node the weighted heights, the weights, and the distance from
        // the nearest pavement.
        let mut sums = vec![(0., 0., f64::INFINITY); n * n];
        let mut visit = |at: P, half: f64, reach: f64, weight: f64, head: Option<(P, P)>, level: f64| {
            let span = reach + SHOULDER + FADE;
            let lo = ((at - span - ground.origin) / ground.step).ceil().max(P::ZERO);
            let hi = ((at + span - ground.origin) / ground.step).floor().min(P::splat((n - 1) as f64));
            if !(lo.x <= hi.x && lo.y <= hi.y) { return; }
            for y in lo.y as usize..=hi.y as usize {
                for x in lo.x as usize..=hi.x as usize {
                    let p = ground.node(y * n + x);
                    let d = p.distance(at);
                    if d > span { continue; }
                    let mut off = d - reach;
                    let mut k = weight / (1. + (d / half.clamp(2., 7.)).powi(2)).powi(4);
                    if let Some((end, out)) = head {
                        let beyond = (p - end).dot(out);
                        if beyond > 0. {
                            off = off.max(0.) + 1.3 * beyond;
                            k *= (1. - beyond / 12.).max(0.).powi(2);
                        }
                    }
                    let sum = &mut sums[y * n + x];
                    sum.0 += k * level;
                    sum.1 += k;
                    sum.2 = sum.2.min(off);
                }
            }
        };
        for (id, s) in self.samples.iter().enumerate() {
            visit(s.at, s.half, s.reach, s.weight * s.priority, s.head, levels[id]);
            // Halfway to the next, so that the sum hardly depends on where
            // the samples are.
            for &(next, d) in &self.links[id] {
                let t = &self.samples[next];
                if next > id { visit((s.at + t.at) / 2., s.half.min(t.half), s.reach.min(t.reach), d * s.priority.min(t.priority), s.head.or(t.head), (levels[id] + levels[next]) / 2.); }
            }
        }
        let mut held = vec![0.; n * n];
        for (i, &(sum, weight, off)) in sums.iter().enumerate() {
            if weight <= 0. { continue; }
            let t = ((off - SHOULDER) / FADE).clamp(0., 1.);
            held[i] = 1. - t * t * (3. - 2. * t);
            ground.heights[i] += (sum / weight - ground.heights[i]) * held[i];
        }
        self.settle(&mut ground, &levels, &held);
        ground
    }

    /// Bends the triangles under each carriageway closer to its profile where
    /// roads at different heights share grid nodes.
    fn settle(&self, ground: &mut Ground, levels: &[f64], held: &[f64]) {
        let n = Ground::NODES;
        let mut points = vec![];
        for road in &self.roads {
            for w in road.windows(2) {
                let (a, b) = (&self.samples[w[0]], &self.samples[w[1]]);
                let side = (b.at - a.at).normalize_or_zero().perp() * a.half.min(b.half) * 0.9;
                for off in [-1., 0., 1.] { points.push(((a.at + b.at) / 2. + side * off, (levels[w[0]] + levels[w[1]]) / 2., a.priority.min(b.priority))); }
            }
        }
        let corners: Vec<[(usize, f64); 3]> = points.iter().map(|&(p, ..)| {
            let q = ((p - ground.origin) / ground.step).clamp(P::ZERO, P::splat((n - 1) as f64 - 1e-6));
            let (x, y) = (q.x as usize, q.y as usize);
            let (fx, fy) = (q.x - x as f64, q.y - y as f64);
            let i = y * n + x;
            if fx + fy <= 1. { [(i, 1. - fx - fy), (i + 1, fx), (i + n, fy)] } else { [(i + n + 1, fx + fy - 1.), (i + n, 1. - fx), (i + 1, 1. - fy)] }
        }).collect();
        let mut sums = vec![(0., 0.); n * n];
        for _ in 0..8 {
            sums.fill((0., 0.));
            for (&(_, level, priority), corners) in points.iter().zip(&corners) {
                let error = level - corners.iter().map(|&(i, w)| ground.heights[i] * w).sum::<f64>();
                for &(i, w) in corners {
                    sums[i].0 += priority * w * error;
                    sums[i].1 += priority * w;
                }
            }
            for (i, &(sum, weight)) in sums.iter().enumerate() {
                if weight > 0.002 { ground.heights[i] += held[i] * sum / weight; }
            }
        }
    }
}
