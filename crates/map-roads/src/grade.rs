//! Ground that roads can be driven on.
//!
//! Heights follow the terrain along each road, smoothed over some 15 m, and
//! are level across it. Influence dies off within a few smoothing lengths, so
//! a node far inside the margin gets the same height in every unit.
//!
//! Where the terrain beside a road is too far above or below it, as beside a
//! ramp or on a terrace, the road leaves the ground: see [`Cut`].
use crate::graph::{through, Network};
use crate::tags;
use map_core::{geom, Cut, Frame, Ground, Inputs, Shape, Structure, Terrain, P};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};

mod highway;
use highway::Run;

/// Smoothing length, applied twice, metres.
const SMOOTH: f64 = 8.;
/// Distance between samples along a road.
const STEP: f64 = 4.;
/// Level ground beside the pavement, about one cell of the grid, and the
/// slope back to the terrain beyond.
const SHOULDER: f64 = 6.5;
const FADE: f64 = 8.;
/// From the pavement of a cut to its walls, as in a tunnel.
pub const EDGE: f64 = 0.5;
/// The least step beside a road that a wall holds rather than a slope, and
/// how far from the pavement it is looked for.
const DROP: f64 = 1.2;
const BESIDE: f64 = 3.;
/// The steepest that ground beside a road just goes on.
const SLOPE: f64 = 0.35;
/// Not worth a wall, and how far a cut may go on until there.
const LEVEL: f64 = 0.3;
const START: f64 = 60.;
/// How far a cut goes on beyond that, and over which part of that it
/// has the ground's own nodes: more than a cell's diagonal, so that both
/// surfaces are one where it ends.
const RUNOUT: f64 = 18.;
const SHARED: f64 = 9.5;

struct Sample {
    at: P,
    /// Of the frame: see [`Frame::metre`]. Distances along roads are true.
    metre: f64,
    along: P,
    terrain: f64,
    /// Half the pavement, and half the carriageway.
    reach: f64,
    half: f64,
    /// At a flared toll plaza the lane widths vary along a single way.
    bank: bool,
    lanes: u32,
    /// Metres of road it stands for.
    weight: f64,
    /// Who keeps its level where the grid can't do justice to two roads.
    priority: f64,
    highway: bool,
    mainline: bool,
    /// This street passes underneath a motorway bridge.
    underneath: bool,
    /// This street crosses the roof of a motorway tunnel.
    on_roof: bool,
    /// Two highway approaches share this pavement at a bridge end.
    bridge_merge: bool,
    /// Neighbours along the same or the continuing road.
    pair: Option<[(usize, f64); 2]>,
    /// A bridge or tunnel begins at a place, in a direction.
    head: Option<(P, P)>,
    /// Which is a tunnel's.
    portal: bool,
}

/// Ground roads as samples that share those at junctions.
pub struct Profile {
    samples: Vec<Sample>,
    links: Vec<Vec<(usize, f64)>>,
    runs: Vec<Run>,
    /// Crossfall between two arms on the same pavement.
    shared: Vec<Run>,
    /// Reachable rise between ground connections of a deck.
    spans: Vec<Run>,
    /// Samples of each road, along it.
    roads: Vec<Vec<usize>>,
    nodes: BTreeMap<u64, usize>,
    /// How far the ground has to give way for a bridge or tunnel.
    cuts: Vec<f64>,
    terrain: Terrain,
    frame: Frame,
}

/// Where the ground beside a cut has to be.
struct Bank {
    at: P,
    level: f64,
}

/// Which samples lie apart from the ground, by the cut they are in. `shared`
/// ones shape both.
struct Sunk {
    cut: Vec<Option<usize>>,
    apart: Vec<bool>,
    /// The ends of each cut that lead back to the ground.
    ends: Vec<Vec<P>>,
}

/// Ground::corners clamps at the rim. Neither a grade measured there
/// nor a constraint on those corners belongs to a distant road.
pub(super) fn on_grid(ground: &Ground, p: P) -> bool {
    let far = ground.origin + ground.step * (Ground::NODES - 1) as f64;
    p.cmpge(ground.origin).all() && p.cmple(far).all()
}

/// Fractions strictly inside a segment where the ground can change
/// slope. The diagonal edges of its triangles have constant x + y.
pub(super) fn grid_crossings(ground: &Ground, line: [P; 2], mut visit: impl FnMut(f64)) {
    let [p, q] = line.map(|p| (p - ground.origin) / ground.step);
    for axis in [P::X, P::Y, P::ONE] {
        let (s, t) = (p.dot(axis), q.dot(axis));
        if s == t { continue; }
        for k in s.min(t).ceil() as i64..=s.max(t).floor() as i64 {
            let f = (k as f64 - s) / (t - s);
            if f > 0. && f < 1. { visit(f); }
        }
    }
}

impl Profile {
    /// The motorway centreline still carries its original width when
    /// only part of a long approach flares under a toll roof. Shape the
    /// ground all the way to the outer channels, including the spread
    /// at a shared gate node. Leave the remote end of the way unchanged.
    pub fn toll_banks(&mut self, net: &Network, roads: &map_core::Roads) {
        for (&i, taper) in &roads.toll_tapers {
            if taper.bank.is_none() { continue; }
            let road = &net.roads[i];
            let length = geom::length(&road.line).max(0.01);
            let mut station = 0.;
            let mut last = road.line[0];
            for &index in &self.roads[i] {
                let sample = &mut self.samples[index];
                station += last.distance(sample.at);
                last = sample.at;
                let half = road.width * 0.5 + taper.extra(station / length);
                sample.bank = true;
                sample.half = sample.half.max(half);
                sample.reach = sample.reach.max(half);
            }
        }
    }

    pub fn new(net: &Network, inputs: &Inputs, bare: &Ground) -> Self {
        let height = |p: P| inputs.terrain.at(p).unwrap_or_else(|| bare.at(p));
        let mut it = Self {
            samples: vec![], links: vec![], runs: vec![], shared: vec![], spans: vec![],
            roads: vec![vec![]; net.roads.len()], nodes: BTreeMap::new(), cuts: vec![],
            terrain: inputs.terrain.clone(), frame: inputs.frame,
        };
        for (i, road) in net.roads.iter().enumerate() {
            if road.structure != Structure::Ground { continue; }
            let half = road.width / 2.;
            let highway = matches!(tags::kind(&road.class), "motorway" | "trunk");
            let mainline = matches!(road.class.as_str(), "motorway" | "trunk");
            let reach = half + road.left.sidewalk.max(road.right.sidewalk);
            let priority = match tags::rank(&road.class) { r if r <= tags::rank("tertiary_link") => 1., r if r <= tags::rank("residential") => 0.4, _ => 0.05 };
            let mut points: Vec<(P, P)> = vec![];
            for w in road.line.windows(2) {
                let n = (w[0].distance(w[1]) / it.frame.metre(w[0]) / STEP).ceil().max(1.) as usize;
                let along = (w[1] - w[0]).normalize_or_zero();
                points.extend((0..n).map(|k| (w[0].lerp(w[1], k as f64 / n as f64), along)));
            }
            let end = road.line[road.line.len() - 1];
            // Even a very short opening between two bores has a floor
            // of its own. Sample the interior so sunk() can distinguish
            // the continuous cut from a pair of isolated steps.
            if !highway && points.len() == 1 && [road.from, road.to].into_iter().all(|node| {
                let arms = &net.arms[&node];
                arms.len() == 2 && arms.iter().any(|a| net.roads[a.road].structure == Structure::Tunnel)
            }) {
                let (start, along) = points[0];
                points.push((start.lerp(end, 0.5), along));
            }
            points.push((end, points[points.len() - 1].1));
            let last = points.len() - 1;
            for (k, &(at, along)) in points.iter().enumerate() {
                let node = match k { 0 => Some(road.from), k if k == last => Some(road.to), _ => None };
                let known = node.and_then(|n| it.nodes.get(&n).copied());
                let id = known.unwrap_or_else(|| {
                    let side = along.perp() * half * 0.6;
                    let terrain = height(at) / 2. + (height(at + side) + height(at - side)) / 4.;
                    it.samples.push(Sample {
                        lanes: road.lanes, bank: false, at, metre: it.frame.metre(at), along, terrain, reach, half,
                        weight: 0., priority, highway, mainline, underneath: false, on_roof: false, bridge_merge: false,
                        pair: None, head: None, portal: false,
                    });
                    it.links.push(vec![]);
                    it.samples.len() - 1
                });
                if let Some(n) = node { it.nodes.insert(n, id); }
                it.samples[id].half = it.samples[id].half.max(half);
                it.samples[id].lanes = it.samples[id].lanes.max(road.lanes);
                it.samples[id].reach = it.samples[id].reach.max(reach);
                it.samples[id].priority = it.samples[id].priority.max(priority);
                it.samples[id].mainline |= mainline;
                it.samples[id].highway |= highway;
                if let Some(&before) = it.roads[i].last() {
                    let d = it.apart(before, id);
                    if highway {
                        let limit = d * if mainline { 0.07 } else { 0.085 };
                        it.runs.push(Run { a: before, b: id, limit });
                    }
                    it.links[before].push((id, d));
                    it.links[id].push((before, d));
                    it.samples[before].weight += d / 2.;
                    it.samples[id].weight += d / 2.;
                }
                it.roads[i].push(id);
            }
            for w in it.roads[i].windows(3) {
                let d = |a: usize, b: usize| it.apart(a, b);
                it.samples[w[1]].pair = Some([(w[0], d(w[0], w[1])), (w[2], d(w[2], w[1]))]);
            }
        }
        for (node, arms) in &net.arms {
            let Some(&id) = it.nodes.get(node) else { continue };
            let ground: Vec<_> = arms.iter().filter(|a| net.roads[a.road].structure == Structure::Ground).collect();
            if ground.len() >= 2 {
                let bridge = arms.iter().any(|arm| {
                    let road = &net.roads[arm.road];
                    road.structure == Structure::Bridge && matches!(tags::kind(&road.class), "motorway" | "trunk")
                });
                it.shared_pavement(net, &ground, bridge.then_some(id));
            }
            let known: Vec<_> = ground.iter().map(|a| (a.away, tags::rank(&net.roads[a.road].class))).collect();
            let next = |k: usize| {
                let samples = &it.roads[ground[k].road];
                let n = if ground[k].start { samples[1] } else { samples[samples.len() - 2] };
                (n, it.apart(n, id))
            };
            if let Some((a, b)) = through(&known) {
                it.samples[id].pair = Some([next(a), next(b)]);
            }
            if ground.len() < arms.len() {
                it.head(net, id, &ground[..], arms.iter().find(|a| net.roads[a.road].structure != Structure::Ground).unwrap(), &height);
            }
        }
        it.extend_approaches();
        it.mark_roofs(net);
        it.cuts = vec![0.; it.samples.len()];
        it
    }

    /// A street below a bridge or at a tunnel mouth can climb back to
    /// the upper road. Once the crossings are known, limit the grade on
    /// the connecting paths, keeping unrelated branches out of the fit.
    pub fn crossing_links(&mut self) {
        let mut pairs = BTreeSet::new();
        for (i, lower) in self.samples.iter().enumerate().filter(|(_, s)| (s.portal || s.underneath) && !s.highway) {
            let distance = self.spread_while(&[(i, 0.)], 2. * START, |j| !self.samples[j].highway);
            for (&j, &far) in &distance {
                if far < RUNOUT { continue; }
                for &(h, _) in &self.links[j] {
                    let end = &self.samples[h];
                    if !end.highway || end.at.distance(lower.at) > START * lower.metre { continue; }
                    if !lower.portal && end.head.is_none() { continue; }
                    pairs.insert((j.min(h), j.max(h)));
                    // Two paths can share the climb but start at different
                    // crossings. Follow each one all the way back.
                    let mut k = j;
                    while let Some(&(prev, _)) = self.links[k].iter().find(|&&(n, d)| {
                        distance.get(&n).is_some_and(|s| s + d <= distance[&k] + 1e-6)
                    }) {
                        pairs.insert((prev.min(k), prev.max(k)));
                        k = prev;
                    }
                }
            }
        }
        for (a, b) in pairs { self.runs.push(Run { a, b, limit: 0.14 * self.apart(a, b) }); }
    }

    /// Even a service road may need its own terrain triangles beneath
    /// a high abutment. Include enough approach to recognise a sustained
    /// step, without giving the whole street motorway priority.
    pub fn underneath(&mut self, road: usize, at: P, half: f64) {
        let reach = (half / self.frame.metre(at)).min(24.) + 10.;
        for i in self.spread(&self.around(road, at), reach).into_keys() {
            self.samples[i].underneath = true;
        }
    }

    /// True metres from one sample to another.
    fn apart(&self, a: usize, b: usize) -> f64 {
        (self.samples[a].at.distance(self.samples[b].at) / self.samples[a.min(b)].metre).max(0.01)
    }

    /// Terrain drops off, or rises, just where a bridge or tunnel begins and
    /// the map is a few metres out. Continue the approach instead.
    fn head(&mut self, net: &Network, id: usize, ground: &[&crate::graph::Arm], structure: &crate::graph::Arm, height: &impl Fn(P) -> f64) {
        let Sample { at, metre: m, .. } = self.samples[id];
        self.samples[id].pair = None;
        self.samples[id].portal = net.roads[structure.road].structure == Structure::Tunnel;
        // Both halves of a divided approach carry the same abutment.
        // The terrain at their junction can be the bottom of the cut.
        let divided = matches!(ground, [a, b] if net.divided_bank(*structure, **a, **b));
        if ground.len() != 1 && !divided { return; }
        for arm in ground {
            let mainline = self.samples[id].mainline && matches!(net.roads[structure.road].class.as_str(), "motorway" | "trunk");
            let reach = if mainline { 60. } else { 20. };
            // A change of way (often just a lane count) needn't end the
            // approach. Follow the ground samples up to the first junction.
            let mut approach = vec![(id, 0.)];
            let mut current = **arm;
            let mut distance = 0.;
            while distance < reach {
                let samples = &self.roads[current.road];
                for i in 1..samples.len() {
                    let k = samples[if current.start { i } else { samples.len() - 1 - i }];
                    distance += self.apart(approach.last().unwrap().0, k);
                    approach.push((k, distance));
                    if distance >= reach { break; }
                }
                let road = &net.roads[current.road];
                let node = if current.start { road.to } else { road.from };
                let [a, b] = net.arms[&node][..] else { break };
                current = if a.road == current.road { b } else { a };
                if net.roads[current.road].structure != Structure::Ground { break; }
                if mainline && !matches!(net.roads[current.road].class.as_str(), "motorway" | "trunk") { break; }
            }
            // The strip between two consecutive underpasses is both
            // approaches. Limit it once, even when split into several ways.
            if !self.samples[id].highway && self.samples[id].portal && distance < reach
                && net.roads[current.road].structure == Structure::Tunnel
                && id < approach.last().unwrap().0 {
                for pair in approach.windows(2) {
                    let [(a, da), (b, db)] = [pair[0], pair[1]];
                    self.runs.push(Run { a, b, limit: 0.14 * (db - da) });
                }
            }
            let line: Vec<_> = approach.iter().map(|&(k, _)| self.samples[k].at).collect();
            if geom::length(&line) > 16. * m {
                let [a, b] = [8., 16.].map(|s| geom::at(&line, s * m).map_or(0., |q| height(q.0)));
                let level = a + (a - b).clamp(-0.8, 0.8);
                let bridge = net.roads[structure.road].structure == Structure::Bridge;
                let off = level - self.samples[id].terrain;
                if bridge && off > 0.3 || !bridge && off < -0.3 {
                    for &(k, d) in &approach {
                        if d < 8. { self.samples[k].terrain = level + (a - level) * d / 8.; }
                    }
                }
            }
            // A hillside can reach well beyond the portal in a coarse
            // terrain grid. Continue a plausible approach from farther
            // back, lowering only towards a tunnel and raising only
            // towards a bridge. Clearance cuts still apply afterwards.
            if mainline || divided {
                for pair in approach.windows(2).rev() {
                    let [(a, da), (b, db)] = [pair[0], pair[1]];
                    let z = self.samples[b].terrain;
                    let rise = 0.075 * (db - da);
                    let old = self.samples[a].terrain;
                    self.samples[a].terrain = if self.samples[id].portal { old.min(z + rise) } else { old.max(z - rise) };
                }
            }
            // Ground beyond the end isn't the road's.
            for &(k, d) in &approach {
                if d < 20. {
                    let direction = if divided && k == id { structure.away } else { -arm.away };
                    self.samples[k].head = Some((at, direction));
                }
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
        pair.into_iter().flatten().map(|&i| (i, self.samples[i].at.distance(p) / self.samples[i].metre)).collect()
    }

    /// Existing cut at a ground connection, before the final deck fit.
    pub fn depth(&self, index: usize) -> f64 {
        self.cuts[index]
    }

    /// A grade limit may already have taken the road below its requested
    /// cut. Measure from the same profile sample that cut() will lower.
    /// The bank above it can itself have been raised for another road.
    pub fn fitted_depth(&self, index: usize, ground: &Ground, cut: Option<&Cut>) -> f64 {
        let sample = &self.samples[index];
        let Some(cut) = cut.filter(|c| on_grid(ground, sample.at) && c.contains(sample.at)) else {
            return self.depth(index);
        };
        self.depth(index).max(sample.terrain - cut.at(ground, sample.at))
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
        self.limit_grades(&mut out);
        if self.round_merges(&mut out) { self.limit_grades(&mut out); }
        out
    }

    /// Finds roads with a step beside them.
    fn sunk(&self, levels: &[f64]) -> (Sunk, Vec<Bank>) {
        let n = self.samples.len();
        let beside = |i: usize, side: f64, off: f64| {
            let s = &self.samples[i];
            self.terrain.at(s.at + s.along.perp() * side * (s.reach + off * s.metre))
        };
        // Up to a wall first: where one road is above another the lower one
        // has it.
        let step = |i: usize, side: f64| {
            let (Some(edge), Some(far)) = (beside(i, side, 0.), beside(i, side, BESIDE)) else { return 0. };
            // A slope can just go on, unless the road was dug into it.
            if self.cuts[i] > DROP / 3. || (far - edge).abs() > SLOPE * BESIDE && (far - edge) * (far - levels[i]) > 0. { far - levels[i] } else { 0. }
        };
        let index = Nearby::new(self.samples.iter().map(|s| s.at));
        // Parallel carriageways or a street over a motorway portal
        // can need the same triangles at quite different elevations.
        // Keep the lower cut open even when the DEM misses the wall.
        let higher = |i: usize| {
            let a = &self.samples[i];
            (a.priority >= 1. || a.underneath) && index.within(a.at, 30. * a.metre).any(|j| {
                let b = &self.samples[j];
                let rise = levels[j] - levels[i];
                if !(a.highway || b.highway) || rise <= DROP { return false; }
                // Even a local street needs its own level over the mouth.
                if b.priority < 1. && !(b.on_roof && a.head.is_some()) { return false; }
                let gap = (a.at.distance(b.at) - a.half - b.half) / a.metre;
                gap < SHOULDER + FADE + 2. * EDGE && rise > SLOPE * gap
            })
        };
        let above: Vec<bool> = (0..n).map(|i| step(i, 1.).max(step(i, -1.)) > DROP || higher(i)).collect();
        // A lone step is noise. From the others on to where the road is as high
        // as its banks, or the shallow start of a ramp would still pull at the
        // ground.
        let off = |i: usize| [1., -1.].into_iter().filter_map(|side| Some((beside(i, side, BESIDE)? - levels[i]).abs())).fold(0., f64::max);
        let run = |steep: &[bool], pass: &dyn Fn(usize) -> bool| {
            let firm: Vec<(usize, f64)> = (0..n).filter(|&i| steep[i] && self.spread(&[(i, 0.)], 10.).keys().filter(|&&j| steep[j]).count() > 2).map(|i| (i, 0.)).collect();
            self.spread_while(&firm, START, |i| off(i) > LEVEL && pass(i))
        };
        let ramps = run(&above, &|_| true);
        // Beside a ramp the ground has to stay with the higher road: one sheet
        // can't hold both either, and they may meet further on.
        let upper: Vec<bool> = (0..n).map(|i| !ramps.contains_key(&i) && {
            let s = &self.samples[i];
            index.within(s.at, 30. * s.metre).any(|j| ramps.contains_key(&j) && levels[j] < levels[i] - LEVEL && self.samples[j].at.distance(s.at) < self.samples[j].reach + s.reach + SHOULDER * s.metre)
        }).collect();
        let below: Vec<bool> = (0..n).map(|i| !upper[i] && step(i, 1.).min(step(i, -1.)) < -DROP).collect();
        let start: Vec<(usize, f64)> = ramps.into_keys().chain(run(&below, &|i| !upper[i]).into_keys()).map(|i| (i, 0.)).collect();
        let reach = self.spread_while(&start, RUNOUT, |i| !upper[i]);
        let mut sunk = Sunk { cut: vec![None; n], apart: vec![false; n], ends: vec![] };
        for (&i, &d) in &reach { sunk.apart[i] = d < RUNOUT - SHARED - STEP; }
        for &first in reach.keys() {
            if sunk.cut[first].is_some() { continue; }
            let id = sunk.ends.len();
            sunk.ends.push(vec![]);
            let mut queue = vec![first];
            while let Some(i) = queue.pop() {
                if sunk.cut[i].replace(id).is_some() { continue; }
                for &(j, _) in &self.links[i] {
                    if reach.contains_key(&j) && sunk.cut[j].is_none() { queue.push(j); }
                }
            }
        }
        self.separate_crossings(&mut sunk, levels, &index);
        let mut last = vec![];
        for &i in reach.keys() {
            let Some(id) = sunk.cut[i] else { continue };
            if self.links[i].iter().any(|&(j, _)| sunk.cut[j] != Some(id)) {
                sunk.ends[id].push(self.samples[i].at);
                last.push((i, 0.));
            }
        }
        // A slip road can share the outer lane for a long way before the
        // two centrelines meet. End the wall where their pavements touch.
        // Keep the separate levels beside a genuinely raised or sunken road.
        let widest = self.samples.iter().map(|s| s.half).fold(0., f64::max);
        for &i in reach.keys() {
            let s = &self.samples[i];
            let Some(id) = sunk.cut[i] else { continue };
            for side in [-1., 1.] {
                let edge = s.at + s.along.perp() * side * (s.half + EDGE * s.metre);
                let shared = index.within(edge, widest).any(|j| {
                    let other = &self.samples[j];
                    sunk.cut[j].is_none() && (levels[i] - levels[j]).abs() < LEVEL
                        && edge.distance(other.at) < other.half
                });
                if shared {
                    sunk.ends[id].push(edge);
                    last.push((i, 0.));
                }
            }
        }
        for i in self.spread(&last, SHARED + STEP).into_keys() { sunk.apart[i] = false; }
        // A cut borrows the ground's triangles at its ends. Allow the
        // neighbouring highway to shape them even when its samples are in
        // a different cut. Leave roads on distinct levels independent.
        for &(i, _) in &last {
            let s = &self.samples[i];
            for j in index.within(s.at, SHARED * s.metre + widest) {
                let other = &self.samples[j];
                if (s.highway || other.highway) && other.priority >= 1. && (levels[i] - levels[j]).abs() < DROP
                    && s.at.distance(other.at) < SHARED * s.metre + other.half {
                    sunk.apart[j] = false;
                }
            }
        }
        let mut banks = vec![];
        for i in (0..n).filter(|&i| sunk.apart[i]) {
            let s = &self.samples[i];
            for side in [1., -1.] {
                // A wall is sharper than the terrain has it: out to where it
                // is level again.
                let profile: Vec<f64> = (1..=6).map_while(|k| beside(i, side, f64::from(k))).collect();
                let Some(&near) = profile.first() else { continue };
                let steep = |w: &&[f64]| (w[1] - w[0]).abs() > SLOPE && (w[1] - w[0]) * (w[1] - levels[i]) > 0.;
                let run = profile.windows(2).skip_while(|w| !steep(w)).take_while(steep).last();
                let level = run.map_or(near, |w| w[1]);
                let at = s.at + s.along.perp() * side * (s.reach + (EDGE + 0.3) * s.metre);
                // Not on another road, which has a level of its own.
                let taken = index.within(at, 12. * s.metre).any(|j| {
                    let o = &self.samples[j];
                    self.links[j].iter().any(|&(k, _)| (sunk.cut[j].is_none() || sunk.cut[j] == sunk.cut[i]) && k != i && j != i && geom::project(&[o.at, self.samples[k].at], at).1 < o.half)
                });
                if !taken { banks.push(Bank { at, level }); }
            }
        }
        (sunk, banks)
    }

    /// A street may join the upper road farther along, putting both
    /// levels in one connected cut. A triangle at a tunnel mouth or
    /// bridge abutment then needs two heights. Split at half the rise
    /// on the connecting street, where the cuts can share a landing.
    fn separate_crossings(&self, sunk: &mut Sunk, levels: &[f64], index: &Nearby) {
        let widest = self.samples.iter().map(|s| s.reach).fold(0., f64::max);
        for (i, a) in self.samples.iter().enumerate().filter(|(_, s)| s.portal || s.underneath && !s.mainline) {
            let Some(id) = sunk.cut[i] else { continue };
            let reach = a.reach + SHARED * a.metre;
            let upper = index.within(a.at, reach + widest).filter(|&j| {
                let b = &self.samples[j];
                let abutment = !b.portal && b.head.is_some_and(|(at, _)| at == b.at);
                b.highway && (a.portal || abutment) && sunk.cut[j] == Some(id)
                    && a.at.distance(b.at) < reach + b.reach && levels[j] - levels[i] > 2. * DROP
            }).map(|j| levels[j]).reduce(f64::min);
            let Some(top) = upper else { continue };
            let lower = self.spread_while(&[(i, 0.)], START, |j| {
                // Follow the lower street or ramp up to its junction.
                let next = &self.samples[j];
                let same = !next.mainline && next.highway == a.highway;
                sunk.cut[j] == Some(id) && (a.portal || same) && levels[j] < (levels[i] + top) / 2.
            });
            for j in lower.into_keys() { sunk.cut[j] = Some(sunk.ends.len()); }
            sunk.ends.push(vec![]);
        }
    }

    /// Samples along the roads from some with their distances, up to `limit`.
    fn spread(&self, from: &[(usize, f64)], limit: f64) -> BTreeMap<usize, f64> {
        self.spread_while(from, limit, |_| true)
    }

    fn spread_while(&self, from: &[(usize, f64)], limit: f64, pass: impl Fn(usize) -> bool) -> BTreeMap<usize, f64> {
        let mut seen: BTreeMap<usize, f64> = from.iter().copied().collect();
        let mut queue: Vec<usize> = seen.keys().copied().collect();
        while let Some(i) = queue.pop() {
            for &(j, d) in &self.links[i] {
                let far = seen[&i] + d;
                if far <= limit && pass(j) && seen.get(&j).is_none_or(|&s| far < s - 1e-9) {
                    seen.insert(j, far);
                    queue.push(j);
                }
            }
        }
        seen
    }

    /// The terrain with roads let into it.
    pub fn shape(&self, bare: &Ground) -> Ground {
        let levels = self.levels();
        let (sunk, banks) = self.sunk(&levels);
        let mut ground = bare.clone();
        let mut sheet = Sheet::new(&ground);
        self.press(&mut sheet, &ground, &levels, &sunk, |i| !sunk.apart[i]);
        // Under a cut only the banks count.
        let mut holes = vec![false; ground.heights.len()];
        for (i, s) in self.samples.iter().enumerate().filter(|s| sunk.apart[s.0]) {
            for &(j, _) in self.links[i].iter().filter(|l| sunk.apart[l.0]) {
                if j > i { ground.around((s.at + self.samples[j].at) / 2., s.reach.max(self.samples[j].reach) + (EDGE + 1.6 + STEP / 2.) * s.metre, |k, _| {
                    holes[k] |= geom::project(&[s.at, self.samples[j].at], bare.node(k)).1 < s.reach.max(self.samples[j].reach) + (EDGE + 1.6) * s.metre;
                }); }
            }
        }
        let mut banks = banks;
        for (s, level) in self.samples.iter().zip(&levels).enumerate().filter(|s| sunk.apart[s.0] && s.1.0.portal).map(|s| s.1) {
            let Some((end, out)) = s.head else { continue };
            // The terrain may show the ramp going on where the map has a roof.
            let above: Vec<f64> = [4., 6., 8., 10.].iter().filter_map(|d| self.terrain.at(end + out * *d * s.metre)).collect();
            let Some(top) = above.iter().copied().find(|h| h - level > 4.5).or(above.iter().copied().reduce(f64::max)) else { continue };
            for side in [-0.8, 0., 0.8] { banks.push(Bank { at: end + out * 0.5 + out.perp() * side * s.reach, level: top }); }
            ground.around(end, s.reach + 10. * s.metre, |k, _| holes[k] |= geom::project(&[end, end + out * 8. * s.metre], bare.node(k)).1 < s.reach + (EDGE + 1.6) * s.metre);
        }
        // What is under other roads is theirs.
        for (i, s) in self.samples.iter().enumerate().filter(|s| !sunk.apart[s.0]) {
            if !self.links[i].is_empty() { ground.around(s.at, s.reach + SHOULDER / 2. * s.metre, |k, _| holes[k] = false); }
        }
        // The far corner of a diagonal triangle can be outside both
        // samples' radii. Clamping it to a bank after the grade fit
        // creates a spike between two otherwise level points.
        for run in &self.runs {
            if sunk.apart[run.a] || sunk.apart[run.b] { continue; }
            let (a, b) = (self.samples[run.a].at, self.samples[run.b].at);
            for t in [0., 0.25, 0.5, 0.75, 1.] {
                for (k, _) in ground.corners(a.lerp(b, t)) { holes[k] = false; }
            }
        }
        let mut near: HashMap<usize, [f64; 2]> = sheet.touched.iter().map(|&k| (k, [f64::INFINITY, f64::NEG_INFINITY])).collect();
        for b in &banks {
            let m = self.frame.metre(b.at);
            ground.around(b.at, (SHOULDER + FADE) * m, |k, d| if holes[k] {
                sheet.add(k, STEP / (1. + (d / m / 2.).powi(2)).powi(4), b.level, 0.);
                let [lo, hi] = near.entry(k).or_insert([f64::INFINITY, f64::NEG_INFINITY]);
                (*lo, *hi) = (lo.min(b.level), hi.max(b.level));
            });
        }
        sheet.lay(&mut ground);
        self.settle(&mut ground, &sheet, &levels, |i| !sunk.apart[i], &banks, &holes);
        // Between the banks, not beyond: a node can serve only one side.
        for &i in sheet.touched.iter().filter(|&&i| holes[i]) {
            let [lo, hi] = near[&i];
            if lo <= hi { ground.heights[i] = ground.heights[i].clamp(lo, hi); }
        }
        // Most cuts never meet another. Build lane outlines only for
        // those that do, independently of the order of the two cuts.
        let lanes = vec![std::cell::OnceCell::new(); sunk.ends.len()];
        let carriageway = |id: usize| lanes[id].get_or_init(|| {
            let mine = |i: usize| sunk.cut[i] == Some(id);
            // Even the estimated lane widths can overlap. Reserve the
            // travel paths on both levels before assigning the shoulders.
            // Keep most of a narrow lane and at least the inner lanes on
            // wide roads. Treat verges on slower streets as more flexible.
            let core = self.strips(mine, |s| {
                let edge = if s.highway { 0.4 } else { 0.8 };
                s.half - (s.half / 4.).min(edge * s.metre)
            });
            (self.strips(mine, |s| s.half), core)
        });
        for (id, ends) in sunk.ends.iter().enumerate() {
            let mine = |i: usize| sunk.cut[i] == Some(id);
            let mut floor = ground.clone();
            let mut sheet = Sheet::new(&floor);
            self.press(&mut sheet, &floor, &levels, &sunk, mine);
            sheet.lay(&mut floor);
            self.settle(&mut floor, &sheet, &levels, mine, &[], &[]);
            let mut heights: HashMap<_, _> = sheet.touched.iter().map(|&k| (k, floor.heights[k])).collect();
            // The same samples shape both near an end.
            for &end in ends { ground.around(end, SHARED * self.frame.metre(end), |k, _| { heights.remove(&k); }); }
            let mut cut = Cut::new(id, self.outline(mine), heights);
            // The lower cut wins ties. Its sidewalk or rounded corner
            // must still stop short of the other road's lanes.
            for k in 0..ground.cuts.len() {
                let other = &ground.cuts[k];
                if !geom::overlaps(other.bounds, cut.bounds) { continue; }
                let (theirs, ours): (Vec<_>, Vec<_>) = cut.shape.and(&other.shape).0.into_iter().partition(|p| {
                    let p = p.centroid();
                    other.at(&ground, p) < cut.at(&ground, p)
                });
                if ours.is_empty() && theirs.is_empty() { continue; }
                let ((a, path_a), (b, path_b)) = (carriageway(id), carriageway(other.id));
                let (ours, theirs) = (Shape(ours), Shape(theirs));
                let take = theirs.and(a).minus(b).or(&theirs.and(path_a).minus(path_b));
                let give = ours.and(b).minus(a).or(&ours.and(path_b).minus(path_a));
                let ours = ours.minus(&give).or(&take);
                let theirs = theirs.minus(&take).or(&give);
                if !ours.is_empty() { ground.cuts[k] = Cut::new(other.id, other.shape.minus(&ours), other.heights.clone()); }
                if !theirs.is_empty() { cut = Cut::new(id, cut.shape.minus(&theirs), cut.heights); }
            }
            ground.cuts.push(cut);
        }
        ground.cuts.retain(|c| !c.shape.is_empty());
        self.fit_grades(&mut ground, &levels, &sunk);
        ground
    }

    /// Surveyed asphalt can be wider than its road. A cut takes in what
    /// belongs to it, up to other roads.
    pub fn widen(&self, ground: &mut Ground, asphalt: &Shape) {
        if ground.cuts.is_empty() { return; }
        let (sunk, _) = self.sunk(&self.levels());
        // A highway can leave its own cut through the side. Moving
        // that boundary across the pavement after fitting the grades
        // would put a wall back in the lane.
        let lanes = self.strips(|i| self.samples[i].highway, |s| s.half);
        for k in 0..ground.cuts.len() {
            let id = ground.cuts[k].id;
            let beside = self.bands(|i| sunk.cut[i] == Some(id), BESIDE).and(asphalt).minus(&ground.cuts[k].shape).minus(&lanes);
            // Piece by piece: only few other roads are near each.
            let more = beside.0.into_iter().filter(|p| p.area() > 0.05 * self.frame.metre(p.rings[0][0]).powi(2)).flat_map(|piece| {
                let [lo, hi] = piece.bounds();
                let near = |i: usize| self.samples[i].at.cmpge(lo - 20.).all() && self.samples[i].at.cmple(hi + 20.).all();
                // A butt cap stops exactly on the abutment. Leave a
                // little room beyond it or closing the outline can
                // pull the bridge end down to the road below.
                let others = self.bands(|i| near(i) && sunk.cut[i] != Some(id), 0.).buffer(0.2);
                ground.cuts.iter().enumerate().filter(|c| c.0 != k).fold(Shape::from(piece).minus(&others), |s, c| s.minus(&c.1.shape)).0
            }).collect::<Vec<_>>();
            if more.is_empty() { continue; }
            let more = Shape(more);
            let cut = &mut ground.cuts[k];
            *cut = Cut::new(id, cut.shape.or(&more).close(0.04), std::mem::take(&mut cut.heights));
        }
    }

    /// The area between a cut's walls, with the corners of its junctions.
    fn outline(&self, mine: impl Fn(usize) -> bool) -> Shape {
        // Kerbs turn around corners.
        self.bands(mine, 0.).close(6.)
    }

    /// Along roads from wall to wall, and `more` on both sides.
    fn bands(&self, mine: impl Fn(usize) -> bool, more: f64) -> Shape {
        self.strips(mine, |s| s.reach + EDGE + more)
    }

    fn strips(&self, mine: impl Fn(usize) -> bool, half: impl Fn(&Sample) -> f64) -> Shape {
        let mut bands = vec![];
        for road in &self.roads {
            for run in road.split(|&i| !mine(i)).filter(|r| r.len() > 1) {
                let line: Vec<P> = run.iter().map(|&i| self.samples[i].at).collect();
                if run.iter().all(|&i| self.samples[i].bank) {
                    bands.push(crate::tolls::strip(&line, |k, _| half(&self.samples[run[k]])));
                } else {
                    // Junctions are as wide as their widest road.
                    let reach = run.iter().map(|&i| half(&self.samples[i])).fold(f64::INFINITY, f64::min);
                    bands.extend(geom::stroke(&line, 2. * reach, geom::Cap::Butt).0);
                }
            }
        }
        Shape::union(bands)
    }

    /// Weighs the levels of some samples at the nodes around them.
    fn press(&self, sheet: &mut Sheet, ground: &Ground, levels: &[f64], sunk: &Sunk, mine: impl Fn(usize) -> bool) {
        let mut visit = |at: P, half: f64, reach: f64, weight: f64, head: Option<(P, P)>, level: f64| {
            let m = self.frame.metre(at);
            ground.around(at, reach + (SHOULDER + FADE) * m, |i, d| {
                let mut off = (d - reach) / m;
                let mut k = weight / (1. + (d / m / (half / m).clamp(2., 7.)).powi(2)).powi(4);
                if let Some((end, out)) = head {
                    let beyond = (ground.node(i) - end).dot(out) / m;
                    if beyond > 0. {
                        off = off.max(0.) + 1.3 * beyond;
                        k *= (1. - beyond / 12.).max(0.).powi(2);
                    }
                }
                sheet.add(i, k, level, off);
            });
        };
        for (id, s) in self.samples.iter().enumerate().filter(|s| mine(s.0)) {
            // The triangle carrying a deck end can reach beyond it.
            // A cut has its own nodes under the roof. Keep the whole
            // cell diagonal at road height there, or the bank above
            // can lift one lane while the centre meets the deck.
            let head = s.head.map(|(p, out)| {
                if s.at != p { return (p, out); }
                let reach = if s.mainline { ground.step }
                    else if s.portal && sunk.apart[id] { ground.step * std::f64::consts::SQRT_2 }
                    else { 0. };
                (p + out * reach, out)
            });
            visit(s.at, s.half, s.reach, s.weight * s.priority, head, levels[id]);
            // Halfway to the next, so that the sum hardly depends on where
            // the samples are.
            for &(next, d) in &self.links[id] {
                let t = &self.samples[next];
                if next > id && mine(next) { visit((s.at + t.at) / 2., s.half.min(t.half), s.reach.min(t.reach), d * s.priority.min(t.priority), s.head.or(t.head), (levels[id] + levels[next]) / 2.); }
            }
        }
    }

    /// Bends the triangles under each carriageway closer to its profile where
    /// roads at different heights share grid nodes, and those beside a cut to
    /// the top of its walls.
    fn settle(&self, ground: &mut Ground, sheet: &Sheet, levels: &[f64], mine: impl Fn(usize) -> bool, banks: &[Bank], holes: &[bool]) {
        let mut points: Vec<(P, f64, f64)> = banks.iter().map(|b| (b.at, b.level, 0.4)).collect();
        // The last few metres can cross a triangle untouched by the last
        // midpoint. Constrain the shared edge all the way across the deck.
        for &i in self.nodes.values() {
            let s = &self.samples[i];
            let Some((end, out)) = s.head else { continue };
            if s.mainline && end == s.at && mine(i) {
                for off in [-0.9, -0.45, 0., 0.45, 0.9] {
                    points.push((end + out.perp() * s.half * off, levels[i], s.priority));
                }
            }
        }
        for road in &self.roads {
            for w in road.windows(2).filter(|w| mine(w[0]) && mine(w[1])) {
                let (a, b) = (&self.samples[w[0]], &self.samples[w[1]]);
                let side = (b.at - a.at).normalize_or_zero().perp() * a.half.min(b.half) * 0.9;
                for off in [-1., 0., 1.] { points.push(((a.at + b.at) / 2. + side * off, (levels[w[0]] + levels[w[1]]) / 2., a.priority.min(b.priority))); }
            }
        }
        for (i, s) in self.samples.iter().enumerate() {
            if s.highway && mine(i) { points.push((s.at, levels[i], 4.)); }
        }
        let triangles: Vec<_> = points.iter().enumerate().filter(|(_, p)| on_grid(ground, p.0))
            .map(|(n, p)| (n, ground.corners(p.0))).collect();
        let mut sums = vec![(0., 0.); ground.heights.len()];
        for _ in 0..8 {
            for &(n, corners) in &triangles {
                let (_, level, priority) = points[n];
                let error = level - corners.iter().map(|&(i, w)| ground.heights[i] * w).sum::<f64>();
                // Banks are where they are. Only what a cut took away moves.
                for &(i, w) in corners.iter().filter(|c| n >= banks.len() || holes[c.0]) {
                    sums[i].0 += priority * w * error;
                    sums[i].1 += priority * w;
                }
            }
            for &i in &sheet.touched {
                let (sum, weight) = std::mem::take(&mut sums[i]);
                if weight > 0.002 { ground.heights[i] += sheet.held[&i] * sum / weight; }
            }
            // What a bank's triangle has beyond the nodes in work.
            for c in triangles.iter().flat_map(|t| &t.1) { sums[c.0] = (0., 0.); }
        }
    }
}

/// Levels gathered at the grid's nodes.
struct Sheet {
    /// Per node the weighted heights, the weights, and the distance from the
    /// nearest pavement.
    sums: Vec<(f64, f64, f64)>,
    touched: Vec<usize>,
    /// How far each of those follows, from 0 to 1.
    held: HashMap<usize, f64>,
}

impl Sheet {
    fn new(ground: &Ground) -> Self {
        Self { sums: vec![(0., 0., f64::INFINITY); ground.heights.len()], touched: vec![], held: HashMap::new() }
    }

    fn add(&mut self, i: usize, weight: f64, level: f64, off: f64) {
        let sum = &mut self.sums[i];
        if weight <= 0. { return; }
        if sum.1 == 0. { self.touched.push(i); }
        *sum = (sum.0 + weight * level, sum.1 + weight, sum.2.min(off));
    }

    /// Moves the ground to them.
    fn lay(&mut self, ground: &mut Ground) {
        self.held = self.touched.iter().map(|&i| {
            let (sum, weight, off) = self.sums[i];
            let t = ((off - SHOULDER) / FADE).clamp(0., 1.);
            let held = 1. - t * t * (3. - 2. * t);
            ground.heights[i] += (sum / weight - ground.heights[i]) * held;
            (i, held)
        }).collect();
    }
}

/// Points by cells of 16 m.
struct Nearby {
    points: Vec<P>,
    cells: HashMap<[i32; 2], Vec<usize>>,
}

impl Nearby {
    const CELL: f64 = 16.;

    fn cell(p: P) -> [i32; 2] {
        (p / Self::CELL).floor().to_array().map(|v| v as i32)
    }

    fn new(points: impl Iterator<Item = P>) -> Self {
        let points: Vec<P> = points.collect();
        let mut cells: HashMap<_, Vec<_>> = HashMap::new();
        for (i, &p) in points.iter().enumerate() { cells.entry(Self::cell(p)).or_default().push(i); }
        Self { points, cells }
    }

    fn within(&self, p: P, reach: f64) -> impl Iterator<Item = usize> + '_ {
        let ([x0, y0], [x1, y1]) = (Self::cell(p - reach), Self::cell(p + reach));
        (x0..=x1).flat_map(move |x| (y0..=y1).map(move |y| [x, y])).filter_map(|c| self.cells.get(&c)).flatten().copied().filter(move |&i| self.points[i].distance(p) < reach)
    }
}

/// A surveyed cycle path can run along the seam between an approach
/// and its bank. A shallow step inside continuous asphalt is a grade
/// mismatch, not a retaining wall. Match the bank to the road grid
/// there, leaving the deck profile and actual drops alone.
pub fn cycle_paths(inputs: &Inputs, asphalt: &Shape, ground: &mut Ground) {
    if ground.cuts.is_empty() { return; }
    let mut joins = BTreeMap::new();
    let mut seams = BTreeMap::new();
    let pavement = geom::Rows::new(asphalt);
    for f in &inputs.features {
        if !f.is("highway", "cycleway") || tags::structure(&f.tags) != Structure::Ground { continue; }
        let map_core::Geometry::Line(nodes) = &f.geometry else { continue };
        for segment in nodes.windows(2) {
            let (a, b) = (segment[0].1, segment[1].1);
            let reach = 1.5 * inputs.frame.metre(a);
            let area = [a.min(b) - reach, a.max(b) + reach];
            for cut in ground.cuts.iter().filter(|c| geom::overlaps(c.bounds, area)) {
                for edge in cut.rows.edges(area) {
                    let [u, v] = edge;
                    let across = (v - u).normalize_or_zero().perp() * 0.2;
                    let n = u.distance(v).ceil().max(1.) as u32;
                    for j in 0..n {
                        let p = u.lerp(v, (f64::from(j) + 0.5) / f64::from(n));
                        if geom::project(&[a, b], p).1 > reach || !pavement.contains(p + across) || !pavement.contains(p - across) { continue; }
                        let corners = ground.corners(p);
                        if corners.iter().any(|&(k, _)| cut.heights.get(&k).is_some_and(|h| (h - ground.heights[k]).abs() > DROP)) { continue; }
                        let seam = seams.entry(corners.map(|(k, _)| k)).or_insert(Some((cut, edge, p, across)));
                        if seam.is_some_and(|(c, e, _, _)| c.id != cut.id || e != edge) { *seam = None; }
                        for (k, _) in corners {
                            if let Some(&h) = cut.heights.get(&k) {
                                // A node shared with two different levels must stay independent.
                                joins.entry(k).and_modify(|value| { if *value != Some(h) { *value = None; } }).or_insert(Some(h));
                            }
                        }
                    }
                }
            }
        }
    }
    // A bend or two adjoining triangles can require the whole planes
    // to agree. At an isolated straight seam only the edge has to meet.
    // Copying all three heights can tip a motorway sharing a far corner.
    let mut uses = BTreeMap::<_, usize>::new();
    for k in seams.keys().flatten() { *uses.entry(*k).or_default() += 1; }
    for (keys, seam) in seams {
        let Some((cut, _, p, across)) = seam else { continue };
        if keys.iter().any(|k| uses[k] != 1) { continue; }
        let [Some(x), Some(y), Some(z)] = keys.map(|k| joins.get(&k).copied().flatten()) else { continue };
        let target = [x, y, z];
        let old = keys.map(|k| ground.heights[k]);
        // Find the actual change of floor, including the cut's rim.
        let mut bank = if cut.contains(p + across) { p - across } else { p + across };
        if cut.contains(bank) { continue; }
        let mut rim = p;
        while rim.distance(bank) > 0.0001 {
            let mid = (rim + bank) / 2.;
            if cut.contains(mid) { rim = mid; } else { bank = mid; }
        }
        if ground.corners(bank).map(|(i, _)| i) != keys { continue; }
        // Planes agreeing on a line differ by a multiple of signed
        // distance from it. Choose the multiple nearest the old bank.
        let d = keys.map(|k| (ground.node(k) - rim).dot(across));
        let tilt = (0..3).map(|i| d[i] * (old[i] - target[i])).sum::<f64>() / d.iter().map(|v| v * v).sum::<f64>();
        let fit: [_; 3] = std::array::from_fn(|i| target[i] + tilt * d[i]);
        if (0..3).all(|i| (fit[i] - old[i]).abs() <= (target[i] - old[i]).abs() && (fit[i] - target[i]).abs() <= DROP) {
            for (k, h) in keys.into_iter().zip(fit) { joins.insert(k, Some(h)); }
        }
    }
    for (k, h) in joins {
        if let Some(h) = h { ground.heights[k] = h; }
    }
}

#[test]
fn a_cut_keeps_the_whole_drive_level_at_the_deck_end() {
    use map_core::{fixture, Evidence, Feature, Geometry, Id, Kind};
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(405.);
    let bare = Ground::new(&inputs.frame, &inputs.terrain);
    let way = |id, nodes| Feature {
        id: Id::new(Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped,
        tags: [("highway".into(), "service".into()), ("width".into(), "5".into())].into(),
        geometry: Geometry::Line(nodes),
    };
    // Vary the direction and position within a grid cell. A corner
    // carrying the edge of the lane can be well behind the mouth.
    for (cell, along) in [(P::new(0., -0.25), P::Y), (P::splat(0.8), P::from_angle(120_f64.to_radians()))] {
        let end = cell * bare.step;
        let mut covered = way(2, vec![(1, end - along * 60.), (2, end)]);
        covered.tags.insert("tunnel".into(), "yes".into());
        let above = end - along * 10.;
        let cross = along.perp() * 70.;
        let mut upper = way(4, vec![(4, above - cross), (5, above + cross)]);
        upper.tags.insert("highway".into(), "primary".into());
        inputs.features = vec![covered, way(3, vec![(2, end), (3, end + along * 100.)]), upper];
        let net = crate::graph::build(&inputs);
        let mut profile = Profile::new(&net, &inputs, &bare);
        profile.cut(&[(profile.node(2).unwrap(), 0.)], 5., 30.);
        let ground = profile.shape(&bare);
        assert!((ground.floor(above) - 405.).abs() < 0.05);
        for forward in [0., 0.5, 2.] {
            for offset in [-2.25, -1.25, 0., 1.25, 2.25] {
                let p = end + along * forward + along.perp() * offset;
                let floor = ground.floor(p);
                assert!((floor - 400.).abs() < 0.05, "{p}: {floor}");
                assert!(ground.at(p) > 404.9);
            }
        }
    }
}

#[test]
fn a_paved_cycle_path_joins_a_shallow_bank_but_not_a_real_drop() {
    use map_core::{fixture, Evidence, Feature, Geometry, Id, Kind, Polygon};
    let mut inputs = fixture::town();
    inputs.features = vec![Feature {
        id: Id::new(Kind::OsmWay, 1), source: 0, evidence: Evidence::Mapped,
        tags: [("highway".into(), "cycleway".into())].into(),
        geometry: Geometry::Line(vec![(1, P::new(0., -10.)), (2, P::new(0., 10.))]),
    }];
    let bank = Polygon::rectangle([P::new(-20., -20.), P::new(0., 20.)]);
    let base = Ground::new(&inputs.frame, &inputs.terrain);
    for (step, edge, joined) in [(0.65, 1.5, true), (3., 1.5, false), (0.65, 0., false)] {
        let asphalt = Polygon::rectangle([P::new(-2., -15.), P::new(edge, 15.)]);
        let mut ground = base.clone();
        let heights = ground.heights.iter().enumerate().map(|(i, h)| (i, h - step)).collect();
        ground.cuts.push(Cut::new(0, bank.clone().into(), heights));
        cycle_paths(&inputs, &asphalt.into(), &mut ground);
        let p = P::new(0., 0.6);
        let difference = ground.at(p) - ground.cuts[0].at(&ground, p);
        assert!((difference - if joined { 0. } else { step }).abs() < 0.001);
    }
}

#[test]
fn a_short_cycle_path_seam_leaves_the_next_lane_level() {
    use map_core::{fixture, Evidence, Feature, Geometry, Id, Kind, Polygon};
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(405.);
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let step = ground.step;
    let p = P::splat(step / 3.);
    inputs.features = vec![Feature {
        id: Id::new(Kind::OsmWay, 1), source: 0, evidence: Evidence::Mapped,
        tags: [("highway".into(), "cycleway".into())].into(),
        geometry: Geometry::Line(vec![(1, p - P::X * step), (2, p + P::X * step)]),
    }];
    // A climbing path leaves a cut through the middle of one triangle.
    // The corner east of the path also supports the next road.
    let bank = Polygon::rectangle([P::splat(-step), P::new(p.x, step)]);
    let heights = ground.corners(p).map(|(i, _)| (i, 405.1 + 0.15 * (ground.node(i).x - p.x)));
    ground.cuts.push(Cut::new(0, bank.into(), heights.into()));
    let asphalt = Polygon::rectangle([p - 1., p + 1.]);
    cycle_paths(&inputs, &asphalt.into(), &mut ground);
    let path = |x| ground.floor(p + P::X * x);
    assert!((path(0.04) - path(0.06)).abs() < 0.005);
    let lane = |y| ground.floor(P::new(0.9, y) * step);
    assert!((lane(0.75) - lane(0.25)).abs() < 0.075 * step / 2.);
}
