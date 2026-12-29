//! Ways cut into roads between shared nodes, with bends as they are driven.
mod abutments;
mod garages;
mod placement;
use crate::index::Index;
use crate::tags;
use map_core::{geom, Country, Evidence, Frame, Geometry, Inputs, Polygon, Road, Structure, P};
use std::collections::{BTreeMap, HashMap, HashSet};

/// Roads shorter than this lie, with all that shapes them, within the inputs
/// of every unit they touch. Only they may be judged as a whole.
const WHOLE: f64 = 200.;

/// The end of a road at a node.
#[derive(Clone, Copy, Debug)]
pub struct Arm {
    pub road: usize,
    /// The road starts here.
    pub start: bool,
    /// Unit vector away from the node, over the road's first metres.
    pub away: P,
}

pub struct Network {
    pub frame: Frame,
    pub roads: Vec<Road>,
    /// Per road the map's nodes on it and their stations.
    pub nodes: Vec<Vec<(u64, f64)>>,
    pub arms: BTreeMap<u64, Vec<Arm>>,
    /// Stops on an OSM lane reference moved to the carriageway axis.
    pub shifted_tolls: BTreeMap<map_core::Id, P>,
}

impl Network {
    /// Recompute both end directions after changing the shape of a road.
    pub fn refresh_arms(&mut self, i: usize) {
        let road = &self.roads[i];
        let n = geom::length(&road.line);
        let reach = 4. * self.frame.metre(road.line[0]);
        for (node, start) in [(road.from, true), (road.to, false)] {
            let Some(arms) = self.arms.get_mut(&node) else { continue };
            let Some(arm) = arms.iter_mut().find(|a| a.road == i && a.start == start) else { continue };
            let (end, inner) = if start { (0., n.min(reach)) } else { (n, (n - reach).max(0.)) };
            if let (Some(a), Some(b)) = (geom::at(&road.line, end), geom::at(&road.line, inner)) { arm.away = (b.0 - a.0).normalize_or_zero(); }
        }
    }

    /// Move a road laterally without adding or removing vertices.
    fn realign(&mut self, i: usize, stations: &[f64], adjusted: Vec<P>) {
        // Nodes in the smoothed line stay at the same vertex indices.
        let mut distance = 0.;
        let mut j = 0;
        for (_, s) in &mut self.nodes[i] {
            while j + 1 < stations.len() && stations[j] + 1e-6 < *s {
                distance += adjusted[j].distance(adjusted[j + 1]);
                j += 1;
            }
            *s = distance;
        }
        self.roads[i].line = adjusted;
        self.refresh_arms(i);
    }

    /// A road's line seen from an arm's node.
    pub fn outward(&self, arm: Arm) -> Vec<P> {
        let mut line = self.roads[arm.road].line.clone();
        if !arm.start { line.reverse(); }
        line
    }
}

struct Cut {
    road: Road,
    nodes: Vec<(u64, P)>,
    walks_known: bool,
    lanes_known: bool,
}

/// Away from the first node, looking past its immediate neighbour.
fn heading(nodes: &[(u64, P)], metre: f64) -> P {
    let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
    geom::at(&line, 6. * metre).map_or(P::ZERO, |(p, _)| (p - line[0]).normalize_or_zero())
}

/// Indices of two of `arms` that continue one another, the straightest and
/// most important pair. Two arms alone always do.
pub fn through(arms: &[(P, u8)]) -> Option<(usize, usize)> {
    if arms.len() == 2 { return Some((0, 1)); }
    let mut best: Option<(f64, usize, usize)> = None;
    for i in 0..arms.len() {
        for j in i + 1..arms.len() {
            let bend = 1. + arms[i].0.dot(arms[j].0);
            let score = bend + 0.05 * f64::from(arms[i].1 + arms[j].1);
            if bend < 0.35 && best.is_none_or(|(s, ..)| score < s) { best = Some((score, i, j)); }
        }
    }
    best.map(|(_, i, j)| (i, j))
}

pub fn build(inputs: &Inputs) -> Network {
    let ways = ways(inputs);
    let mut usage: HashMap<u64, u32> = HashMap::new();
    for way in &ways {
        for &(id, _) in &way.nodes { *usage.entry(id).or_default() += 1; }
    }
    let mut cuts = vec![];
    for way in ways {
        let last = way.nodes.len() - 1;
        let mut from = 0;
        // A fourth lane may enter before the bores have moved apart.
        // Keep width estimates local even on long, unbroken tunnel ways.
        // Use the original nodes so nearby junctions outside the margin
        // cannot shift these boundaries from one unit to the next.
        let wide = wide_bore(&way.road) && way.road.lanes >= 4;
        let mut length = 0.;
        for i in 1..=last {
            let split = if wide && i < last {
                let p = way.nodes[i].1;
                length += p.distance(way.nodes[i - 1].1);
                length + p.distance(way.nodes[i + 1].1) > WHOLE * inputs.frame.metre(p)
            } else { false };
            if split { length = 0.; }
            if i < last && usage[&way.nodes[i].0] < 2 && !split { continue; }
            let run = &way.nodes[from..=i];
            from = i;
            // Two distinct ends, also for a loop.
            let far = if run[0].0 == run[run.len() - 1].0 {
                (0..run.len()).max_by(|&a, &b| run[a].1.distance(run[0].1).total_cmp(&run[b].1.distance(run[0].1))).filter(|&f| f > 0)
            } else {
                None
            };
            for part in far.map_or(vec![run], |f| vec![&run[..=f], &run[f..]]) {
                if part.windows(2).map(|w| w[0].1.distance(w[1].1)).sum::<f64>() < 0.05 { continue; }
                let road = Road { from: part[0].0, to: part[part.len() - 1].0, ..way.road.clone() };
                cuts.push(Cut { road, nodes: part.to_vec(), walks_known: way.walks_known, lanes_known: way.lanes_known });
            }
        }
    }
    // The same stretch mapped twice. The more important road stays.
    let mut order: Vec<usize> = (0..cuts.len()).collect();
    order.sort_by_key(|&i| (tags::rank(&cuts[i].road.class), i));
    let mut seen = HashSet::new();
    let keep: HashSet<usize> = order.into_iter().filter(|&i| {
        let mut ids: Vec<u64> = cuts[i].nodes.iter().map(|n| n.0).collect();
        if ids[0] > ids[ids.len() - 1] { ids.reverse(); }
        seen.insert(ids)
    }).collect();
    let mut i = 0;
    cuts.retain(|_| { i += 1; keep.contains(&(i - 1)) });

    let mut net = Network { frame: inputs.frame, roads: vec![], nodes: vec![], arms: BTreeMap::new(), shifted_tolls: BTreeMap::new() };
    for (i, cut) in cuts.iter().enumerate() {
        let back: Vec<_> = cut.nodes.iter().rev().copied().collect();
        for (start, nodes) in [(true, &cut.nodes), (false, &back)] {
            net.arms.entry(nodes[0].0).or_default().push(Arm { road: i, start, away: heading(nodes, inputs.frame.metre(nodes[0].1)) });
        }
    }
    // Per road the direction of travel at both ends.
    let mut ends = vec![[None; 2]; cuts.len()];
    for arms in net.arms.values() {
        let known: Vec<_> = arms.iter().map(|a| (a.away, tags::rank(&cuts[a.road].road.class))).collect();
        let Some((i, j)) = through(&known) else { continue };
        let next = |arm: Arm| {
            let nodes = &cuts[arm.road].nodes;
            let at = |k: usize| nodes[if arm.start { k } else { nodes.len() - 1 - k }].1;
            (1..nodes.len()).map(at).find(|p| p.distance(at(0)) > 0.3 * inputs.frame.metre(at(0))).unwrap_or(at(nodes.len() - 1))
        };
        let node = if arms[i].start { cuts[arms[i].road].nodes[0].1 } else { cuts[arms[i].road].nodes.last().unwrap().1 };
        let m = inputs.frame.metre(node);
        let Some(tangent) = tangent(next(arms[i]) / m, node / m, next(arms[j]) / m) else { continue };
        for (arm, forward) in [(arms[i], false), (arms[j], true)] {
            ends[arm.road][usize::from(!arm.start)] = Some(if forward == arm.start { tangent } else { -tangent });
        }
    }
    let mut assumed = vec![];
    let known: Vec<bool> = cuts.iter().map(|c| c.lanes_known).collect();
    for (cut, ends) in cuts.into_iter().zip(ends) {
        // In true metres, so that every unit bends it alike.
        let m = inputs.frame.metre(cut.nodes[0].1);
        let points: Vec<P> = cut.nodes.iter().map(|n| n.1 / m).collect();
        let (line, stations) = smooth(&points, ends, cut.road.roundabout);
        net.nodes.push(cut.nodes.iter().map(|n| n.0).zip(stations.into_iter().map(|s| s * m)).collect());
        net.roads.push(Road { line: line.into_iter().map(|p| p * m).collect(), ..cut.road });
        net.refresh_arms(net.roads.len() - 1);
        assumed.push(!cut.walks_known);
    }
    placement::apply(inputs, &mut net);
    crate::galleries::bridges(inputs, &mut net.roads);
    crossovers(inputs, &mut net);
    recesses(inputs, &mut net);
    bores(&mut net, &known);
    narrow_bores(&mut net);
    bridge_crossings(inputs, &mut net);
    survey(inputs, &mut net);
    room(inputs, &mut net);
    dual(&mut net, &assumed);
    abutments::fit(&mut net);
    net
}

/// The negative layer of a toll bank can describe its position under a
/// canopy. A nearby plaza or a toll tag alone cannot disprove a tunnel.
fn under_toll_roof(inputs: &Inputs, line: &[(u64, P)]) -> bool {
    let path: Vec<P> = line.iter().map(|n| n.1).collect();
    inputs.features.iter().any(|f| {
        let Geometry::Point(p) = f.geometry else { return false };
        f.is("barrier", "toll_booth") && geom::project(&path, p).1 <= 0.6 * inputs.frame.metre(p)
            && inputs.features.iter().any(|r| r.is("building", "roof") && matches!(&r.geometry, Geometry::Area(a) if a.contains(p)))
    })
}

fn ways(inputs: &Inputs) -> Vec<Cut> {
    let indoor = garages::indoor(inputs);
    let mut underground = HashSet::new();
    for f in &inputs.features {
        let Geometry::Line(line) = &f.geometry else { continue };
        if indoor.contains(&f.id) || !f.is("tunnel", "yes") || !tags::drivable(&f.tags) { continue; }
        let Some(layer) = f.tag("layer").and_then(|s| s.parse::<i32>().ok()).filter(|&l| l < 0) else { continue };
        underground.extend(line.iter().map(|&(node, _)| (node, layer, f.tag("highway"))));
    }
    // Rank coincident ways before counting shared nodes. Otherwise an
    // earlier service way can erase a motorway, or split it at every point.
    let mut seen: HashMap<Vec<u64>, usize> = HashMap::new();
    let mut ways: Vec<Cut> = vec![];
    for f in inputs.features.iter().filter(|f| tags::drivable(&f.tags)) {
        if indoor.contains(&f.id) { continue; }
        let Geometry::Line(line) = &f.geometry else { continue };
        let mut nodes: Vec<(u64, P)> = vec![];
        for &(id, p) in line {
            if p.is_finite() && nodes.last().is_none_or(|n| n.0 != id) { nodes.push((id, p)); }
        }
        if nodes.len() < 2 { continue; }
        let middle = nodes[nodes.len() / 2].1;
        let local = || nodes.windows(2).map(|w| w[0].1.distance(w[1].1)).sum::<f64>() <= WHOLE * inputs.frame.metre(middle);
        let mut structure = tags::structure(&f.tags);
        // Most building passages are at grade. A junction continuing a
        // tunnel on the same explicit negative layer stays below the street.
        if structure == Structure::Ground && f.is("tunnel", "building_passage") && local()
            && f.tag("layer").and_then(|s| s.parse().ok()).is_some_and(|l| nodes.iter().any(|n| underground.contains(&(n.0, l, f.tag("highway"))))) {
            structure = Structure::Tunnel;
        }
        let Some(mut section) = tags::at_structure(&f.tags, inputs.country_at(middle), structure) else { continue };
        if section.road.layer < 0 && (f.is("covered", "yes") && !tags::set(&f.tags, "tunnel")
            || f.is("tunnel", "building_passage")) && !tags::set(&f.tags, "bridge")
            && !f.is("location", "underground") && under_toll_roof(inputs, &nodes) {
            section.road.structure = Structure::Ground;
            // This layer relates the road to its roof. Treat the bank
            // and both open approaches as one level for lane continuity.
            section.road.layer = 0;
        }
        // North and south of an edge a frame's metres differ by 0.03 %, which
        // shows where a kerb runs almost along it. The way's own place decides.
        let scale = inputs.frame.scale(nodes[0].1);
        let Road { width, left, right, .. } = &mut section.road;
        for w in [width, &mut left.sidewalk, &mut left.parking, &mut left.cycle, &mut right.sidewalk, &mut right.parking, &mut right.cycle] { *w /= scale; }
        if section.reverse { nodes.reverse(); }
        let mut ids: Vec<u64> = nodes.iter().map(|n| n.0).collect();
        if ids[0] > ids[ids.len() - 1] { ids.reverse(); }
        let cut = Cut { road: Road { id: f.id, ..section.road }, nodes, walks_known: section.walks_known, lanes_known: section.lanes_known };
        let index = *seen.entry(ids).or_insert(ways.len());
        if index == ways.len() {
            ways.push(cut);
        } else if tags::rank(&cut.road.class) < tags::rank(&ways[index].road.class) {
            ways[index] = cut;
        }
    }
    ways
}

/// A straight continuation one lane wider, with its lane split seen
/// in the direction of this way (OSM may reverse the next way).
fn wider(net: &Network, i: usize, width: f64) -> Option<(&Road, u32)> {
    let road = &net.roads[i];
    [road.from, road.to].into_iter().find_map(|node| {
        let arms = &net.arms[&node];
        if arms.len() != 2 || arms[0].away.dot(arms[1].away) > -0.94 { return None; }
        let next = arms.iter().find(|a| a.road != i)?;
        let r = &net.roads[next.road];
        (r.structure == Structure::Ground && r.class == road.class && r.oneway == road.oneway
            && r.lanes == road.lanes + 1 && (width - r.width).abs() < 3. * net.frame.metre(road.line[0]))
            .then_some((r, if next.start == (node == road.to) { r.forward } else { r.lanes - r.forward }))
    })
}

/// On a short bridge the turn lane can start before the lane count changes.
/// A mapped kerb-to-kerb crossing gives the width independently of the tags.
/// Require a wider continuation as well, so a long path across a median or
/// the sidewalks alone cannot add a lane.
fn bridge_crossings(inputs: &Inputs, net: &mut Network) {
    let mut crossings = HashMap::new();
    for f in &inputs.features {
        let Geometry::Line(nodes) = &f.geometry else { continue };
        if !f.is("footway", "crossing") || nodes.len() != 3 { continue; }
        crossings.insert(nodes[1].0, [nodes[0].1, nodes[2].1]);
    }
    for i in 0..net.roads.len() {
        let road = &net.roads[i];
        if road.structure != Structure::Bridge || road.width_evidence != Evidence::Inferred { continue; }
        let m = net.frame.metre(road.line[0]);
        if geom::length(&road.line) > 40. * m { continue; }
        let Some(width) = net.nodes[i].iter().find_map(|(node, s)| {
            let ends = crossings.get(node)?;
            let (p, along) = geom::at(&road.line, *s)?;
            let [a, b] = ends.map(|q| (q - p).dot(along.perp()));
            let width = (a - b).abs();
            (a * b < 0. && (a + b).abs() < 1.5 * m && width > road.width + 1.8 * m
                && (ends[1] - ends[0]).length() < width * 1.1).then_some(width)
        }) else { continue };
        if let Some((_, forward)) = wider(net, i, width) {
            let road = &mut net.roads[i];
            road.width = width;
            road.lanes += 1;
            road.forward = forward;
        }
    }
}

/// A closed maintenance link between two viaducts sometimes has
/// no bridge tags. Giving it a ground surface creates four false
/// abutments, drawing both carriageways into the valley.
fn crossovers(inputs: &Inputs, net: &mut Network) {
    let mut changes = vec![];
    for (i, road) in net.roads.iter().enumerate() {
        if road.structure != Structure::Ground || road.class != "service"
            || geom::length(&road.line) > 40. * inputs.frame.metre(road.line[0]) { continue; }
        let deck = |node| {
            let arms = &net.arms[&node];
            if arms.len() != 3 { return None; }
            let mut others = arms.iter().filter(|a| a.road != i);
            let (a, b) = (others.next()?, others.next()?);
            let [left, right] = [a, b].map(|arm| &net.roads[arm.road]);
            if a.away.dot(b.away) > -0.85 || left.layer != right.layer
                || ![left, right].iter().all(|r| r.structure == Structure::Bridge
                    && matches!(tags::kind(&r.class), "motorway" | "trunk")) { return None; }
            Some((left.layer, a.away))
        };
        let (Some((layer, a)), Some((other, b))) = (deck(road.from), deck(road.to)) else { continue };
        if layer != other || a.dot(b).abs() < 0.85 { continue; }
        let Some(f) = inputs.features.iter().find(|f| f.id == road.id) else { continue };
        if !matches!(f.tag("access"), Some("no" | "private"))
            || ["bridge", "location", "tunnel"].iter().any(|k| f.tag(k).is_some())
            || f.tag("layer").is_some() && road.layer != layer { continue; }
        changes.push((i, layer));
    }
    for (i, layer) in changes {
        net.roads[i].structure = Structure::Bridge;
        net.roads[i].layer = layer;
    }
}

/// A short private dead end off the middle of a motorway bore can have
/// only a layer tag. Treat it as part of that bore. At ground level it
/// would punch a hole through the road above. A ramp out, a portal and
/// an explicit open cut all stay as mapped.
fn recesses(inputs: &Inputs, net: &mut Network) {
    let mut changes = vec![];
    for (i, road) in net.roads.iter().enumerate() {
        if road.structure != Structure::Ground || road.class != "service" || road.layer >= 0
            || geom::length(&road.line) > 40. * inputs.frame.metre(road.line[0]) { continue; }
        let attached = |from, to| {
            net.arms[&to].len() == 1 && net.arms[&from].iter().filter(|a| {
                let r = &net.roads[a.road];
                r.structure == Structure::Tunnel && r.layer == road.layer && r.class == "motorway"
            }).count() >= 2
        };
        if !attached(road.from, road.to) && !attached(road.to, road.from) { continue; }
        let Some(f) = inputs.features.iter().find(|f| f.id == road.id) else { continue };
        if !f.is("access", "private") || f.tags.contains_key("tunnel") || f.tags.contains_key("location")
            || tags::set(&f.tags, "cutting") || f.is("covered", "no") { continue; }
        changes.push(i);
    }
    for i in changes { net.roads[i].structure = Structure::Tunnel; }
}

/// A tunnel or bridge without a word about its lanes has room for those of the
/// street that it is a part of: the most that a way of this street has nearby.
/// Too wide does less harm than walls where there is a lane.
fn bores(net: &mut Network, known: &[bool]) {
    const NEARBY: f64 = 60.;
    let found: Vec<(usize, Road)> = (0..net.roads.len()).filter(|&i| net.roads[i].structure != Structure::Ground && !known[i]).filter_map(|i| {
        let me = &net.roads[i];
        let highway = matches!(tags::kind(&me.class), "motorway" | "trunk");
        let mut best: Option<(u32, bool, usize)> = None;
        for forward in [true, false] {
            let (mut road, mut ahead, mut far) = (i, forward, 0.);
            while far < NEARBY {
                let node = if ahead { net.roads[road].to } else { net.roads[road].from };
                // On along the same street, also past where another joins.
                // Motorway spans often have names of their own. An
                // unbranched continuation carries the same traffic.
                let same = |a: &&Arm| {
                    let other = &net.roads[a.road];
                    a.road != road && other.class == me.class && other.oneway == me.oneway
                        && (!highway || !me.oneway || a.start == forward)
                        && (other.name == me.name || highway && net.arms[&node].len() == 2)
                };
                let mut next = net.arms[&node].iter().filter(same);
                let (Some(arm), None) = (next.next(), next.next()) else { break };
                far += geom::length(&net.roads[arm.road].line) / net.frame.metre(net.roads[arm.road].line[0]);
                (road, ahead) = (arm.road, arm.start);
                if road == i { break; }
                if known[road] {
                    if best.is_none_or(|b| net.roads[road].lanes > b.0) { best = Some((net.roads[road].lanes, ahead == forward, road)); }
                    // A turn lane beyond that first count does not run
                    // through the bridge or tunnel.
                    if highway { break; }
                }
            }
        }
        let (lanes, along, from) = best.filter(|b| b.0 > me.lanes)?;
        let from = &net.roads[from];
        let strips = |r: &Road| r.left.parking + r.left.cycle + r.right.parking + r.right.cycle;
        let forward = if me.oneway { lanes } else if along { from.forward } else { lanes.saturating_sub(from.forward).max(1) };
        Some((i, Road { lanes, forward, width: from.width - strips(from) + strips(me), ..me.clone() }))
    }).collect();
    for (i, road) in found { net.roads[i] = road; }
}

fn main_bore(r: &Road) -> bool {
    r.structure == Structure::Tunnel && r.oneway && matches!(r.class.as_str(), "motorway" | "trunk")
}

fn wide_bore(r: &Road) -> bool {
    main_bore(r) && r.lanes >= 3 && r.width_evidence == Evidence::Inferred
}

/// Short stretches widen at tunnel exits. The normal lane width can
/// extend a merge lane into traffic going the other way. Reserve a
/// strip of lining along a sustained overlap, keeping measured widths.
fn narrow_bores(net: &mut Network) {
    // Only use a complete section and neighbours visible to either unit.
    let inferred = |r: &Road| wide_bore(r) && geom::length(&r.line) <= WHOLE * net.frame.metre(r.line[0]);
    if !net.roads.iter().any(inferred) { return; }
    let others = Index::new(net.roads.iter().map(|r| if main_bore(r) { r.line.as_slice() } else { &[] }));
    let mut widths = vec![];
    for (i, r) in net.roads.iter().enumerate() {
        if !inferred(r) { continue; }
        let m = net.frame.metre(r.line[0]);
        let mut width = r.width;
        let mut run = [r.width; 3];
        let steps = (geom::length(&r.line) / (4. * m)).floor() as usize;
        for k in 0..steps {
            let Some((p, dir)) = geom::at(&r.line, (4. * k as f64 + 2.) * m) else { continue };
            let mut allowed = r.width;
            for hit in others.near(p, 24. * m) {
                let other = &net.roads[hit.line];
                // The two directions may change layer at different
                // points. Stacked bores have too little lateral offset.
                if i == hit.line || r.layer.abs_diff(other.layer) > 1 || hit.along.dot(dir) > -0.94 { continue; }
                let side = (hit.at - p).perp_dot(dir).abs();
                let half = (r.width + other.width) / 2.;
                if side < 0.85 * half || side < 0.98 * hit.distance { continue; }
                let shortage = (half + 0.8 * m - side).max(0.);
                // A width adjustment frees half as much space along
                // this edge. Share the loss in proportion to the widths
                // when both sides can give up some room.
                let share = if inferred(other) { r.width / half } else { 2. };
                allowed = allowed.min(r.width - shortage * share);
            }
            // Three consecutive stations rule out a single kink.
            run[k % 3] = allowed;
            width = width.min(run.into_iter().fold(0., f64::max));
        }
        let width = width.max(3.15 * m * f64::from(r.lanes));
        if width < r.width { widths.push((i, width)); }
    }
    for (i, width) in widths { net.roads[i].width = width; }
}

/// Of the circle through three points, at the middle one.
fn tangent(a: P, b: P, c: P) -> Option<P> {
    let (u, v) = (b - a, c - b);
    let (l, m) = (u.length(), v.length());
    if l < 1e-6 || m < 1e-6 { return None; }
    let (u, v) = (u / l, v / m);
    let bend = u.angle_to(v).abs();
    // A street corner, not a curve drawn with too few points.
    if bend > 1.8 || l.min(m) * (bend / 2.).tan() * 4. / 27. > 1.2 { return None; }
    (u * m + v * l).try_normalize()
}

/// A curve through all points, with the station of each. It leaves the ends
/// along the given directions, and only the neighbours of a point shape it.
fn smooth(raw: &[P], ends: [Option<P>; 2], round: bool) -> (Vec<P>, Vec<f64>) {
    let last = raw.len() - 1;
    let before = |i: usize| (0..i).rev().map(|k| raw[k]).find(|p| p.distance(raw[i]) > 0.3);
    let after = |i: usize| (i + 1..=last).map(|k| raw[k]).find(|p| p.distance(raw[i]) > 0.3);
    let tangents: Vec<Option<P>> = (0..=last).map(|i| match i {
        0 => ends[0],
        i if i == last => ends[1],
        _ => tangent(before(i)?, raw[i], after(i)?),
    }).collect();
    // How much of a real corner to cut on both sides.
    let corner = |i: usize| -> f64 {
        if i == 0 || i == last || tangents[i].is_some() { return 0.; }
        let (u, v) = (raw[i] - raw[i - 1], raw[i + 1] - raw[i]);
        // 0.3 m off the point, more only where the corner is sharp.
        let reach = (0.6 / (u.angle_to(v).abs() / 2.).sin().max(0.01)).max(2.5);
        (u.length().min(v.length()) * 0.35).min(reach)
    };
    let mut line = vec![raw[0]];
    let mut marks = vec![0usize; raw.len()];
    for i in 0..last {
        let (a, b) = (raw[i], raw[i + 1]);
        let l = a.distance(b);
        if l > 1e-6 {
            let u = (b - a) / l;
            let slope = |t: Option<P>| t.map_or(0., |t| if t.dot(u) > 0.3 { t.perp_dot(u) / -t.dot(u) } else { 0. });
            let (ta, tb) = (slope(tangents[i]), -slope(tangents[i + 1]));
            // Both ends bend the same way: an arc. Otherwise a long straight
            // must not bow out because of a bend at its end.
            let arc = l < 100. && ta * tb > 0. && (ta / tb).ln().abs() < 0.7;
            let cap = if round { 4. } else if arc { 1. } else { 0.35 };
            // Not far: the next unit may not know what is at the other end.
            let reach = |t: f64| if t.abs() < 1e-6 { 0. } else { l.min(100.).min(cap * 6.75 / t.abs()) };
            let (ea, eb) = (reach(ta), reach(tb));
            let bump = |s: f64, e: f64| if s < e { s * (1. - s / e).powi(2) } else { 0. };
            let (ca, cb) = (corner(i), corner(i + 1));
            let mut stations: Vec<f64> = vec![];
            for (e, t, far) in [(ea, ta, false), (eb, tb, true)] {
                let n = (t.abs() / 0.045).ceil().min(12.) as usize;
                stations.extend((1..=n).map(|k| e * k as f64 / n as f64).map(|s| if far { l - s } else { s }));
            }
            let n = ((l - ca - cb) / 8.).ceil().max(1.) as usize;
            stations.extend((1..n).map(|k| ca + (l - ca - cb) * k as f64 / n as f64));
            stations.sort_by(f64::total_cmp);
            let mut done = ca;
            for s in stations {
                if s < done + 0.6 || s > l - cb - 0.6 { continue; }
                done = s;
                line.push(a + u * s + u.perp() * (ta * bump(s, ea) + tb * bump(l - s, eb)));
            }
        }
        let c = corner(i + 1);
        if c > 0.05 {
            let (p, q) = (b + (a - b).normalize_or_zero() * c, b + (raw[i + 2] - b).normalize_or_zero() * c);
            for k in 0..=4 {
                let t = f64::from(k) / 4.;
                if k == 2 { marks[i + 1] = line.len(); }
                line.push(p.lerp(b, t).lerp(b.lerp(q, t), t));
            }
        } else {
            if line[line.len() - 1].distance(b) > 1e-6 { line.push(b); }
            marks[i + 1] = line.len() - 1;
        }
    }
    let mut along = vec![0.];
    for w in line.windows(2) { along.push(along[along.len() - 1] + w[0].distance(w[1])); }
    let stations = marks.into_iter().map(|m| along[m]).collect();
    (line, stations)
}

/// A Swiss bus lane can move into the middle of the road while a
/// general traffic lane continues beside it. Look for the paired white
/// and yellow paint and a separate white stripe on the expected side.
/// They need not be visible in the same places (trees, tents, traffic).
fn extra_lane(inputs: &Inputs, road: &Road, forward: u32, width: f64) -> bool {
    let Some(photo) = &inputs.photo else { return false };
    if inputs.country_at(road.line[0]) != Country::CH || photo.resolution > 0.15 { return false; }
    let m = inputs.frame.metre(road.line[0]);
    let side = if forward == 2 { -m } else { m };
    let mut paired = 0;
    let mut outer = 0;
    for k in 5..(geom::length(&road.line) / m) as usize - 5 {
        let Some((p, along)) = geom::at(&road.line, k as f64 * m) else { continue };
        let rgb = |d: f64| photo.at(p + along.perp() * d * side).unwrap_or_default();
        let white = |d| { let [r, g, b] = rgb(d); r.min(g).min(b) };
        if (-10..=10).any(|i| {
            let d = f64::from(i) / 10.;
            let [r, g, b] = rgb(d);
            r.min(g) > 140. && r.min(g) - b > 20. && white(d - 0.25) > 160. && white(d + 0.4) < 150.
        }) { paired += 1; }
        if (25..=38).any(|i| {
            let d = f64::from(i) / 10.;
            let v = white(d);
            width / 2. - d >= 2.4 && v > 155. && v > white(d - 0.4).max(white(d + 0.4)) + 20.
        }) { outer += 1; }
    }
    paired >= 10 && outer >= 6
}

pub(crate) fn surveyed_kerbs<'a>(inputs: &'a Inputs, kind: &str) -> Vec<([P; 2], &'a Polygon)> {
    inputs.features.iter().filter_map(|f| match &f.geometry {
        Geometry::Area(p) if f.is("survey:surface", kind) => Some((p.bounds(), p)),
        _ => None,
    }).collect()
}

/// Distance in metres to each surveyed kerb.
pub(crate) fn clearance(kerbs: &[([P; 2], &Polygon)], p: P, along: P, m: f64) -> Option<[f64; 2]> {
    let (_, polygon) = kerbs.iter().find(|(b, s)| geom::overlaps(*b, [p, p]) && s.contains(p))?;
    let ray = [p - along.perp() * 20., p + along.perp() * 20.];
    let mut sides = [f64::INFINITY; 2];
    for ring in &polygon.rings {
        for (i, &a) in ring.iter().enumerate() {
            let Some((s, _)) = crate::index::cross(ray, [a, ring[(i + 1) % ring.len()]]) else { continue };
            let d = (s * 40. - 20.) / m;
            sides[usize::from(d > 0.)] = sides[usize::from(d > 0.)].min(d.abs());
        }
    }
    sides.iter().all(|d| d.is_finite()).then_some(sides)
}

/// A bridge can have two general lanes and a bus lane against them. Its
/// short approach may be split again at each change of tagging. Keep the
/// deck's split as far as the first junction, only while the same bus lane
/// continues and both surveyed kerbs leave room for all three lanes.
fn bus_approaches(net: &mut Network, kerbs: &[([P; 2], &Polygon)]) {
    for i in 0..net.roads.len() {
        let deck = &net.roads[i];
        if deck.structure != Structure::Bridge || deck.oneway || deck.lanes != 3
            || !matches!((deck.forward, deck.left.bus, deck.right.bus), (2, true, false) | (1, false, true)) { continue; }
        for start in [false, true] {
            let (mut previous, mut at_start, mut distance) = (i, start, 0.);
            loop {
                let last = &net.roads[previous];
                let node = if at_start { last.from } else { last.to };
                let arms = &net.arms[&node];
                if arms.len() != 2 || arms[0].away.dot(arms[1].away) > -0.94 { break; }
                let Some(arm) = arms.iter().find(|a| a.road != previous) else { break };
                let road = &net.roads[arm.road];
                let deck = &net.roads[i];
                let bus_left = deck.left.bus ^ (arm.start == start);
                if road.structure != Structure::Ground || road.oneway || road.roundabout || road.unpaved || road.lanes != 2
                    || road.name != deck.name || road.class != deck.class || road.width_evidence != Evidence::Inferred
                    || road.left.bus != bus_left || road.right.bus == bus_left || !road.turns.is_empty() || !road.turns_back.is_empty()
                    || [road.left, road.right].iter().any(|s| s.parking > 0. || s.cycle > 0.) { break; }
                let m = net.frame.metre(road.line[0]);
                let n = geom::length(&road.line);
                distance += n / m;
                if distance > 20. { break; }
                // A side street may widen one side. Limit the width by the
                // nearer kerb, and never exceed the actual bridge width.
                let Some(width) = [0.2, 0.5, 0.8].into_iter().try_fold(deck.width / m, |width, fraction| {
                    let (p, along) = geom::at(&road.line, n * fraction)?;
                    let [a, b] = clearance(kerbs, p, along, m)?;
                    Some(width.min(2. * a.min(b)))
                }) else { break };
                if width < 9. || width < deck.width / m - 2. { break; }
                let link = &mut net.roads[arm.road];
                link.width = width * m;
                link.lanes = 3;
                link.forward = if bus_left { 2 } else { 1 };
                (previous, at_start) = (arm.road, !arm.start);
            }
        }
    }
}

/// A highway way can follow the divider of the through lanes even where
/// an extra lane has opened on one side. Keep the outer driving lanes
/// inside the surveyed carriageway without paving over the median.
fn align_highways(net: &mut Network, kerbs: &[([P; 2], &Polygon)]) {
    for i in 0..net.roads.len() {
        let road = &net.roads[i];
        if road.structure != Structure::Ground || road.lanes < 2 || road.roundabout
            || !matches!(tags::kind(&road.class), "motorway" | "trunk") { continue; }
        let line = &road.line;
        let m = net.frame.metre(line[0]);
        let outer = road.width / m * (0.5 - 0.5 / f64::from(road.lanes));
        let mut stations = vec![0.];
        for w in line.windows(2) { stations.push(stations.last().unwrap() + w[0].distance(w[1])); }
        let length = *stations.last().unwrap();
        if length < 18. * m { continue; }
        let normal = |j: usize| (line[(j + 1).min(line.len() - 1)] - line[j.saturating_sub(1)]).normalize_or_zero().perp();
        let shifts: Vec<_> = line.iter().enumerate().map(|(j, &p)| {
            let [right, left] = clearance(kerbs, p, -normal(j).perp(), m)?;
            if right + left < 2. * outer + 1. || right.min(left) < 0.2 { return None; }
            // Leave the axis alone where both outer lanes already fit.
            let room = (outer + 1.).min((left + right) * 0.5);
            let d = (room - right).max(0.) - (room - left).max(0.);
            Some(d.clamp(-2., 2.))
        }).collect();
        if !shifts.iter().flatten().any(|d| d.abs() > 0.) { continue; }
        let adjusted: Vec<_> = line.iter().enumerate().map(|(j, &p)| {
            // Require corroboration beyond a single narrow point. Ease back
            // to the shared node at each end to keep adjoining ways joined.
            let s = stations[j];
            let a = stations.partition_point(|&t| t < s - 12. * m);
            let b = stations.partition_point(|&t| t <= s + 12. * m);
            let mut offsets: Vec<_> = shifts[a..b].iter().flatten().copied().collect();
            if offsets.len() < 2 { return p; }
            offsets.sort_by(f64::total_cmp);
            let d = (offsets[(offsets.len() - 1) / 2] + offsets[offsets.len() / 2]) / 2.;
            p + normal(j) * d * m * (s.min(length - s) / (8. * m)).min(1.)
        }).collect();
        net.realign(i, &stations, adjusted);
    }
}

/// Untagged widths from surveyed kerbs. Only for roads that
/// are known [`WHOLE`] in every unit.
fn survey(inputs: &Inputs, net: &mut Network) {
    let kerbs = surveyed_kerbs(inputs, "road");
    if kerbs.is_empty() { return; }
    bus_approaches(net, &kerbs);
    let mut wide = vec![];
    for (i, road) in net.roads.iter_mut().enumerate() {
        let m = inputs.frame.metre(road.line[0]);
        let n = geom::length(&road.line) / m;
        if road.width_evidence == Evidence::Mapped || road.structure != Structure::Ground || !(20. ..=WHOLE).contains(&n) { continue; }
        let count = ((n - 14.) / 5.) as usize;
        let mut widths = vec![];
        for k in 0..=count {
            let Some((p, along)) = geom::at(&road.line, (7. + (n - 14.) * k as f64 / count.max(1) as f64) * m) else { continue };
            let Some(sides) = clearance(&kerbs, p, along, m) else { continue };
            // The line should run near the middle, or it isn't this road's.
            if sides[0] + sides[1] < 30. && (sides[0] - sides[1]).abs() < 3. { widths.push(sides[0] + sides[1]); }
        }
        widths.sort_by(f64::total_cmp);
        if widths.len() * 2 <= count { continue; }
        let width = widths[widths.len() / 2];
        let strips = (road.left.parking + road.left.cycle + road.right.parking + road.right.cycle) / m;
        // Width alone could be parking or a junction flare. Check for an
        // omitted lane only on consistently wide, unsplit carriageways.
        if road.lanes == 2 && !road.oneway && !road.name.is_empty() && strips == 0. && !road.left.bus && !road.right.bus
            && road.turns.is_empty() && road.turns_back.is_empty() && (9. ..=13.5).contains(&width)
            && widths.len() >= 7 && widths[widths.len() * 3 / 4] - widths[widths.len() / 4] < 1. {
            wide.push((i, width, m));
        }
        if width - strips >= 2.3 && width / f64::from(road.lanes) >= 2.1 && (width * m / road.width).ln().abs() < 0.7 {
            road.width = width * m;
            road.width_evidence = Evidence::Surveyed;
        }
    }
    align_highways(net, &kerbs);
    // Compare only to pre-existing three-lane roads, never propagate a guess.
    let corrections: Vec<_> = wide.into_iter().filter_map(|(i, width, m)| {
        let r = &net.roads[i];
        let (next, forward) = wider(net, i, width * m)?;
        let side = if next.forward == 2 { &next.right } else { &next.left };
        (next.name == r.name && (side.bus || side.inner_bus) && (1..=2).contains(&forward)
            && next.width_evidence != Evidence::Inferred && (next.width / m - width).abs() < 1.
            && extra_lane(inputs, r, forward, width)).then_some((i, width * m, forward))
    }).collect();
    for (i, width, forward) in corrections {
        let road = &mut net.roads[i];
        road.width = width;
        road.width_evidence = Evidence::Surveyed;
        road.lanes = 3;
        road.forward = forward;
        let side = if forward == 2 { &mut road.right } else { &mut road.left };
        side.inner_bus = true;
    }
}

/// Italian one-way streets with a single lane are lanes between old walls or
/// have room to pass a parked car, and tags don't tell which. The buildings on
/// both sides do. It stays a guess: none of this measures the kerbs.
fn room(inputs: &Inputs, net: &mut Network) {
    /// The norm's least width for such a street, shoulders included.
    const USUAL: f64 = 5.5;
    let wanted: Vec<usize> = (0..net.roads.len()).filter(|&i| {
        let road = &net.roads[i];
        road.oneway && road.lanes == 1 && !road.roundabout && !road.unpaved && road.structure == Structure::Ground && road.width < USUAL
            && road.width_evidence == Evidence::Inferred && matches!(road.class.as_str(), "tertiary" | "unclassified" | "residential")
            && geom::length(&road.line) <= WHOLE * inputs.frame.metre(road.line[0]) && inputs.country_at(road.line[0]) == Country::IT
    }).collect();
    if wanted.is_empty() { return; }
    let walls: Vec<Vec<P>> = inputs.features.iter().filter(|f| tags::set(&f.tags, "building")).filter_map(|f| match &f.geometry {
        Geometry::Area(p) => Some(p.rings.first()?.iter().chain(p.rings[0].first()).copied().collect()),
        _ => None,
    }).collect();
    let index = Index::new(walls.iter().map(|w| &w[..]));
    for i in wanted {
        let road = &mut net.roads[i];
        let n = geom::length(&road.line);
        let m = inputs.frame.metre(road.line[0]);
        let count = (n / m / 5.).ceil() as usize;
        let roomy = (0..count).filter(|&k| {
            let Some((p, along)) = geom::at(&road.line, n * (k as f64 + 0.5) / count as f64) else { return false };
            let clear = [-1., 1.].map(|side| {
                let ray = [p, p + along.perp() * side * 20.];
                index.segments(geom::bounds(&ray)).into_iter().filter_map(|(w, j)| crate::index::cross(ray, [walls[w][j], walls[w][j + 1]]))
                    .map(|(s, _)| s * 20. / m).fold(f64::INFINITY, f64::min)
            });
            // With a metre for walking on each side.
            clear.iter().all(|&c| c > USUAL / 2. + 0.3) && (USUAL + 2. ..40.).contains(&(clear[0] + clear[1]))
        }).count();
        if roomy * 3 >= count * 2 { road.width = USUAL * m; }
    }
}

/// The other half of a dual carriageway to the left of a point: its nearest
/// point, and the gap between the kerbs, like `reach` in true metres.
pub fn opposite(net: &Network, index: &Index, i: usize, p: P, along: P, reach: f64) -> Option<(usize, P, f64)> {
    let (roads, m) = (&net.roads, net.frame.metre(p));
    let road = &roads[i];
    index.near(p, (reach + 8.) * m + road.width / 2.).into_iter().filter_map(|n| {
        let other = &roads[n.line];
        let twin = n.line != i && other.oneway && !other.roundabout && other.structure == road.structure && other.layer == road.layer
            && (other.class == road.class || !road.name.is_empty() && other.name == road.name);
        let gap = (n.distance - (road.width + other.width) / 2.) / m;
        let beside = along.perp_dot(n.at - p) > 0.97 * n.distance && n.along.dot(along) < -0.9;
        (twin && beside && gap < reach).then_some((n.line, n.at, gap))
    }).min_by(|a, b| a.2.total_cmp(&b.2))
}

/// Nobody walks between the halves of a dual carriageway.
fn dual(net: &mut Network, assumed: &[bool]) {
    let index = Index::roads(&net.roads);
    let bare: Vec<usize> = (0..net.roads.len()).filter(|&i| {
        let road = &net.roads[i];
        let n = geom::length(&road.line);
        if !assumed[i] || !road.oneway || road.roundabout || road.left.sidewalk == 0. || n > WHOLE * net.frame.metre(road.line[0]) { return false; }
        let hits = [0.25, 0.5, 0.75].into_iter().filter(|f| {
            geom::at(&road.line, n * f).is_some_and(|(p, along)| opposite(net, &index, i, p, along, 12.).is_some())
        }).count();
        hits >= 2
    }).collect();
    for i in bare { net.roads[i].left.sidewalk = 0.; }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curves_pass_through_their_points() {
        let arc: Vec<P> = (0..7).map(|i| P::from_angle(f64::from(i) * 0.3) * 40.).collect();
        let (line, stations) = smooth(&arc, [None; 2], false);
        for (p, s) in arc.iter().zip(&stations) { assert!(geom::at(&line, *s).unwrap().0.distance(*p) < 1e-6); }
        // Between the ends, where the tangents are known, it is round.
        let middle = geom::slice(&line, stations[1], stations[5]);
        assert!(middle.iter().all(|p| (p.length() - 40.).abs() < 0.05));
        let bend = line.windows(3).map(|w| (w[1] - w[0]).angle_to(w[2] - w[1]).abs()).fold(0., f64::max);
        assert!(bend < 0.12, "{bend}");
    }

    #[test]
    fn corners_and_straights_stay() {
        let (line, _) = smooth(&[P::ZERO, P::new(60., 0.), P::new(60., 60.)], [None; 2], false);
        assert!(line.iter().all(|p| p.x <= 60. + 1e-9 && p.y >= -1e-9));
        assert!(geom::project(&line, P::new(60., 0.)).1 < 1.);
        // A gentle bend at the end of a long straight.
        let (line, _) = smooth(&[P::ZERO, P::new(150., 0.), P::new(158., 2.), P::new(165., 5.)], [None; 2], false);
        assert!(line.iter().filter(|p| p.x < 150.).all(|p| p.y.abs() < 0.36));
    }

    #[test]
    fn the_main_road_goes_through() {
        let arms = [(P::X, 4), (P::new(-1., 0.1).normalize(), 4), (P::Y, 16)];
        assert_eq!(through(&arms), Some((0, 1)));
        assert_eq!(through(&[(P::X, 1), (P::Y, 1)]), Some((0, 1)));
        assert_eq!(through(&[(P::X, 1), (P::Y, 1), (P::new(1., 1.).normalize(), 1)]), None);
    }
}
