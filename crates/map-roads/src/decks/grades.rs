//! A ramp may start in the middle of a viaduct and a bridge can end in
//! another bore. Limit the total grade throughout the connected decks,
//! including the grade of the underlying reference profile.
use super::{interpolate, Chain, Decks, Pass, CLEAR, GRADE, RISE, STEP};
use crate::{grade::{Profile, EDGE}, graph::Network, tags};
use map_core::{geom, Bore, Ground, Structure, MARGIN, P};
use std::collections::{BTreeMap, BTreeSet};

type Point = (usize, usize); // local chain and sample

struct Line<'a> {
    index: usize,
    at: &'a [f64],
    grade: f64,
    bridge: bool,
}

pub(super) struct Group<'a> {
    lines: Vec<Line<'a>>,
    junctions: Vec<Vec<Point>>,
    ties: Vec<(Point, Point, f64)>,
    ends: Vec<Point>,
    // Maximum change in height between each pair of ground connections.
    rises: Vec<(Point, Point, f64)>,
}

/// At a shallow exit the shared asphalt continues for some distance
/// after the graph forks. Bound the height difference between matching
/// sections until the outside edges separate, allowing the usual rise
/// for the longitudinal offset of two samples.
fn shared_pavement(decks: &Decks, lines: &[Line<'_>], junction: &[Point]) -> Vec<(Point, Point, f64)> {
    let mut out = vec![];
    for (idx, &(a, start)) in junction.iter().enumerate() {
        let main = &decks.chains[lines[a].index];
        for &(b, join) in &junction[..idx] {
            let exit = &decks.chains[lines[b].index];
            if lines[a].bridge != lines[b].bridge || a == b || (!main.highway(decks.net) && !exit.highway(decks.net)) { continue; }
            let m = decks.net.frame.metre(main.line[start]);
            let rate = lines[a].grade.max(lines[b].grade);
            for da in [-1isize, 1] {
                for db in [-1isize, 1] {
                    let (mut i, mut j) = (start, join);
                    while let (Some(x), Some(y)) = (i.checked_add_signed(da), j.checked_add_signed(db)) {
                        if x >= main.line.len() || y >= exit.line.len() { break; }
                        let u = (main.line[x] - main.line[i]).normalize_or_zero();
                        let v = (exit.line[y] - exit.line[j]).normalize_or_zero();
                        if u.dot(v) < 0.65 { break; }
                        let left = &decks.net.roads[main.road_at(i.min(x))];
                        let right = &decks.net.roads[exit.road_at(j.min(y))];
                        if left.layer != right.layer { break; }
                        let along = (u + v).normalize();
                        let dx = main.line[x] - exit.line[y];
                        if dx.perp_dot(along).abs() > (left.width + right.width) / 2. + m { break; }
                        if (main.stations[x] - main.stations[start]).abs() > 120. * m { break; }
                        let rise = rate * dx.dot(along).abs() + 0.035;
                        out.push(((a, x), (b, y), rise));
                        if dx.dot(along) <= 0. { i = x; } else { j = y; }
                    }
                }
            }
        }
    }
    out
}

impl Chain {
    pub(super) fn highway(&self, net: &Network) -> bool {
        self.roads.iter().any(|&(i, _)| matches!(tags::kind(&net.roads[i].class), "motorway" | "trunk"))
    }

    fn nodes<'a>(&'a self, net: &'a Network) -> impl Iterator<Item = (u64, usize)> + 'a {
        self.roads.iter().zip(&self.marks).map(|(&(i, forward), marks)| {
            let road = &net.roads[i];
            if forward { (road.from, marks[0]) } else { (road.to, marks[marks.len() - 1]) }
        }).chain([(self.to, self.line.len() - 1)])
    }
}

/// A local bridge or underpass can obstruct the motorway it crosses.
fn affects_highway(decks: &Decks, c: usize) -> bool {
    decks.chains[c].highway(decks.net) || decks.middle.contains(&c) || decks.passes[c].iter().any(|pass| {
        match decks.net.roads.get(pass.line) {
            Some(road) => matches!(tags::kind(&road.class), "motorway" | "trunk"),
            None => decks.chains[pass.line - decks.net.roads.len()].highway(decks.net),
        }
    })
}

/// Only the upper bridge records a crossing. The lower one can still
/// need a grade fit, even if it carries a local road.
fn bridges<'a>(decks: &'a Decks) -> impl Iterator<Item = (usize, &'a Pass, usize)> {
    decks.passes.iter().enumerate().filter(|(c, _)| decks.sign(*c) > 0.).flat_map(move |(c, passes)| {
        passes.iter().filter_map(move |pass| {
            let o = pass.line.checked_sub(decks.net.roads.len())?;
            (decks.chains[c].highway(decks.net) || decks.chains[o].highway(decks.net)).then_some((c, pass, o))
        })
    })
}

/// Only the upper bridge records the crossing. The grade fit and the
/// street cuts must also see it from the lower bridge.
pub(super) fn middle_bridges(decks: &Decks) -> BTreeSet<usize> {
    bridges(decks).map(|(_, _, o)| o).filter(|&o| {
        !decks.chains[o].highway(decks.net) && decks.passes[o].iter().any(|p| p.line < decks.net.roads.len())
    }).collect()
}

/// A ramp and a neighbouring lane can share one bridge for the
/// crossing, even when their ways never meet. Look for overlapping
/// crossings of the same span, on either side of the flyover.
fn neighbouring_ramps(decks: &Decks) -> BTreeSet<(usize, usize)> {
    let mut pairs = BTreeSet::new();
    let mut on = BTreeMap::<_, Vec<(usize, P, f64)>>::new();
    for (c, pass, o) in bridges(decks) {
        for (span, i, half) in [(c, o, pass.half), (o, c, pass.under)] {
            let crossings = on.entry(span).or_default();
            for &(j, at, other) in crossings.iter() {
                if i != j && pass.at.distance(at) <= half + other { pairs.insert((i.min(j), i.max(j))); }
            }
            crossings.push((i, pass.at, half));
        }
    }
    let ramp = |c: usize| decks.chains[c].roads.iter().any(|&(r, _)| {
        matches!(decks.net.roads[r].class.as_str(), "motorway_link" | "trunk_link")
    });
    pairs.retain(|&(a, b)| ramp(a) || ramp(b));
    pairs
}

/// A way split can change the layer. Use both ends of each matching
/// segment and interpolate where the outside edges separate.
fn shared_stations(decks: &Decks, a: usize, b: usize) -> Vec<(f64, f64)> {
    let (source, target) = (&decks.chains[a], &decks.chains[b]);
    let projected = source.line.iter().zip(&source.stations).map(|(&p, &s)| {
        let (t, d) = geom::project(&target.line, p);
        (s, t, d)
    });
    if decks.sign(a) < 0. {
        return projected.filter_map(|(s, t, d)| (d <= 8.).then_some((s, t))).collect();
    }
    let mut out = vec![];
    let projected: Vec<_> = projected.collect();
    for (i, w) in projected.windows(2).enumerate() {
        let [(s0, t0, d0), (s1, t1, d1)] = [w[0], w[1]];
        if t0 == t1 { continue; }
        let middle = (t0 + t1) / 2.;
        let j = target.stations.partition_point(|&at| at < middle).saturating_sub(1).min(target.line.len() - 2);
        let left = &decks.net.roads[source.road_at(i)];
        let right = &decks.net.roads[target.road_at(j)];
        if !left.oneway || !right.oneway || left.layer != right.layer
            || tags::kind(&left.class) != tags::kind(&right.class)
            || !(left.class.ends_with("_link") || right.class.ends_with("_link")) { continue; }
        let u = (source.line[i + 1] - source.line[i]).normalize_or_zero();
        let v = (target.line[j + 1] - target.line[j]).normalize_or_zero();
        if u.dot(v).abs() < 0.94 { continue; }
        let reach = (left.width + right.width) / 2. + 2. * EDGE;
        if d0 <= reach { out.push((s0, t0)); }
        if (d0 <= reach) != (d1 <= reach) {
            let f = (reach - d0) / (d1 - d0);
            out.push((s0 + f * (s1 - s0), t0 + f * (t1 - t0)));
        }
        if d1 <= reach { out.push((s1, t1)); }
    }
    out.dedup();
    out
}

/// Corresponding stations and maximum height difference in metres, by chain.
pub(super) type Floors = BTreeMap<usize, BTreeMap<usize, Vec<(f64, f64, f64)>>>;

/// A portal or a change of grade on one side can lie between two samples on the other.
/// Insert the projected station there so the grade and crossfall bounds
/// work in both directions, including back from a fixed approach.
pub(super) fn align(decks: &mut Decks, shared: &[[usize; 2]]) -> Floors {
    let mut pairs = Floors::new();
    super::viaducts::align(decks, &mut pairs);
    let mut neighbours = neighbouring_ramps(decks);
    if !shared.is_empty() {
        let mut chain = vec![None; decks.net.roads.len()];
        for (i, c) in decks.chains.iter().enumerate() {
            for &(r, _) in &c.roads { chain[r] = Some(i); }
        }
        for &[a, b] in shared {
            let (Some(i), Some(j)) = (chain[a], chain[b]) else { continue };
            if i != j { neighbours.insert((i.min(j), i.max(j))); }
        }
    }
    for (i, j) in neighbours {
        for (u, v) in [(i, j), (j, i)] {
            for (s, t) in shared_stations(decks, u, v) {
                pairs.entry(u).or_default().entry(v).or_default().push((s, t, 0.01));
                pairs.entry(v).or_default().entry(u).or_default().push((t, s, 0.01));
            }
        }
    }
    for (&i, others) in &pairs {
        decks.chains[i].add_stations(others.values().flatten().map(|&(s, _, _)| s));
    }
    pairs
}

/// Stop at actual abutments and mouths. A short secondary road sharing a
/// deck with a motorway exit has to move with the exit at the fork.
pub(super) fn groups<'a>(decks: &'a Decks, profile: &mut Profile, pairs: &Floors) -> Vec<Group<'a>> {
    let net = decks.net;
    let mut at = BTreeMap::<u64, Vec<usize>>::new();
    for (i, c) in decks.chains.iter().enumerate() {
        for (node, _) in c.nodes(net) {
            if !decks.heads.contains(&node) { at.entry(node).or_default().push(i); }
        }
    }
    let mut out = vec![];
    let mut seen = vec![false; decks.chains.len()];
    let below: BTreeSet<_> = bridges(decks).map(|(_, _, o)| o).collect();
    for root in 0..decks.chains.len() {
        if seen[root] || !(below.contains(&root) || affects_highway(decks, root)) { continue; }
        let mut todo = vec![root];
        let mut links = BTreeMap::<_, Vec<Point>>::new();
        let mut lines = vec![];
        let mut heads = vec![];
        while let Some(index) = todo.pop() {
            if std::mem::replace(&mut seen[index], true) { continue; }
            let c = &decks.chains[index];
            if let Some(other) = pairs.get(&index) { todo.extend(other.keys().copied()); }
            for (node, k) in c.nodes(net) {
                let point = (lines.len(), k);
                if let Some(others) = at.get(&node) {
                    if others.len() > 1 {
                        links.entry(node).or_default().push(point);
                        todo.extend(others.iter().filter(|&&o| !seen[o]).copied());
                    }
                } else {
                    heads.push((node, point));
                }
            }
            let bridge = net.roads[c.roads[0].0].structure == Structure::Bridge;
            if bridge && c.highway(net) {
                for pass in &decks.passes[index] {
                    let Some(road) = net.roads.get(pass.line) else { continue };
                    // A ramp can loop under its own mainline and join
                    // the approach farther along, just like a local road.
                    if !matches!(road.class.as_str(), "motorway" | "trunk") {
                        profile.underneath(pass.line, pass.at, pass.under);
                    }
                }
            }
            let grade = if c.highway(net) { GRADE } else { 0.14 };
            lines.push(Line { index, at: &c.stations, grade: grade / net.frame.metre(c.line[0]), bridge });
        }
        let mut ties: Vec<_> = links.values().flat_map(|j| shared_pavement(decks, &lines, j)).collect();
        for (i, a) in lines.iter().enumerate() {
            let Some(others) = pairs.get(&a.index) else { continue };
            for (&pair, stations) in others {
                let Some(j) = lines[..i].iter().position(|b| b.index == pair) else { continue };
                for &(s, t, rise) in stations {
                    let k = decks.chains[a.index].sample(s);
                    let m = decks.chains[pair].sample(t);
                    ties.push(((i, k), (j, m), rise));
                }
            }
        }
        let mut group = Group {
            ties, lines, junctions: links.into_values().collect(), ends: heads.iter().map(|h| h.1).collect(), rises: vec![],
        };
        // Give short spans some room to meet their approaches, including
        // where the path between them passes through a fork. Never grade
        // the terrain beneath the span as though it carried the road.
        for (i, &(node, (c, k))) in heads.iter().enumerate().skip(1) {
            let mut costs = group.empty();
            costs[c][k] = 0.;
            group.spread(&mut costs, 1.);
            for &(other, (p, q)) in &heads[..i] {
                let rise = costs[p][q];
                if rise > 1e-6 {
                    group.rises.push(((c, k), (p, q), rise));
                    if rise <= GRADE * MARGIN { profile.span(node, other, 0.75 * rise); }
                }
            }
        }
        out.push(group);
    }
    profile.crossing_links();
    out
}

/// Signed height of the least favourable part of the crossing street.
fn street(decks: &Decks, ground: &Ground, pass: &Pass, sign: f64) -> f64 {
    if let Some([a, b, c, d]) = pass.footprint {
        // The outside lane can be higher than the centre, especially
        // on the floor of a cut. Include crests inside the overlap.
        let mut top = sign * ground.floor(pass.at);
        for triangle in [[a, c, b], [b, c, d]] {
            ground.cut(triangle, |piece| {
                for &p in piece {
                    if super::on_grid(ground, p) { top = top.max(sign * ground.floor(p)); }
                }
            });
        }
        return top;
    }
    let line = &decks.net.roads[pass.line].line;
    let s = geom::project(line, pass.at).0;
    let length = geom::length(line);
    let side = pass.under.min(24. * decks.net.frame.metre(pass.at));
    [s - side, s + side].into_iter()
        .filter_map(|x| geom::at(line, x.clamp(0., length)))
        .map(|(p, _)| sign * ground.floor(p)).fold(sign * ground.floor(pass.at), f64::max)
}

/// Most demanding height across the width of a deck crossing, in
/// signed heights (positive up for bridges, down for tunnels).
fn stacked(decks: &Decks, levels: &[Vec<f64>], c: usize, pass: &Pass, other: usize) -> f64 {
    let line = &decks.chains[other];
    let at = geom::project(&line.line, pass.at).0;
    let side = pass.under.min(24. * decks.net.frame.metre(pass.at));
    let surface = [at, at - side, at + side].into_iter().map(|s|
        decks.sign(c) * interpolate(&line.stations, &levels[other], s)
    ).fold(f64::NEG_INFINITY, f64::max);
    // Include the underside of a bridge sitting above a tunnel roof.
    let room = if decks.sign(c) < 0. && decks.sign(other) > 0. { decks.bores[c].depth() + 0.9 } else { decks.clearance(c) };
    surface + room
}

/// An exit can join another deck high above its approach. A rise limited
/// relative to that initial grade can leave even the middle of the
/// crossing obstructed. Reserve the absolute clearance before fitting
/// the connected decks, where the junction itself is free to move.
pub(super) fn crossings(
    decks: &Decks, ground: &Ground, common: &mut [Vec<f64>], local: &mut [Vec<f64>],
    ceilings: &mut [Vec<(usize, f64)>], stacks: bool,
) {
    let mut wants = vec![];
    for (c, chain) in decks.chains.iter().enumerate() {
        if !affects_highway(decks, c) { continue; }
        let sign = decks.sign(c);
        for pass in &decks.passes[c] {
            if (pass.line >= decks.net.roads.len()) != stacks { continue; }
            let target = if pass.line < decks.net.roads.len() {
                let surface = street(decks, ground, pass, sign);
                surface + if sign < 0. { decks.bores[c].depth() } else { CLEAR }
            } else {
                stacked(decks, common, c, pass, pass.line - decks.net.roads.len())
            };
            // Include both stations straddling each kerb. Leave a little
            // room for the crossfall between the sampled positions.
            for k in across(chain, pass.station, pass.half) {
                if k == 0 && decks.heads.contains(&chain.from) || k + 1 == chain.stations.len() && decks.heads.contains(&chain.to) { continue; }
                wants.push((c, k, target + 0.12));
            }
        }
    }
    // Read every crossing before changing any heights. A ramp can cross
    // one road on its way up and run beneath another at the same junction.
    for (c, k, target) in wants {
        let sign = decks.sign(c);
        if sign < 0. { ceilings[c].push((k, -target)); }
        for h in [&mut common[c][k], &mut local[c][k]] { *h = sign * target.max(sign * *h); }
    }
}

fn across(chain: &Chain, station: f64, half: f64) -> std::ops::RangeInclusive<usize> {
    let start = chain.stations.partition_point(|&x| x < station - half).saturating_sub(1);
    let end = chain.stations.partition_point(|&x| x <= station + half).min(chain.stations.len() - 1);
    start..=end
}

/// A bridge can run out of rise from its abutment, or a lower ramp
/// can rise as it is fitted to a fork. Reserve the underside of the
/// fitted upper deck and carry the limit along the lower approaches.
pub(super) fn fit(
    decks: &Decks, groups: &[Group<'_>], levels: &mut [Vec<f64>],
    shared: &[Vec<usize>], ceilings: &[Vec<(usize, f64)>],
) {
    for group in groups { group.fit(levels, shared, ceilings); }
    // A ramp lowered under a flyover can itself cross another bridge.
    // Use the layer at the crossing, which can change along a chain.
    let mut layers = BTreeMap::<_, Vec<_>>::new();
    for (c, pass, o) in bridges(decks) {
        let chain = &decks.chains[c];
        let k = chain.stations.partition_point(|&s| s < pass.station).saturating_sub(1).min(chain.line.len() - 2);
        let layer = decks.net.roads[chain.road_at(k)].layer;
        layers.entry(layer).or_default().push((c, pass, o));
    }
    for crossings in layers.into_values().rev() {
        let mut limits = None;
        for (c, pass, o) in crossings {
            let lower = &decks.chains[o];
            let at = geom::project(&lower.line, pass.at).0;
            let cap = limiting_height(&decks.chains[c], &levels[c], pass, 1.) - CLEAR;
            let interval = across(lower, at, pass.under);
            if levels[o][interval.clone()].iter().any(|&z| z > cap) {
                let limits = limits.get_or_insert_with(|| ceilings.to_vec());
                limits[o].extend(interval.map(|k| (k, cap)));
            }
        }
        if let Some(limits) = limits {
            for group in groups {
                if group.lines.iter().any(|l| limits[l.index].len() > ceilings[l.index].len()) {
                    group.fit(levels, shared, &limits);
                }
            }
        }
    }
}

/// The lowest point of a fitted bridge (highest floor of a tunnel)
/// lies at an edge of the crossing or a change of grade inside it.
fn limiting_height(chain: &Chain, levels: &[f64], pass: &Pass, sign: f64) -> f64 {
    let (a, b) = (pass.station - pass.half, pass.station + pass.half);
    let start = chain.stations.partition_point(|&s| s < a);
    let end = chain.stations.partition_point(|&s| s <= b);
    [a, b].into_iter().map(|s| interpolate(&chain.stations, levels, s))
        .chain(levels[start..end].iter().copied())
        .map(|z| sign * z).fold(f64::INFINITY, f64::min)
}

/// A short reach to a portal can put the grade limit in conflict
/// with the clearance constraint. Use the solved heights to lower the
/// surface road below a bridge or the approach to a lower tunnel.
pub(super) fn corrections(decks: &Decks, ground: &Ground, levels: &[Vec<f64>], profile: &Profile, below: bool) -> BTreeMap<usize, f64> {
    let mut cuts = BTreeMap::new();
    for (c, chain) in decks.chains.iter().enumerate() {
        if !affects_highway(decks, c) { continue; }
        let highway = chain.highway(decks.net);
        let middle = decks.middle.contains(&c);
        let sign = decks.sign(c);
        if below && sign > 0. && !middle { continue; }
        for pass in &decks.passes[c] {
            let goal = if let Some(o) = pass.line.checked_sub(decks.net.roads.len()) {
                if sign > 0. { continue; }
                let target = stacked(decks, levels, c, pass, o);
                if below && limiting_height(chain, &levels[c], pass, sign) >= target { continue; }
                -target - 0.12
            } else {
                let road = &decks.net.roads[pass.line];
                if !highway && !middle && !matches!(tags::kind(&road.class), "motorway" | "trunk") { continue; }
                // Deepening a cut that contains an abutment or portal
                // can pull both roads down together.
                let independent = || ground.cuts.iter().find(|cut| cut.contains(pass.at)
                    && !cut.contains(chain.line[0]) && !cut.contains(chain.line[chain.line.len() - 1]));
                if below && independent().is_none() { continue; }
                let surface = street(decks, ground, pass, sign);
                let gap = limiting_height(chain, &levels[c], pass, sign) - surface;
                if sign > 0. {
                    if gap >= CLEAR - 0.2 { continue; }
                    let cutting = independent();
                    for (index, _) in profile.around(pass.line, pass.at) {
                        let depth = profile.fitted_depth(index, ground, cutting) + (CLEAR - gap);
                        let value = cuts.entry(index).or_insert(0f64);
                        *value = value.max(depth);
                    }
                    continue;
                }
                // The street over this tunnel may itself have been cut
                // to pass under an adjacent bridge. Check its final floor.
                let bore = decks.bores[c];
                if gap >= bore.low + Bore::COVER { continue; }
                -surface - bore.depth() - 0.12
            };
            let grade = if highway { GRADE } else { 0.14 };
            let m = decks.net.frame.metre(pass.at);
            for (node, k) in [(chain.from, 0), (chain.to, chain.stations.len() - 1)] {
                let Some(index) = profile.node(node) else { continue };
                let free = (((chain.stations[k] - pass.station).abs() - pass.half) / m - STEP).max(0.);
                let short = levels[c][k] - goal - free * grade;
                if short <= 0.15 || free >= RISE { continue; }
                let depth = profile.depth(index) + short.min(8.);
                let value = cuts.entry(index).or_insert(0f64);
                *value = value.max(depth);
            }
        }
    }
    cuts
}

impl Group<'_> {
    fn empty(&self) -> Vec<Vec<f64>> {
        self.lines.iter().map(|l| vec![f64::INFINITY; l.at.len()]).collect()
    }

    /// Lowest upper bound reachable at each station. Each sweep can cross
    /// one more junction or link between overlapping decks. Negate the heights for the highest lower bound.
    fn spread(&self, z: &mut [Vec<f64>], scale: f64) {
        for _ in 0..=self.junctions.len() + self.ties.len() {
            for (line, values) in self.lines.iter().zip(z.iter_mut()) {
                let rise = |k: usize| scale * line.grade * (line.at[k] - line.at[k - 1]);
                for k in 1..values.len() {
                    values[k] = values[k].min(values[k - 1] + rise(k));
                }
                for k in (1..values.len()).rev() {
                    values[k - 1] = values[k - 1].min(values[k] + rise(k));
                }
            }
            let mut changed = false;
            for junction in &self.junctions {
                let h = junction.iter().map(|&(c, k)| z[c][k]).fold(f64::INFINITY, f64::min);
                for &(c, k) in junction {
                    if h < z[c][k] { z[c][k] = h; changed = true; }
                }
            }
            for &((a, i), (b, j), rise) in &self.ties {
                let step = rise * scale;
                if z[a][i] + step < z[b][j] { z[b][j] = z[a][i] + step; changed = true; }
                else if z[b][j] + step < z[a][i] { z[a][i] = z[b][j] + step; changed = true; }
            }
            if !changed { break; }
        }
    }

    pub(super) fn fit(&self, levels: &mut [Vec<f64>], shared: &[Vec<usize>], ceilings: &[Vec<(usize, f64)>]) {
        let anchors = self.ends.iter().copied().chain(self.lines.iter().enumerate().flat_map(|(c, line)| {
            shared.get(line.index).into_iter().flatten().map(move |&k| (c, k))
        }));
        let height = |(c, k): Point| levels[self.lines[c].index][k];
        // If two fixed approaches are already too steep, distribute
        // that rise over the entire run instead of leaving a step.
        let scale = self.rises.iter().map(|&(a, b, rise)| (height(a) - height(b)).abs() / rise).fold(1., f64::max);
        // Projecting a ramp onto another deck can put a shared sample
        // below the lowest height reachable from a fixed approach. Bound
        // that target before the last sweep can pull the abutment down.
        let limited = !self.ends.is_empty() && self.lines.iter().any(|l| shared.get(l.index).is_some_and(|s| !s.is_empty()));
        let lower = limited.then(|| {
            let mut negated = self.empty();
            for &(c, k) in &self.ends { negated[c][k] = -height((c, k)); }
            self.spread(&mut negated, scale);
            negated
        });
        let height = |(c, k): Point| {
            let target = height((c, k));
            lower.as_ref().map_or(target, |z| target.max(-z[c][k]))
        };
        let mut z = self.empty();
        // A bridge can run straight into a tunnel. Reserve the tunnel
        // headroom before deciding how high to carry that bridge.
        for (c, line) in self.lines.iter().enumerate() {
            for &(k, h) in &ceilings[line.index] { z[c][k] = z[c][k].min(h); }
        }
        for (c, k) in anchors.clone() { z[c][k] = height((c, k)); }
        self.spread(&mut z, scale);

        // Keep the clearance over roads below a bridge wherever the two
        // approaches permit it. Let each crest extend into its neighbours.
        for (line, values) in self.lines.iter().zip(&mut z) {
            if !line.bridge { values.fill(f64::INFINITY); continue; }
            for (v, &h) in values.iter_mut().zip(&levels[line.index]) { *v = -v.min(h); }
        }
        for (c, k) in anchors.clone() { z[c][k] = -height((c, k)); }
        self.spread(&mut z, scale);

        // The resulting bridge heights are fixed. Take tunnels as deep
        // as they need to be within the remaining grade allowance.
        for (line, values) in self.lines.iter().zip(&mut z) {
            for (v, &h) in values.iter_mut().zip(&levels[line.index]) {
                *v = if line.bridge { -*v } else { h.max(-*v) };
            }
        }
        for (c, k) in anchors.clone() { z[c][k] = height((c, k)); }
        self.spread(&mut z, scale);
        for (line, values) in self.lines.iter().zip(z) { levels[line.index] = values; }
    }
}

#[test]
fn a_crest_on_the_cut_floor_can_lie_inside_the_overlapping_lane() {
    use map_core::{Cut, Polygon};
    let inputs = super::tests::roads(&[
        ("highway=motorway lanes=2 width=8 bridge=yes layer=1", &[[-301, -1], [301, -1]]),
        ("highway=primary lanes=2 width=8", &[[150, 3], [-150, 3]]),
    ]);
    let net = crate::graph::build(&inputs);
    let decks = Decks::new(&net, &inputs);
    let pass = decks.passes[0].iter().min_by(|a, b| a.at.x.abs().total_cmp(&b.at.x.abs())).unwrap();
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let strip = Polygon::rectangle([P::new(-30., -1.), P::new(30., 7.)]);
    let peak = Ground::NODES * Ground::NODES / 2;
    ground.cuts.push(Cut::new(0, strip.into(), [(peak, 403.)].into()));
    assert!(ground.floor(pass.at) < 402.);
    assert!((street(&decks, &ground, pass, 1.) - 403.).abs() < 1e-6);
}

#[test]
fn a_shallow_crossing_clears_the_high_kerb_between_stations() {
    let inputs = super::tests::roads(&[
        ("highway=motorway lanes=3 width=12 bridge=yes layer=1", &[[-90, 0], [90, 0]]),
        ("highway=primary lanes=2 width=8", &[[-90, -45], [90, 45]]),
    ]);
    let net = crate::graph::build(&inputs);
    let decks = Decks::new(&net, &inputs);
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    ground.heights[Ground::NODES * Ground::NODES / 2 + 1] = 403.;
    let highest = decks.passes[0].iter().map(|p| street(&decks, &ground, p, 1.)).fold(0., f64::max);
    assert!((highest - 403.).abs() < 1e-6);
}

#[test]
fn the_street_under_a_middle_bridge_clears_the_whole_mapped_slab() {
    use map_core::{Cut, Geometry, Polygon};
    let mut inputs = super::tests::roads(&[
        ("highway=motorway bridge=yes layer=2", &[[-180, 18], [180, 18]]),
        ("highway=tertiary bridge=yes layer=1 lanes=1 width=4", &[[0, -12], [0, 42]]),
        ("highway=primary lanes=2 width=8", &[[-120, 0], [120, 0]]),
        ("man_made=bridge", &[[-10, -13], [10, 43]]),
    ]);
    inputs.features.last_mut().unwrap().geometry = Geometry::Area(Polygon::rectangle([P::new(-10., -13.), P::new(10., 43.)]));
    let net = crate::graph::build(&inputs);
    let decks = Decks::new(&net, &inputs);
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let profile = Profile::new(&net, &inputs, &ground);
    // The crest is beyond the tagged lane and the sidewalk, still
    // underneath the mapped bridge. Only the motorway sees both decks.
    ground.heights[Ground::NODES * Ground::NODES / 2 + 1] = 402.;
    let levels: Vec<_> = decks.chains.iter().map(|c| vec![403.; c.line.len()]).collect();
    let mut common = levels.clone();
    let mut local = levels.clone();
    crossings(&decks, &ground, &mut common, &mut local, &mut vec![vec![]; levels.len()], false);
    let k = decks.chains[0].sample(12.);
    assert!(common[0][k] >= 402. + CLEAR && local[0][k] >= 402. + CLEAR);

    // If the fixed approach keeps the middle deck at 403 m, the
    // street must supply the missing four metres instead.
    let cuts = corrections(&decks, &ground, &levels, &profile, false);
    assert_eq!(cuts.len(), 2);
    assert!(cuts.values().all(|d| (d - 4.).abs() < 1e-6));
    assert!(corrections(&decks, &ground, &levels, &profile, true).is_empty());
    // Only a separate cut can safely be deepened after the refit.
    let strip = Polygon::rectangle([P::new(-30., -5.), P::new(30., 5.)]);
    ground.cuts.push(Cut::new(0, strip.into(), Default::default()));
    assert_eq!(corrections(&decks, &ground, &levels, &profile, true), cuts);
}

#[test]
fn a_bridge_cut_starts_at_the_fitted_floor_only_between_the_abutments() {
    use map_core::{Cut, Polygon};
    let inputs = super::tests::roads(&[
        ("highway=residential", &[[-150, 0], [-20, 0]]),
        ("highway=residential bridge=yes layer=1", &[[-20, 0], [20, 0]]),
        ("highway=residential", &[[20, 0], [150, 0]]),
        ("highway=motorway lanes=3", &[[0, -150], [0, 150]]),
    ]);
    let net = crate::graph::build(&inputs);
    let decks = Decks::new(&net, &inputs);
    let bare = Ground::new(&inputs.frame, &inputs.terrain);
    let mut profile = Profile::new(&net, &inputs, &bare);
    let crossing = &decks.passes[0][0];
    profile.cut(&profile.around(crossing.line, crossing.at), 1., super::LANDING);
    let levels = vec![vec![400.; decks.chains[0].stations.len()]];

    // A one metre request, but the fitted lane is four metres below
    // its original profile. Raising the bank must not deepen the cut.
    // Only a cut clear of both ends can use the extra depth.
    for (right, bank, base) in [(7., 400., 4.), (7., 404., 4.), (21., 400., 1.)] {
        let mut ground = bare.clone();
        let strip = Polygon::rectangle([P::new(-7., -30.), P::new(right, 30.)]);
        let heights = ground.heights.iter().enumerate().map(|(i, h)| (i, h - 4.)).collect();
        ground.heights.fill(bank);
        ground.cuts.push(Cut::new(0, strip.into(), heights));
        let cuts = corrections(&decks, &ground, &levels, &profile, false);
        assert_eq!(cuts.len(), 2);
        assert!(cuts.values().all(|z| (z - base - (CLEAR - 4.)).abs() < 1e-6));
    }
}

#[test]
fn shared_ramp_pavement_cannot_lower_a_fixed_abutment() {
    let group = Group {
        lines: vec![Line { index: 0, at: &[0., 4., 8., 12.], grade: 0.1, bridge: true }],
        junctions: vec![], ties: vec![],
        ends: vec![(0, 0), (0, 3)], rises: vec![((0, 0), (0, 3), 1.2)],
    };
    // The height projected from the other deck is too low to reach
    // from the approach in the four metres available.
    for (k, mut heights) in [(1, vec![400., 399.45, 399.3, 399.]), (2, vec![399., 399.3, 399.45, 400.])] {
        let ends = [heights[0], heights[3]];
        group.fit(std::slice::from_mut(&mut heights), &[vec![k]], &[vec![]]);
        assert_eq!([heights[0], heights[3]], ends);
        assert!(heights.windows(2).all(|w| (w[0] - w[1]).abs() <= 0.40001));
    }
}
