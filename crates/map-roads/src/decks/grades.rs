//! A ramp may start in the middle of a viaduct and a bridge can end in
//! another bore. Limit the total grade throughout the connected decks,
//! including the grade of the underlying reference profile.
use super::{Chain, Decks, CLEAR, GRADE};
use crate::{grade::Profile, graph::Network, tags};
use map_core::{geom, Ground, Structure, MARGIN};
use std::collections::BTreeMap;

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
    ends: Vec<Point>,
    // Maximum change in height between each pair of ground connections.
    rises: Vec<(Point, Point, f64)>,
}

impl Chain {
    fn highway(&self, net: &Network) -> bool {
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
    decks.chains[c].highway(decks.net) || decks.passes[c].iter().any(|pass| {
        decks.net.roads.get(pass.line).is_some_and(|r| matches!(tags::kind(&r.class), "motorway" | "trunk"))
    })
}

/// Stop at actual abutments and mouths. A short secondary road sharing a
/// deck with a motorway exit has to move with the exit at the fork.
pub(super) fn groups<'a>(decks: &'a Decks, profile: &mut Profile) -> Vec<Group<'a>> {
    let net = decks.net;
    let mut at = BTreeMap::<u64, Vec<usize>>::new();
    for (i, c) in decks.chains.iter().enumerate() {
        for (node, _) in c.nodes(net) {
            if !decks.heads.contains(&node) { at.entry(node).or_default().push(i); }
        }
    }
    let mut out = vec![];
    let mut seen = vec![false; decks.chains.len()];
    for root in 0..decks.chains.len() {
        if seen[root] || !affects_highway(decks, root) { continue; }
        let mut todo = vec![root];
        let mut links = BTreeMap::<_, Vec<Point>>::new();
        let mut lines = vec![];
        let mut heads = vec![];
        while let Some(index) = todo.pop() {
            if std::mem::replace(&mut seen[index], true) { continue; }
            let c = &decks.chains[index];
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
            let grade = if c.highway(net) { GRADE } else { 0.14 };
            lines.push(Line { index, at: &c.stations, grade: grade / net.frame.metre(c.line[0]), bridge });
        }
        let mut group = Group {
            lines, junctions: links.into_values().collect(), ends: heads.iter().map(|h| h.1).collect(), rises: vec![],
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
    out
}

/// An exit can join another deck high above its approach. A rise limited
/// relative to that initial grade can leave even the middle of the
/// crossing obstructed. Reserve the absolute clearance before fitting
/// the connected decks, where the junction itself is free to move.
pub(super) fn crossings(decks: &Decks, ground: &Ground, common: &mut [Vec<f64>], local: &mut [Vec<f64>]) {
    for (c, chain) in decks.chains.iter().enumerate() {
        if !affects_highway(decks, c) { continue; }
        let sign = decks.sign(c);
        let clearance = if sign < 0. { decks.bores[c].depth() } else { CLEAR };
        let last = chain.stations.len() - 1;
        for pass in &decks.passes[c] {
            let Some(road) = decks.net.roads.get(pass.line) else { continue };
            let s = geom::project(&road.line, pass.at).0;
            let length = geom::length(&road.line);
            let side = pass.under.min(24. * decks.net.frame.metre(pass.at));
            let surface = [s - side, s + side].into_iter()
                .filter_map(|x| geom::at(&road.line, x.clamp(0., length)))
                .map(|(p, _)| sign * ground.floor(p)).fold(sign * ground.floor(pass.at), f64::max);
            // Include both stations straddling each kerb. Leave a little
            // room for the crossfall between the sampled positions.
            let target = surface + clearance + 0.12;
            let start = chain.stations.partition_point(|&x| x < pass.station - pass.half).saturating_sub(1);
            let end = chain.stations.partition_point(|&x| x <= pass.station + pass.half).min(last);
            for k in start..=end {
                if k == 0 && decks.heads.contains(&chain.from) || k == last && decks.heads.contains(&chain.to) { continue; }
                for h in [&mut common[c][k], &mut local[c][k]] { *h = sign * target.max(sign * *h); }
            }
        }
    }
}

impl Group<'_> {
    fn empty(&self) -> Vec<Vec<f64>> {
        self.lines.iter().map(|l| vec![f64::INFINITY; l.at.len()]).collect()
    }

    /// Lowest upper bound reachable at each station. Each sweep crosses
    /// one more junction. Negate the heights for the highest lower bound.
    fn spread(&self, z: &mut [Vec<f64>], scale: f64) {
        for _ in 0..=self.junctions.len() {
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
            if !changed { break; }
        }
    }

    pub(super) fn fit(&self, levels: &mut [Vec<f64>], shared: &[Vec<usize>]) {
        let anchors = self.ends.iter().copied().chain(self.lines.iter().enumerate().flat_map(|(c, line)| {
            shared.get(line.index).into_iter().flatten().map(move |&k| (c, k))
        }));
        let height = |(c, k): Point| levels[self.lines[c].index][k];
        // If two fixed approaches are already too steep, distribute
        // that rise over the entire run instead of leaving a step.
        let scale = self.rises.iter().map(|&(a, b, rise)| (height(a) - height(b)).abs() / rise).fold(1., f64::max);
        let mut z = self.empty();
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
