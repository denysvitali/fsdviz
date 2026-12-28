//! Inferred paint follows a carriageway through way boundaries. A link has
//! its own chain, even where it shares a node with the main carriageway.
use crate::{junctions::Junctions, lines::{self, Line, Run}, track::Track};
use map_core::{Country, Marking, Road, P};
use std::collections::BTreeMap;

struct Piece {
    length: f64,
    neighbour: [Option<usize>; 2],
    origin: Option<f64>,
    // Left and right offsets, and their adjustments at either end.
    edges: [f64; 2],
    adjust: [[f64; 2]; 2],
    gaps: [Vec<[f64; 2]>; 2],
}

impl Piece {
    fn edge(&self, side: usize, s: f64) -> f64 {
        let taper = (self.length / 2.).min(12.);
        self.edges[side] + self.adjust[0][side] * (1. - s / taper).max(0.)
            + self.adjust[1][side] * (1. - (self.length - s) / taper).max(0.)
    }
}

pub struct Network(BTreeMap<usize, Piece>);

impl Network {
    pub fn new(roads: &[Road], countries: &[Country], junctions: &Junctions, tracks: &mut [Option<Track>]) -> Self {
        let mut net = Self(BTreeMap::new());
        for (i, road) in roads.iter().enumerate() {
            if countries[i] != Country::CH || road.unpaved || !road.oneway || road.roundabout || !matches!(road.class.as_str(), "motorway" | "motorway_link") { continue; }
            let Some(track) = &tracks[i] else { continue };
            let borders = lines::borders(road);
            if borders[0] - borders[1] < 2. { continue; }
            let edges = lines::edges(road, &borders);
            net.0.insert(i, Piece { length: track.length(), neighbour: [None; 2], origin: None, edges, adjust: [[0.; 2]; 2], gaps: Default::default() });
        }
        if net.0.is_empty() { return net; }
        let mut ramps = vec![];
        for arms in junctions.arms.values() {
            if !(2..=3).contains(&arms.len()) || arms.iter().any(|&(i, start)| !net.0.contains_key(&i) || junctions.cuts[i][usize::from(!start)] > 0.) { continue; }
            let through: Vec<_> = arms.iter().copied().filter(|&(i, _)| arms.len() == 2 || roads[i].class == "motorway").collect();
            let (a, b) = match through[..] {
                [(a, false), (b, true)] | [(b, true), (a, false)] => (a, b),
                _ => continue,
            };
            if roads[a].class != roads[b].class { continue; }
            let Ok([Some(before), Some(after)]) = tracks.get_disjoint_mut([a, b]).map(|pair| pair.map(Option::as_mut)) else { continue };
            if !before.join(after) { continue; }
            for (i, j, end) in [(a, b, 1), (b, a, 0)] {
                let other = net.0[&j].edges;
                let piece = net.0.get_mut(&i).unwrap();
                piece.neighbour[end] = Some(j);
                // Taper the wider shoulder to the narrower pavement.
                for (side, offset) in other.into_iter().enumerate() {
                    let delta = offset - piece.edges[side];
                    if offset.abs() < piece.edges[side].abs() && delta.abs() < 2. { piece.adjust[end][side] = delta; }
                }
            }
            if let Some(&(link, start)) = arms.iter().find(|&&(i, _)| i != a && i != b) {
                if roads[link].lanes == 1 { ramps.push((if start { b } else { a }, link, start)); }
            }
        }
        // Walk chains once, then any closed loops from a stable node.
        let mut order: Vec<_> = net.0.keys().copied().collect();
        order.sort_by_key(|&i| (net.0[&i].neighbour[0].is_some(), roads[i].from));
        for mut i in order {
            let mut distance = 0.;
            while let Some(piece) = net.0.get_mut(&i).filter(|p| p.origin.is_none()) {
                piece.origin = Some(distance);
                distance += piece.length;
                let Some(next) = piece.neighbour[1] else { break };
                i = next;
            }
        }
        for (main, link, start) in ramps { net.open_ramp(tracks, main, link, start); }
        net
    }

    pub fn origin(&self, i: usize) -> Option<f64> {
        self.0.get(&i)?.origin
    }

    pub fn offset(&self, i: usize, line: &Line, s: f64) -> f64 {
        if line.kind != Marking::Edge { return line.left; }
        self.0.get(&i).map_or(line.left, |p| p.edge(usize::from(line.left < 0.), s))
    }

    pub fn trim(&self, i: usize, line: &Line, runs: &mut Vec<Run>) {
        if line.kind != Marking::Edge { return; }
        let Some(piece) = self.0.get(&i) else { return };
        for &[a, b] in &piece.gaps[usize::from(line.left < 0.)] {
            let mut kept = vec![];
            for run in runs.drain(..) {
                if run.from < a { kept.push(Run { to: run.to.min(a), ..run }); }
                if run.to > b { kept.push(Run { from: run.from.max(b), ..run }); }
            }
            *runs = kept;
        }
    }

    /// Follow both edges away from a merge or divergence, including across
    /// short pieces. Distances increase away from the node for either flow.
    fn trace(&self, tracks: &[Option<Track>], mut i: usize, start: bool, side: usize) -> Vec<(f64, P)> {
        let first = i;
        let mut points = vec![];
        let mut d = 0.;
        while d < 120. {
            let piece = &self.0[&i];
            let track = tracks[i].as_ref().unwrap();
            let length = piece.length.min(120. - d);
            let steps = (length / 2.).ceil();
            for k in 0..=steps as usize {
                let along = length * k as f64 / steps;
                let s = if start { along } else { piece.length - along };
                points.push((d + along, track.at(s, piece.edge(side, s))));
            }
            d += length;
            let Some(next) = piece.neighbour[usize::from(start)] else { break };
            if next == first { break; }
            i = next;
        }
        points
    }

    fn gap(&mut self, mut i: usize, start: bool, side: usize, from: f64, to: f64) {
        let mut d = 0.;
        while d < to {
            let piece = self.0.get_mut(&i).unwrap();
            let a = (from - d).max(0.);
            let b = (to - d).min(piece.length);
            if a < b {
                piece.gaps[side].push(if start { [a, b] } else { [piece.length - b, piece.length - a] });
            }
            d += piece.length;
            let Some(next) = piece.neighbour[usize::from(start)] else { break };
            i = next;
        }
    }

    /// Open only the side crossed by both ramp edges. Stop each ramp edge
    /// at its own intersection so neither stripe runs through traffic.
    fn open_ramp(&mut self, tracks: &[Option<Track>], main: usize, link: usize, start: bool) {
        let [left, right] = [0, 1].map(|side| self.trace(tracks, link, start, side));
        for side in 0..2 {
            let edge = self.trace(tracks, main, start, side);
            if let (Some((a, l)), Some((b, r))) = (cross(&edge, &left), cross(&edge, &right)) {
                self.gap(main, start, side, a.min(b), a.max(b));
                self.gap(link, start, 0, 0., l);
                self.gap(link, start, 1, 0., r);
                break;
            }
        }
    }
}

/// Distances along two sampled edges at their first intersection.
fn cross(main: &[(f64, P)], ramp: &[(f64, P)]) -> Option<(f64, f64)> {
    for a in main.windows(2) {
        let u = a[1].1 - a[0].1;
        for b in ramp.windows(2) {
            let v = b[1].1 - b[0].1;
            let det = u.perp_dot(v);
            if det.abs() < 1e-8 { continue; }
            let delta = b[0].1 - a[0].1;
            let (t, s) = (delta.perp_dot(v) / det, delta.perp_dot(u) / det);
            if (0. ..=1.).contains(&t) && (0. ..=1.).contains(&s) {
                return Some((a[0].0 + t * (a[1].0 - a[0].0), b[0].0 + s * (b[1].0 - b[0].0)));
            }
        }
    }
    None
}
