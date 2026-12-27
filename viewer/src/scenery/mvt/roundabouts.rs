//! Neither map has a roundabout flag, and both leave the ring two-way where
//! OSM implies the direction. Rings are drawn with their traffic, so follow the
//! lines keeping to one side: a round island leads back to the start.
use crate::scenery::details::{Class, Road};
use std::collections::{HashMap, HashSet};

const MIN_LENGTH: f32 = 20.;
const MAX_LENGTH: f32 = 380.;
/// 4πA/P²: 1 for a circle, 0.79 for a square block.
const ROUND: f32 = 0.82;
/// Two-way rings must be smaller, rounder and have two arms: not a loop
/// at the end of a street or a crescent around a green.
const IMPLIED_LENGTH: f32 = 260.;
const IMPLIED_ROUND: f32 = 0.88;
const MAX_EDGES: usize = 128;
/// Sharpest turn away from the island.
const AWAY: f32 = 0.6;
/// Give up on a road that stays straight: metres, then radians per metre.
const STRAIGHT: (f32, f32) = (60., 0.006);

/// A road and one of its pieces.
pub type Edge = (usize, usize);
type Node = (i32, i32);

struct Graph<'a> {
    roads: &'a [Road],
    out: HashMap<Node, Vec<Edge>>,
    arrivals: HashMap<Node, usize>,
}

fn node(p: [f32; 2]) -> Node {
    ((p[0] * 32768.).round() as i32, (p[1] * 32768.).round() as i32)
}

impl Graph<'_> {
    fn ends(&self, e: Edge) -> [[f32; 2]; 2] {
        [self.roads[e.0].line[e.1], self.roads[e.0].line[e.1 + 1]]
    }

    fn junction(&self, n: Node) -> bool {
        self.out.get(&n).map_or(0, Vec::len) + self.arrivals.get(&n).copied().unwrap_or(0) > 2
    }

    /// The loop through `start` around an island on `side` (−1 left, 1 right).
    fn trace(&self, start: Edge, side: f32, width: f32) -> Option<Vec<Edge>> {
        let [home, mut at] = self.ends(start);
        let (mut path, mut edge) = (vec![start], start);
        let d = |[a, b]: [[f32; 2]; 2]| [b[0] - a[0], b[1] - a[1]];
        let cross = |a: [f32; 2], b: [f32; 2]| a[0] * b[1] - a[1] * b[0];
        let (mut length, mut area, mut turned) = (0., 0., 0.);
        loop {
            let step = d(self.ends(edge));
            length += step[0].hypot(step[1]) * width;
            let from = self.ends(edge)[0];
            area += cross([from[0] - home[0], from[1] - home[1]], [at[0] - home[0], at[1] - home[1]]) * 0.5 * width * width;
            if length > MAX_LENGTH || turned < (length - STRAIGHT.0) * STRAIGHT.1 || path.len() > MAX_EDGES { return None; }
            if node(at) == node(home) { break; }
            let turn = |e: Edge| {
                let n = d(self.ends(e));
                // v points down: positive turns right.
                cross(step, n).atan2(step[0] * n[0] + step[1] * n[1]) * side
            };
            let (best, next) = self.out.get(&node(at))?.iter().map(|&e| (turn(e), e))
                .filter(|t| t.0 < 2.6).max_by(|a, b| a.0.total_cmp(&b.0))?;
            // One class all round, unlike traffic circling a station square.
            if best < -AWAY || self.roads[next.0].class != self.roads[start.0].class || path.contains(&next) { return None; }
            turned += best;
            path.push(next);
            edge = next;
            at = self.ends(next)[1];
        }
        let round = 4. * std::f32::consts::PI * area * side / (length * length);
        let arms = || path.iter().filter(|&&e| self.junction(node(self.ends(e)[0]))).count();
        let ring = path.iter().all(|e| self.roads[e.0].oneway) || (length <= IMPLIED_LENGTH && round >= IMPLIED_ROUND && arms() > 1);
        (ring && length >= MIN_LENGTH && round >= ROUND).then_some(path)
    }
}

/// Marks circulating roads, cutting lines that also carry an entry or exit.
pub fn mark(roads: Vec<Road>, width: f32) -> Vec<Road> {
    let found = loops(&roads, width);
    cut(roads, found.into_iter().flatten())
}

/// The way around each island.
pub fn loops(roads: &[Road], width: f32) -> Vec<Vec<Edge>> {
    let candidate = |r: &Road| r.class > Class::Service;
    let mut graph = Graph { roads, out: HashMap::new(), arrivals: HashMap::new() };
    for (i, r) in roads.iter().enumerate().filter(|(_, r)| candidate(r)) {
        for (j, w) in r.line.windows(2).enumerate() {
            if node(w[0]) == node(w[1]) { continue; }
            graph.out.entry(node(w[0])).or_default().push((i, j));
            *graph.arrivals.entry(node(w[1])).or_default() += 1;
        }
    }
    let (mut found, mut used) = (vec![], HashSet::new());
    for (i, r) in roads.iter().enumerate().filter(|(_, r)| candidate(r)) {
        for (j, w) in r.line.windows(2).enumerate() {
            let from = node(w[0]);
            // Every loop has a line start or a junction.
            if j > 0 && !graph.junction(from) { continue; }
            if node(w[1]) == from || used.contains(&(i, j)) { continue; }
            let Some(path) = [-1., 1.].into_iter().find_map(|side| graph.trace((i, j), side, width)) else { continue };
            used.extend(path.iter().copied());
            found.push(path);
        }
    }
    found
}

/// Cuts the pieces of rings out of their roads and marks them.
pub fn cut(roads: Vec<Road>, rings: impl Iterator<Item = Edge>) -> Vec<Road> {
    let mut marks: HashMap<usize, Vec<bool>> = HashMap::new();
    for (road, edge) in rings {
        marks.entry(road).or_insert_with(|| vec![false; roads[road].line.len() - 1])[edge] = true;
    }
    let mut out = Vec::with_capacity(roads.len());
    for (i, road) in roads.into_iter().enumerate() {
        let Some(marks) = marks.get(&i) else {
            out.push(road);
            continue;
        };
        let mut start = 0;
        for run in marks.chunk_by(|a, b| a == b) {
            out.push(Road { line: road.line[start..=start + run.len()].to_vec(), roundabout: road.roundabout || run[0], oneway: road.oneway || run[0], ..road });
            start += run.len();
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn road(line: Vec<[f32; 2]>) -> Road {
        Road { line, class: Class::Tertiary, width: 0., oneway: true, link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false }
    }

    /// Anticlockwise seen from above, 15 m radius on a 1 km tile.
    fn arc(from: usize, to: usize) -> Vec<[f32; 2]> {
        (from..=to).map(|i| {
            let a = (i % 16) as f32 / 16. * std::f32::consts::TAU;
            [0.5 + 0.015 * a.cos(), 0.5 - 0.015 * a.sin()]
        }).collect()
    }

    #[test]
    fn finds_the_loop_across_segments_and_leaves_its_arms() {
        let mut leaving = arc(6, 16);
        leaving.push([0.56, 0.5]);
        let entry = road(vec![[0.5, 0.42], arc(4, 4)[0]]);
        // The last arc closes the ring; the second also drives off it.
        let roads = vec![road(arc(0, 6)), road(leaving), entry];
        let marked = mark(roads, 1000.);
        let ring: usize = marked.iter().filter(|r| r.roundabout).map(|r| r.line.len() - 1).sum();
        assert_eq!(ring, 16);
        assert_eq!(marked.iter().filter(|r| !r.roundabout).count(), 2);
    }

    #[test]
    fn city_blocks_and_turning_loops_are_no_roundabouts() {
        let block = road(vec![[0.5, 0.5], [0.55, 0.5], [0.55, 0.55], [0.5, 0.55], [0.5, 0.5]]);
        let mut ring = road(arc(0, 16));
        ring.oneway = false;
        let arm = |i| road(vec![arc(i, i)[0], arc(i, i)[0].map(|v| 0.5 + (v - 0.5) * 4.)]);
        assert!(mark(vec![block, ring.clone(), arm(0)], 1000.).iter().all(|r| !r.roundabout));
        // OSM implies the direction once streets meet around it.
        let marked = mark(vec![ring, arm(0), arm(6)], 1000.);
        assert_eq!(marked.iter().map(|r| r.roundabout && r.oneway).collect::<Vec<_>>(), [true, false, false]);
        assert!(mark(vec![road(arc(0, 16))], 1000.)[0].roundabout);
        assert!(!mark(vec![road(arc(0, 16))], 10_000.)[0].roundabout);
    }
}
