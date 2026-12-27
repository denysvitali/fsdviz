//! One tile's drivable roads as smooth centrelines. Roads are stitched
//! where only the way was split, small one-way loops become true circles,
//! driveways reach their street and coarse bends become splines. Independent
//! of the car, so it is built once per tile and never shifts while driving.
use super::junctions::{self, Junction};
use super::strokes::{self, Index, Stroke, Style, BESIDE};
use crate::analysis::crossings::Zebra;
use crate::analysis::geometry::length;
use crate::scenery::details::{Class, Crossing, Road};
use crate::scenery::mvt::ground::Areas;
use crate::scenery::region::Region;
use crate::render::layers::underpass::Decks;
use glam::Vec2;
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};

const MAX_WAYS: usize = 3000;
const MAX_POINTS: usize = 32 * 1024;
/// Shared nodes differ by at most the tile grid (0.4 m) once clipped.
const TOUCH: f32 = 0.5;

#[derive(Clone, Debug)]
pub struct Way {
    pub line: Vec<Vec2>,
    pub half: f32,
    pub class: Class,
    pub oneway: bool,
    pub link: bool,
    pub structure: bool,
    /// The circle each end meets.
    pub rings: [Option<usize>; 2],
    /// The circle this way is.
    pub ring: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ring {
    pub centre: Vec2,
    pub radius: f32,
    pub half: f32,
    /// Counterclockwise from above: right-hand traffic.
    pub left: bool,
}

#[derive(Default)]
pub struct Network {
    pub ways: Vec<Way>,
    pub rings: Vec<Ring>,
    pub strokes: Vec<Stroke>,
    /// Regional paint bounds in tile metres, min then max. Empty on fallback.
    pub region: [f32; 4],
    pub zebras: Vec<Zebra>,
    /// Traffic islands at crossings.
    pub refuges: Vec<strokes::Refuge>,
    pub junctions: Vec<Junction>,
}

/// The usual half width of a two-way residential street, metres.
pub const RESIDENTIAL: f32 = 3.1;

/// Half the paved width: mapped, or usual for the class.
pub fn half(r: &Road) -> f32 {
    if (2.5..=30.).contains(&r.width) {
        return (r.width * 0.5).max(1.6);
    }
    let single = r.oneway || r.link;
    match r.class {
        _ if r.roundabout => 3.3,
        Class::Motorway if !r.link => 5.6,
        Class::Trunk if !r.link => 5.,
        Class::Motorway | Class::Trunk => 2.8,
        Class::Primary | Class::Secondary if !single => 4.5,
        // A divided arterial ordinarily has two through lanes or a
        // traffic lane and parking. Slip roads keep the narrow fallback.
        Class::Primary if !r.link => 3.9,
        Class::Secondary if !r.link => 3.35,
        Class::Tertiary if !single => 3.6,
        Class::Unclassified if !single => 3.2,
        Class::Residential if !single => RESIDENTIAL,
        Class::Service => 2.1,
        Class::Living => 2.7,
        _ => 2.5,
    }
}

/// Directions leaving vertex `i` of a line.
pub(super) fn exits(line: &[Vec2], i: usize) -> impl Iterator<Item = Vec2> + '_ {
    let next = (i + 1 < line.len()).then_some(i + 1);
    [i.checked_sub(1), next].into_iter().flatten().map(move |j| (line[j] - line[i]).normalize_or_zero())
}

pub(super) type Cell = [i32; 2];

/// Things by the cell they lie in. A cell is asked for at every step along a
/// road: the standard hash costs more than what is found there.
pub(super) type Cells<T> = HashMap<Cell, T, std::hash::BuildHasherDefault<Mix>>;

#[derive(Default)]
pub(super) struct Mix(u32);

impl std::hash::Hasher for Mix {
    fn finish(&self) -> u64 {
        // The table takes its bits from either end.
        u64::from(self.0) << 32 | u64::from(self.0 ^ self.0 >> 15)
    }

    fn write(&mut self, bytes: &[u8]) {
        for &word in bytes.as_chunks::<4>().0 {
            self.0 = (self.0.rotate_left(5) ^ u32::from_le_bytes(word)).wrapping_mul(0x9e37_79b1);
        }
    }

    /// The length of a cell.
    fn write_usize(&mut self, _: usize) {}
}

pub(super) fn cell(p: Vec2, size: f32) -> Cell {
    (p / size).floor().to_array().map(|v| v as i32)
}

/// Vertices shared between ways.
pub(super) struct Nodes {
    cells: Cells<Vec<u32>>,
    at: Vec<Vec2>,
    /// (way, vertex) at each node.
    pub arms: Vec<Vec<(usize, usize)>>,
}

impl Nodes {
    pub fn of(ways: &[Way]) -> Self {
        let mut nodes = Nodes { cells: Default::default(), at: vec![], arms: vec![] };
        for (w, way) in ways.iter().enumerate() {
            for (i, &p) in way.line.iter().enumerate() {
                let id = nodes.find(p).unwrap_or_else(|| {
                    nodes.at.push(p);
                    nodes.arms.push(vec![]);
                    let id = nodes.at.len() - 1;
                    nodes.cells.entry(cell(p, 1.)).or_default().push(id as u32);
                    id
                });
                nodes.arms[id].push((w, i));
            }
        }
        nodes
    }

    pub fn find(&self, p: Vec2) -> Option<usize> {
        let [x, y] = cell(p, 1.);
        (0..9).filter_map(|k| self.cells.get(&[x + k % 3 - 1, y + k / 3 - 1])).flatten()
            .map(|&id| (id as usize, self.at[id as usize].distance_squared(p)))
            .filter(|n| n.1 < TOUCH * TOUCH)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|n| n.0)
    }

    pub fn arms_at(&self, p: Vec2) -> &[(usize, usize)] {
        self.find(p).map_or(&[], |id| &self.arms[id])
    }
}

fn ways(roads: impl Iterator<Item = Road>) -> Vec<Way> {
    let mut budget = MAX_POINTS;
    roads
        .filter(|r| r.class >= Class::Service && !r.unpaved)
        .filter_map(|r| {
            let mut line: Vec<Vec2> = r.line.iter().map(|&p| Vec2::from(p)).filter(|p| p.is_finite()).collect();
            line.dedup_by(|a, b| a.distance_squared(*b) < 0.01);
            budget = budget.checked_sub(line.len()).filter(|_| line.len() >= 2)?;
            Some(Way { half: half(&r), line, class: r.class, oneway: r.oneway || r.roundabout, link: r.link, structure: r.structure, rings: [None; 2], ring: None })
        })
        .take(MAX_WAYS)
        .collect()
}

/// Centre and radius of a loop, if it is round.
fn fit(points: &[Vec2]) -> Option<Ring> {
    let total = length(points);
    if !(22. ..=260.).contains(&total) {
        return None;
    }
    // Weigh by length: vertices cluster where the exits are.
    let pieces = || points.windows(2).map(|w| ((w[0] + w[1]) * 0.5, w[0].distance(w[1]) / total));
    let mut centre = pieces().map(|(p, w)| p * w).sum::<Vec2>();
    let radius = pieces().map(|(p, w)| p.distance(centre) * w).sum::<f32>();
    let area: f32 = points.windows(2).map(|w| (w[0] - centre).perp_dot(w[1] - centre)).sum();
    // Sparse chords pull the mean inside the circle.
    let radius = radius.max((area.abs() / TAU).sqrt());
    centre = if centre.is_finite() { centre } else { return None };
    let round = points.iter().all(|p| (p.distance(centre) - radius).abs() < (0.15 * radius).max(1.));
    (round && area.abs() > 2. * radius * radius).then_some(Ring { centre, radius, half: 0., left: area > 0. })
}

/// Follows one-way roads out of `start`, always turning the same way.
fn walk(ways: &[Way], nodes: &Nodes, start: usize, sense: f32) -> Option<Vec<usize>> {
    let home = ways[start].line[0];
    let mut path = vec![start];
    let mut total = length(&ways[start].line);
    loop {
        let line = &ways[*path.last()?].line;
        let end = *line.last()?;
        if end.distance(home) < TOUCH {
            return Some(path);
        }
        let heading = (end - line[line.len() - 2]).normalize_or_zero();
        let turn = |w: usize| {
            let out = (ways[w].line[1] - ways[w].line[0]).normalize_or_zero();
            sense * heading.perp_dot(out).atan2(heading.dot(out))
        };
        let next = nodes.arms_at(end).iter()
            .filter(|&&(w, i)| i == 0 && ways[w].oneway && !ways[w].structure && !path.contains(&w))
            .map(|&(w, _)| w)
            .max_by(|&a, &b| turn(a).total_cmp(&turn(b)))?;
        total += length(&ways[next].line);
        if path.len() >= 16 || total > 260. {
            return None;
        }
        path.push(next);
    }
}

/// Replaces round one-way loops with circles and moves the ends of the
/// roads that meet them onto the circle.
fn rings(ways: &mut Vec<Way>) -> Vec<Ring> {
    let nodes = Nodes::of(ways);
    let mut used = vec![false; ways.len()];
    let mut found: Vec<(Ring, Vec<Vec2>, Way)> = vec![];
    for start in 0..ways.len() {
        let way = &ways[start];
        if used[start] || !way.oneway || way.structure || length(&way.line) > 260. {
            continue;
        }
        let ring = [1., -1.].into_iter().find_map(|sense| {
            let path = walk(ways, &nodes, start, sense)?;
            let mut points: Vec<Vec2> = path.iter().flat_map(|&w| ways[w].line.iter().copied()).collect();
            points.push(points[0]);
            let ring = fit(&points)?;
            path.iter().all(|&w| !used[w]).then_some((ring, points, path))
        });
        let Some((mut ring, points, path)) = ring else { continue };
        ring.half = path.iter().map(|&w| ways[w].half).fold(3., f32::max).min(ring.radius * 0.8);
        let class = path.iter().map(|&w| ways[w].class).max().unwrap_or(way.class);
        let n = (ring.radius * 3.).clamp(24., 72.) as usize;
        let turn = if ring.left { TAU } else { -TAU };
        let line = (0..=n).map(|i| ring.centre + Vec2::from_angle(turn * i as f32 / n as f32) * ring.radius).collect();
        let circle = Way { line, half: ring.half, class, ring: Some(found.len()), ..*way };
        path.iter().for_each(|&w| used[w] = true);
        found.push((ring, points, circle));
    }
    let mut keep = used.iter();
    ways.retain(|_| !keep.next().unwrap());
    for (k, (ring, points, _)) in found.iter().enumerate() {
        for way in ways.iter_mut() {
            for (e, i) in [0, way.line.len() - 1].into_iter().enumerate() {
                let p = way.line[i];
                if way.rings[e].is_none() && points.iter().any(|q| q.distance(p) < TOUCH) {
                    way.rings[e] = Some(k);
                    way.line[i] = ring.centre + (p - ring.centre).normalize_or(Vec2::X) * ring.radius;
                }
            }
            // Entries flare out at the circle by themselves.
            if way.oneway && way.rings.contains(&Some(k)) {
                way.half = way.half.min(2.3);
            }
        }
    }
    let (rings, circles): (Vec<_>, Vec<_>) = found.into_iter().map(|(r, _, w)| (r, w)).unzip();
    ways.extend(circles);
    rings
}

/// Joins ways that only continue each other.
fn stitch(ways: &[Way]) -> Vec<Way> {
    let nodes = Nodes::of(ways);
    let end = |w: usize, i: usize| (ways[w].ring.is_none() && (i == 0 || i + 1 == ways[w].line.len())).then_some(usize::from(i != 0));
    let mut links = vec![[None; 2]; ways.len()];
    for arms in &nodes.arms {
        let &[(a, i), (b, j)] = arms.as_slice() else { continue };
        let (Some(ea), Some(eb)) = (end(a, i), end(b, j)) else { continue };
        let (p, q) = (&ways[a], &ways[b]);
        let same = (p.class, p.oneway, p.link, p.structure) == (q.class, q.oneway, q.link, q.structure) && (p.half - q.half).abs() < 0.3;
        if a != b && same && (!p.oneway || ea != eb) && p.rings[ea].is_none() && q.rings[eb].is_none() {
            links[a][ea] = Some((b, eb));
            links[b][eb] = Some((a, ea));
        }
    }
    let mut seen = vec![false; ways.len()];
    let mut out = vec![];
    // Chains from their open ends, then what is left: loops.
    for open in [true, false] {
        for w in 0..ways.len() {
            for e in 0..2 {
                if seen[w] || (open && links[w][e].is_some()) || (ways[w].oneway && e == 1) {
                    continue;
                }
                let mut chain = Way { line: vec![], rings: [ways[w].rings[e], None], ..ways[w] };
                let (mut at, mut from) = (w, e);
                while !seen[at] {
                    seen[at] = true;
                    let skip = usize::from(!chain.line.is_empty());
                    let line = &ways[at].line;
                    if from == 0 {
                        chain.line.extend(line.iter().skip(skip));
                    } else {
                        chain.line.extend(line.iter().rev().skip(skip));
                    }
                    chain.rings[1] = ways[at].rings[1 - from];
                    let Some(next) = links[at][1 - from] else { break };
                    (at, from) = next;
                }
                out.push(chain);
            }
        }
    }
    out
}

/// The way that carries on from an end, and the shared direction there.
pub(super) fn onward(ways: &[Way], nodes: &Nodes, w: usize, e: usize) -> Option<(usize, Vec2)> {
    let line = &ways[w].line;
    let i = if e == 0 { 0 } else { line.len() - 1 };
    if ways[w].rings[e].is_some() {
        return None;
    }
    let out = exits(line, i).next()?;
    nodes.arms_at(line[i]).iter()
        .filter(|&&(v, _)| v != w && ways[v].ring.is_none())
        .flat_map(|&(v, j)| exits(&ways[v].line, j).map(move |d| (v, d)))
        .min_by(|a, b| out.dot(a.1).total_cmp(&out.dot(b.1)))
        .filter(|(_, d)| out.dot(*d) < -0.8)
        .map(|(v, d)| (v, (out - d).normalize_or(out)))
}

/// Evens out the tile grid's rounding, then an interpolating spline.
/// Turns past about 50° stay corners. `ends` are the directions into the
/// line at its two ends.
fn smooth(line: &[Vec2], ends: [Option<Vec2>; 2]) -> Vec<Vec2> {
    let last = line.len() - 1;
    let mut points = Vec::with_capacity(line.len());
    points.push(line[0]);
    for (i, &p) in line.iter().enumerate().skip(1) {
        if points[points.len() - 1].distance(p) > 1.5 {
            points.push(p);
        } else if i == last {
            if points.len() > 1 { points.pop(); }
            points.push(p);
        }
    }
    let mut a = points[0];
    for w in 1..points.len() - 1 {
        let (p, b) = (points[w], points[w + 1]);
        let pull = (a + b) * 0.5 - p;
        // Long straights know their corner well enough.
        let weight = 0.5 * (1. - (a.distance(b) / 60.).min(1.));
        points[w] = p + (pull * weight).clamp_length_max(0.35);
        a = p;
    }
    // A short loop or a turn back over the same tile cell can collapse
    // to two identical endpoints. Keep the original bend: a zero chord
    // has no direction and would leave the paint with just one point.
    if points.len() < 2 || points.windows(2).any(|p| p[0] == p[1]) {
        return line.to_vec();
    }
    let n = points.len();
    let dir = |i: usize| (points[i + 1] - points[i]).normalize_or_zero();
    // Directions leaving and arriving at each point.
    let tangent = |i: usize| -> [Vec2; 2] {
        if i == 0 { return [ends[0].unwrap_or(dir(0)); 2]; }
        if i == n - 1 { return [ends[1].map_or(dir(n - 2), |d| -d); 2]; }
        let (a, b) = (dir(i - 1), dir(i));
        if a.dot(b) < 0.62 { return [b, a]; }
        // The longer side is the straighter one: keep nearer to it.
        let (la, lb) = (points[i].distance(points[i - 1]), points[i].distance(points[i + 1]));
        [(a * la + b * lb).normalize_or(a); 2]
    };
    let mut out = Vec::with_capacity(n);
    out.push(points[0]);
    let mut leaving = tangent(0)[0];
    for i in 0..n - 1 {
        let (p, q) = (points[i], points[i + 1]);
        let (m, chord, direction) = (leaving, p.distance(q), dir(i));
        let [next, k] = tangent(i + 1);
        leaving = next;
        let bend = m.angle_to(direction).abs() + k.angle_to(direction).abs();
        // Long chords only bend near their ends: a mapper drew a straight.
        let steps = (bend / 0.07).ceil().clamp(1., 12.) as usize;
        let reach = chord.min(45.);
        for s in 1..=steps {
            let t = s as f32 / steps as f32;
            let (t2, t3) = (t * t, t * t * t);
            let lift = (m - direction) * (reach * (t3 - 2. * t2 + t)) + (k - direction) * (reach * (t3 - t2));
            out.push(p.lerp(q, t) + lift);
        }
    }
    out
}

/// Some driveways are mapped only up to the sidewalk. They go on to the
/// middle of the street, as those that join it do.
fn reach(ways: &mut [Way], nodes: &Nodes) {
    let index = Index::new(ways);
    let mut found = vec![];
    for (w, way) in ways.iter().enumerate().filter(|(_, w)| w.class == Class::Service && !w.structure) {
        for i in [0, way.line.len() - 1] {
            let end = way.line[i];
            let Some(out) = exits(&way.line, i).next().map(|d| -d).filter(|_| nodes.arms_at(end).len() < 2) else { continue };
            let middle = index.near(end).filter(|n| ways[n.0].class > Class::Service).filter_map(|(s, k, ..)| {
                let (street, a, b) = (&ways[s], ways[s].line[k], ways[s].line[k + 1]);
                let along = (b - a).normalize_or_zero();
                let (sine, off) = (out.perp_dot(along), (a - end).perp_dot(along));
                let at = end + out * (off / sine);
                let beside = (street.half..street.half + BESIDE).contains(&off.abs());
                (beside && sine.abs() > 0.5 && off * sine > 0. && (at - a).dot(along) >= 0. && (b - at).dot(along) >= 0.).then_some(at)
            }).min_by(|a, b| a.distance_squared(end).total_cmp(&b.distance_squared(end)));
            found.extend(middle.map(|at| (w, i, at)));
        }
    }
    // The last end first: a vertex before the line would move its index.
    for (w, i, at) in found.into_iter().rev() {
        ways[w].line.insert(if i == 0 { 0 } else { i + 1 }, at);
    }
}

impl Network {
    pub fn rails(&self) -> impl Iterator<Item = &Stroke> + Clone {
        // Painted last.
        self.strokes.iter().rev().take_while(|s| s.ink.is_rail())
    }

    /// Replace only the paint. Keep the crossing and island records used by
    /// the rest of the scene, and the tracks at the end of the draw order.
    pub fn regional(&mut self, region: &Region, bounds: [Vec2; 2]) {
        let [lo, hi] = region.bounds.map(Vec2::from);
        if !lo.cmplt(hi).all() { return; }
        let Some(mut paint) = strokes::measured(&region.paint) else { return };
        // Discard strokes wholly in the region on the CPU. A stroke belongs
        // to the tile of its midpoint, so an end can poke beyond a tile edge.
        // The shader clips strokes crossing an interior boundary per pixel.
        let inside = |p: Vec2| {
            let q = p.clamp(bounds[0], bounds[1]);
            q.cmpge(lo).all() && q.cmple(hi).all()
        };
        for stroke in &self.strokes {
            if stroke.ink.is_rail() || !stroke.ends.iter().all(|&p| inside(p - stroke.half) && inside(p + stroke.half)) {
                if paint.len() == strokes::MAX_STROKES { return; }
                paint.push(*stroke);
            }
        }
        self.strokes = paint;
        self.region = [lo.x, lo.y, hi.x, hi.y];
    }

    /// `roads`, `crossings` and the tracks of `land` in metres from the
    /// tile's centre. Paint stays within `bounds`: the neighbour draws its own.
    pub fn build(roads: impl Iterator<Item = Road>, crossings: &[Crossing], land: &Areas, decks: &Decks, bounds: [Vec2; 2], style: Style) -> Self {
        let mut ways = ways(roads);
        let rings = rings(&mut ways);
        let raw = stitch(&ways);
        let nodes = Nodes::of(&raw);
        let onwards: Vec<_> = (0..raw.len()).map(|w| [0, 1].map(|e| onward(&raw, &nodes, w, e))).collect();
        let mut ways: Vec<_> = raw.iter().zip(&onwards).map(|(way, next)| {
            if way.ring.is_some() { return way.clone(); }
            Way { line: smooth(&way.line, next.map(|n| n.map(|(_, d)| d))), ..*way }
        }).collect();
        reach(&mut ways, &nodes);
        let next: Vec<_> = onwards.iter().map(|n| n.map(|n| n.map(|(w, _)| w))).collect();
        let (strokes, zebras, refuges) = strokes::paint(&strokes::Input { ways: &ways, raw: &raw, nodes: &nodes, rings: &rings, next: &next, crossings, land, decks, bounds, style });
        let junctions = junctions::find(&raw, &nodes, &rings);
        Network { ways, rings, strokes, zebras, refuges, junctions, region: [0.; 4] }
    }
}

/// Shortest signed angle from `a` to `b`.
pub(super) fn turn(a: f32, b: f32) -> f32 {
    (b - a + PI).rem_euclid(TAU) - PI
}

#[cfg(test)]
pub mod tests {
    use super::*;

    pub fn road(class: Class, oneway: bool, line: &[[f32; 2]]) -> Road {
        Road { line: line.to_vec(), class, width: 0., oneway, link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false }
    }

    pub const STYLE: Style = Style { yellow_crossings: true, yellow_lines: false, teeth: true, left: false };

    pub fn build(roads: &[Road], crossings: &[Crossing]) -> Network {
        Network::build(roads.iter().cloned(), crossings, &Areas::default(), &Decks::default(), [Vec2::splat(-800.), Vec2::splat(800.)], STYLE)
    }

    #[test]
    fn regional_paint_replaces_lines_but_keeps_tracks_and_crossing_records() {
        let bounds = [Vec2::splat(-80.), Vec2::splat(80.)];
        let mut land = Areas::default();
        land.track(vec![[-60., 10.], [60., 10.]], 1., crate::scenery::mvt::ground::TrackBed::Street, 1.);
        let crossing = Crossing { at: [0.; 2], signals: false, zebra: true, yellow: true, island: true };
        let street = road(Class::Primary, false, &[[-70., 0.], [70., 0.]]);
        let mut n = Network::build(std::iter::once(street), &[crossing], &land, &Decks::default(), bounds, STYLE);
        let rails: Vec<_> = n.rails().copied().collect();
        assert!(!rails.is_empty() && rails.len() < n.strokes.len());
        let mut region = Region { bounds: bounds.map(|p| p.to_array()), ..Default::default() };
        let long = 1_000_000.;
        region.paint.push(crate::scenery::region::Paint { points: vec![[0., 0.], [long, 0.], [long, 1.], [0., 1.]], colour: crate::scenery::region::Colour::White });
        let before = n.strokes.clone();
        n.regional(&region, bounds);
        assert_eq!(n.region, [0.; 4]);
        assert_eq!(n.strokes, before);
        // Even an unpainted region is evidence against guessing a centreline.
        region.paint.clear();
        n.regional(&region, bounds);
        assert_eq!(n.rails().copied().collect::<Vec<_>>(), rails);
        assert_eq!(n.strokes.len(), rails.len());
        assert_eq!((n.zebras.len(), n.refuges.len()), (1, 2));
    }

    /// A ring of three ways, drawn with eight coarse vertices.
    pub fn roundabout() -> Vec<Road> {
        let p = |i: usize| {
            let a = TAU * i as f32 / 8.;
            // The tile grid's rounding.
            [(14. * a.cos() / 0.4).round() * 0.4, (14. * a.sin() / 0.4).round() * 0.4]
        };
        let arc = |r: std::ops::RangeInclusive<usize>| road(Class::Primary, true, &r.map(|i| p(i % 8)).collect::<Vec<_>>());
        vec![
            arc(0..=3), arc(3..=5), arc(5..=8),
            road(Class::Primary, false, &[p(0), [120., 0.]]),
            road(Class::Residential, false, &[[-120., 80.], p(3)]),
            road(Class::Primary, true, &[p(5), [-60., -90.]]),
        ]
    }

    #[test]
    fn a_split_loop_becomes_one_circle_with_its_roads_attached() {
        let n = build(&roundabout(), &[]);
        assert_eq!((n.rings.len(), n.ways.len()), (1, 4));
        let ring = n.rings[0];
        assert!(ring.centre.length() < 0.6 && (ring.radius - 14.).abs() < 0.8 && ring.left, "{ring:?}");
        let circle = n.ways.iter().find(|w| w.ring == Some(0)).unwrap();
        assert!(circle.line.iter().all(|p| (p.distance(ring.centre) - ring.radius).abs() < 0.01));
        assert_eq!(n.ways.iter().flat_map(|w| w.rings).flatten().count(), 3);
        for w in n.ways.iter().filter(|w| w.ring.is_none()) {
            let e = usize::from(w.rings[1].is_some()) * (w.line.len() - 1);
            assert!((w.line[e].distance(ring.centre) - ring.radius).abs() < 0.01);
        }
    }

    #[test]
    fn one_way_blocks_are_not_roundabouts() {
        let c = [[0., 0.], [50., 0.], [50., 50.], [0., 50.]];
        let block: Vec<_> = (0..4).map(|i| road(Class::Residential, true, &[c[i], c[(i + 1) % 4]])).collect();
        assert!(build(&block, &[]).rings.is_empty());
    }

    #[test]
    fn split_ways_join_and_bends_turn_gently() {
        let bend = [[-100., 0.], [-40., 0.], [0., 10.], [30., 40.], [40., 100.]];
        let roads = [road(Class::Tertiary, false, &bend[..3]), road(Class::Tertiary, false, &[bend[4], bend[3], bend[2]])];
        let n = build(&roads, &[]);
        assert_eq!(n.ways.len(), 1);
        let line = &n.ways[0].line;
        assert!(line.len() > 12);
        for w in line.windows(3) {
            assert!((w[1] - w[0]).angle_to(w[2] - w[1]).abs() < 0.25);
        }
        for p in bend {
            let near = line.iter().map(|q| q.distance(p.into())).fold(f32::MAX, f32::min);
            assert!(near < 0.5, "{p:?} {near}");
        }
        // A right angle stays one.
        let corner = build(&[road(Class::Service, false, &[[0., 0.], [40., 0.], [40., 40.]])], &[]);
        assert_eq!(corner.ways[0].line.len(), 3);
    }

    #[test]
    fn a_driveway_that_ends_on_the_sidewalk_goes_on_to_its_street() {
        let street = road(Class::Residential, false, &[[-60., 0.], [0., 0.], [60., 0.]]);
        let drive = |line: &[[f32; 2]]| {
            let n = build(&[street.clone(), road(Class::Service, false, line)], &[]);
            n.ways.into_iter().find(|w| w.class == Class::Service).unwrap().line
        };
        // Whichever way it was drawn, and at an angle.
        assert_eq!(drive(&[[5., 4.2], [5., 30.]])[0], Vec2::new(5., 0.));
        assert_eq!(*drive(&[[5., -30.], [5., -4.2]]).last().unwrap(), Vec2::new(5., 0.));
        assert!(drive(&[[5., 5.], [15., 15.]])[0].distance(Vec2::ZERO) < 0.01);
        // A yard further off, an aisle beside the street, past the street's
        // end and what already joins it stay as mapped.
        for line in [[[5., 8.], [5., 30.]], [[5., 4.2], [45., 5.]], [[62., 4.2], [62., 30.]], [[0., 0.], [0., 30.]]] {
            assert_eq!(drive(&line)[0], Vec2::from(line[0]));
        }
        // So does one that goes on as another.
        let on = road(Class::Service, false, &[[-30., 4.2], [5., 4.2], [30., 4.2]]);
        let n = build(&[street.clone(), on, road(Class::Service, false, &[[5., 4.2], [5., 30.]])], &[]);
        assert!(n.ways.iter().filter(|w| w.class == Class::Service).flat_map(|w| &w.line).all(|p| p.y > 4.));
    }

    #[test]
    fn a_short_return_to_the_same_tile_cell_keeps_a_paintable_line() {
        for x in [0.5, 2.] {
            let line = [[0., 0.], [x, 0.], [1., 0.], [0., 0.]];
            let network = build(&[road(Class::Primary, false, &line)], &[]);
            let points = &network.ways[0].line;
            assert!(points.len() >= 2 && points.windows(2).all(|p| p[0] != p[1]));
            assert_eq!(points.first(), points.last());
        }
    }

    #[test]
    fn hostile_roads_are_bounded() {
        let nan = road(Class::Primary, true, &[[f32::NAN, 0.], [1., 1.]]);
        let dot = road(Class::Primary, true, &[[3., 3.]; 9]);
        let long: Vec<_> = (0..MAX_POINTS + 9).map(|i| [i as f32, 0.]).collect();
        assert!(build(&[nan, dot, road(Class::Primary, false, &long)], &[]).ways.is_empty());
    }
}
