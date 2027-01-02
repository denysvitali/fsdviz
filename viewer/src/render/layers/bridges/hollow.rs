//! The land below the bridges we drive over. The scene's ground follows our
//! road, so what such a bridge crosses has to lie lower: all of it within
//! sight of the deck, with the roads and tracks on it. Our own road stays at
//! zero, on an embankment beside the deck, and whatever meets it at grade
//! comes down from there no steeper than a road can.
//!
//! Planned from the route and the map alone, so it neither depends on where
//! the car is nor on what arrived first.
#[cfg(test)]
mod tests;

use super::lines::{beside, Street};
use super::{foot, foot_near, nearest, Deck, Sample, LEVEL, SPARE};
use glam::Vec2;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

/// Cells of the field, its rows from the south, and metres across one.
pub const SIZE: usize = 256;
pub const STEP: f32 = 3.;
pub const SPAN: f32 = SIZE as f32 * STEP;
/// Two decks above each other are as deep as it gets.
pub const MOST: f32 = 2. * LEVEL;
/// Metres across the land per metre down: the bank of our road.
const BANK: f32 = 1.6;
/// Level ground beside our road, metres: a footway or a verge.
const VERGE: f32 = 3.;
/// Metres down per metre along a road, and along a railway.
const GRADE: [f32; 2] = [0.08, 0.03];
/// Room to come down before a road passes below us, at the steepest.
const DIVE: f32 = 0.14;
/// Around low ground, metres down. The flat ground still covers it
/// (`sunk_at` in the shaders), but the land's own mesh starts there: its
/// squares would miss a corner of the low ground between theirs.
const RIM: f32 = 0.025;
/// The land reaches this far in below a deck, for the road to run onto it
/// without a gap, metres.
const LEAD: f32 = 3.5;
/// Bare wall below a house on a slope at most, metres.
const PLINTH: f32 = 1.2;
/// Metres between the places a way is looked at.
const PACE: f32 = 6.;
/// Two ways this near meet, metres.
const TOUCH: f32 = 0.75 * PACE;
/// Of the depth, where a neighbouring bridge crosses the same low ground.
const SHARED: f32 = 0.6;

/// A deck on our level, about whose span the land is low.
struct Span {
    ends: [Vec2; 2],
    long: f32,
    dir: Vec2,
    depth: f32,
    /// Metres beside it as low as below it, and back up to our level.
    beside: [f32; 2],
    /// Metres past its ends until the land is on our level.
    past: f32,
}

fn smooth(t: f32) -> f32 {
    let t = t.clamp(0., 1.);
    t * t * (3. - 2. * t)
}

impl Span {
    fn new(deck: &Deck) -> Self {
        let line = deck.line();
        let long = super::length(&line);
        // A short one is an underpass more likely than a valley.
        let [a, b] = [line[0], line[line.len() - 1]];
        let apart = a.distance(b).max(0.1);
        Self { ends: [a, b], long: apart, dir: (b - a) / apart, depth: LEVEL * f32::from(deck.rank), beside: [(0.9 * long).clamp(20., 90.), 150.], past: long.clamp(30., 90.) }
    }

    fn depth(&self, p: Vec2) -> f32 {
        let from = p - self.ends[0];
        let across = from.perp_dot(self.dir).abs();
        if across >= self.beside[0] + self.beside[1] { return 0.; }
        let along = from.dot(self.dir);
        let past = (-along).max(along - self.long).max(0.);
        if past >= self.past { return 0.; }
        self.depth * (1. - smooth(past / self.past)) * (1. - smooth((across - self.beside[0]) / self.beside[1]))
    }
}

/// What our own bridges take a deck down by.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sunk {
    pub drop: f32,
    /// Only while the land is sunk for a bridge that we also pass below,
    /// such as before a slip road leads up to it ([`Turn`]).
    pub turns: bool,
}

/// Where the route drives over such bridges and where it passes below them,
/// in metres driven. In between, on the way up or down, the one becomes the
/// other.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Turn(Vec<(f32, bool)>);

impl Turn {
    /// Of the way between the two, counted from the bridge.
    const SHARE: [f32; 2] = [0.25, 0.65];

    /// How far the land is sunk for them, 0 to 1.
    pub fn at(&self, meters: f32) -> f32 {
        let next = self.0.partition_point(|m| m.0 <= meters);
        let (before, after) = (next.checked_sub(1).map(|i| self.0[i]), self.0.get(next).copied());
        match (before, after) {
            (Some(a), Some(b)) if a.1 != b.1 => {
                let (over, below) = if a.1 { (a.0, b.0) } else { (b.0, a.0) };
                1. - smooth(((meters - over) / (below - over) - Self::SHARE[0]) / (Self::SHARE[1] - Self::SHARE[0]))
            }
            (Some(m), _) | (_, Some(m)) => f32::from(m.1),
            _ => 0.,
        }
    }
}

/// Finds the decks that stay on our level with the land sunk below them, and
/// those that go down with it.
pub fn settle(decks: &mut [Deck], route: &[Sample], owned: &[Option<usize>]) -> Turn {
    let lines: Vec<Vec<Vec2>> = decks.iter().map(Deck::line).collect();
    let leads = super::ride::LEADS;
    let ours = |i: usize, k: usize| owned[i.saturating_sub(leads)..(i + leads + 1).min(owned.len())].contains(&Some(k));
    // Where the route passes below each deck.
    let below: Vec<Vec<usize>> = (0..decks.len()).map(|k| (0..route.len()).filter(|&i| {
        foot(route[i].at, &lines[k]).is_some_and(|(d, q, dir, _)| d < decks[k].half + 1.5 && (route[i].at - q).dot(dir).abs() < 0.5) && !ours(i, k)
    }).collect()).collect();
    let mine: Vec<usize> = (0..decks.len()).filter(|&k| owned.contains(&Some(k))).collect();
    let (steady, both): (Vec<usize>, Vec<usize>) = mine.iter().partition(|&&k| below[k].is_empty());
    let mut turn: Vec<(f32, bool)> = both.iter().flat_map(|&k| {
        let on = (0..route.len()).filter(move |&i| owned[i] == Some(k)).map(|i| (route[i].meters, true));
        on.chain(below[k].iter().map(|&i| (route[i].meters, false)))
    }).collect();
    turn.sort_by(|a, b| a.0.total_cmp(&b.0));
    let turn = Turn(turn);
    for (mine, turns) in [(steady, false), (mine, true)] {
        let spans: Vec<(u8, Span)> = mine.iter().map(|&k| (decks[k].rank, Span::new(&decks[k]))).collect();
        for k in 0..decks.len() {
            let rank = decks[k].rank;
            if decks[k].sunk.is_some() || spans.is_empty() { continue; }
            let clear = below[k].iter().all(|&i| turns && turn.at(route[i].meters) == 0.);
            let twin = || mine.iter().any(|&j| decks[j].rank == rank && beside(&lines[j], &lines[k]));
            // One that we cross up there, or that crosses the same low ground.
            let crossed = || mine.iter().filter(|&&j| decks[j].rank > rank && super::lines::cross(&lines[j], &lines[k])).map(|&j| decks[j].rank).max();
            let across = || spans.iter().filter(|(r, s)| {
                let low = lines[k].iter().filter(|&&p| s.depth(p) > SHARED * s.depth).count();
                *r >= rank && 2 * low > lines[k].len()
            }).map(|s| s.0).max();
            let laid = mine.contains(&k) || clear && twin();
            let to = if laid { Some(rank) } else if clear && !owned.contains(&Some(k)) { crossed().or_else(across) } else { None };
            (decks[k].sunk, decks[k].laid) = (to.map(|r| Sunk { drop: LEVEL * f32::from(r), turns }), laid);
        }
    }
    turn
}

/// Leaves the parapets of our own bridges out where another of them goes on,
/// and where a road leads off at their ends.
pub fn open(decks: &mut [Deck], streets: &[Street], route: &[Sample], hollow: &Hollow) {
    /// Metres between the places looked at, and ground this far down has
    /// nothing at grade.
    const PACE: f32 = 1.;
    const GRADE: f32 = 0.5;
    /// The least that stands between two gaps, metres.
    const LEAST: f32 = 3.;
    struct Level { deck: usize, rank: u8, line: Vec<Vec2>, half: [f32; 2], area: [Vec2; 2] }
    let level: Vec<Level> = decks.iter().enumerate().filter(|(_, d)| d.on_our_level()).map(|(k, d)| {
        let line = d.line();
        Level { deck: k, rank: d.rank, area: super::bounds(&line), line, half: d.stations[d.mapped.start].half }
    }).collect();
    let inside = |k: usize, rank: u8, p: Vec2| level.iter().any(|l| l.deck != k && l.rank == rank && !super::apart([p; 2], l.area, l.half[0].max(l.half[1]) + SPARE) && foot_near(p, &l.line, l.half[0].max(l.half[1])).is_some_and(|(d, q, dir)| {
        (p - q).dot(dir).abs() < 0.1 && d < l.half[usize::from((p - q).dot(dir.perp()) < 0.)] - 0.3
    }));
    let near: Vec<&Street> = streets.iter().filter(|s| level.iter().any(|l| !super::apart(s.bounds, l.area, 20.))).collect();
    let crossed = |p: Vec2| hollow.at(p, 1.) < GRADE
        && (near.iter().any(|s| !super::apart([p; 2], s.bounds, s.half + SPARE) && foot_near(p, &s.points, s.half).is_some()) || route.iter().any(|s| s.at.distance(p) < 3.5));
    let gaps: Vec<(usize, [Vec<[f32; 2]>; 2])> = level.iter().map(|&Level { deck: k, rank, .. }| (k, [0, 1].map(|side| {
        let mut gaps: Vec<[f32; 2]> = vec![];
        let (first, last) = (decks[k].stations[0].along, decks[k].stations[decks[k].stations.len() - 1].along);
        for w in decks[k].stations.windows(2) {
            let long = w[1].along - w[0].along;
            for i in 0..(long / PACE).ceil() as usize {
                let t = (i as f32 + 0.5) * PACE / long.max(PACE);
                let edge = |s: &super::Station| s.at + s.side * if side == 0 { -s.half[0] } else { s.half[1] };
                let p = edge(&w[0]).lerp(edge(&w[1]), t.min(1.));
                if !inside(k, rank, p) && !crossed(p) { continue; }
                let at = w[0].along + long * t;
                match gaps.last_mut().filter(|g| at - g[1] < LEAST) { Some(g) => g[1] = at + 0.5 * PACE, None => gaps.push([at - 0.5 * PACE, at + 0.5 * PACE]) }
            }
        }
        for g in &mut gaps {
            if g[0] - first < LEAST { g[0] = first; }
            if last - g[1] < LEAST { g[1] = last; }
        }
        gaps
    }))).collect();
    for (k, gaps) in gaps { decks[k].gaps = gaps; }
}

pub struct Hollow {
    /// Of the fields, about the anchor.
    middle: Vec2,
    /// Metres below our road, without and with the bridges we also pass
    /// below.
    depth: [Vec<f32>; 2],
    pub turn: Turn,
    /// The decks on our level: nothing on them goes down.
    decks: Vec<(Vec<Vec2>, f32, bool)>,
}

/// A place along a way: how far down it may be, and has to be.
struct Node {
    at: Vec2,
    half: f32,
    most: f32,
    least: f32,
}

impl Hollow {
    /// `phase`: a point the cells keep to, wherever the anchor is.
    pub fn new(decks: &[Deck], ways: [&[Street]; 2], route: &[Sample], owned: &[Option<usize>], turn: Turn, phase: Vec2) -> Option<Self> {
        let up: Vec<&Deck> = decks.iter().filter(|d| d.on_our_level()).collect();
        if up.is_empty() { return None; }
        let turns = |d: &&Deck| d.sunk.is_some_and(|s| s.turns);
        // The ground is on our level wherever we drive while it shows.
        let held = |shown: &dyn Fn(f32) -> bool| -> Vec<(Vec2, f32)> {
            route.iter().zip(owned).filter(|(s, o)| shown(turn.at(s.meters)) && !o.is_some_and(|k| decks[k].on_our_level())).map(|(s, _)| {
                let road = ways[0].iter().filter(|w| !super::apart([s.at; 2], w.bounds, 8.)).filter_map(|w| {
                    let (d, _, dir) = foot_near(s.at, &w.points, 8.)?;
                    (dir.perp_dot(s.heading).abs() < super::ALONGSIDE).then_some((d, w.half + d.min(3.)))
                }).min_by(|a, b| a.0.total_cmp(&b.0));
                (s.at, road.map_or(4., |r| r.1))
            }).collect()
        };
        let middle = phase - (phase / STEP).round() * STEP;
        let steady: Vec<&Deck> = up.iter().copied().filter(|d| !turns(d)).collect();
        let field = |up: &[&Deck], held| Field::new(middle, up, ways, held).depth;
        let after = if up.len() > steady.len() { Some(field(&up, held(&|t| t > 0.))) } else { None };
        let before = field(&steady, held(&|t| after.is_none() || t < 1.));
        let after = after.unwrap_or_else(|| before.clone());
        Some(Self { middle, depth: [before, after], turn, decks: up.iter().map(|d| (d.line(), d.widest(), turns(d))).collect() })
    }

    /// Metres below our road, about the anchor. `turned` is [`Turn::at`].
    pub fn at(&self, p: Vec2, turned: f32) -> f32 {
        let at = (p - self.middle) / STEP + SIZE as f32 / 2. - 0.5;
        if at.cmplt(Vec2::ZERO).any() || at.cmpge(Vec2::splat(SIZE as f32 - 1.)).any() { return 0.; }
        let (cell, t) = (at.floor(), at - at.floor());
        let i = cell.y as usize * SIZE + cell.x as usize;
        let of = |i: usize| self.depth[0][i] + (self.depth[1][i] - self.depth[0][i]) * turned;
        let row = |i: usize| of(i) + (of(i + 1) - of(i)) * t.x;
        row(i) + (row(i + SIZE) - row(i)) * t.y
    }

    /// How far down a building stands: on the ground beside it that is
    /// highest, or its door would be buried, but not up on a bare wall.
    pub fn stand(&self, outline: impl Iterator<Item = Vec2>, turned: f32) -> f32 {
        let [least, most] = outline.map(|p| self.at(p, turned)).fold([f32::MAX, 0.], |[lo, hi], d| [lo.min(d), hi.max(d)]);
        (least + PLINTH).min(most)
    }

    /// Whether the ground is ever sunk in a box.
    pub fn sinks(&self, lo: Vec2, hi: Vec2) -> bool {
        cells(self.middle, lo - STEP, hi + STEP).any(|i| self.depth[0][i].max(self.depth[1][i]) > 0.01)
    }

    /// Whether a deck on our level lies there, or within so many metres.
    pub fn carries(&self, p: Vec2, reach: f32, turned: f32) -> bool {
        self.decks.iter().filter(|(_, _, turns)| !turns || turned > 0.5).any(|(line, half, _)| line.windows(2).any(|w| nearest(p, w[0], w[1]).0 < half + reach))
    }

    pub fn depths(&self) -> &[Vec<f32>; 2] {
        &self.depth
    }

    pub fn middle(&self) -> Vec2 {
        self.middle
    }
}

/// The cells of a box about a field's middle.
fn cells(middle: Vec2, lo: Vec2, hi: Vec2) -> impl Iterator<Item = usize> {
    let index = |p: Vec2, by: f32| ((p - middle) / STEP + SIZE as f32 / 2. + by).floor().clamp(Vec2::ZERO, Vec2::splat(SIZE as f32));
    let (lo, hi) = (index(lo, 0.), index(hi, 1.));
    (lo.y as usize..hi.y as usize).flat_map(move |y| (lo.x as usize..hi.x as usize).map(move |x| y * SIZE + x))
}

/// One field in the making.
struct Field {
    middle: Vec2,
    depth: Vec<f32>,
}

impl Field {
    /// About the decks on our level. `held`: places of our road off them,
    /// and half its width.
    fn new(middle: Vec2, up: &[&Deck], ways: [&[Street]; 2], mut held: Vec<(Vec2, f32)>) -> Self {
        let mut field = Self { middle, depth: vec![0.; SIZE * SIZE] };
        let spans: Vec<Span> = up.iter().map(|d| Span::new(d)).collect();
        if spans.is_empty() { return field; }
        let depth = |p: Vec2| spans.iter().map(|s| s.depth(p)).fold(0., f32::max);
        for s in &spans {
            // Nowhere else is it low.
            let [lo, hi] = super::bounds(&s.ends);
            let reach = s.past.max(s.beside[0] + s.beside[1]);
            for i in cells(middle, lo - reach, hi + reach) {
                if field.depth[i] >= s.depth { continue; }
                let low = s.depth(field.centre(i));
                if low > field.depth[i] { field.depth[i] = low; }
            }
        }
        // The other decks end on a bank as well.
        held.extend(up.iter().flat_map(|d| {
            let line = d.line();
            [line[0], line[line.len() - 1]].into_iter().zip(d.cut).filter(|e| !e.1).map(|(p, _)| (p, d.widest())).collect::<Vec<_>>()
        }));
        held.retain(|(p, _)| depth(*p) > 0.);
        let nodes = nodes(ways, up, &held, depth);
        // The banks, then the roads and tracks that have to get through.
        for n in &nodes {
            let low = depth(n.at).min(n.most).max(n.least);
            if low < depth(n.at) - 0.05 { field.bank(n.at, n.half + 1.5, |past| low + past / BANK); }
        }
        for &(at, half) in &held { field.bank(at, half + VERGE, |past| past / BANK); }
        for n in nodes.iter().filter(|n| n.least > 0.05) {
            field.stamp(n.at, n.half + 1.5, |d, past| d.max(n.least - past / BANK * 2.));
        }
        for &(at, half) in &held { field.bank(at, half + VERGE, |past| 4. * past); }
        // Nothing reaches through a deck: its ends stand on the bank.
        for deck in up {
            let (line, half, long) = (deck.line(), deck.widest() + 1.5, super::length(&deck.line()));
            let most = LEVEL * f32::from(deck.rank);
            field.along(&line, half, |d, s| {
                let far = [s, long - s].into_iter().zip(deck.cut).filter(|c| !c.1).map(|c| c.0).fold(f32::MAX, f32::min);
                (d.max(1.2 * (far - LEAD))).min(most) * f32::from(far > LEAD)
            });
        }
        // Back on our level at the border.
        for i in 0..field.depth.len() {
            if field.depth[i] == 0. { continue; }
            let off = (field.centre(i) - middle).abs().max_element();
            field.depth[i] = field.depth[i].min(MOST) * (1. - smooth((off - 0.5 * SPAN + 45.) / 40.));
        }
        for step in [1, SIZE] {
            let low: Vec<bool> = field.depth.iter().map(|&d| d >= RIM).collect();
            for i in 2 * step..field.depth.len() - 2 * step {
                if [i - 2 * step, i - step, i, i + step, i + 2 * step].iter().any(|&j| low[j]) { field.depth[i] = field.depth[i].max(RIM); }
            }
        }
        field
    }

    fn centre(&self, cell: usize) -> Vec2 {
        self.middle + (Vec2::new((cell % SIZE) as f32, (cell / SIZE) as f32) + 0.5 - SIZE as f32 / 2.) * STEP
    }

    /// Reshapes the ground around a level place, by the metres past it.
    fn stamp(&mut self, at: Vec2, radius: f32, to: impl Fn(f32, f32) -> f32) {
        let reach = Vec2::splat(radius + MOST * BANK);
        for i in cells(self.middle, at - reach, at + reach) {
            self.depth[i] = to(self.depth[i], (self.centre(i).distance(at) - radius).max(0.));
        }
    }

    /// The same with a limit to the depth, which changes nothing on level land.
    fn bank(&mut self, at: Vec2, radius: f32, most: impl Fn(f32) -> f32) {
        let reach = Vec2::splat(radius + MOST * BANK);
        for i in cells(self.middle, at - reach, at + reach) {
            if self.depth[i] == 0. { continue; }
            self.depth[i] = self.depth[i].min(most((self.centre(i).distance(at) - radius).max(0.)));
        }
    }

    /// Reshapes the ground below a deck, by the metres along it.
    fn along(&mut self, line: &[Vec2], half: f32, to: impl Fn(f32, f32) -> f32) {
        // Only what runs past a cell can be nearest to it: the same as
        // `foot` of the whole line, for a fraction of its pieces.
        let (mut slot, mut found) = (vec![u32::MAX; self.depth.len()], vec![]);
        let mut before = 0.;
        for w in line.windows(2) {
            let (reach, long) = (half + SPARE, w[0].distance(w[1]));
            for i in cells(self.middle, w[0].min(w[1]) - reach, w[0].max(w[1]) + reach) {
                let (d, q) = nearest(self.centre(i), w[0], w[1]);
                if d >= half { continue; }
                if slot[i] == u32::MAX { slot[i] = found.len() as u32; found.push((i, f32::MAX, Vec2::ZERO, Vec2::ZERO, 0.)); }
                let best = &mut found[slot[i] as usize];
                if d < best.1 { *best = (i, d, q, (w[1] - w[0]).normalize_or_zero(), before + w[0].distance(q)); }
            }
            before += long;
        }
        for (i, _, q, dir, s) in found {
            if (self.centre(i) - q).dot(dir).abs() < 0.1 { self.depth[i] = to(self.depth[i], s); }
        }
    }
}

/// Every road and track over the low ground, with how far down each place
/// may lie by the way to it from our road, and has to lie below a deck.
fn nodes(ways: [&[Street]; 2], up: &[&Deck], held: &[(Vec2, f32)], depth: impl Fn(Vec2) -> f32) -> Vec<Node> {
    let (mut nodes, mut links): (Vec<Node>, Vec<Vec<(usize, f32)>>) = (vec![], vec![]);
    let decks: Vec<([Vec2; 2], Vec<Vec2>, f32, f32)> = up.iter().map(|d| {
        let line = d.line();
        (super::bounds(&line), line, d.widest(), LEVEL * f32::from(d.rank))
    }).collect();
    // Per way its places, and whether it is a railway.
    let mut runs: Vec<(&Street, std::ops::Range<usize>, usize)> = vec![];
    for (kind, way) in ways.iter().enumerate().flat_map(|(kind, w)| w.iter().map(move |w| (kind, w))) {
        let first = nodes.len();
        let mut places: Vec<Vec2> = vec![];
        for w in way.points.windows(2) {
            let steps = (w[0].distance(w[1]) / PACE).ceil().max(1.) as usize;
            places.extend((usize::from(!places.is_empty())..=steps).map(|k| w[0].lerp(w[1], k as f32 / steps as f32)));
        }
        if places.iter().any(|&at| depth(at) > 0.05) {
            for at in places {
                let free = decks.iter().filter(|d| !super::apart([at; 2], d.0, d.2 + way.half + SPARE)).filter_map(|(_, line, half, deep)| {
                    let (_, q, dir) = foot_near(at, line, half + way.half)?;
                    ((at - q).dot(dir).abs() < 0.1).then_some(*deep)
                }).fold(0., f32::max);
                let ours = held.iter().any(|(p, half)| p.distance(at) < half + 1.);
                nodes.push(Node { at, half: way.half, most: if ours && free == 0. { 0. } else { f32::MAX }, least: free });
                links.push(vec![]);
                if nodes.len() - 1 > first {
                    let (a, b) = (nodes.len() - 2, nodes.len() - 1);
                    let long = nodes[a].at.distance(nodes[b].at);
                    links[a].push((b, long * GRADE[kind]));
                    links[b].push((a, long * GRADE[kind]));
                }
            }
        }
        if nodes.len() > first { runs.push((way, first..nodes.len(), kind)); }
    }
    // Ways that cross or touch do so at grade: bridges aren't among them.
    let cell = |p: Vec2| (p / TOUCH).floor().to_array().map(|v| v as i32);
    let mut grid: HashMap<[i32; 2], Vec<(usize, usize)>> = HashMap::new();
    for (j, (_, to, _)) in runs.iter().enumerate() {
        for n in to.clone() { grid.entry(cell(nodes[n].at)).or_default().push((j, n)); }
    }
    for (i, (a, from, _)) in runs.iter().enumerate() {
        // The nearest place of each later way to each of this one's.
        let mut touching: Vec<(usize, usize, f32, usize)> = vec![];
        for m in from.clone() {
            let p = nodes[m].at;
            let [cx, cy] = cell(p);
            let about = (-1..=1).flat_map(|y| (-1..=1).map(move |x| [cx + x, cy + y]));
            touching.extend(about.filter_map(|at| grid.get(&at)).flatten()
                .filter(|(j, n)| *j > i && nodes[*n].at.distance(p) < TOUCH && !super::apart(a.bounds, runs[*j].0.bounds, 1.))
                .map(|&(j, n)| (j, m, nodes[n].at.distance_squared(p), n)));
        }
        touching.sort_by(|a, b| (a.0, a.1).cmp(&(b.0, b.1)).then(a.2.total_cmp(&b.2)).then(a.3.cmp(&b.3)));
        touching.dedup_by_key(|t| (t.0, t.1));
        for (_, m, _, n) in touching {
            links[m].push((n, 0.));
            links[n].push((m, 0.));
        }
    }
    // Down from our road as far as the grade allows.
    let key = |v: f32| (v * 1000.) as i64;
    let mut heap: BinaryHeap<(Reverse<i64>, usize)> = nodes.iter().enumerate().filter(|(_, n)| n.most == 0.).map(|(i, _)| (Reverse(0), i)).collect();
    while let Some((Reverse(at), i)) = heap.pop() {
        if at > key(nodes[i].most) { continue; }
        for &(j, fall) in &links[i] {
            let to = nodes[i].most + fall;
            if to < MOST && to < nodes[j].most - 1e-3 { (nodes[j].most, _) = (to, heap.push((Reverse(key(to)), j))); }
        }
    }
    // And in time before each deck, but never on our road.
    let mut heap: BinaryHeap<(i64, usize)> = nodes.iter().enumerate().filter(|(_, n)| n.least > 0.).map(|(i, n)| (key(n.least), i)).collect();
    while let Some((at, i)) = heap.pop() {
        if at < key(nodes[i].least) { continue; }
        for &(j, _) in &links[i] {
            let to = nodes[i].least - nodes[i].at.distance(nodes[j].at) * DIVE;
            if to > nodes[j].least + 1e-3 && nodes[j].most > 0. { (nodes[j].least, _) = (to, heap.push((key(to), j))); }
        }
    }
    nodes
}
