//! How high the land, the roads and the houses around lie above the road we
//! drive. The scene follows our road, so every height counts from it: along
//! the route, and on along the road it leads onto. Any other road gets one
//! height across and a smooth one along, from where it leaves ours. A house
//! stands as high as its street, or as its door lies above or below that.
//!
//! All of it reaches farther than the raised ground ([`super::Field`]), so a
//! house keeps its height when that moves on.
use super::{centre, felt, MOST, SIZE, STEP};
use crate::render::layers::bridges::tunnel;
use crate::render::layers::buildings_mesh::Plan;
use crate::render::layers::street_map::network::Way;
use crate::scenery::details::Class;
use glam::Vec2;
use std::collections::HashMap;

/// Cells of the terrain each way, [`STEP`] metres wide, and how far from the
/// anchor that and the roads matter.
pub const WIDE: usize = SIZE + 192;
pub const REACH: f32 = WIDE as f32 * STEP / 2.;
/// Metres between two places on a road.
pub const EVERY: f32 = 4.;
/// The route has a gap where its places are this far apart, metres.
const GAP: f32 = 3. * EVERY;
/// Less than this is noise or a kerb, metres. The full height counts from the second.
pub const NOISE: [f32; 2] = [0.4, 1.4];
/// The same for a road. The car sees the lanes of one about as high as ours
/// on its own level, and they are drawn there.
const LEVEL: [f32; 2] = [1., 2.5];
/// The same for a house above or below its street. A survey only guesses the ground under one.
const PLINTH: [f32; 2] = [0.8, 2.];
/// A house needs no bank. It stands on its own cellar, whose wall may face
/// the footway. Metres past the kerb where that begins, and metres up per
/// metre from there.
const CELLAR: [f32; 2] = [1.5, 1.];
/// Share of the ground under a house that lies lower than its door.
const DOOR: f32 = 0.35;
/// A house takes its street from this near, metres.
const STREET: f32 = 40.;
/// Roads meet where an end of one is this near the other, metres.
const TOUCH: f32 = 3.;
/// We are on a mapped bridge or in a tunnel this near its line, metres. The
/// terrain there is what lies below or above. The sine between them.
const WITHIN: f32 = 4.;
const ASKEW: f32 = 0.35;
/// How much a place takes after each neighbour against the terrain: about
/// 10 m of road count.
const STIFF: f32 = 6.;
/// Level from the edge of the road we are on in an underpass, and in a tunnel to
/// past its walls: between two cells the ground already rises. Metres.
const INSIDE: [f32; 2] = [2.7, 5.];
const SWEEPS: usize = 30;

struct Place {
    /// (east, north) of the anchor.
    at: Vec2,
    along: Vec2,
    half: f32,
    shared: bool,
    structure: bool,
    /// In a tunnel long enough to have walls of its own.
    vault: bool,
    /// Neighbours along the road and where roads meet.
    next: Vec<usize>,
    /// Metres above our road.
    lift: f32,
}

/// The land around the anchor.
pub struct Land {
    /// Metres above the sea, rows from the south, NaN where unknown.
    height: Vec<f32>,
    ours: Ours,
    /// The way we drive.
    route: Vec<Vec2>,
    places: Vec<Place>,
    /// The places by squares of [`SQUARE`].
    squares: Squares,
}

type Squares = HashMap<[i32; 2], Vec<u32>>;
const SQUARE: f32 = 16.;

fn square(p: Vec2) -> [i32; 2] {
    (p / SQUARE).floor().to_array().map(|v| v as i32)
}

/// The places in the squares over a box.
fn within(squares: &Squares, lo: Vec2, hi: Vec2) -> impl Iterator<Item = usize> + '_ {
    let ([x0, y0], [x1, y1]) = (square(lo), square(hi));
    (y0..=y1).flat_map(move |y| (x0..=x1).map(move |x| [x, y])).filter_map(|s| squares.get(&s)).flatten().map(|&i| i as usize)
}

/// Height of our road above the sea, as a smooth field about the anchor:
/// [`FINE`]² places [`SPACING`] metres apart, rows from the south.
struct Ours {
    heights: Vec<f32>,
}

/// Places either way that a height and its grade are read from.
const AROUND: usize = 5;
/// Every which of them says how high our road is around it.
const TELLS: usize = 3;
const NODES: usize = 57;
const APART: f32 = 2. * REACH / (NODES - 1) as f32;
/// Finer places between two nodes. The road is drawn along them.
const BETWEEN: usize = 4;
pub const FINE: usize = (NODES - 1) * BETWEEN + 1;
pub const SPACING: f32 = APART / BETWEEN as f32;

impl Ours {
    /// The heights along `runs` of road, and in between them all elsewhere.
    /// The nearest counts by far the most, but what lies inside a bend must
    /// not jump from one end of it to the other. Each goes on at its grade,
    /// or land far to the side would count from wherever the run ends.
    fn new(runs: &[Vec<(Vec2, f32)>]) -> Option<Self> {
        let mut known: Vec<(Vec2, f32, Vec2)> = vec![];
        for run in runs {
            for i in (0..run.len()).step_by(TELLS).filter(|&i| run[i].1.is_finite()) {
                // A line fitted along the road: without the noise and the odd
                // car on it, also where the run or what we know of it ends.
                let around = i.saturating_sub(AROUND)..(i + AROUND + 1).min(run.len());
                let (at, dir) = (run[i].0, (run[around.end - 1].0 - run[around.start].0).normalize_or_zero());
                let fit = |(n, x, y, xx, xy): (f32, f32, f32, f32, f32), p: &(Vec2, f32)| {
                    let s = (p.0 - at).dot(dir);
                    (n + 1., x + s, y + p.1, xx + s * s, xy + s * p.1)
                };
                let (n, x, y, xx, xy) = run[around].iter().filter(|p| p.1.is_finite()).fold((0., 0., 0., 0., 0.), fit);
                let climb = if n * xx - x * x > 1. { ((n * xy - x * y) / (n * xx - x * x)).clamp(-0.25, 0.25) } else { 0. };
                known.push((at, (y - climb * x) / n, dir * climb));
            }
        }
        let node = |i: usize| {
            let p = Vec2::new((i % NODES) as f32, (i / NODES) as f32) * APART - REACH;
            let (sum, weight) = known.iter().fold((0., 0.), |(sum, weight), (at, h, slope)| {
                let by = p - *at;
                let w = (by.length_squared() + 4.).powi(-2);
                (sum + w * (h + slope.dot(by)), weight + w)
            });
            sum / weight
        };
        (!known.is_empty()).then(|| Self { heights: rounded(&(0..NODES * NODES).map(node).collect::<Vec<_>>()) })
    }

    fn at(&self, p: Vec2) -> f32 {
        let at = ((p + REACH) / SPACING).clamp(Vec2::ZERO, Vec2::splat((FINE - 1) as f32 - 1e-3));
        let (i, f) = (at.y as usize * FINE + at.x as usize, at.fract());
        let row = |i: usize| self.heights[i] + (self.heights[i + 1] - self.heights[i]) * f.x;
        row(i) + (row(i + FINE) - row(i)) * f.y
    }
}

/// A cubic B-spline over the nodes: between straight pieces the road would
/// have a kink every [`APART`] metres.
fn rounded(nodes: &[f32]) -> Vec<f32> {
    let weights: [[f32; 4]; BETWEEN] = std::array::from_fn(|k| {
        let t = k as f32 / BETWEEN as f32;
        let (t2, t3) = (t * t, t * t * t);
        [1. - 3. * t + 3. * t2 - t3, 4. - 6. * t2 + 3. * t3, 1. + 3. * t + 3. * t2 - 3. * t3, t3].map(|w| w / 6.)
    });
    let along = |i: usize, node: &dyn Fn(usize) -> f32| -> f32 {
        weights[i % BETWEEN].iter().enumerate().map(|(k, w)| w * node((i / BETWEEN + k).saturating_sub(1).min(NODES - 1))).sum()
    };
    let rows: Vec<f32> = (0..NODES).flat_map(|y| (0..FINE).map(move |x| (x, y))).map(|(x, y)| along(x, &|i| nodes[y * NODES + i])).collect();
    (0..FINE * FINE).map(|i| along(i / FINE, &|y| rows[y * FINE + i % FINE])).collect()
}

/// Every road as places tied to their neighbours. `ways` come with their
/// tile's centre from the anchor.
fn places<'a>(ways: impl Iterator<Item = (Vec2, &'a Way)>) -> (Vec<Place>, Squares) {
    let mut places: Vec<Place> = vec![];
    let mut ends = vec![];
    for (by, way) in ways {
        let vault = way.structure && way.line.windows(2).map(|w| w[0].distance(w[1])).sum::<f32>() >= tunnel::LONG;
        let mut last = None;
        for w in way.line.windows(2) {
            let (a, b) = (w[0] + by, w[1] + by);
            let long = a.distance(b);
            if long < 1e-3 { continue; }
            let steps = (long / EVERY).ceil();
            for k in usize::from(last.is_some())..=steps as usize {
                let at = a.lerp(b, k as f32 / steps);
                if at.abs().max_element() > REACH { ends.extend(last.take()); continue; }
                let i = places.len();
                let shared = way.class == Class::Restricted;
                places.push(Place { at, along: (b - a) / long, half: way.half, shared, structure: way.structure, vault, next: vec![], lift: 0. });
                match last {
                    Some(j) => { places[i].next.push(j); places[j].next.push(i); }
                    None => ends.push(i),
                }
                last = Some(i);
            }
        }
        ends.extend(last);
    }
    let mut squares = Squares::new();
    for (i, p) in places.iter().enumerate() { squares.entry(square(p.at)).or_default().push(i as u32); }
    for end in ends {
        let at = places[end].at;
        let others: Vec<usize> = within(&squares, at - TOUCH, at + TOUCH).filter(|&i| i != end && places[i].at.distance(at) < TOUCH).collect();
        for i in others {
            if !places[end].next.contains(&i) { places[end].next.push(i); places[i].next.push(end); }
        }
    }
    (places, squares)
}

impl Land {
    /// `height` lies on a grid of [`WIDE`]² about the anchor, `route` is
    /// where we drive, in order. It still has to be surveyed and raised.
    pub fn new<'a>(height: Vec<f32>, ways: impl Iterator<Item = (Vec2, &'a Way)>, route: Vec<Vec2>) -> Self {
        let (places, squares) = places(ways);
        Self { height, ours: Ours { heights: vec![] }, route, places, squares }
    }

    /// Finds how high our road is. None if nothing says so.
    pub fn surveyed(mut self) -> Option<Self> {
        let runs: Vec<_> = self.route.chunk_by(|a, b| a.distance(*b) < GAP).filter(|run| run.len() > 1).map(|run| self.run(run)).collect();
        self.ours = Ours::new(&runs)?;
        Some(self)
    }

    /// How high our road is around the anchor, metres above there: [`FINE`]²
    /// places, [`SPACING`] metres apart.
    pub fn climb(&self) -> Vec<f32> {
        let here = self.ours.at(Vec2::ZERO);
        self.ours.heights.iter().map(|h| h - here).collect()
    }

    /// The terrain at a point, NaN where unknown.
    fn terrain(&self, p: Vec2) -> f32 {
        let at = p / STEP + WIDE as f32 / 2. - 0.5;
        if at.cmplt(Vec2::ZERO).any() || at.cmpge(Vec2::splat(WIDE as f32 - 1.)).any() { return f32::NAN; }
        let (i, f) = (at.y as usize * WIDE + at.x as usize, at.fract());
        let row = |i: usize| self.height[i] + (self.height[i + 1] - self.height[i]) * f.x;
        row(i) + (row(i + WIDE) - row(i)) * f.y
    }

    /// How far the terrain lies above our road at a cell of the field. NaN
    /// where unknown.
    pub fn above(&self, i: usize) -> f32 {
        const IN: usize = (WIDE - SIZE) / 2;
        self.height[(i / SIZE + IN) * WIDE + i % SIZE + IN] - self.ours.at(centre(i))
    }

    /// The places of the bridge or tunnel we are on at a point of a run.
    fn carrying<'a>(&'a self, run: &'a [Vec2], i: usize) -> impl Iterator<Item = usize> + 'a {
        let along = (run[(i + 1).min(run.len() - 1)] - run[i.saturating_sub(1)]).normalize_or_zero();
        within(&self.squares, run[i] - 2. * WITHIN, run[i] + 2. * WITHIN).map(|k| (k, &self.places[k]))
            .filter(move |(_, p)| p.structure && p.at.distance(run[i]) < WITHIN.max(p.half) && p.along.perp_dot(along).abs() < ASKEW).map(|(k, _)| k)
    }

    /// Where we drive on a bridge or in a tunnel, how far that is level to
    /// either side. Nothing over a tunnel may come down into it, whatever
    /// crosses there.
    pub fn carried(&self, mut each: impl FnMut(Vec2, f32)) {
        for run in self.route.chunk_by(|a, b| a.distance(*b) < GAP) {
            for i in 0..run.len() { self.carrying(run, i).map(|k| &self.places[k]).for_each(|p| each(p.at, p.half + INSIDE[usize::from(p.vault)])); }
        }
    }

    /// Goes along both sides of every road on the ground and of the underpasses
    /// we drive through: from one place to the next, their ways out from the
    /// middle, and half the width there.
    pub fn sides(&self, mut each: impl FnMut([Vec2; 2], [Vec2; 2], f32)) {
        let mut ours = vec![false; self.places.len()];
        for run in self.route.chunk_by(|a, b| a.distance(*b) < GAP) {
            for i in 0..run.len() {
                for k in self.carrying(run, i).filter(|&k| !self.places[k].vault) { ours[k] = true; }
            }
        }
        let shown = |i: usize| !self.places[i].structure || ours[i];
        for (i, p) in self.places.iter().enumerate().filter(|(i, _)| shown(*i)) {
            for q in p.next.iter().filter(|&&j| j < i && shown(j)).map(|&j| &self.places[j]).filter(|q| q.along.dot(p.along).abs() > 0.8) {
                // Its own way on, not another road that meets it here.
                if (p.at - q.at).normalize_or_zero().dot(p.along).abs() < 0.8 || (p.half - q.half).abs() > 0.5 { continue; }
                let turn = if q.along.dot(p.along) < 0. { -1. } else { 1. };
                for side in [-1., 1.] { each([q.at, p.at], [q.along.perp() * turn * side, p.along.perp() * side], p.half.max(q.half)); }
            }
        }
    }

    /// A stretch we drive, and the road before and after it.
    fn run(&self, run: &[Vec2]) -> Vec<(Vec2, f32)> {
        let level = |i: usize| {
            let carried = self.carrying(run, i).next().is_some();
            (run[i], if carried { f32::NAN } else { self.terrain(run[i]) })
        };
        let mut all = self.onward(run[0], run[0] - run[1]);
        all.reverse();
        all.extend((0..run.len()).map(level));
        all.extend(self.onward(run[run.len() - 1], run[run.len() - 1] - run[run.len() - 2]));
        all
    }

    /// The road past an end of the route, straight on wherever it forks.
    fn onward(&self, from: Vec2, dir: Vec2) -> Vec<(Vec2, f32)> {
        let mut dir = dir.normalize_or_zero();
        let mut out = vec![];
        let start = self.places.iter().enumerate().filter(|(_, p)| p.at.distance(from) < 2. * EVERY && p.along.perp_dot(dir).abs() < ASKEW)
            .min_by(|a, b| a.1.at.distance_squared(from).total_cmp(&b.1.at.distance_squared(from)));
        let Some((mut here, _)) = start else { return out };
        for _ in 0..(3. * REACH / EVERY) as usize {
            let at = self.places[here].at;
            let ahead = |i: &usize| (self.places[*i].at - at).normalize_or_zero().dot(dir);
            let Some(next) = self.places[here].next.iter().copied().max_by(|a, b| ahead(a).total_cmp(&ahead(b))).filter(|i| ahead(i) > 0.7) else { break };
            dir = (dir + self.places[next].at - at).normalize_or_zero();
            here = next;
            out.push((self.places[here].at, self.level(&self.places[here])));
        }
        out
    }

    /// The terrain across the road there, NaN below a bridge.
    fn level(&self, p: &Place) -> f32 {
        if p.structure { return f32::NAN; }
        [-0.5, 0., 0.5].map(|k| self.terrain(p.at + p.along.perp() * k * p.half)).iter().sum::<f32>() / 3.
    }

    /// Finds every road's height above ours.
    pub fn raised(mut self) -> Self {
        let raw: Vec<f32> = self.places.iter().map(|p| self.level(p) - self.ours.at(p.at)).collect();
        let mut lift: Vec<f32> = raw.iter().map(|&h| if h.is_finite() { h } else { 0. }).collect();
        for _ in 0..SWEEPS {
            for (i, p) in self.places.iter().enumerate() {
                let (h, w) = if raw[i].is_finite() { (raw[i], 1.) } else { (0., 0.) };
                // Only one side would pull a dead end down the hill.
                let stiff = if p.next.len() < 2 { 1. } else { STIFF };
                let sum: f32 = p.next.iter().map(|&j| lift[j]).sum();
                let weight = w + stiff * p.next.len() as f32;
                if weight > 0. { lift[i] = (h + stiff * sum) / weight; }
            }
        }
        for (p, v) in self.places.iter_mut().zip(lift) { p.lift = felt(v, LEVEL); }
        self
    }

    /// Goes along the way we drive, a cell at a time.
    pub fn driven(&self, mut each: impl FnMut(Vec2)) {
        for w in self.route.windows(2) {
            let long = w[0].distance(w[1]);
            if long >= GAP { continue; }
            let steps = (long / STEP).ceil().max(1.);
            for k in 0..=steps as usize { each(w[0].lerp(w[1], k as f32 / steps)); }
        }
    }

    /// Goes along every road on the ground: its middle, half its width and
    /// its height above ours, a cell at a time. The last flag is for
    /// shared drives where yards reach the road.
    pub fn roads(&self, mut each: impl FnMut(Vec2, f32, f32, bool)) {
        for (i, p) in self.places.iter().enumerate().filter(|(_, p)| !p.structure) {
            for q in p.next.iter().filter(|&&j| j < i).map(|&j| &self.places[j]).filter(|q| !q.structure) {
                let steps = (p.at.distance(q.at) / STEP).ceil().max(1.);
                for k in 0..=steps as usize {
                    let t = k as f32 / steps;
                    each(p.at.lerp(q.at, t), p.half + (q.half - p.half) * t, p.lift + (q.lift - p.lift) * t, p.shared || q.shared);
                }
            }
            if p.next.is_empty() { each(p.at, p.half, p.lift, p.shared); }
        }
    }

    /// Whether part `id` of `plan` lies on it, `by` metres from the anchor.
    pub fn reaches(plan: &Plan, id: u32, by: Vec2) -> bool {
        let part = &plan.parts[id as usize];
        (Vec2::from(part.min) + by).max_element() <= REACH && (Vec2::from(part.max) + by).min_element() >= -REACH
    }

    /// How high part `id` of `plan` stands, `by` metres from the anchor. One
    /// height counts for all of it: no house leans.
    pub fn stand(&self, plan: &Plan, id: u32, by: Vec2) -> f32 {
        if !Self::reaches(plan, id, by) { return 0.; }
        let part = &plan.parts[id as usize];
        let (lo, hi) = (Vec2::from(part.min), Vec2::from(part.max));
        // About forty points, and at least one.
        let step = ((hi.x - lo.x) * (hi.y - lo.y) / 40.).sqrt().max(1.);
        let mut under = vec![];
        for i in 0..((hi.x - lo.x) / step).ceil() as usize {
            for j in 0..((hi.y - lo.y) / step).ceil() as usize {
                let p = lo + (Vec2::new(i as f32, j as f32) + 0.5) * step;
                let above = self.terrain(p + by) - self.ours.at(p + by);
                if above.is_finite() && plan.inside(id, p.into()) { under.push(above); }
            }
        }
        if under.is_empty() { return 0.; }
        let door = (under.len() as f32 * DOOR) as usize;
        let door = *under.select_nth_unstable_by(door, f32::total_cmp).1;
        let (mut gap, mut street) = (f32::INFINITY, 0.);
        for p in within(&self.squares, lo + by - STREET, hi + by + STREET).map(|i| &self.places[i]).filter(|p| !p.structure) {
            // Most are farther from the box around it already.
            let at = p.at - by;
            if at.distance(at.clamp(lo, hi)) - p.half >= gap { continue; }
            let past = plan.distance(id, at.into()) - p.half;
            if past < gap { (gap, street) = (past, p.lift); }
        }
        let up = door - street;
        (street + felt(up.min((gap - CELLAR[0]).max(0.) * CELLAR[1]), PLINTH) - felt(-up, PLINTH)).clamp(0., MOST)
    }
}
