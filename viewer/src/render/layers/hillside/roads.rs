//! How high the land, the roads and the houses around lie above the road we
//! drive. The scene follows our road, so every height counts from it: along
//! the route, and on along the road it leads onto. Any other road gets one
//! height across and a smooth one along, from where it leaves ours. A house
//! stands as high as its street, or as its door lies above or below that.
//!
//! All of it reaches farther than the raised ground ([`super::Field`]): what
//! lies beyond says how high our road is and where the others come from.
mod profile;

use super::{bilinear, border, centre, felt, MOST, SIZE, SLOPE, STEP};
use crate::analysis::geometry::length;
use crate::render::layers::bridges::tunnel::{self, Beside, BACK, STRAYS};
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
/// Metres across the road between two heights read there. Map, GPS and survey
/// agree within two of these.
const ACROSS: f32 = 2.;
/// Ground that leans by more than this across the road is no road, but a bank
/// beside it or the slope below a viaduct.
const LEANS: f32 = 0.08;
/// How far the other carriageway counts where ours can't be read.
const TWIN: f32 = 0.3;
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
    class: Class,
    /// A motorway or the like, and one carriageway of it.
    fast: bool,
    divided: bool,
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
    /// Where the car is, and its heading.
    car: [Vec2; 2],
    places: Vec<Place>,
    /// The places by squares of [`SQUARE`].
    squares: Squares,
    /// The most a place can lie above our road, for those beside us.
    bound: Vec<f32>,
}

/// A point of our road.
struct Station {
    at: Vec2,
    along: Vec2,
    /// The place on the map we are at.
    own: Option<usize>,
    /// In a tunnel, also where the map shows none near.
    inside: bool,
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

/// A point of our road.
struct Known {
    at: Vec2,
    heading: Vec2,
    /// Metres driven up to here.
    driven: f32,
    height: f32,
    slope: Vec2,
}

/// Where our road passes over itself there is one surface for two heights:
/// the pass nearer to the car counts, by metres driven.
fn sooner(known: &mut Vec<Known>, [car, heading]: [Vec2; 2]) {
    /// Metres between two passes, and between their heights.
    const CROSSES: [f32; 2] = [8., 2.];
    /// The other pass doesn't count for so far either way, metres.
    const LEAVES: f32 = 45.;
    let off = |k: &Known| k.at.distance_squared(car) + if k.heading.dot(heading) < 0.7 { 1e4 } else { 0. };
    let Some(here) = known.iter().min_by(|a, b| off(a).total_cmp(&off(b))).map(|k| k.driven) else { return };
    let mut squares = Squares::new();
    for (i, k) in known.iter().enumerate() { squares.entry(square(k.at)).or_default().push(i as u32); }
    let away = |k: &Known| (k.driven - here).abs();
    let given_up: Vec<f32> = known.iter().filter(|k| within(&squares, k.at - CROSSES[0], k.at + CROSSES[0]).map(|j| &known[j]).any(|j| {
        away(j) < away(k) && (j.driven - k.driven).abs() > LEAVES && (j.height - k.height).abs() > CROSSES[1] && j.at.distance(k.at) < CROSSES[0]
    })).map(|k| k.driven).collect();
    // Both are in order.
    known.retain(|k| {
        let next = given_up.partition_point(|&d| d < k.driven - LEAVES);
        given_up.get(next).is_none_or(|&d| d > k.driven + LEAVES)
    });
}

/// Height of our road above the sea, as a smooth field about the anchor:
/// [`FINE`]² places [`SPACING`] metres apart, rows from the south.
struct Ours {
    heights: Vec<f32>,
}

/// Every which of them says how high our road is around it.
const TELLS: usize = 3;
const NODES: usize = 57;
const APART: f32 = 2. * REACH / (NODES - 1) as f32;
/// Finer places between two nodes. The road is drawn along them.
const BETWEEN: usize = 4;
pub const FINE: usize = (NODES - 1) * BETWEEN + 1;
pub const SPACING: f32 = APART / BETWEEN as f32;

impl Ours {
    /// The heights along our road, and in between them all elsewhere.
    /// The nearest counts by far the most, but what lies inside a bend must
    /// not jump from one end of it to the other. Each goes on at its grade,
    /// or land far to the side would count from wherever the road ends.
    fn new(known: &[Known]) -> Option<Self> {
        let node = |i: usize| {
            let p = Vec2::new((i % NODES) as f32, (i / NODES) as f32) * APART - REACH;
            let (sum, weight) = known.iter().fold((0., 0.), |(sum, weight), k| {
                let by = p - k.at;
                let w = (by.length_squared() + 4.).powi(-2);
                (sum + w * (k.height + k.slope.dot(by)), weight + w)
            });
            sum / weight
        };
        (!known.is_empty()).then(|| Self { heights: rounded(&(0..NODES * NODES).map(node).collect::<Vec<_>>()) })
    }

    fn at(&self, p: Vec2) -> f32 {
        let at = ((p + REACH) / SPACING).clamp(Vec2::ZERO, Vec2::splat((FINE - 1) as f32 - 1e-3));
        bilinear(&self.heights, FINE, at)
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
        let vault = way.structure && length(&way.line) >= tunnel::LONG;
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
                let fast = !way.link && way.class >= Class::Trunk;
                places.push(Place { at, along: (b - a) / long, half: way.half, class: way.class, fast, divided: fast && way.oneway, structure: way.structure, vault, next: vec![], lift: 0. });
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

impl Place {
    /// Whether the other is right beside, on the other carriageway of the same road.
    fn twin(&self, other: &Place) -> bool {
        self.divided && other.divided && self.class == other.class && self.apart(other) > self.half
            && (other.at - self.at).dot(self.along).abs() < 2. * EVERY
    }

    /// Metres across the road from its middle to the other's.
    fn apart(&self, other: &Place) -> f32 {
        (other.at - self.at).perp_dot(self.along).abs()
    }

    /// Metres between the two roads.
    fn gap(&self, other: &Place) -> f32 {
        self.apart(other) - self.half - other.half
    }
}

/// Height of a strip of ground from three [`ACROSS`] it, and how much it leans.
fn strip([a, b, c]: [f32; 3]) -> Option<(f32, f32)> {
    let mean = (a + b + c) / 3.;
    mean.is_finite().then(|| (mean, (a - b).abs().max((b - c).abs()) / ACROSS))
}

/// How far ground that leans so much counts as a road.
fn trusted(leans: f32) -> f32 {
    1. / (1. + (leans / LEANS).powi(2))
}

impl Land {
    /// `height` lies on a grid of [`WIDE`]² about the anchor, `route` is
    /// where we drive, in order, and `car` its place and heading. It still has to be surveyed and raised.
    pub fn new<'a>(height: Vec<f32>, ways: impl Iterator<Item = (Vec2, &'a Way)>, route: Vec<Vec2>, car: [Vec2; 2]) -> Self {
        let (places, squares) = places(ways);
        let bound = vec![f32::INFINITY; places.len()];
        Self { height, ours: Ours { heights: vec![] }, route, car, places, squares, bound }
    }

    /// Finds how high our road is. None if nothing says so.
    pub fn surveyed(mut self) -> Option<Self> {
        let (mut known, mut driven) = (vec![], 0.);
        for run in self.route.chunk_by(|a, b| a.distance(*b) < GAP).filter(|run| run.len() > 1) {
            let stations = self.stations(run);
            let seen: Vec<_> = stations.iter().enumerate().map(|(i, s)| {
                let step = if i > 0 { s.at.distance(stations[i - 1].at) } else { 0. };
                self.seen(s, step)
            }).collect();
            if let Some(heights) = profile::settle(&seen) {
                for (i, s) in stations.iter().enumerate() {
                    driven += seen[i].step;
                    let (a, b) = (i.saturating_sub(1), (i + 1).min(stations.len() - 1));
                    let by = stations[b].at - stations[a].at;
                    known.push(Known { at: s.at, heading: by.normalize_or_zero(), driven, height: heights[i], slope: by * (heights[b] - heights[a]) / by.length_squared().max(1.) });
                }
            }
            for s in &stations { Self::beside(&self.places, &self.squares, s, |i, most| self.bound[i] = self.bound[i].min(most)); }
        }
        sooner(&mut known, self.car);
        self.ours = Ours::new(&known.into_iter().step_by(TELLS).collect::<Vec<_>>())?;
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
        bilinear(&self.height, WIDE, at)
    }

    /// How far the terrain lies above our road at a cell of the field. NaN
    /// where unknown.
    pub fn above(&self, i: usize) -> f32 {
        const IN: usize = (WIDE - SIZE) / 2;
        self.height[(i / SIZE + IN) * WIDE + i % SIZE + IN] - self.ours.at(centre(i))
    }

    /// The places that run along `along` within reach of a point, and how far off.
    fn alongside<'a>(places: &'a [Place], squares: &'a Squares, at: Vec2, along: Vec2, reach: f32) -> impl Iterator<Item = (usize, f32)> + 'a {
        within(squares, at - reach, at + reach).filter(move |&k| places[k].along.perp_dot(along).abs() < ASKEW)
            .map(move |k| (k, places[k].at.distance(at))).filter(move |k| k.1 < reach)
    }

    fn heading(run: &[Vec2], i: usize) -> Vec2 {
        (run[(i + 1).min(run.len() - 1)] - run[i.saturating_sub(1)]).normalize_or_zero()
    }

    /// The places of the bridge or tunnel we are on at a point of a run.
    fn carrying<'a>(&'a self, run: &'a [Vec2], i: usize) -> impl Iterator<Item = usize> + 'a {
        Self::alongside(&self.places, &self.squares, run[i], Self::heading(run, i), 2. * WITHIN)
            .filter(move |&(k, d)| self.places[k].structure && d < WITHIN.max(self.places[k].half)).map(|k| k.0)
    }

    /// The place on the map we are at along a run, and whether that is in a
    /// tunnel.
    fn own(&self, run: &[Vec2]) -> Vec<(Option<usize>, bool)> {
        let near: Vec<_> = (0..run.len()).map(|i| {
            let mut near = [(None, f32::INFINITY); 2];
            let mut portal = false;
            for (k, d) in Self::alongside(&self.places, &self.squares, run[i], Self::heading(run, i), STRAYS) {
                let p = &self.places[k];
                portal |= p.vault && (p.next.len() < 2 || p.next.iter().any(|&j| !self.places[j].vault));
                // A street beside a short bridge isn't on it.
                if p.structure && !p.vault && d > WITHIN.max(p.half) { continue; }
                let best = &mut near[usize::from(p.vault)];
                if d < best.1 { *best = (Some(k), d); }
            }
            (near, portal)
        }).collect();
        let inside = tunnel::inside(near.iter().map(|&([ground, tunnel], portal)| Beside { ground: ground.1, tunnel: tunnel.1, portal }));
        near.iter().zip(inside).map(|((near, _), inside)| (near[usize::from(inside)].0, inside)).collect()
    }

    /// Where we drive on a bridge or in a tunnel, how far that is level to
    /// either side. Nothing over a tunnel may come down into it, whatever
    /// crosses there. While we are astray in one it is level as much wider,
    /// also a while past its end: the way ahead leads back to its line, but
    /// the position doesn't yet.
    pub fn carried(&self, mut each: impl FnMut(Vec2, f32)) {
        let runs: Vec<_> = self.route.chunk_by(|a, b| a.distance(*b) < GAP).map(|run| (run, self.own(run))).collect();
        let near = runs.iter().flat_map(|(run, own)| run.iter().zip(own)).filter(|(at, own)| own.1 && at.distance(self.car[0]) < BACK);
        let astray = near.filter_map(|(at, own)| own.0.map(|k| &self.places[k]).map(|p| ((*at - p.at).perp_dot(p.along).abs(), p.half)))
            .filter(|(off, half)| off > half).map(|a| a.0).fold(0., f32::max);
        let mut out = f32::INFINITY;
        for (run, own) in runs {
            for (i, (own, inside)) in own.into_iter().enumerate() {
                out = if inside { 0. } else if i > 0 { out + run[i].distance(run[i - 1]) } else { out };
                if astray > 0. && out < BACK { each(run[i], own.map_or(0., |k| self.places[k].half) + INSIDE[1] + astray * ((BACK - out) / 30.).min(1.)); }
                self.carrying(run, i).map(|k| &self.places[k]).for_each(|p| each(p.at, p.half + INSIDE[usize::from(p.vault)]));
                // Off its line on the map we are inside all the same.
                if inside { each(run[i], own.map_or(0., |k| self.places[k].half) + INSIDE[1]); }
            }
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
    fn stations(&self, run: &[Vec2]) -> Vec<Station> {
        let mut all = self.onward(run[0], run[0] - run[1]);
        all.reverse();
        all.extend(self.own(run).into_iter().enumerate().map(|(i, (own, inside))| Station { at: run[i], along: Self::heading(run, i), own, inside }));
        all.extend(self.onward(run[run.len() - 1], run[run.len() - 1] - run[run.len() - 2]));
        all
    }

    /// What the survey says about our road at a point of it: the flattest
    /// strip across, a few metres to either side at most, or the other
    /// carriageway where ours has none.
    fn seen(&self, s: &Station, step: f32) -> profile::Point {
        let own = s.own.map(|k| &self.places[k]);
        let (steepest, smooth) = match own {
            Some(p) if p.fast => (0.09, 40.),
            Some(p) if p.class >= Class::Secondary => (0.16, 18.),
            _ => (0.28, 12.),
        };
        let (mut height, mut trust) = (0., 0.);
        if !s.inside && !own.is_some_and(|p| p.structure) {
            let across: [f32; 9] = std::array::from_fn(|k| self.terrain(s.at + s.along.perp() * (k as f32 - 4.) * ACROSS));
            let mut least = f32::INFINITY;
            for k in 2..7 {
                let Some((h, leans)) = strip([across[k - 1], across[k], across[k + 1]]) else { continue };
                let cost = (leans / LEANS).powi(2) + ((k as f32 - 4.) * ACROSS / 3.).powi(2);
                if cost < least { (least, height, trust) = (cost, h, trusted(leans)); }
            }
        }
        if let Some(own) = own.filter(|p| p.divided && !s.inside) {
            for (k, _) in Self::alongside(&self.places, &self.squares, s.at, s.along, STRAYS) {
                let p = &self.places[k];
                if p.structure || !own.twin(p) || own.gap(p) > ACROSS { continue; }
                let Some((h, leans)) = strip([-1., 0., 1.].map(|k| self.terrain(p.at + p.along.perp() * k * ACROSS))) else { continue };
                if TWIN * trusted(leans) > trust { (height, trust) = (h, TWIN * trusted(leans)); }
            }
        }
        profile::Point { step, height, trust, steepest, smooth }
    }

    /// Visits the other carriageway of our road, and the most it can lie above
    /// ours: there is only so much room for a bank between them. A survey
    /// shows it on the roof of its tunnel, or as it was before the last works.
    fn beside(places: &[Place], squares: &Squares, s: &Station, mut each: impl FnMut(usize, f32)) {
        let Some(own) = s.own.map(|k| &places[k]).filter(|p| p.divided) else { return };
        for (k, _) in Self::alongside(places, squares, own.at, own.along, STRAYS).filter(|&(k, _)| own.twin(&places[k])) {
            each(k, own.gap(&places[k]).max(0.) * SLOPE);
        }
    }

    /// The road past an end of the route, straight on wherever it forks.
    fn onward(&self, from: Vec2, dir: Vec2) -> Vec<Station> {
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
            out.push(Station { at: self.places[here].at, along: self.places[here].along, own: Some(here), inside: self.places[here].vault });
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
        let raw: Vec<f32> = self.places.iter().zip(&self.bound).map(|(p, &most)| {
            let up = self.level(p) - self.ours.at(p.at);
            if up > most { most } else { up }
        }).collect();
        let mut lift: Vec<f32> = raw.iter().map(|&h| if h.is_finite() { h } else { 0. }).collect();
        for _ in 0..SWEEPS {
            for (i, p) in self.places.iter().enumerate() {
                let (h, w) = if raw[i].is_finite() { (raw[i], 1.) } else { (0., 0.) };
                // Only one side would pull a dead end down the hill.
                let stiff = if p.next.len() < 2 { 1. } else { STIFF };
                let sum: f32 = p.next.iter().map(|&j| lift[j]).sum();
                let weight = w + stiff * p.next.len() as f32;
                if weight > 0. { lift[i] = ((h + stiff * sum) / weight).min(self.bound[i]); }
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
        let shared = |p: &Place| p.class == Class::Restricted;
        for (i, p) in self.places.iter().enumerate().filter(|(_, p)| !p.structure) {
            for q in p.next.iter().filter(|&&j| j < i).map(|&j| &self.places[j]).filter(|q| !q.structure) {
                let steps = (p.at.distance(q.at) / STEP).ceil().max(1.);
                for k in 0..=steps as usize {
                    let t = k as f32 / steps;
                    each(p.at.lerp(q.at, t), p.half + (q.half - p.half) * t, p.lift + (q.lift - p.lift) * t, shared(p) || shared(q));
                }
            }
            if p.next.is_empty() { each(p.at, p.half, p.lift, shared(p)); }
        }
    }

    /// The most part `id` of `plan` can rise with the ground around it, `by`
    /// metres from the anchor. Any more would stand on a tower.
    pub fn most(plan: &Plan, id: u32, by: Vec2) -> f32 {
        let part = &plan.parts[id as usize];
        border(Vec2::from(part.min) + by).min(border(Vec2::from(part.max) + by)).min(MOST)
    }

    /// How high part `id` of `plan` stands, `by` metres from the anchor. One
    /// height counts for all of it: no house leans.
    pub fn stand(&self, plan: &Plan, id: u32, by: Vec2) -> f32 {
        let most = Self::most(plan, id, by);
        if most <= 0. { return 0.; }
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
        (street + felt(up.min((gap - CELLAR[0]).max(0.) * CELLAR[1]), PLINTH) - felt(-up, PLINTH)).clamp(0., most)
    }
}

#[cfg(test)]
mod replay;
