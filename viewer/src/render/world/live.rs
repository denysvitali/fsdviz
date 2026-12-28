//! What the car sees of the road against what the map says of it. The map is
//! context: its paint is moved onto the lines the car sees, and where there
//! are none to move it onto, the car is right. Pure, tested natively. Places
//! are scene (x, z) in metres.
use crate::analysis::pose::{pose_at, relative, PoseSample};
use crate::log::model::{Lane, Log};
use crate::render::layers::road_wear::curve;
use crate::scenery::snap::{Estimate, MAX_YAW};
use glam::Vec2;
use std::collections::{HashMap, VecDeque};
use std::ops::Range;

/// Lines are searched for this far to either side, metres.
const REACH: f32 = 2.4;
/// A line of the map this near a seen one is the same, metres.
const SAME: f32 = 0.3;
/// Lane lines are this wide, metres.
const WIDTHS: Range<f32> = 0.05..0.5;
/// Metres between two looks, and the shortest stretch that proves the map wrong.
const STEP: f32 = 2.;
const PROOF: f32 = 9.;
/// The car's sight of a line is good up to here, metres.
const CLEAR: f32 = 45.;

/// A closed outline of the map's paint.
pub struct Shape {
    ring: Vec<Vec2>,
    lo: Vec2,
    hi: Vec2,
}

impl Shape {
    pub fn new(ring: Vec<Vec2>) -> Option<Self> {
        let lo = ring.iter().copied().reduce(Vec2::min)?;
        let hi = ring.iter().copied().reduce(Vec2::max)?;
        Some(Self { ring, lo, hi })
    }

    /// Where a line across `at` meets it: the middle of each stripe about as
    /// wide as a lane line that runs `along`, metres in the direction `side`.
    fn across(&self, at: Vec2, side: Vec2, along: Vec2, out: &mut Vec<f32>) {
        if (at + REACH).cmplt(self.lo).any() || (at - REACH).cmpgt(self.hi).any() { return; }
        let mut hits: Vec<f32> = vec![];
        for i in 0..self.ring.len() {
            let (a, b) = (self.ring[i] - at, self.ring[(i + 1) % self.ring.len()] - at);
            let (u, v) = (a.dot(along), b.dot(along));
            if (u < 0.) == (v < 0.) { continue; }
            // A stop line's long side runs across.
            if (b - a).normalize_or_zero().dot(along).abs() < 0.94 { return; }
            hits.push((a + (b - a) * (u / (u - v))).dot(side));
        }
        hits.sort_by(f32::total_cmp);
        out.extend(hits.chunks_exact(2).filter(|h| WIDTHS.contains(&(h[1] - h[0]))).map(|h| (h[0] + h[1]) / 2.).filter(|o| o.abs() < REACH));
    }
}

/// A line the car sees now.
pub struct Line {
    pub points: Vec<Vec2>,
    pub dashed: bool,
}

/// One place on a seen line, and the map's lines beside it.
pub struct Look {
    pub at: Vec2,
    /// To its right.
    side: Vec2,
    pub offsets: Vec<f32>,
    pub line: usize,
}

pub fn look(lines: &[Line], paint: &[Shape]) -> Vec<Look> {
    let mut out = vec![];
    for (line, l) in lines.iter().enumerate() {
        let mut left = 0.;
        for w in l.points.windows(2) {
            let (length, along) = (w[0].distance(w[1]), (w[1] - w[0]).normalize_or_zero());
            if length <= 0. { continue; }
            while left < length {
                let at = w[0] + along * left;
                left += STEP;
                if at.length() > CLEAR { continue; }
                // Ahead is −z: right of it is +x.
                let side = Vec2::new(-along.y, along.x);
                let mut offsets = vec![];
                for shape in paint { shape.across(at, side, along, &mut offsets); }
                out.push(Look { at, side, offsets, line });
            }
            left -= length;
        }
    }
    out
}

/// Metres of a bin of [`Votes`], and the bins to either side of none.
const BIN: f32 = 0.05;
const BINS: usize = 80;

/// Which shift would lay the map's lines on the car's, over the last seconds:
/// one look at a few dashes fits many, the same lane for a while only one.
/// Shifts count from GPS alone.
pub struct Votes(Vec<f32>);

impl Default for Votes {
    fn default() -> Self {
        Self(vec![0.; 2 * BINS + 1])
    }
}

impl Votes {
    /// What is left of older looks at each new one.
    const KEEP: f32 = 0.86;

    /// `base` is how far the map was shifted for these looks.
    fn add(&mut self, looks: &[Look], base: f32) {
        self.0.iter_mut().for_each(|v| *v *= Self::KEEP);
        let count = looks.iter().filter(|l| !l.offsets.is_empty()).count().max(8) as f32;
        for l in looks.iter().filter(|l| l.side.x.abs() > 0.8) {
            for o in &l.offsets {
                let at = ((base - o / l.side.x) / BIN + BINS as f32).round() as i32;
                for (k, w) in [(-3, 0.2), (-2, 0.5), (-1, 0.8), (0, 1.), (1, 0.8), (2, 0.5), (3, 0.2)] {
                    if let Some(v) = usize::try_from(at + k).ok().and_then(|i| self.0.get_mut(i)) { *v += w * (1. - 0.2 * o.abs() / REACH) / count; }
                }
            }
        }
    }

    /// The best shift that may be, and how good the best other one is against it.
    fn best(&self, may: impl Fn(f32) -> bool) -> Option<(f32, f32)> {
        let shift = |i: usize| (i as f32 - BINS as f32) * BIN;
        let some: Vec<usize> = (0..self.0.len()).filter(|i| self.0[*i] > 0. && may(shift(*i))).collect();
        let best = some.iter().copied().max_by(|a, b| self.0[*a].total_cmp(&self.0[*b]))?;
        let other = some.iter().filter(|i| i.abs_diff(best) > (0.5 / BIN) as usize).map(|i| self.0[*i]).fold(0., f32::max);
        Some((shift(best), other / self.0[best]))
    }
}

/// The map's lines where the car is about to drive, metres to its right. None if
/// it sees itself on a line: then it may be on one of the map's too.
fn ahead(lines: &[Line], paint: &[Shape]) -> Vec<f32> {
    /// Metres ahead, seen well and driven soon.
    const FAR: f32 = 16.;
    let on = lines.iter().flat_map(|l| l.points.windows(2)).any(|w| {
        let d = w[1] - w[0];
        d.y.abs() > d.x.abs() && (0..4).map(|k| -4. * k as f32).any(|z| {
            let t = (z - w[0].y) / d.y;
            (0. ..=1.).contains(&t) && (w[0].x + d.x * t).abs() < 0.9
        })
    });
    let mut out = vec![];
    if on { return out; }
    for k in 0..=(FAR / STEP) as i32 {
        for shape in paint { shape.across(Vec2::new(0., -STEP * k as f32), Vec2::X, Vec2::NEG_Y, &mut out); }
    }
    out
}

/// How the map has to move for its lines to lie on the car's. None without
/// enough of them, or if two ways would do. Never so that a line comes to lie
/// under the car that it doesn't see there: `ahead` are those near it.
pub fn fit(looks: &[Look], ahead: &[f32], votes: &mut Votes, base: f32) -> Option<Estimate> {
    /// Metres from the middle of the car to a line it is certainly on.
    const ASTRIDE: f32 = 0.7;
    let clear = |right: f32| ahead.iter().filter(|x| (*x + right).abs() < ASTRIDE).count() < 2;
    votes.add(looks, base);
    let seen = looks.iter().filter(|l| !l.offsets.is_empty()).count();
    if seen < 6 { return None; }
    let (best, other) = votes.best(|shift| clear(shift - base))?;
    let (mut right, mut yaw) = (best - base, 0f32);
    for scale in [0.35, 0.25, 0.15, 0.1] {
        // A turn is only believed with lines both near and far.
        let mut m = [[0.02f32, 0.], [0., 12.]];
        let mut b = [0.02 * right, 0.];
        for l in looks {
            let turn = l.side.x * l.at.y - l.side.y * l.at.x;
            let gap = |o: f32| o + right * l.side.x + yaw * turn;
            let Some(o) = l.offsets.iter().copied().min_by(|a, b| gap(*a).abs().total_cmp(&gap(*b).abs())) else { continue };
            let w = (1. - (gap(o) / (2. * scale)).powi(2)).max(0.).powi(2);
            let row = [l.side.x, turn];
            for i in 0..2 {
                b[i] -= w * row[i] * o;
                for j in 0..2 { m[i][j] += w * row[i] * row[j]; }
            }
        }
        let det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
        (right, yaw) = ((b[0] * m[1][1] - b[1] * m[0][1]) / det, ((m[0][0] * b[1] - m[1][0] * b[0]) / det).clamp(-MAX_YAW as f32, MAX_YAW as f32));
    }
    if !clear(right) { return None; }
    let agree = looks.iter().filter(|l| {
        let turn = l.side.x * l.at.y - l.side.y * l.at.x;
        l.offsets.iter().any(|o| (o + right * l.side.x + yaw * turn).abs() < 0.15)
    }).count() as f32;
    let sure = (agree / seen as f32) * (agree / 14.).min(1.) * (1. - other.powi(2) * 0.7);
    (sure > 0.25).then(|| Estimate { right: right.into(), yaw: yaw.into(), confidence: sure.clamp(0., 1.).into() })
}

/// The same for the car's own lane alone, where the map's lanes have another
/// width and no shift fits all lines.
fn centre(lines: &[Line], paint: &[Shape]) -> Option<f32> {
    /// Metres between lane lines.
    const LANE: Range<f32> = 2.3..5.2;
    let mut at = vec![];
    let mut found = vec![];
    for z in (0..=8).map(|k| -STEP * k as f32) {
        let (mut left, mut right) = (f32::NEG_INFINITY, f32::INFINITY);
        for w in lines.iter().flat_map(|l| l.points.windows(2)) {
            let d = w[1] - w[0];
            let t = (z - w[0].y) / d.y;
            if !(0. ..=1.).contains(&t) { continue; }
            let x = w[0].x + d.x * t;
            if x < 0. { left = left.max(x) } else { right = right.min(x) }
        }
        let own = (left + right) / 2.;
        if !LANE.contains(&(right - left)) || own.abs() > 1. { continue; }
        for side in [-2.2, 2.2] {
            found.clear();
            for shape in paint { shape.across(Vec2::new(own + side, z), Vec2::X, Vec2::NEG_Y, &mut found); }
            at.extend(found.iter().map(|x| x + side));
        }
    }
    at.sort_by(f32::total_cmp);
    let mapped: Vec<f32> = at.chunk_by(|a, b| b - a < 0.4).filter(|c| c.len() > 1).map(|c| c.iter().sum::<f32>() / c.len() as f32).collect();
    let mut by: Vec<f32> = mapped.windows(2).filter(|w| LANE.contains(&(w[1] - w[0]))).map(|w| -(w[0] + w[1]) / 2.).collect();
    by.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
    // Between two lanes either would do.
    by.first().copied().filter(|b| b.abs() < 1.7 && by.get(1).is_none_or(|c| c.abs() > b.abs() + 0.5))
}

/// What the car knows better, once the map lies as well as it can.
#[derive(Default, Debug, PartialEq)]
pub struct Differs {
    /// Seen lines the map doesn't have: both ends, and whether they're dashed.
    pub missing: Vec<([Vec2; 2], bool)>,
    /// Places where the map's paint is wrong.
    pub wrong: Vec<Vec2>,
}

/// `sure` says that the map lies right, so that what differs is the road.
/// `plain` tells places where lines run on: in junctions and roundabouts the car
/// joins up pieces that nobody painted.
pub fn differs(lines: &[Line], looks: &[Look], sure: bool, plain: impl Fn(Vec2) -> bool) -> Differs {
    let mut out = Differs::default();
    for (i, line) in lines.iter().enumerate() {
        let looks: Vec<&Look> = looks.iter().filter(|l| l.line == i).collect();
        let nearest = |l: &Look| l.offsets.iter().map(|o| o.abs()).fold(f32::INFINITY, f32::min);
        for run in looks.chunk_by(|a, b| (nearest(a) < SAME) == (nearest(b) < SAME)) {
            if nearest(run[0]) < SAME || (run.len() as f32) * STEP < PROOF || !run.iter().all(|l| plain(l.at)) { continue; }
            // Nothing new is painted next to a map that lies wrong.
            if !sure { continue; }
            out.missing.extend(run.windows(2).map(|w| ([w[0].at, w[1].at], line.dashed)));
            // Lines beside it that no other seen line accounts for.
            for l in run {
                for o in &l.offsets {
                    let p = l.at + l.side * *o;
                    let known = lines.iter().any(|m| m.points.windows(2).any(|w| {
                        let d = w[1] - w[0];
                        p.distance(w[0] + d * ((p - w[0]).dot(d) / d.length_squared().max(1e-6)).clamp(0., 1.)) < SAME
                    }));
                    if !known { out.wrong.push(p); }
                }
            }
        }
    }
    out
}

/// Mapped lines in the middle of the car's own lane, between two it sees: it
/// drives there, whatever the map lies like.
fn astride(lines: &[Line], looks: &[Look]) -> Vec<Vec2> {
    const CLEAR: f32 = 0.6;
    let beside = |p: Vec2| lines.iter().flat_map(|l| l.points.windows(2)).filter_map(|w| {
        let (d, to) = (w[1] - w[0], p - w[0]);
        let t = to.dot(d) / d.length_squared().max(1e-6);
        ((0. ..=1.).contains(&t) && d.y.abs() > d.x.abs()).then(|| p.x - (w[0] + d * t).x)
    }).fold([f32::INFINITY; 2], |[left, right], x| if x >= 0. { [left.min(x), right] } else { [left, right.min(-x)] });
    looks.iter().flat_map(|l| l.offsets.iter().map(|o| l.at + l.side * *o)).filter(|p| {
        let [left, right] = beside(*p);
        left > CLEAR && right > CLEAR && left + right < 4.5 && p.x.abs() < 1.2 && p.y > -30.
    }).collect()
}

/// Metres across the picture of what the map must not show, and its texels.
pub const SPAN: f64 = 96.;
pub const SIZE: usize = 192;
/// Looks that make a line certain: about a second.
const OFTEN: u8 = 5;
/// What was seen this far away is forgotten, metres.
const KEPT: f64 = 90.;

type Cell = (i32, i32);

/// Remembers it in the plane the car's poses are in, so that nothing returns
/// once it is behind. A newer look at a place replaces the older one.
#[derive(Default)]
pub struct Watch {
    /// Seconds of the last lane packet.
    last: Option<f64>,
    /// With how often it was seen.
    missing: HashMap<Cell, ([[f64; 2]; 2], bool, u8)>,
    votes: Votes,
    /// Seconds since when the map didn't lie right.
    unsure: Option<f64>,
    wrong: HashMap<Cell, [f64; 2]>,
    driven: VecDeque<[f64; 2]>,
    /// The last place it was noted.
    here: [f64; 2],
    /// How the map should still move.
    pub estimate: Option<Estimate>,
    /// How far the car's lines lay from the map's at the last look, the median
    /// in metres.
    pub gap: Option<f32>,
    /// Middle of the picture.
    middle: [f64; 2],
}

fn plane(pose: &PoseSample, p: Vec2) -> [f64; 2] {
    let (s, c) = pose.heading.sin_cos();
    let (x, z) = (f64::from(p.x), f64::from(p.y));
    [pose.east + x * s - z * c, pose.north - x * c - z * s]
}

impl Watch {
    /// Takes in the newest lines at or before `time`. True if something is new.
    /// `base` is how far right the lanes hold the map already.
    pub fn see(&mut self, log: &Log, time: f64, car: &PoseSample, base: f32, plain: impl Fn(Vec2) -> bool, paint: impl FnOnce() -> Vec<Shape>) -> bool {
        const PAUSE: f64 = 0.18;
        let Some(i) = log.lanes.packets.index_at(time) else { return false };
        let at = log.lanes.packets.time(i);
        // Sought, or the lanes stopped coming.
        if self.last.is_some_and(|l| !(-0.01..3.).contains(&(at - l))) { *self = Self::default(); }
        if self.last.is_some_and(|l| at - l < PAUSE) || time - at > 1. { return false; }
        let Some(pose) = pose_at(&log.poses, at).filter(|p| !p.gap && p.heading.is_finite()) else { return false };
        self.last = Some(at);
        let lines = seen(log, i);
        let shapes = paint();
        // The registration is the car's now. It moved on since the packet.
        let r = relative(Some(&pose), Some(car));
        let lines: Vec<Line> = lines.into_iter().map(|l| Line {
            points: l.points.iter().map(|p| {
                let (x, z) = (f64::from(p.x), f64::from(p.y));
                Vec2::new((r.dx + r.c * x + r.s * z) as f32, (r.dz - r.s * x + r.c * z) as f32)
            }).collect(),
            ..l
        }).collect();
        let looks = look(&lines, &shapes);
        let ahead = ahead(&lines, &shapes);
        self.estimate = fit(&looks, &ahead, &mut self.votes, base)
            .or_else(|| Some(Estimate { right: centre(&lines, &shapes)?.into(), yaw: 0., confidence: 0.4 }));
        let mut gaps: Vec<f32> = looks.iter().filter_map(|l| l.offsets.iter().map(|o| o.abs()).min_by(f32::total_cmp)).collect();
        gaps.sort_by(f32::total_cmp);
        self.gap = gaps.get(gaps.len() / 2).copied().filter(|_| gaps.len() >= 6);
        let sure = self.estimate.is_some_and(|e| e.confidence > 0.45 && e.right.abs() < 0.15);
        self.unsure = if sure { None } else { self.unsure.or(Some(at)) };
        let mut new = differs(&lines, &looks, sure, &plain);
        if self.unsure.is_some_and(|since| at - since > 1.5) { new.wrong.extend(astride(&lines, &looks)); }
        self.learn(car, &looks, new);
        self.drive(&pose);
        true
    }

    fn learn(&mut self, car: &PoseSample, looks: &[Look], new: Differs) {
        let cell = |p: [f64; 2]| -> Cell { p.map(|v| (v / f64::from(STEP)).round() as i32).into() };
        let middle = |ends: &[[f64; 2]; 2]| [0, 1].map(|k| (ends[0][k] + ends[1][k]) / 2.);
        let beside = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) < 0.6 * f64::from(STEP);
        let around = |(x, y): Cell| (0..9).map(move |i| (x + i % 3 - 1, y + i / 3 - 1));
        for l in looks.iter().filter(|l| l.offsets.iter().any(|o| o.abs() < SAME)) {
            let at = plane(car, l.at);
            for c in around(cell(at)) {
                if self.missing.get(&c).is_some_and(|m| beside(middle(&m.0), at)) { self.missing.remove(&c); }
                if self.wrong.get(&c).is_some_and(|p| beside(*p, at)) { self.wrong.remove(&c); }
            }
        }
        for (ends, dashed) in new.missing {
            let ends = ends.map(|p| plane(car, p));
            let at = middle(&ends);
            let mut count = 1;
            for c in around(cell(at)) {
                if self.missing.get(&c).is_some_and(|m| beside(middle(&m.0), at)) { count = count.max(self.missing.remove(&c).map_or(0, |m| m.2) + 1); }
            }
            self.missing.insert(cell(at), (ends, dashed, count.min(OFTEN)));
        }
        for p in new.wrong {
            let p = plane(car, p);
            self.wrong.insert(cell(p), p);
        }
        let near = |p: &[f64; 2]| (p[0] - car.east).hypot(p[1] - car.north) < KEPT;
        self.missing.retain(|_, m| near(&m.0[0]));
        self.wrong.retain(|_, p| near(p));
    }

    fn drive(&mut self, pose: &PoseSample) {
        let at = [pose.east, pose.north];
        if (self.here[0] - at[0]).hypot(self.here[1] - at[1]) < 0.8 && !self.driven.is_empty() { return; }
        // The whole body, from behind the rear axle to the front.
        self.driven.extend([-0.7, 0.9, 2.4, 3.5].map(|z| plane(pose, Vec2::new(0., -z))));
        while self.driven.len() > 320 { self.driven.pop_front(); }
        self.here = at;
        self.middle = at;
    }

    /// Paint the map lacks: ends in the scene, and only the painted parts of
    /// dashed lines, which are about a third.
    pub fn stripes(&self, car: &PoseSample) -> Vec<[Vec2; 2]> {
        let to = |p: [f64; 2]| { let [x, z] = car.to_scene(p); Vec2::new(x as f32, z as f32) };
        self.missing.values().filter(|m| m.2 >= OFTEN).filter(|(ends, dashed, _)| {
            // Fixed to the ground: along the way it runs.
            let [a, b] = ends;
            let along = [b[0] - a[0], b[1] - a[1]].map(|v| v / (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-6));
            !dashed || (a[0] * along[0] + a[1] * along[1]).rem_euclid(9.) < 3.
        }).map(|(ends, ..)| ends.map(to)).collect()
    }

    /// Red where the map's paint is wrong, green where the car went.
    pub fn picture(&self) -> Vec<[u8; 2]> {
        let mut out = vec![[0; 2]; SIZE * SIZE];
        let texel = SPAN / SIZE as f64;
        let mut disc = |p: &[f64; 2], r: f64, channel: usize| {
            let at = [0, 1].map(|k| (p[k] - self.middle[k]) / texel + SIZE as f64 / 2.);
            let range = |c: f64| ((c - r / texel).floor().max(0.) as usize)..((c + r / texel).ceil().clamp(0., SIZE as f64) as usize);
            for y in range(at[1]) {
                for x in range(at[0]) {
                    if (x as f64 + 0.5 - at[0]).hypot(y as f64 + 0.5 - at[1]) * texel <= r { out[y * SIZE + x][channel] = 255; }
                }
            }
        };
        for p in self.wrong.values() { disc(p, 1.3, 0); }
        for p in &self.driven { disc(p, 1.15, 1); }
        out
    }

    /// From the scene to that picture.
    pub fn placement(&self, car: &PoseSample) -> [[f32; 4]; 2] {
        if self.last.is_none() { return [[0.; 4]; 2]; }
        let (s, c) = car.heading.sin_cos();
        [
            [s / SPAN, -c / SPAN, (car.east - self.middle[0]) / SPAN + 0.5, 1.],
            [-c / SPAN, -s / SPAN, (car.north - self.middle[1]) / SPAN + 0.5, 0.],
        ].map(|r| r.map(|v| v as f32))
    }
}

/// The painted lines of a packet, each once: lanes side by side share them.
fn seen(log: &Log, packet: usize) -> Vec<Line> {
    let mut out: Vec<Line> = vec![];
    for lane in log.lanes.packets.items(packet) {
        for (edge, style) in log.lanes.lines(lane)[1..].iter().zip(lane.styles) {
            let Some(solid) = Lane::paint(style) else { continue };
            let points: Vec<Vec2> = curve(edge).into_iter().map(|[x, z]| Vec2::new(x as f32, z as f32)).collect();
            let Some(mid) = points.get(points.len() / 2) else { continue };
            let twice = out.iter().any(|l| l.points.windows(2).any(|w| {
                let d = w[1] - w[0];
                mid.distance(w[0] + d * ((mid - w[0]).dot(d) / d.length_squared().max(1e-6)).clamp(0., 1.)) < SAME
            }));
            if !twice { out.push(Line { points, dashed: !solid }); }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stripe 12 cm wide ahead, `x` metres to the right, from `a` to `b` metres.
    fn stripe(x: f32, a: f32, b: f32, yaw: f32) -> Shape {
        let turn = |p: Vec2| Vec2::new(p.x + yaw * p.y, p.y - yaw * p.x);
        Shape::new([(x - 0.06, -a), (x + 0.06, -a), (x + 0.06, -b), (x - 0.06, -b)].map(|(x, z)| turn(Vec2::new(x, z))).to_vec()).unwrap()
    }

    fn seen(x: f32) -> Line {
        Line { points: vec![Vec2::new(x, 0.), Vec2::new(x, -20.), Vec2::new(x, -40.)], dashed: false }
    }

    #[test]
    fn moves_the_map_onto_the_lanes() {
        let lines = [seen(-1.7), seen(1.7), seen(5.1)];
        for (off, yaw) in [(0., 0.), (0.4, 0.), (-0.7, 0.01), (0.9, -0.015)] {
            let paint: Vec<_> = [-1.7, 1.7, 5.1].iter().flat_map(|x| (0..7).map(move |k| stripe(x + off, 6. * k as f32, 6. * k as f32 + 3., yaw))).collect();
            let e = fit(&look(&lines, &paint), &ahead(&lines, &paint), &mut Votes::default(), 0.).unwrap();
            assert!((e.right + f64::from(off)).abs() < 0.03 && (e.yaw + f64::from(yaw)).abs() < 0.002 && e.confidence > 0.5, "{off} {yaw}: {e:?}");
        }
        assert_eq!(fit(&look(&lines, &[]), &[], &mut Votes::default(), 0.), None);
    }

    #[test]
    fn centres_a_lane_that_the_map_has_narrower() {
        let lines = [seen(-5.6), seen(-1.8), seen(2.)];
        for off in [-0.9, 0., 0.7] {
            let paint: Vec<_> = [-5.2, -2.1, 1.].iter().flat_map(|x| (0..5).map(move |k| stripe(*x + off, 9. * k as f32, 9. * k as f32 + 5., 0.))).collect();
            let right = centre(&lines, &paint).unwrap();
            assert!((right + off - 0.65).abs() < 0.03, "{off}: {right}");
        }
    }

    #[test]
    fn never_puts_the_car_on_a_line_it_does_not_see() {
        // In the middle of its lane, whose left line is worn off. The next lines
        // lie 1.2 m beside another pair, which would do for them alone.
        let paint: Vec<_> = [-3.0, 0.5, 1.7, 5.1].iter().flat_map(|x| (0..5).map(move |k| stripe(*x + 1.2, 9. * k as f32, 9. * k as f32 + 5., 0.))).collect();
        for lines in [vec![seen(1.7), seen(5.1)], vec![seen(-1.8), seen(1.7)]] {
            let mut votes = Votes::default();
            for _ in 0..20 {
                if let Some(e) = fit(&look(&lines, &paint), &ahead(&lines, &paint), &mut votes, 0.) {
                    assert!([-3.0f32, 0.5, 1.7, 5.1].iter().all(|x| (x + 1.2 + e.right as f32).abs() > 0.6), "{e:?}");
                }
            }
        }
        // Changing lanes it sees the line under itself.
        let lines = [seen(-3.3), seen(0.1), seen(3.5)];
        let paint: Vec<_> = [-3.3, 0.1, 3.5].map(|x| stripe(x + 0.8, 0., 42., 0.)).into_iter().collect();
        let e = fit(&look(&lines, &paint), &ahead(&lines, &paint), &mut Votes::default(), 0.).unwrap();
        assert!((e.right + 0.8).abs() < 0.03, "{e:?}");
    }

    #[test]
    fn a_stop_line_is_no_lane_line() {
        let stop = Shape::new([(-3., -10.), (3., -10.), (3., -10.4), (-3., -10.4)].map(Vec2::from).to_vec()).unwrap();
        assert!(look(&[seen(1.7)], &[stop]).iter().all(|l| l.offsets.is_empty()));
    }

    #[test]
    fn a_moved_lane_overrules_the_map() {
        // Two lines as mapped, the third moved by a metre for roadworks.
        let lines = [seen(-1.7), seen(1.7), seen(4.1)];
        let paint: Vec<_> = [-1.7, 1.7, 5.1].map(|x| stripe(x, 0., 42., 0.)).into_iter().collect();
        let looks = look(&lines, &paint);
        assert!(fit(&looks, &ahead(&lines, &paint), &mut Votes::default(), 0.).unwrap().right.abs() < 0.02);
        let d = differs(&lines, &looks, true, |_| true);
        assert!(d.missing.len() > 15 && d.missing.iter().all(|m| (m.0[0].x - 4.1).abs() < 0.01));
        assert!(d.wrong.len() > 15 && d.wrong.iter().all(|p| (p.x - 5.1).abs() < 0.02));
        // Not while nobody knows where the map lies.
        assert_eq!(differs(&lines, &looks, false, |_| true), Differs::default());
        assert_eq!(differs(&lines[..2], &look(&lines[..2], &paint), true, |_| true), Differs::default());
        // Nor what it makes up across a junction.
        assert_eq!(differs(&lines, &looks, true, |p| p.y > -15.), Differs::default());
    }

    #[test]
    fn remembers_in_the_plane_until_it_looks_again() {
        let car = |north: f64| PoseSample { time: 0., east: 5., north, heading: std::f64::consts::FRAC_PI_2, meters: north, gap: false };
        let lines = [seen(-1.7), seen(1.7), seen(4.1)];
        let wrong: Vec<_> = [-1.7, 1.7, 5.1].map(|x| stripe(x, 0., 42., 0.)).into_iter().collect();
        let looks = look(&lines, &wrong);
        let mut w = Watch { last: Some(0.), ..Default::default() };
        w.learn(&car(0.), &looks, differs(&lines, &looks, true, |_| true));
        // Once is no proof.
        assert!(w.stripes(&car(10.)).is_empty());
        for _ in 1..OFTEN { w.learn(&car(0.), &looks, differs(&lines, &looks, true, |_| true)); }
        w.drive(&car(0.));
        // Ten metres on, the same line lies ten metres farther back.
        let ends: Vec<_> = w.stripes(&car(10.)).concat();
        assert!(!ends.is_empty() && ends.iter().all(|p| (p.x - 4.1).abs() < 0.01 && p.y < 10.1));
        let picture = w.picture();
        let at = |x: f32, z: f32| {
            let [u, v] = w.placement(&car(10.)).map(|r| r[0] * x + r[1] * z + r[2]);
            picture[(v * SIZE as f32) as usize * SIZE + (u * SIZE as f32) as usize]
        };
        assert_eq!((at(5.1, -10.), at(1.7, -10.), at(0., 10.)), ([255, 0], [0, 0], [0, 255]));
        // The map was corrected: nothing differs any more.
        let right: Vec<_> = [-1.7, 1.7, 4.1].map(|x| stripe(x, 0., 42., 0.)).into_iter().collect();
        w.learn(&car(0.), &look(&lines, &right), Differs::default());
        assert!(w.stripes(&car(0.)).is_empty());
    }

    #[test]
    fn a_metre_off_beside_many_lines_is_found_in_a_while() {
        // Cycle lanes and turn lanes: lines 1.4 to 3.3 m apart, all a metre off.
        let lines = [seen(-1.6), seen(1.7)];
        let mut votes = Votes::default();
        let mut base = 0.;
        for k in 0..25 {
            let at = |x: f32| x + 1.05 - base;
            // Only some dashes at a time, and a stray line now and then.
            let mut paint: Vec<_> = [-4.9, -1.6, 1.7, 3.1].iter().flat_map(|x| (0..5).map(move |i| (*x, i))).filter(|(_, i)| (i + k) % 3 != 0)
                .map(|(x, i)| stripe(at(x), 9. * i as f32, 9. * i as f32 + 3., 0.)).collect();
            if k % 4 == 0 { paint.push(stripe(-0.6, 0., 14., 0.)); }
            if let Some(e) = fit(&look(&lines, &paint), &ahead(&lines, &paint), &mut votes, -base) {
                // The map follows gently.
                if k > 3 { base -= (e.right as f32).clamp(-0.2, 0.2); }
            }
        }
        assert!((base - 1.05).abs() < 0.08, "{base}");
    }

    #[test]
    fn no_mapped_line_stays_in_the_middle_of_the_lane() {
        let lines = [seen(-1.6), seen(1.7)];
        let looks = look(&lines, &[stripe(0.1, 0., 40., 0.), stripe(1.6, 0., 40., 0.)]);
        let found = astride(&lines, &looks);
        assert!(!found.is_empty() && found.iter().all(|p| (p.x - 0.1).abs() < 0.02));
    }
}
