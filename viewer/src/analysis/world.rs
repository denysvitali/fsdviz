//! Distance-indexed reconstruction of gaps in the recorded BEV. Samples live
//! in the chained pose frame, split at every outage (including GPS jumps).
//! The index stops at the playhead; only a few recent sections are retained.
//! A section is a function of its observations, independent of seek order.
use super::barriers::{raised_edges, EdgePoint};
use super::pose::{pose_at, poses_at, with_poses, PoseSample, Poses, Relative};
use super::route::{route_index, Pose};
use super::velocity::velocity;
use crate::log::{LanePoint, Log};
use std::cell::LazyCell;
use std::collections::{HashMap, HashSet, VecDeque};

const STEP: f64 = 2.;
pub(crate) const DRIVEN_HALF_WIDTH: f64 = 2.25;
const BEHIND: i32 = 58;
const AHEAD: i32 = 74;
const STATIONS: usize = (BEHIND + AHEAD + 1) as usize;
// The 384-row surface extends 110 m forward. Keep enough range for a
// vehicle entering the surface to have a previous measured position.
const REACH: f64 = 125.;
/// Voting on the lanes takes most of a survey. In this many steps
/// [`World::prepare`] still finishes one between two at 60 Hz.
const LANE_STEPS: usize = 2;
const ZONE: usize = 24; // 48 m of road
const EDGE_PACKETS: usize = 60;
const CACHE: usize = 4;

#[derive(Default)]
pub struct World {
    local: bool,
    revision: u64,
    indexed: usize,
    gaps: Vec<usize>,
    recent: VecDeque<Section>,
    next: Option<Survey>,
    edges: HashMap<usize, EdgeReturns>,
    traffic: HashMap<usize, Observations>,
    votes: Vec<Votes>, // emptied for each section, for their allocations
}

/// Coordinates in the local scene frame of `pose`. Extents are [left,
/// right] in x (right positive). A weak lane hypothesis can contribute to
/// the road envelope without qualifying as paint.
#[derive(Default, Clone, Debug, PartialEq)]
pub struct Station {
    pub pose: PoseSample,
    pub driven: bool,
    pub motorway: bool,
    pub lines: Vec<Line>,
    pub extent: [f64; 2],
    pub opposing: [Option<[f64; 2]>; 2],
    pub rail: [Option<[f64; 2]>; 2], // x, height
}

impl Station {
    pub fn multilane(&self) -> bool {
        self.lines.iter().filter(|line| line.kind == Kind::Centre).nth(1).is_some()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    pub x: f64,
    pub kind: Kind,
    pub confidence: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Centre,
    Solid,
    Broken,
    Unknown,
}

/// Swept path of a moving vehicle in the local world plane, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Branch {
    pub a: [f64; 2],
    pub b: [f64; 2],
    pub radius: f64,
}

impl Branch {
    // Only extend a measured displacement along the vehicle's own heading.
    // Reject recycled IDs, stationary jitter and sideways jumps.
    fn sweep(t: &crate::log::Track, heading: f64, a: [f64; 2], b: [f64; 2], expected: f64) -> Option<Self> {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let d = dx.hypot(dy);
        let (sy, cy) = (heading - f64::from(t.yaw)).sin_cos();
        if !(d > 0.12 && d < 0.8 + expected * 1.8 && dx * cy + dy * sy > 0.72 * d) {
            return None;
        }
        let reach = (0.34 * f64::from(t.length)).clamp(0.6, 3.);
        Some(Self {
            a: [a[0] - reach * cy, a[1] - reach * sy],
            b: [b[0] + reach * cy, b[1] + reach * sy],
            radius: (0.5 * f64::from(t.width) + 0.85).clamp(1.65, 2.35),
        })
    }
}

pub struct Section {
    pub origin: PoseSample,
    pub samples: Vec<Station>,
    pub branches: Vec<Branch>,
    pub revision: u64,
    through: usize,
}

impl World {
    /// Inputs stop at the last complete tenth of a second, or the first
    /// observation after a pose gap. The limit applies even on a full
    /// recording. Rebuild at a stop as new traffic arrives.
    pub fn section(&mut self, log: &Log, time: f64, shown: &mut Option<Section>) -> bool {
        let poses = poses_at(&log.poses, &log.route, time);
        let local = matches!(poses, Poses::Local(_));
        let cleared = local != self.local && shown.is_some();
        if local != self.local {
            *shown = None;
            *self = Self { local, revision: self.revision + 1, ..Self::default() };
        }
        with_poses!(poses, r => self.select(log, r, time, shown)) || cleared
    }

    /// Use spare replay frames to fit the next tenth of a second. Never
    /// publish it here. A seek, new input or a pose break invalidates work
    /// in progress. Live and paused views still compute sections on demand.
    pub fn prepare(&mut self, log: &Log, time: f64, shown: &Section) {
        let cutoff = ((time * 10.).floor() + 1.) / 10.;
        let poses = poses_at(&log.poses, &log.route, cutoff);
        if matches!(poses, Poses::Local(_)) != self.local { return; }
        with_poses!(poses, route => self.advance(log, route, shown));
    }

    fn advance<P: Pose>(&mut self, log: &Log, route: &[P], shown: &Section) {
        let Some(&span) = self.gaps.last() else { return };
        let Some(through) = route.len().checked_sub(1) else { return };
        if through <= shown.through || self.indexed > route.len() || !route[through].heading().is_finite()
            || self.recent.iter().any(|s| s.through == through)
            || (self.indexed..route.len()).any(|i| gap(route, i)) {
            return;
        }
        self.fit(log, &route[span..], span, through);
    }

    /// One step of a survey.
    fn fit<P: Pose>(&mut self, log: &Log, r: &[P], span: usize, through: usize) {
        self.next = Some(match self.next.take().filter(|s| s.matches(log, span, through)) {
            Some(mut next) => { next.step(log, r, self); next }
            None => survey(log, r, span, through, &mut self.votes),
        });
    }

    /// Whether [`Self::section`] has the one at `time` ready. If not, takes
    /// a step towards it, for callers that can wait for several frames.
    pub fn approach(&mut self, log: &Log, time: f64, shown: &Option<Section>) -> bool {
        let poses = poses_at(&log.poses, &log.route, time);
        if matches!(poses, Poses::Local(_)) != self.local { return true; }
        with_poses!(poses, route => {
            let Some((span, through)) = self.locate(route, time) else { return true };
            // More of the log arrived since the last step: don't start over
            // with every block.
            let growing = |s: &Survey| s.section.through == through && s.records != log.records;
            if shown.as_ref().is_some_and(|s| s.revision == self.revision && s.through == through)
                || self.recent.iter().any(|s| s.through == through)
                || self.next.as_ref().is_some_and(|s| growing(s) || s.stage == Stage::Ready && s.matches(log, span, through)) {
                return true;
            }
            self.fit(log, &route[span..=through], span, through);
            false
        })
    }

    /// The first pose of the drive at `time`, and the last one a section
    /// may use.
    fn locate<P: Pose>(&mut self, route: &[P], time: f64) -> Option<(usize, usize)> {
        if self.indexed > route.len() {
            self.gaps.truncate(self.gaps.partition_point(|&i| i < route.len()));
            self.indexed = route.len();
        }
        for i in self.indexed..route.len() {
            if gap(route, i) {
                self.gaps.push(i);
            }
        }
        self.indexed = route.len();
        let &span = self.gaps.last()?;
        let latest = route.last()?;
        if !latest.heading().is_finite() || time - latest.time() >= 0.5 {
            return None;
        }
        let cutoff = (time * 10.).floor() / 10.;
        Some((span, route_index(route, cutoff).unwrap_or(span).max(span)))
    }

    fn select<P: Pose>(&mut self, log: &Log, route: &[P], time: f64, shown: &mut Option<Section>) -> bool {
        let Some((span, through)) = self.locate(route, time) else { return shown.take().is_some() };
        if shown.as_ref().is_some_and(|s| s.revision == self.revision && s.through == through) {
            return false;
        }
        // Everything downstream, including pose smoothing and station
        // interpolation, sees only this prefix. Ahead of it station_pose
        // supplies a tangent basis for lane observations, never a driven path.
        let r = &route[span..=through];
        let mut next = match self.recent.iter().position(|s| s.through == through) {
            Some(i) => self.recent.remove(i).unwrap(),
            None => {
                let mut next = self.next.take().filter(|s| s.matches(log, span, through))
                    .unwrap_or_else(|| survey(log, r, span, through, &mut self.votes));
                while next.stage != Stage::Ready { next.step(log, r, self); }
                next.section
            }
        };
        if let Some(old) = shown.take() {
            self.recent.push_front(old);
            self.recent.truncate(CACHE);
        }
        self.revision += 1;
        next.revision = self.revision;
        *shown = Some(next);
        true
    }
}

fn gap<P: Pose>(route: &[P], i: usize) -> bool {
    i == 0 || route[i].gap() || route[i].time() - route[i - 1].time() >= 0.5 || !route[i - 1].heading().is_finite()
}

fn station_pose<P: Pose>(r: &[P], m: f64) -> PoseSample {
    let j = r.partition_point(|p| p.meters() < m);
    if j == 0 || j == r.len() {
        let mut p = PoseSample::of(&r[j.min(r.len() - 1)]);
        let (s, c) = p.heading.sin_cos();
        p.east += (m - p.meters) * c;
        p.north += (m - p.meters) * s;
        p.meters = m;
        return p;
    }
    let (a, b) = (&r[j - 1], &r[j]);
    // Stations are fixed in distance. Smoothing their timestamps moved
    // the paint whenever another pose arrived after the same crossing.
    // The strict partition above guarantees a.meters() < m <= b.meters().
    let k = (m - a.meters()) / (b.meters() - a.meters());
    PoseSample { meters: m, ..PoseSample::between(a, b, k) }
}

// Evaluate the logged cubic Hermite spline at a cross-section through
// the target station. Only accept crossings inside the measured segment.
// `ahead` (see there) lines meet the station at most once: search for it.
fn crossing(knots: &[LanePoint], ahead: bool, t: Relative, z: f64) -> Option<f64> {
    let depth = |p: &LanePoint| t.dz + t.c * -f64::from(p.x) - t.s * -f64::from(p.y) - z;
    let transform = |p: &LanePoint| {
        let (x, y, dx, dy) = (-f64::from(p.y), -f64::from(p.x), -f64::from(p.dy), -f64::from(p.dx));
        [t.dx + t.c * x + t.s * y, depth(p), t.c * dx + t.s * dy, t.c * dy - t.s * dx]
    };
    let knots = if ahead {
        let first = knots.partition_point(|p| depth(p) > 0.).saturating_sub(1);
        &knots[first..(first + 2).min(knots.len())]
    } else {
        knots
    };
    // Few segments reach the station. Transform the rest of a knot only then.
    let mut end = depth(knots.first()?);
    for pair in knots.windows(2) {
        let start = std::mem::replace(&mut end, depth(&pair[1]));
        if !(start >= 0. && end <= 0. && (0.01..160.).contains(&(start - end))) {
            continue;
        }
        let (a, b) = (transform(&pair[0]), transform(&pair[1]));
        let at = |u: f64, i: usize| {
            let v = 1. - u;
            a[i] * (1. + 2. * u) * v * v + b[i] * (1. + 2. * v) * u * u + u * v * (v * a[i + 2] - u * b[i + 2])
        };
        // Lane knots are usually almost linear in the longitudinal
        // direction. Start at the chord intersection and refine inside
        // a bracket. A flat derivative falls back to bisection.
        let (mut lo, mut hi) = (0., 1.);
        let mut u = a[1] / (a[1] - b[1]);
        for _ in 0..12 {
            let residual = at(u, 1);
            if residual.abs() < 0.001 {
                break;
            }
            if residual > 0. {
                lo = u;
            } else {
                hi = u;
            }
            let derivative = 6. * u * (1. - u) * (b[1] - a[1])
                + (1. - u) * (1. - 3. * u) * a[3] + u * (3. * u - 2.) * b[3];
            let step = u - residual / derivative;
            u = if step > lo && step < hi { step } else { (lo + hi) * 0.5 };
        }
        let x = at(u, 0);
        if x.abs() < 20. {
            return Some(x);
        }
    }
    None
}

/// Whether every knot lies further ahead than the last for any station
/// `lines` looks from, up to 46° off the car.
fn ahead(knots: &[LanePoint]) -> bool {
    knots.windows(2).all(|p| p[1].x - p[0].x > 1.1 * (p[1].y - p[0].y).abs() + 0.01)
}

/// Lanes used of a packet.
const LANES: usize = 10;

/// One lane packet.
struct Frame {
    axes: Axes,
    packet: usize,
    /// Which lines of each lane run [`ahead`].
    ahead: [[bool; 3]; LANES],
}

impl Frame {
    fn new(log: &Log, axes: Axes, packet: usize) -> Self {
        let mut all = [[false; 3]; LANES];
        for (l, lane) in all.iter_mut().zip(log.lanes.packets.items(packet)) { *l = log.lanes.lines(lane).map(ahead); }
        Self { axes, packet, ahead: all }
    }
}

fn lines<const EDGES: bool>(log: &Log, f: &Frame, to: &Axes, z: f64, mut emit: impl FnMut(f64, Kind)) {
    let t = to.relative(&f.axes);
    if t.c < 0.7 {
        return;
    }
    for (l, ahead) in log.lanes.packets.items(f.packet).iter().zip(&f.ahead) {
        let [mid, left, right] = log.lanes.lines(l);
        if let Some(x) = crossing(mid, ahead[0], t, z) {
            emit(x, Kind::Centre)
        }
        if !EDGES {
            continue;
        }
        for ((edge, &ahead), style) in [left, right].into_iter().zip(&ahead[1..]).zip(l.styles) {
            if let Some(x) = crossing(edge, ahead, t, z) {
                emit(
                    x,
                    match style {
                        4 => Kind::Solid,
                        6 => Kind::Broken,
                        _ => Kind::Unknown,
                    },
                );
            }
        }
    }
}

// A small local pose graph. Constrain each observation by matching the
// lanes in overlapping views at two baselines. Solve the lateral/yaw
// normal equations with an odometry prior; longitudinal drift cannot be
// determined from parallel stripes. Never alter the recorded ego trace.
fn register(log: &Log, frames: &mut [Frame]) {
    let moved: Vec<_> = frames.iter().enumerate().map(|(i, f)| {
        let (mut a, mut b, mut c, mut x, mut y) = (5., 0., 1500., 0., 0.);
        for z in [-5., 5.] {
            let mut own = Vec::new();
            lines::<false>(log, f, &f.axes, z, |x, _| own.push(x));
            for other in &frames[i.saturating_sub(3)..(i + 4).min(frames.len())] {
                if other.packet == f.packet {
                    continue;
                }
                lines::<false>(log, other, &f.axes, z, |v, _| {
                    let Some(delta) = own.iter().map(|&u| v - u).min_by(|u, v| u.abs().total_cmp(&v.abs())) else { return };
                    let w = (1. - (delta / 0.75).powi(2)).max(0.);
                    a += w;
                    b += w * z;
                    c += w * z * z;
                    x += w * delta;
                    y += w * z * delta;
                });
            }
        }
        let den = a * c - b * b;
        let dx = ((c * x - b * y) / den).clamp(-0.35, 0.35);
        let angle = ((a * y - b * x) / den).clamp(-0.018, 0.018);
        let Axes { pose, sin, cos } = f.axes;
        PoseSample { east: pose.east + sin * dx, north: pose.north - cos * dx, heading: pose.heading + angle, ..pose }
    }).collect();
    for (f, pose) in frames.iter_mut().zip(moved) { f.axes = Axes::new(pose); }
}

#[derive(Default)]
struct Votes {
    lanes: Vec<(f64, Kind, f64)>,
    total: f64,
    edges: [Vec<f64>; 2],
    rail: [Vec<(f64, f64)>; 2],
    traffic: [Vec<f64>; 2],
    parallel: [Vec<f64>; 2],
    queue: Vec<[f64; 2]>,
    signalled: usize,
}

impl Votes {
    fn clear(&mut self) {
        let Self { lanes, total, edges, rail, traffic, parallel, queue, signalled } = self;
        lanes.clear();
        queue.clear();
        rail.iter_mut().for_each(Vec::clear);
        edges.iter_mut().chain(traffic).chain(parallel).for_each(Vec::clear);
        (*total, *signalled) = (0., 0);
    }
}

fn lane_votes(log: &Log, frames: &[Frame], axes: &Axes, s: &mut Station, votes: &mut Votes) {
    let mut last = None;
    for f in frames {
        let distance = (f.axes.pose.meters - s.pose.meters).abs();
        let reach = if s.driven { 20. } else { 95. };
        if distance > reach || Some(f.packet) == last {
            continue;
        }
        last = Some(f.packet);
        let w = 1. / (1. + (distance / 7.).powi(2));
        votes.total += w;
        let start = votes.lanes.len();
        lines::<true>(log, f, axes, 0., |x, k| {
            // Adjacent lanes typically report the same edge twice.
            if !votes.lanes[start..].iter().any(|&(u, kind, _)| (kind == Kind::Centre) == (k == Kind::Centre) && (x - u).abs() < 0.25) {
                votes.lanes.push((x, k, w));
            }
        });
    }
    votes.lanes.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    for centre in [false, true] {
        let mut iter = votes.lanes.iter().filter(|v| (v.1 == Kind::Centre) == centre).peekable();
        while let Some(&(start, _, _)) = iter.peek().copied() {
            let (mut x, mut solid, mut broken, mut n) = (0., 0., 0., 0.);
            while let Some(&(u, k, w)) = iter.next_if(|v| v.0 - start < 0.9) {
                x += u * w;
                n += w;
                if k == Kind::Solid {
                    solid += w
                }
                if k == Kind::Broken {
                    broken += w
                }
            }
            let confidence = (n / votes.total).min(1.);
            if confidence < 0.27 {
                continue;
            }
            let kind = if centre {
                Kind::Centre
            } else if solid.max(broken) < 0.5 * n {
                Kind::Unknown
            } else if solid > broken {
                Kind::Solid
            } else {
                Kind::Broken
            };
            s.lines.push(Line { x: x / n, kind, confidence });
        }
    }
}

/// Closest station to the projection of a return. Project along the
/// tangent of the nearby station itself so a bend doesn't smear widths.
fn project(transforms: &[(Relative, f64)], forward: f64, left: f64) -> Option<(usize, f64, f64)> {
    let mut best = 4.;
    let mut hit = None;
    // Stations are uniformly spaced by odometry. Only consider the
    // neighbourhood that could pass the distance gate below.
    const GATE: f64 = 22.;
    const RADIUS: usize = (GATE / STEP) as usize;
    let center = ((forward - transforms[0].1) / STEP).round() as usize;
    let lo = center.saturating_sub(RADIUS).min(transforms.len());
    let hi = center.saturating_add(RADIUS + 1).min(transforms.len());
    for (offset, &(r, d)) in transforms[lo..hi].iter().enumerate() {
        let i = lo + offset;
        if (d - forward).abs() > GATE {
            continue;
        }
        let x = r.dx - left * r.c - forward * r.s;
        let z = r.dz - forward * r.c + left * r.s;
        let score = z.abs() + 0.02 * (d - forward).abs();
        if score < best && x.abs() < 36. && r.c > 0.65 {
            hit = Some((i, x, z));
            best = score;
        }
    }
    hit
}

// The station axes are fixed for the entire reconstruction. Rotate
// each packet against them with one sin_cos instead of two per station.
#[derive(Clone, Copy)]
struct Axes {
    pose: PoseSample,
    sin: f64,
    cos: f64,
}

impl Axes {
    fn new(pose: PoseSample) -> Self {
        let (sin, cos) = pose.heading.sin_cos();
        Self { pose, sin, cos }
    }

    /// `pose::relative` to this station.
    fn relative(&self, from: &Axes) -> Relative {
        let (e, n) = (from.pose.east - self.pose.east, from.pose.north - self.pose.north);
        Relative {
            dx: e * self.sin - n * self.cos,
            dz: -e * self.cos - n * self.sin,
            c: from.cos * self.cos + from.sin * self.sin,
            s: from.sin * self.cos - from.cos * self.sin,
        }
    }
}

type Table = [(Relative, f64); STATIONS];

fn transforms(axes: &[Axes], p: &PoseSample) -> Table {
    let from = Axes::new(*p);
    std::array::from_fn(|i| (axes[i].relative(&from), axes[i].pose.meters - p.meters))
}

// Only the packet-local filter is reusable. Project returns again for
// each section so a seek cannot carry over a later pose correction.
struct EdgeReturns {
    rails: Vec<EdgePoint>,
    low: Vec<[f32; 2]>,
}

impl EdgeReturns {
    fn new(points: &[crate::log::ObsPoint]) -> Self {
        let rails = raised_edges(points).into_iter().flatten().collect();
        let low = points.iter()
            .filter(|q| (0.07..=0.29).contains(&q.z) && (1.4..16.).contains(&q.y.abs()) && q.x.abs() <= 38.)
            .map(|q| [q.x, q.y])
            .collect();
        Self { rails, low }
    }
}

fn edges<P: Pose>(log: &Log, r: &[P], t0: f64, axes: &[Axes], votes: &mut [Votes], cache: &mut HashMap<usize, EdgeReturns>) {
    let t1 = r.last().unwrap().time();
    let stream = &log.edges;
    let first = stream.index_at(t0).unwrap_or(0);
    let end = stream.index_at(t1).map_or(0, |i| i + 1);
    let stride = (end - first).div_ceil(EDGE_PACKETS).max(1);
    let newest = end.saturating_sub(1);
    cache.retain(|&i, _| (first..end).contains(&i) && (newest - i).is_multiple_of(stride));
    for i in (first..end).rev().step_by(stride) {
        let stamp = stream.time(i);
        if stamp < t0 {
            continue;
        }
        let Some(p) = pose_at(r, stamp) else { continue };
        let points = cache.entry(i).or_insert_with(|| EdgeReturns::new(stream.items(i)));
        let table = transforms(axes, &p);
        for q in &points.rails {
            if let Some((k, x, z)) = project(&table, -q.z, -q.x) {
                if z.abs() <= 1.25 {
                    votes[k].rail[usize::from(x > 0.)].push((x, q.h))
                }
            }
        }
        for &[f, l] in &points.low {
            if let Some((k, x, z)) = project(&table, f64::from(f), f64::from(l)) {
                if z.abs() <= 1.05 && x.abs() > 1.5 {
                    let bin = &mut votes[k].edges[usize::from(x > 0.)];
                    if bin.len() < 1024 {
                        bin.push(x);
                    }
                }
            }
        }
    }
}

// At a standstill a distance-only trace collapses to one point. Cars
// queued in the same direction provide evidence of a continuous surface
// even where the lane stream is empty. Reject isolated parked vehicles,
// opposing traffic and side streets. Never infer paint from this.
fn queue(tracks: &[crate::log::Track]) -> Option<[f64; 4]> {
    let mut cars = vec![0.0];
    let (mut back, mut front) = (-4.0f64, 4.0f64);
    let mut inline = false;
    for t in tracks.iter().take(64) {
        if !matches!(t.kind, 1..=5 | 8..=18) || t.yaw.cos() < 0.96 || !(-15.0..=27.0).contains(&t.x) || t.y.abs() > 9.0 {
            continue;
        }
        inline |= t.y.abs() < 1.8;
        cars.push(-f64::from(t.y));
        back = back.min(f64::from(t.x) - 3.0);
        front = front.max(f64::from(t.x) + 3.0);
    }
    if !inline || cars.len() < 3 {
        return None;
    }
    cars.sort_unstable_by(f64::total_cmp);
    let mut lo = cars.partition_point(|x| *x < 0.0);
    let mut hi = lo;
    while lo > 0 && cars[lo] - cars[lo - 1] < 4.6 { lo -= 1; }
    while hi + 1 < cars.len() && cars[hi + 1] - cars[hi] < 4.6 { hi += 1; }
    Some([back, front, cars[lo], cars[hi]])
}

fn eligible(t: &crate::log::Track) -> bool {
    matches!(t.kind, 1..=5 | 8..=18) && (-84.0..=REACH as f32).contains(&t.x) && t.y.abs() <= 48.
}

// Consecutive sections reuse most of the same packets. Velocities, duplicate
// IDs, lights and queues are local to the packet. The pose, lane votes and
// every projection are still recomputed from the current prefix.
struct Observations {
    lights: bool,
    queue: Option<[f64; 4]>,
    moving: Vec<(usize, f64, bool)>,
}

impl Observations {
    fn new(log: &Log, time: f64, packet: &[crate::log::Track]) -> Self {
        let speed = log.speed.sample(time).map(|&v| f64::from(v));
        let yaw = log.motion.sample(time).map(|v| f64::from(v.yaw_rate));
        // Multiple lanes also occur at lights. A nearby signal and a
        // slow approach distinguish that case from a motorway queue.
        let lights = speed.is_some_and(|v| v < 55.) && log.signals.sample(time).is_some_and(|j| {
            log.signals.items(j).iter().any(|s| (0.0..60.).contains(&s.x) && s.y.abs() < 20.)
        });
        let queue = speed.filter(|&v| v < 10.).and_then(|_| queue(packet));
        let moving = packet.iter().enumerate().filter_map(|(i, t)| {
            if !eligible(t) { return None; }
            let v = velocity(t, speed, yaw).speed.filter(|v| (7.0..185.).contains(v))?;
            let unique = packet.iter().filter(|o| o.id == t.id).nth(1).is_none();
            Some((i, v, unique))
        }).collect();
        Self { lights, queue, moving }
    }
}

fn traffic<P: Pose>(log: &Log, r: &[P], t0: f64, axes: &[Axes], section: &mut Section, votes: &mut [Votes], cache: &mut HashMap<usize, Observations>) {
    let t1 = section.origin.time;
    let stream = &log.tracks;
    let first = stream.index_at(t0).unwrap_or(0);
    let end = stream.index_at(t1).map_or(0, |i| i + 1);
    let mut last = f64::NEG_INFINITY;
    let mut previous: Option<(&[crate::log::Track], PoseSample)> = None;
    // Count repeated crossings once per metre of observed ground.
    let mut seen = HashSet::new();
    // Keep crossing support local. Traffic on a neighbouring ramp
    // cannot be used to connect an unrelated junction.
    let mut approaches = Vec::new();
    let mut crossings = [0usize; STATIONS.div_ceil(ZONE) + 1];
    let shift = (section.samples[0].pose.meters / STEP).round().rem_euclid(ZONE as f64) as usize;
    if first >= end {
        return;
    }
    // Keep recent motion at higher resolution, including the latest
    // packet. A long stop must not decimate away a newly arriving car.
    let latest = end - 1;
    let tail = stream.index_at(t1 - 0.5).unwrap_or(first).max(first).min(latest);
    let stride = (tail - first).div_ceil(1600).max(1);
    cache.retain(|&i, _| (tail..end).contains(&i) || ((first..tail).contains(&i) && (i - first).is_multiple_of(stride)));
    for i in (first..tail).step_by(stride).chain(tail..end) {
        let time = stream.time(i);
        let interval = if i < tail { 0.105 } else { 0.05 };
        if time < t0 || (i != latest && time - last < interval) {
            continue;
        }
        let Some(p) = pose_at(r, time) else { continue };
        // Most packets of a quiet road have no car to place.
        let table = LazyCell::new(|| transforms(axes, &p));
        let packet = stream.items(i);
        let packet = &packet[..packet.len().min(64)];
        // Live input may still append speed, yaw or signals at the last timestamp.
        let pending;
        let observed: &Observations = if time < log.duration {
            cache.entry(i).or_insert_with(|| Observations::new(log, time, packet))
        } else {
            pending = Observations::new(log, time, packet);
            &pending
        };
        let (sin, cos) = p.heading.sin_cos();
        if let Some([back, front, lo, hi]) = observed.queue {
            for ((r, offset), v) in table.iter().zip(&mut *votes) {
                if r.c < 0.96 || !(back..=front).contains(offset) {
                    continue;
                }
                let x = r.dx - offset * r.s;
                v.signalled += usize::from(observed.lights);
                v.queue.push([x + lo * r.c - 2.0, x + hi * r.c + 2.0]);
            }
        }
        let prior_axes = LazyCell::new(|| previous.map(|(_, p)| p.heading.sin_cos()));
        for &(index, v, unique) in &observed.moving {
            let t = &packet[index];
            let (f, l) = (f64::from(t.x), f64::from(t.y));
            let point = [p.east + f * cos - l * sin, p.north + f * sin + l * cos];
            // Assign the path by along-track distance, independently of
            // the tangent projection below. An oblique crossing on a bend
            // need not project onto any of the nearby lane normals.
            let station = p.meters + f - section.samples[0].pose.meters;
            let crossing = t.yaw.cos().abs() < 0.93;
            let recent = t1 - time <= 4.;
            if (0.0..STEP * STATIONS as f64).contains(&station)
                && time - last <= 0.4 && seen.len() < 4096
                && unique
            {
                let index = (station / STEP) as usize;
                let zone = (index + shift) / ZONE;
                let expected = v / 3.6 * (time - last);
                let leg = previous.and_then(|(packet, pose)| {
                    let mut prior = packet.iter().filter(|o| o.id == t.id && eligible(o));
                    let old = prior.next().filter(|o| o.kind == t.kind && prior.next().is_none())?;
                    let (s, c) = (*prior_axes)?;
                    let (x, y) = (f64::from(old.x), f64::from(old.y));
                    let a = [pose.east + x * c - y * s, pose.north + x * s + y * c];
                    Branch::sweep(t, p.heading, a, point, expected)
                });
                if let Some(path) = leg {
                    if seen.insert((point[0].round() as i32, point[1].round() as i32)) {
                        if crossing {
                            crossings[zone] += 1;
                            section.branches.push(path);
                        } else if recent {
                            // Pave only the strip the vehicle occupied, never
                            // the space between it and the ego carriageway.
                            section.branches.push(path);
                        } else if observed.lights || !(section.samples[index].motorway || section.samples[index].multilane()) {
                            approaches.push((zone, path));
                        }
                    }
                }
            }
            let Some((k, x, z)) = project(&table[..], f, l) else { continue };
            let angle = p.heading - section.samples[k].pose.heading - f64::from(t.yaw);
            let along = angle.cos();
            if along.abs() > 0.93 && table[k].0.c > 0.75 {
                if along > 0. && (1.5..13.).contains(&x.abs()) && z.abs() < 2. {
                    let width = f64::from(t.width).clamp(1.5, 3.);
                    let side = usize::from(x > 0.);
                    for bin in votes.iter_mut().take(k + 3).skip(k.saturating_sub(2)) {
                        bin.parallel[side].push(x.abs() + 0.5 * width + 0.85);
                    }
                } else if along < 0. && x.abs() > 3. && z.abs() < 2. && v > 15. {
                    // Use each vehicle's yaw for a short interpolation at
                    // speed. Keep opposite lanes separate from the median.
                    let radius = if v > 55. { 7 } else { 2 };
                    for j in k.saturating_sub(radius)..(k + radius + 1).min(votes.len()) {
                        let t = table[j].0;
                        let x = t.dx - l * t.c - f * t.s;
                        let z = t.dz - f * t.c + l * t.s;
                        let a = section.samples[k].pose.heading - section.samples[j].pose.heading;
                        let slope = (angle + a).tan();
                        if slope.abs() < 0.32 && z.abs() < 15. {
                            votes[j].traffic[usize::from(x > 0.)].push(x - z * slope);
                        }
                    }
                }
            }
        }
        previous = Some((packet, p));
        last = time;
    }
    // Require several metres of observed crossing traffic before joining
    // approach paths. A solitary parallel track is not a junction.
    section.branches.extend(approaches.into_iter().filter_map(|(zone, path)| {
        (crossings[zone] >= 4).then_some(path)
    }));
}

fn resolve(s: &mut Station, votes: &mut Votes) {
    let mut bounds = if s.driven { [-DRIVEN_HALF_WIDTH, DRIVEN_HALF_WIDTH] } else { [0., 0.] };
    for line in &s.lines {
        let margin = if line.kind == Kind::Centre {
            2.
        } else if s.motorway {
            0.95
        } else {
            0.5
        };
        bounds[0] = f64::min(bounds[0], line.x - margin);
        bounds[1] = f64::max(bounds[1], line.x + margin);
    }
    for (side, sign) in [-1., 1.].into_iter().enumerate() {
        if votes.queue.len() >= 4 && !s.motorway && (!s.multilane() || votes.signalled >= 4) {
            // Use the median extent independently on each side. A single
            // erroneous track cannot fill the whole junction.
            let mid = votes.queue.len() / 2;
            votes.queue.select_nth_unstable_by(mid, |a, b| a[side].total_cmp(&b[side]));
            bounds[side] = sign * bounds[side].abs().max(sign * votes.queue[mid][side]);
        }
        // A parallel road can sit just behind a guardrail. Evaluate
        // traffic, rails and kerbs against the independent lane envelope.
        // Letting the estimates compound can add two phantom lanes.
        let edge = bounds[side].abs();
        // A dashed outer line can be the divider to one more occupied
        // lane even when several centre lines are already in the packet.
        let boundary = |kind| s.lines.iter().any(|l| {
            l.kind == kind && l.confidence >= 0.38 && l.x * sign >= edge - 1.2
        });
        let marked = boundary(Kind::Solid) || (s.multilane() && !boundary(Kind::Broken));
        let parallel = &mut votes.parallel[side];
        if parallel.len() >= 4 {
            let at = parallel.len() - 1 - parallel.len() / 10;
            let span = *parallel.select_nth_unstable_by(at, f64::total_cmp).1;
            let limit = if marked { 1.0 } else { 4.5 };
            if (0.0..limit).contains(&(span - edge)) {
                bounds[side] = sign * span;
            }
        }
        let rails = &mut votes.rail[side];
        rails.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        if let Some(&(x, h)) = rails.get(rails.len() / 2) {
            if x.abs() > 2.5 && x.abs() - edge >= -0.45 {
                s.rail[side] = Some([x, h]);
                if x.abs() - edge < 3.5 || x.abs() < bounds[side].abs() + 0.2 {
                    bounds[side] = x - sign * 0.2;
                }
            }
        }
        let kerbs = &mut votes.edges[side];
        kerbs.sort_unstable_by(|a, b| a.abs().total_cmp(&b.abs()));
        if let Some(w) = kerbs.windows(4).find(|w| (w[3] - w[0]).abs() < 0.35 && (w[1].abs() - edge).abs() < 1.6) {
            bounds[side] = 0.6 * w[1] + 0.4 * bounds[side];
        }
        let cars = &mut votes.traffic[side];
        if cars.len() >= 4 {
            let trim = cars.len() / 10;
            let top = cars.len() - 1 - trim;
            let hi = *cars.select_nth_unstable_by(top, f64::total_cmp).1;
            let lo = *cars[..top].select_nth_unstable_by(trim, f64::total_cmp).1;
            if hi - lo < 12. {
                s.opposing[side] = Some([lo - 2.55, hi + 2.55]);
            }
        }
    }
    s.extent = bounds;
}

// Align a single set of observations across the whole visible area.
fn lane_frames<P: Pose>(log: &Log, r: &[P], first: usize) -> Vec<Frame> {
    let mut frames = vec![];
    let mut meters = f64::INFINITY;
    let mut time = f64::INFINITY;
    let stream = &log.lanes.packets;
    // Start at the playhead so a long stationary interval cannot crowd
    // out the most recent observations.
    for p in r[first..].iter().rev().step_by((r.len() - first).div_ceil(3000)) {
        if meters - p.meters() < 1.9 && time - p.time() < 1. {
            continue;
        }
        let Some(packet) = stream.sample(p.time()).filter(|&i| stream.time(i) >= r[0].time()) else { continue };
        let Some(pose) = pose_at(r, stream.time(packet)) else { continue };
        meters = p.meters();
        time = p.time();
        frames.push(Frame::new(log, Axes::new(pose), packet));
        if frames.len() >= 384 {
            break;
        }
    }
    frames.reverse();
    register(log, &mut frames);
    frames
}

#[derive(PartialEq)]
enum Stage {
    /// From this station on.
    Lanes(usize),
    Edges,
    Traffic,
    Ready,
}

/// Only one unfinished section can own the votes in World.
struct Survey {
    section: Section,
    axes: Vec<Axes>,
    frames: Vec<Frame>,
    t0: f64,
    span: usize,
    records: u64,
    stage: Stage,
}

impl Survey {
    fn matches(&self, log: &Log, span: usize, through: usize) -> bool {
        self.records == log.records && self.span == span && self.section.through == through
    }

    fn step<P: Pose>(&mut self, log: &Log, r: &[P], world: &mut World) {
        match self.stage {
            Stage::Lanes(from) => {
                let to = (from + STATIONS.div_ceil(LANE_STEPS)).min(STATIONS);
                for i in from..to {
                    lane_votes(log, &self.frames, &self.axes[i], &mut self.section.samples[i], &mut world.votes[i]);
                }
                self.stage = if to < STATIONS { Stage::Lanes(to) } else { Stage::Edges };
            }
            Stage::Edges => {
                edges(log, r, self.t0, &self.axes, &mut world.votes, &mut world.edges);
                self.stage = Stage::Traffic;
            }
            Stage::Traffic => {
                traffic(log, r, self.t0, &self.axes, &mut self.section, &mut world.votes, &mut world.traffic);
                for (s, v) in self.section.samples.iter_mut().zip(&mut world.votes) {
                    resolve(s, v);
                }
                self.stage = Stage::Ready;
            }
            Stage::Ready => {}
        }
    }
}

fn survey<P: Pose>(log: &Log, r: &[P], span: usize, through: usize, votes: &mut Vec<Votes>) -> Survey {
    let origin = PoseSample::of(r.last().unwrap());
    let start = r[0].meters();
    // The live window drops old poses but keeps cumulative distance.
    // Starting the grid at the oldest retained pose shifts every marking.
    let anchor = (origin.meters / STEP).floor() * STEP;
    let mut samples = Vec::with_capacity(STATIONS);
    for j in -BEHIND..=AHEAD {
        let pose = station_pose(r, anchor + f64::from(j) * STEP);
        let motorway = log.speed.sample(pose.time).is_some_and(|&v| v > 70.);
        samples.push(Station { pose, motorway, driven: pose.meters >= start && pose.meters <= origin.meters, ..Default::default() });
    }
    let section = Section { origin, through, samples, branches: vec![], revision: 0 };
    let min = section.samples[0].pose.meters - REACH;
    let first = r.partition_point(|p| p.meters() < min);
    let frames = lane_frames(log, r, first);
    let axes: Vec<_> = section.samples.iter().map(|s| Axes::new(s.pose)).collect();
    votes.resize_with(STATIONS, Votes::default);
    votes.iter_mut().for_each(Votes::clear);
    Survey { section, axes, frames, t0: r[first].time(), span, records: log.records, stage: Stage::Lanes(0) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::relative;
    use crate::analysis::route::add_pose;
    use crate::analysis::velocity::test_track;
    use crate::log::{Lane, Motion, ObsPoint};

    fn packet(log: &mut Log, t: f64, shift: f32) {
        let start = log.lanes.points.len() as u32;
        for y in [0., 2., -2.] {
            for x in [-15., 40.] {
                log.lanes.points.push(LanePoint { x, y: y + shift, dx: 55., dy: 0. });
            }
        }
        log.lanes.packets.stage(Lane { ego: true, start, len: [2; 3], styles: [4, 6] }).unwrap();
        log.lanes.packets.commit(t, ());
    }

    fn drive(log: &mut Log, range: std::ops::Range<usize>) {
        for i in range {
            let t = i as f64 * 0.1;
            add_pose(&mut log.poses, t, 0, i as f32, 0., 0.);
            if !(35..43).contains(&i) {
                packet(log, t, if i == 28 { 4. } else { 0. });
            }
        }
    }

    fn at(log: &Log, w: &mut World, i: usize) -> Section {
        let mut out = None;
        assert!(w.section(log, log.poses[i].time, &mut out));
        out.unwrap()
    }

    #[test]
    fn preparing_replay_never_shows_later_observations_or_changes_a_seek() {
        let mut log = Log::default();
        drive(&mut log, 0..80);
        let mut world = World::default();
        let mut shown = None;
        for tick in (10..62).chain([17, 18, 45, 24, 25, 70]) {
            let time = tick as f64 * 0.1 + 0.01;
            world.section(&log, time, &mut shown);
            let mut fresh = None;
            World::default().section(&log, time, &mut fresh);
            let expected = fresh.unwrap();
            let current = shown.as_ref().unwrap();
            // Exercise partial, completed and discarded preparation.
            for _ in 0..tick % 7 { world.prepare(&log, time, current); }
            assert_eq!(current.origin, expected.origin);
            assert_eq!(current.samples, expected.samples);
            assert_eq!(current.branches, expected.branches);
        }
    }

    #[test]
    fn a_section_approached_in_steps_is_the_same() {
        let mut log = Log::default();
        drive(&mut log, 0..80);
        let mut world = World::default();
        let mut shown = None;
        world.section(&log, 0.5, &mut shown);
        // The one shown before last is still there.
        for (time, steps) in [(3.01, 3 + LANE_STEPS), (6.01, 3 + LANE_STEPS), (3.01, 0), (7.01, 3 + LANE_STEPS)] {
            assert_eq!((0..20).take_while(|_| !world.approach(&log, time, &shown)).count(), steps, "{time}");
            world.section(&log, time, &mut shown);
            let mut fresh = None;
            World::default().section(&log, time, &mut fresh);
            assert_eq!(shown.as_ref().unwrap().samples, fresh.unwrap().samples);
        }
        // A log that keeps growing isn't started over with every block.
        assert!(!world.approach(&log, 5.01, &shown));
        log.records += 1;
        assert!(world.approach(&log, 5.01, &shown));
    }

    #[test]
    fn a_passed_station_stays_put_through_repeated_poses_and_heading_wrap() {
        let mut route = vec![];
        for (i, d) in [0., 0.5, 1., 1.5, 1.5, 2.5, 2.5, 2.5, 3., 4.].into_iter().enumerate() {
            add_pose(&mut route, i as f64 * 0.02, 1, -d, 0., if i < 5 { 3.1 } else { -3.1 });
        }
        let station = station_pose(&route[..6], 2.);
        assert_eq!(station, station_pose(&route, 2.));
        assert_eq!((station.east, station.meters), (-2., 2.));
        assert!((station.time - 0.09).abs() < 1e-10);
        assert!((station.heading - std::f64::consts::PI).abs() < 1e-8);
    }

    #[test]
    fn dropping_old_poses_preserves_the_road_grid_on_a_bend() {
        let mut log = Log::default();
        for i in 0..=40 {
            let a = i as f32 * 0.01;
            add_pose(&mut log.poses, i as f64 * 0.1, 0, 100. * a.sin(), 100. * (1. - a.cos()), a);
        }
        let full = at(&log, &mut World::default(), 40);
        log.poses.drain(..11);
        let trimmed = at(&log, &mut World::default(), 29);
        assert!(trimmed.samples.iter().any(|s| s.driven));
        for (a, b) in full.samples.iter().zip(&trimmed.samples) {
            assert_eq!(a.pose.meters, b.pose.meters);
            if b.driven {
                assert_eq!(a.pose, b.pose);
                assert!(b.pose.meters >= log.poses[0].meters);
            }
        }
    }

    #[test]
    fn temporal_consensus_suppresses_outliers_and_bridges_occlusion() {
        let mut log = Log::default();
        drive(&mut log, 0..100);
        let mut w = World::default();
        let s = at(&log, &mut w, 32);
        for p in s.samples.iter().filter(|s| (26.0..=42.).contains(&s.pose.meters)) {
            assert_eq!(p.lines.len(), 3);
            assert!(p.lines.iter().all(|l| l.x.abs() <= 2.01 && l.confidence > 0.5));
        }
        let mut cache = Some(s);
        assert!(!w.section(&log, log.poses[32].time, &mut cache));
        assert!(w.section(&log, log.poses[38].time, &mut cache));
    }

    #[test]
    fn streaming_seeking_and_cache_eviction_preserve_anchoring() {
        let mut log = Log::default();
        let mut w = World::default();
        drive(&mut log, 0..25);
        let mut shown = Some(at(&log, &mut w, 24));
        drive(&mut log, 25..1700);
        assert!(!w.section(&log, log.poses[24].time, &mut shown));
        let before = shown.take().unwrap();
        assert!(before.samples.iter().all(|p| !p.driven || p.pose.meters <= 24.));
        for i in (30..1680).step_by(100) {
            assert!(w.section(&log, log.poses[i].time, &mut shown));
            assert!(w.recent.len() <= CACHE);
        }
        for after in [at(&log, &mut w, 24), at(&log, &mut World::default(), 24)] {
            assert_eq!(after.origin, before.origin);
            assert_eq!(after.samples, before.samples);
            assert_eq!(after.branches, before.branches);
        }
    }

    #[test]
    fn far_track_requires_two_unambiguous_observations_and_survives_rewind() {
        let mut log = Log::default();
        for (time, x) in [(0., 109.), (0.2, 105.), (0.28, 103.4), (0.4, 101.)] {
            add_pose(&mut log.poses, time, 0, 0., 0., 0.);
            log.speed.push(time, 0.);
            log.motion.push(time, Motion { steering: 0., longitudinal: 0., lateral: 0., yaw_rate: 0., indicator: None });
            let mut car = test_track(7, 1, x, 12., std::f32::consts::PI);
            car.vx = -20.;
            log.tracks.stage(car).unwrap();
            if time == 0.4 {
                log.tracks.stage(car).unwrap();
            }
            log.tracks.commit(time, ());
        }
        let mut w = World::default();
        let mut shown = None;
        assert!(w.section(&log, 0., &mut shown));
        assert!(shown.as_ref().unwrap().branches.is_empty());
        // The packet at 0.28 is inside the usual decimation interval.
        assert!(w.section(&log, 0.31, &mut shown));
        let legs = shown.as_ref().unwrap().branches.clone();
        assert_eq!(legs.len(), 2);
        assert!(legs.iter().all(|leg| leg.a[1].min(leg.b[1]) - leg.radius > 9.));
        assert!(w.section(&log, 0.4, &mut shown));
        assert_eq!(shown.as_ref().unwrap().branches, legs);
        assert!(w.section(&log, 0., &mut shown));
        assert!(shown.as_ref().unwrap().branches.is_empty());
        assert!(w.section(&log, 0.31, &mut shown));
        assert_eq!(shown.unwrap().branches, legs);
    }

    #[test]
    fn projection_matches_the_pose_transform_on_curves() {
        let axes: Vec<_> = (0..STATIONS).map(|i| {
            let a = i as f64 * 0.04;
            Axes::new(PoseSample { heading: a, east: 50. * a.sin(), north: -50. * a.cos(), meters: i as f64 * STEP, ..Default::default() })
        }).collect();
        let p = axes[50].pose;
        let table = transforms(&axes, &p);
        for (i, &(actual, d)) in table.iter().enumerate() {
            let q = axes[i].pose;
            let expected = relative(Some(&p), Some(&q));
            assert_eq!((actual.dx, actual.dz), (expected.dx, expected.dz));
            assert!((actual.c - expected.c).abs() < 1e-12);
            assert!((actual.s - expected.s).abs() < 1e-12);
            assert_eq!(d, q.meters - p.meters);
        }
    }

    #[test]
    fn lane_intersection_handles_curvature_and_flat_endpoint_tangents() {
        let knots = [
            LanePoint { x: -1., dx: 0., y: 2., dy: 0. },
            LanePoint { x: 9., dx: 0., y: 7., dy: 0. },
        ];
        for z in [-9., -8.99, -3., 0., 1.] {
            let x = crossing(&knots, false, Relative::default(), z).unwrap();
            assert!((x + 2. + (1. - z) * 0.5).abs() < 0.001);
        }
        assert_eq!(crossing(&knots, false, Relative::default(), -10.), None);
    }

    #[test]
    fn searching_a_line_that_runs_ahead_finds_what_a_scan_does() {
        let line = |bend: f32| (0..30).map(|i| {
            let x = i as f32 * 4. - 20.;
            LanePoint { x, dx: 4., y: 1.5 + bend * x * x, dy: 8. * bend * x }
        }).collect::<Vec<_>>();
        // The second turns too far to be searched.
        assert!(ahead(&line(0.004)) && !ahead(&line(0.02)));
        let mut found = 0;
        for bend in [-0.004, 0., 0.004] {
            for turn in -7..=7 {
                let (s, c) = (f64::from(turn) * 0.11).sin_cos();
                for z in -60..=60 {
                    let t = Relative { dx: 1., dz: 3., c, s };
                    let scan = crossing(&line(bend), false, t, f64::from(z));
                    assert_eq!(crossing(&line(bend), true, t, f64::from(z)), scan);
                    found += usize::from(scan.is_some());
                }
            }
        }
        assert!(found > 500, "{found}");
    }

    #[test]
    fn poses_split_evidence_even_at_identical_world_coordinates() {
        let mut log = Log::default();
        drive(&mut log, 0..30);
        for i in 0..30 {
            add_pose(&mut log.poses, 4. + i as f64 * 0.1, 0, i as f32, 0., 0.);
        }
        let mut w = World::default();
        let s = at(&log, &mut w, 35);
        assert!(s.samples.iter().all(|p| p.lines.is_empty()));
        assert!(s.samples.iter().any(|p| p.driven));
        assert!(log.raster.is_empty() && log.points.packets.is_empty());
    }

    #[test]
    fn traffic_accepts_speed_arriving_after_a_packet_at_the_same_time() {
        let mut log = Log::default();
        let mut world = World::default();
        drive(&mut log, 0..3);
        log.duration = 0.2;
        log.tracks.stage(test_track(1, 1, 14., 0., 0.)).unwrap();
        log.tracks.stage(test_track(2, 1, 8., -3.6, 0.)).unwrap();
        log.tracks.commit(0.2, ());
        at(&log, &mut world, 2);
        assert!(world.traffic.is_empty());

        log.speed.push(0.2, 0.);
        drive(&mut log, 3..5);
        log.duration = 0.4;
        let after = at(&log, &mut world, 4);
        assert!(world.traffic[&0].queue.is_some());
        assert_eq!(after.samples, at(&log, &mut World::default(), 4).samples);
    }

    #[test]
    fn stopped_queue_connects_vehicles_without_inventing_lane_lines() {
        let mut log = Log::default();
        for i in 0..20 {
            let t = i as f64 * 0.1;
            add_pose(&mut log.poses, t, 0, 0., 0., 0.);
            log.speed.push(t, 0.);
            log.tracks.stage(test_track(1, 1, 14., 0., 0.)).unwrap();
            log.tracks.stage(test_track(2, 1, 8., -3.6, 0.)).unwrap();
            log.tracks.stage(test_track(3, 1, 10., 8., std::f32::consts::PI)).unwrap();
            log.tracks.commit(t, ());
        }
        let section = at(&log, &mut World::default(), 10);
        let stations: Vec<_> = section.samples.iter().filter(|s| (0.0..=14.0).contains(&s.pose.meters)).collect();
        assert_eq!(stations.len(), 8);
        for s in stations {
            assert!(s.lines.is_empty());
            assert!(s.extent[1] > 5.0 && s.extent[0] >= -2.25);
        }
    }

    #[test]
    fn distant_rail_and_parallel_traffic_do_not_pave_a_second_carriageway() {
        let mut s = Station {
            driven: true,
            lines: vec![Line { kind: Kind::Solid, x: 7., confidence: 0.9 }],
            ..Default::default()
        };
        let mut votes = Votes::default();
        votes.parallel[1].extend([10.8, 10.9, 11., 11.1]);
        votes.rail[1].push((14.2, 0.8));
        resolve(&mut s, &mut votes);
        assert_eq!(s.extent[1], 7.5);
        assert!(s.rail[1].is_some());

        // With no solid edge, traffic may still establish the next lane.
        s.lines[0].kind = Kind::Broken;
        resolve(&mut s, &mut votes);
        assert_eq!(s.extent[1], 11.1);
    }

    #[test]
    fn an_outer_dashed_line_can_have_a_lane_before_the_rail() {
        let mut s = Station {
            driven: true,
            lines: [-3.8, 0., 3.7].map(|x| Line { x, kind: Kind::Centre, confidence: 1. }).to_vec(),
            ..Default::default()
        };
        s.lines.push(Line { kind: Kind::Broken, x: -5.7, confidence: 0.9 });
        s.lines.push(Line { kind: Kind::Solid, x: 5.5, confidence: 0.9 });
        let mut votes = Votes::default();
        votes.rail[0].push((-10.3, 0.8));
        resolve(&mut s, &mut votes);
        assert_eq!(s.extent, [-6.2, 6.]);

        // Repeated tracks beyond the dashed divider, but no widening
        // across a solid edge, even with the same traffic on both sides.
        votes.parallel = [vec![9.1; 6], vec![9.1; 6]];
        resolve(&mut s, &mut votes);
        assert_eq!(s.extent, [-9.1, 6.]);

        votes.parallel[0].fill(10.6);
        resolve(&mut s, &mut votes);
        assert!(s.extent[0] > -10.3);
    }

    #[test]
    fn weak_kerb_returns_cannot_move_a_boundary_without_support() {
        let mut s = Station { driven: true, ..Default::default() };
        let mut votes = Votes::default();
        votes.edges[1].extend([2.8, 2.87, 2.91, 3.7]);
        resolve(&mut s, &mut votes);
        assert_eq!(s.extent, [-2.25, 2.25]);
        votes.edges[1].push(2.86);
        resolve(&mut s, &mut votes);
        assert!((2.5..2.9).contains(&s.extent[1]));
    }

    #[test]
    fn lateral_registration_is_bounded_and_preserves_odometry() {
        let mut log = Log::default();
        drive(&mut log, 0..7);
        let mut frames: Vec<_> = log.poses.iter().enumerate().map(|(i, p)| Frame::new(&log, Axes::new(PoseSample::of(p)), i)).collect();
        frames[3].axes = Axes::new(PoseSample { north: 0.4, heading: 0.01, ..frames[3].axes.pose });
        register(&log, &mut frames);
        let pose = frames[3].axes.pose;
        assert!((0.05..0.35).contains(&pose.north));
        assert!(pose.heading.abs() < 0.01);
        assert_eq!(log.poses[3].north, 0.);
    }

    #[test]
    fn swept_paths_reject_jitter_teleports_and_lateral_sliding() {
        let t = test_track(7, 1, 0., 0., 0.);
        let leg = |b| Branch::sweep(&t, 0., [0., 0.], b, 2.);
        for b in [[0.1, 0.], [10., 0.], [0., 2.], [-2., 0.]] {
            assert!(leg(b).is_none());
        }
        let path = leg([2., 0.]).unwrap();
        assert!(path.a[0] < -1. && path.b[0] > 3. && path.radius > 1.);
    }

    #[test]
    fn wide_queue_needs_repeated_signal_evidence_on_a_multilane_road() {
        let mut s = Station {
            driven: true,
            lines: [-3.5, 0.0].map(|x| Line { x, kind: Kind::Centre, confidence: 1. }).to_vec(),
            ..Default::default()
        };
        let mut votes = Votes { queue: vec![[-5.5, 5.5]; 10], signalled: 1, ..Default::default() };
        resolve(&mut s, &mut votes);
        assert_eq!(s.extent[1], 2.25);
        votes.signalled = 10;
        resolve(&mut s, &mut votes);
        assert_eq!(s.extent[1], 5.5);
    }

    #[test]
    fn parallel_tracks_preserve_a_divided_road_even_with_a_crossing() {
        let mut log = Log::default();
        for i in 0..9 {
            let t = i as f64 * 0.2;
            add_pose(&mut log.poses, t, 0, 5. * i as f32, 0., 0.);
            log.speed.push(t, 90.);
            log.motion.push(t, Motion { steering: 0., longitudinal: 0., lateral: 0., yaw_rate: 0., indicator: None });
            let mut crossing = test_track(1, 1, 25. - 5. * i as f32, 5. - i as f32, std::f32::consts::FRAC_PI_2);
            crossing.vx = -25.;
            crossing.vy = -5.;
            let mut parallel = test_track(2, 1, 3., 12., 0.);
            parallel.vx = 0.;
            log.tracks.stage(crossing).unwrap();
            log.tracks.stage(parallel).unwrap();
            log.tracks.commit(t, ());
        }
        let section = at(&log, &mut World::default(), log.poses.len() - 1);
        assert!(section.branches.len() >= 4);
        let parallel: Vec<_> = section.branches.iter().filter(|b| (b.a[0] - b.b[0]).abs() > 0.01).collect();
        assert!(!parallel.is_empty());
        assert!(parallel.iter().all(|b| b.a[1].min(b.b[1]) - b.radius > 9.));
        assert!(section.samples.iter().all(|s| s.extent[0] > -5.));
    }

    #[test]
    fn repeated_crossings_do_not_crowd_out_a_later_turn() {
        let mut log = Log::default();
        for i in 0..440 {
            let t = i as f64 * 0.2;
            add_pose(&mut log.poses, t, 0, 0., 0., 0.);
            log.speed.push(t, 0.);
            log.motion.push(t, Motion { steering: 0., longitudinal: 0., lateral: 0., yaw_rate: 0., indicator: None });
            let x = if i < 420 { 10. } else { 26. };
            let mut car = test_track(7, 1, x, 10. - (i % 20) as f32, std::f32::consts::FRAC_PI_2);
            car.vx = 0.;
            car.vy = -5.;
            log.tracks.stage(car).unwrap();
            log.tracks.commit(t, ());
        }
        let mut world = World::default();
        let early = at(&log, &mut world, 300);
        assert!(!early.branches.is_empty());
        assert!(early.branches.iter().all(|b| (b.a[0] - 10.).abs() < 0.01));
        let section = at(&log, &mut world, log.poses.len() - 1);
        assert_eq!(at(&log, &mut world, 300).branches, early.branches);
        assert!(at(&log, &mut world, 0).branches.is_empty());
        assert!(section.branches.len() <= 40);
        for x in [10., 26.] {
            assert!(section.branches.iter().any(|b| (b.a[0] - x).abs() < 0.01));
        }
    }

    #[test]
    fn persistent_rails_and_moving_cross_traffic_need_real_support() {
        let mut log = Log::default();
        drive(&mut log, 0..90);
        for f in 0..24 {
            for _ in 0..4 {
                log.edges.stage(ObsPoint { x: f as f32, y: -4., z: 0.72, color: 0 }).unwrap();
            }
        }
        log.edges.commit(0., ());
        for i in 0..12 {
            let t = i as f64 * 0.2;
            log.speed.push(t, 36.);
            log.motion.push(t, Motion { steering: 0., longitudinal: 0., lateral: 0., yaw_rate: 0., indicator: None });
            let mut cross = test_track(6, 1, 20. - 2. * i as f32, 5. - i as f32, std::f32::consts::FRAC_PI_2);
            cross.vx = -10.;
            cross.vy = -5.;
            let mut opposite = test_track(7, 1, 44. - 6. * i as f32, 10., std::f32::consts::PI);
            opposite.vx = -30.;
            log.tracks.stage(cross).unwrap();
            log.tracks.stage(opposite).unwrap();
            log.tracks.commit(t, ());
        }
        let s = at(&log, &mut World::default(), 30);
        assert!(s.samples.iter().filter(|p| p.rail[1].is_some()).count() >= 10);
        assert!(s.samples.iter().any(|p| p.opposing[0].is_some_and(|[l, r]| l <= -10. && r < -5.)));
        assert!(s.branches.len() >= 8);
    }
}
