//! Distance-indexed reconstruction of gaps in the recorded BEV. Samples live
//! in the chained pose frame, split at every outage (including GPS jumps).
//! The index stops at the playhead; only a few recent sections are retained.
//! A section is a function of its observations, independent of seek order.
use super::barriers::{raised_edges, EdgePoint};
use super::pose::{pose_at, poses_at, with_poses, PoseSample, Poses, Relative};
use super::route::{route_index, Pose};
use crate::log::Log;
use lanes::{lane_frames, lane_votes, Frame};
pub(crate) use lanes::lane_lines;
use std::collections::{HashMap, VecDeque};
use traffic::{traffic, Observations};
mod lanes;
mod traffic;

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
    Double,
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
        let marked = boundary(Kind::Solid) || boundary(Kind::Double) || (s.multilane() && !boundary(Kind::Broken));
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
mod tests;
