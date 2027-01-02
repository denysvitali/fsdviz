//! What the car has learned about the edges of the road, kept in the plane
//! of its local poses. The inverse drivable area (channel 107) says which
//! side is road, five times a second. The sparse edge returns say where the
//! lip is and how high (`outline`).
//!
//! Evidence is summed per stretch of road driven and whole stretches are
//! forgotten together. What is known at a time depends only on the packets
//! of the last [`KEPT`] stretches, however the viewer got there: playing, a
//! seek and a capture agree exactly. Standing still adds and loses nothing.
//!
//! The local pose drifts, by metres in a turn on the spot. So what is known
//! moves to where the latest returns show it ([`Evidence::drift`]), and what
//! turns out to be road is forgotten ([`Clear`]).
use super::evidence::{metres, Clear, Evidence, SIZE};
use super::outline::{Fitting, Outline};
use super::profile::{Recent, SCANS};
use super::off_tracks;
use crate::analysis::indoor::Garage;
use crate::analysis::pose::{pose_at, through, PoseSample};
use crate::analysis::route::LocalPose;
use crate::analysis::terrain::{smoothstep, unpack_channel, RasterError, ScanChannel, COUNT, LAG, SCAN_CLOSE};
use crate::analysis::velocity::ground_velocity;
use crate::log::{Log, Track};
use glam::Vec2;
use std::collections::VecDeque;
use std::rc::Rc;

/// Metres driven per stretch, and how many are kept. Both arms of a hairpin
/// fit in with room to spare.
const STRETCH: f64 = 12.;
const KEPT: i64 = 7;
/// A scan counts once the car has moved to another metre or turned to
/// another tenth of a radian since the one before.
const STEP: f64 = 1.;
const TURN: f64 = 0.1;
/// Seconds over which new knowledge replaces old: one scan interval. It
/// starts `LEAD` late, so that learning from the scan, fitting the lines and
/// laying them out for the GPU fall on different frames, some five at 60 Hz.
pub const EASE: f64 = 0.2;
/// Longest transition on a slow replay. Live keeps the scan interval.
pub const REPLAY_EASE: f64 = 0.56;
const LEAD: f64 = 0.08;
/// A recording's next scan is learned up to this much early, seconds, and
/// lines of so many points at a time: one to two milliseconds on a desktop core.
const SOON: f64 = 0.3;
const POINTS: usize = 200;

/// The roadside as known after one scan. Lines and cells are in the scene
/// frame of `origin`, a north-up pose at the centre of the grid.
pub struct Roadside {
    pub origin: PoseSample,
    pub outline: Outline,
    /// Rear axle and forward direction at the scan, in that frame.
    pub axle: Vec2,
    pub facing: Vec2,
    /// When its scan came in, seconds.
    received: f64,
}

#[cfg(test)]
pub(crate) fn test_roadside(origin: PoseSample, outline: Outline) -> Roadside {
    Roadside { origin, outline, axle: Vec2::ZERO, facing: Vec2::NEG_Y, received: 0. }
}

struct Stretch {
    number: i64,
    evidence: Evidence,
}

/// A packet waiting to be added.
#[derive(Clone, Copy)]
struct Step {
    /// Received, seconds.
    time: f64,
    index: usize,
    pose: PoseSample,
    raster: bool,
}

fn stretch(pose: &PoseSample) -> i64 {
    (pose.meters / STRETCH).floor() as i64
}

/// At walking pace `steps` may have no reason to take another scan for
/// a second. Use part of that interval to settle the kerb. Leave room for
/// acceleration and allow for a turn in either direction, including across
/// the heading wrap. These are estimates at receipt, never a future packet.
fn approach(metres: f64, heading: f64, speed: f64, yaw: f64) -> f64 {
    let travel = STEP - metres.rem_euclid(STEP);
    let turn = (heading - (heading / TURN).round() * TURN).abs()
        .min(std::f64::consts::PI - heading.abs()).min(0.1 * TURN);
    let interval = (travel / (speed.abs() + 0.1)).min(turn / yaw.abs().max(0.005));
    (0.8 * interval).clamp(EASE, REPLAY_EASE)
}

#[derive(Default)]
pub struct Memory {
    garage: Garage,
    stretches: VecDeque<Stretch>,
    /// Packets received up to here have been looked at.
    until: Option<f64>,
    /// After each of the last scans, oldest first.
    states: VecDeque<Rc<Roadside>>,
    recent: Recent,
    /// There were others before them.
    more: bool,
    /// Some came after them that nobody asked for.
    skipped: bool,
    /// The next one, from the evidence in `sum`: the car pose and scan.
    fitting: Option<(Fitting, PoseSample, f64)>,
    sum: Option<Evidence>,
    pixels: Vec<u8>,
    covered: Vec<u8>,
    spare: Vec<Evidence>,
}

/// The pose a packet was taken at. Later poses can refine it for as long as
/// a scan stays open, never after.
fn taken(poses: &[LocalPose], received: f64, lag: f64) -> Option<PoseSample> {
    let known = through(poses, received + SCAN_CLOSE);
    let time = received.min(known.first()?.time.max(received - lag));
    pose_at(known, time).filter(|p| p.heading.is_finite())
}

/// When the car will have driven some `metres` more. Without them, the last
/// moment before the poses break or end.
pub fn further(poses: &[LocalPose], time: f64, metres: f64) -> f64 {
    let Some(now) = pose_at(poses, time) else { return time };
    let from = poses.partition_point(|p| p.time <= time);
    let mut last = (time, now.meters);
    for p in poses[from..].iter().take_while(|p| !p.gap) {
        let left = now.meters + metres - last.1;
        if p.meters - last.1 >= left { return last.0 + (p.time - last.0) * left / (p.meters - last.1).max(1e-9); }
        last = (p.time, p.meters);
    }
    last.0
}

/// The steps of one stream received in (`after`, `until`], newest first.
fn steps<'a>(poses: &'a [LocalPose], times: impl Fn(usize) -> f64 + 'a, count: usize, lag: f64, after: f64, raster: bool) -> impl Iterator<Item = Step> + 'a {
    let moved = |a: &PoseSample, b: &PoseSample| {
        let differ = |a: f64, b: f64, step: f64| (a / step).floor() != (b / step).floor();
        differ(a.meters, b.meters, STEP) || differ(a.heading, b.heading, TURN)
    };
    let mut next = count.checked_sub(1).map(|i| (i, taken(poses, times(i), lag)));
    std::iter::from_fn(move || loop {
        let (index, pose) = next?;
        let time = times(index);
        if time <= after { return None; }
        next = index.checked_sub(1).map(|i| (i, taken(poses, times(i), lag)));
        let Some(pose) = pose else { continue };
        if next.and_then(|n| n.1).is_none_or(|p| moved(&p, &pose)) {
            return Some(Step { time, index, pose, raster });
        }
    })
}

fn tracks(log: &Log, time: f64) -> &[Track] {
    log.tracks.sample(time).map_or(&[], |j| log.tracks.items(j))
}

/// The tracks at `time`, and whether each moves.
fn around(log: &Log, time: f64) -> Vec<(Track, bool)> {
    let speed = log.speed.sample(time).map(|&v| f64::from(v));
    let yaw = log.motion.sample(time).map(|m| f64::from(m.yaw_rate));
    tracks(log, time).iter().map(|t| (*t, ground_velocity(t, speed, yaw).is_some_and(|(f, l)| f.hypot(l) > 2.))).collect()
}

/// The returns between two times up to `reach` metres from `centre`, without
/// those off vehicles. No cells.
pub fn gather(log: &Log, centre: &PoseSample, reach: f32, [after, until]: [f64; 2]) -> Evidence {
    let mut evidence = Evidence { corner: [0; 2], cells: vec![], returns: vec![], parked: vec![] };
    evidence.reset(centre, 0.);
    let middle = evidence.local([centre.east, centre.north]);
    let count = log.edges.index_at(until).map_or(0, |i| i + 1);
    for s in steps(through(&log.poses, until), |i| log.edges.time(i), count, 0., after, false) {
        let [car, ahead, _] = evidence.place(&s.pose);
        let to = middle - car;
        let to = Vec2::new(to.dot(ahead), to.perp_dot(ahead));
        let near: Vec<_> = log.edges.items(s.index).iter().filter(|p| to.distance_squared(Vec2::new(p.x, p.y)) < reach * reach).copied().collect();
        evidence.edges(&off_tracks(&near, tracks(log, s.time)), &s.pose);
        evidence.park(&around(log, s.time), &s.pose);
    }
    evidence.unpark(&mut vec![]);
    evidence
}

impl Memory {
    /// Share the same per-scan decision with the background at display time.
    pub fn in_garage(&mut self, log: &Log, time: f64) -> bool {
        self.garage.at(log, time)
    }

    pub fn left_garage(&mut self, log: &Log, time: f64) -> Option<f64> {
        self.garage.left(log, time)
    }

    /// Keep the roadside and enclosure through a live log rollover. Edge
    /// indices restart in the next window, even where the packets overlap.
    pub fn finish_window(&mut self, log: &Log) {
        self.follow(log, log.duration);
        let mut old = std::mem::take(&mut self.garage);
        self.garage.inherit(&mut old, log);
    }

    /// Adds what has arrived by `time`, or starts over from the packets that
    /// still count. Stops short at a raster that has yet to load.
    pub fn follow(&mut self, log: &Log, time: f64) {
        self.catch_up(log, time, usize::MAX);
    }

    /// The same at the live edge, a part per frame until the [`LEAD`] is up.
    /// Whether this frame did any of it.
    pub fn follow_live(&mut self, log: &Log, time: f64) -> bool {
        self.catch_up(log, time, POINTS)
    }

    fn catch_up(&mut self, log: &Log, time: f64, points: usize) -> bool {
        let now = time - SCAN_CLOSE;
        let scan = |m: &Self| m.fitting.as_ref().map(|f| f.2);
        let before = scan(self);
        // What it learned early doesn't count yet.
        if self.until.is_some_and(|t| now < t) && self.more && self.count(time) < 2 { self.forget(); }
        if self.until.is_none_or(|t| now >= t) { self.advance(log, time, now); }
        let learned = scan(self) != before;
        let fits = scan(self).filter(|t| *t <= now);
        if let Some(t) = fits {
            if points == usize::MAX || t <= now - LEAD { self.fit(log, usize::MAX); } else if !learned { self.fit(log, points); }
        }
        while self.count(time) > 2 {
            self.states.pop_front();
            self.more = true;
        }
        learned || fits.is_some()
    }

    /// The scan of a recording to [`Self::prepare`] for, and when it came in.
    /// After a break in the poses all starts over, but not before.
    pub fn due(&self, log: &Log, time: f64) -> Option<f64> {
        if self.next(time).is_some() { return None; }
        if let Some((_, _, received)) = self.fitting { return Some(received); }
        let until = self.until?;
        let i = log.raster.index_at(until).map_or(0, |i| i + 1);
        let received = (i < log.raster.len()).then(|| log.raster.time(i)).filter(|t| *t < time + SOON)?;
        // A file still loading has it all up to a little before its last pose.
        let loaded = log.poses.last().is_some_and(|p| p.time > received + 2. * SCAN_CLOSE);
        let gap = through(&log.poses, received + SCAN_CLOSE).iter().rev().take_while(|p| p.time > until).any(|p| p.gap);
        (loaded && !gap).then_some(received)
    }

    /// One step towards the state after a scan that is [`Self::due`].
    pub fn prepare(&mut self, log: &Log, received: f64) {
        if self.fitting.is_some() { self.fit(log, POINTS); } else { self.advance(log, received + SCAN_CLOSE, received); }
    }

    /// Keep both sides of the current blend through the layout lead
    /// of the incoming scan. Otherwise the last part of the blend snaps
    /// to full weight as soon as the next scan is available.
    fn count(&self, time: f64) -> usize {
        self.states.partition_point(|s| s.received <= time - SCAN_CLOSE - LEAD)
    }

    /// The state that comes after `time`, if it's [prepared](Self::prepare).
    pub fn next(&self, time: f64) -> Option<&Rc<Roadside>> {
        self.states.get(self.count(time))
    }

    /// Looks at what came in by `now`, with the poses up to `time`.
    fn advance(&mut self, log: &Log, time: f64, now: f64) {
        let poses = through(&log.poses, time);
        // Packets before a break in the poses can't be placed.
        let from = self.until.unwrap_or(f64::NEG_INFINITY);
        let begin = poses.iter().rev().take_while(|p| p.time > from).find(|p| p.gap).map(|p| p.time);
        if begin.is_some() { self.forget(); }
        let after = begin.unwrap_or(from);
        let count = |last: Option<usize>| last.map_or(0, |i| i + 1);
        let scans = count(log.raster.index_at(now));
        let edges = count(log.edges.index_at(now));
        let mut todo: Vec<Step> = vec![];
        let mut oldest = i64::MIN;
        for s in steps(poses, |i| log.raster.time(i), scans, LAG, after, true) {
            // Include the raw profiles needed for the first visible state.
            if todo.len() < SCANS { oldest = stretch(&s.pose) - KEPT + 1; }
            if stretch(&s.pose) < oldest { break; }
            todo.push(s);
        }
        let mut left = todo.len();
        for s in steps(poses, |i| log.edges.time(i), edges, 0., after, false) {
            if oldest == i64::MIN { oldest = stretch(&s.pose) - KEPT; }
            if stretch(&s.pose) < oldest { break; }
            todo.push(s);
        }
        // Load the raster before committing a simultaneous edge packet.
        // Otherwise a cache miss advances `until` past that very scan.
        todo.sort_by(|a, b| a.time.total_cmp(&b.time).then(b.raster.cmp(&a.raster)));
        for (k, s) in todo.iter().enumerate() {
            if s.raster {
                self.pixels.resize(COUNT, 0);
                left -= 1;
                match unpack_channel(log, s.index, ScanChannel::Area, &mut self.pixels) {
                    Ok(true) => {}
                    // Don't block the entire remembered stretch on a
                    // damaged scan. Its later neighbours still count.
                    Ok(false) | Err(RasterError::Malformed) => continue,
                    Err(RasterError::Pending) => {
                        // Ask for the rest as well, or a seek loads one per frame.
                        for s in todo[k..].iter().filter(|s| s.raster) {
                            if let Some(blob) = log.raster.value(s.index).area { log.with_blob(blob, |_| ()); }
                        }
                        return;
                    }
                }
            }
            self.until = Some(s.time);
            let number = stretch(&s.pose);
            if self.stretches.back().is_none_or(|b| b.number < number) {
                while self.stretches.front().is_some_and(|b| b.number <= number - KEPT) {
                    self.spare.extend(self.stretches.pop_front().map(|b| b.evidence));
                }
                let mut evidence = self.spare.pop().unwrap_or_default();
                evidence.reset(&s.pose, STRETCH * 0.5);
                self.stretches.push_back(Stretch { number, evidence });
            }
            if s.raster {
                let road = Clear::new(&self.pixels, &s.pose);
                for part in &mut self.stretches { part.evidence.clear(&road); }
            }
            // A scan lags the returns, so it can still belong to the one before.
            let Some(part) = self.stretches.iter_mut().rfind(|b| b.number == number) else { continue };
            if s.raster {
                part.evidence.scan(&self.pixels, &around(log, s.time), &s.pose, &mut self.covered);
                // Only the last change can still be on its way in.
                if left < SCANS { self.learn(log, s); } else { (self.skipped, self.fitting) = (true, None); }
            } else {
                let returns = off_tracks(log.edges.items(s.index), tracks(log, s.time));
                // Only its own stretch tells, or a seek would find another
                // drift than playing did. All that is known moves along.
                if let Some([x, y]) = part.evidence.drift(&returns, &s.pose) {
                    for part in &mut self.stretches { part.evidence.corner = [part.evidence.corner[0] + x, part.evidence.corner[1] + y]; }
                }
                let Some(part) = self.stretches.iter_mut().rfind(|b| b.number == number) else { continue };
                part.evidence.edges(&returns, &s.pose);
            }
        }
        self.until = Some(now.max(after));
    }

    fn forget(&mut self) {
        self.spare.extend(self.stretches.drain(..).map(|s| s.evidence));
        self.until = None;
        self.states.clear();
        self.recent = Recent::default();
        (self.more, self.skipped, self.fitting) = (false, false, None);
    }

    fn learn(&mut self, log: &Log, s: &Step) {
        self.fit(log, usize::MAX);
        let sum = self.sum.get_or_insert_with(Evidence::default);
        sum.reset(&s.pose, 0.);
        for part in &self.stretches { sum.add(&part.evidence); }
        sum.unpark(&mut self.covered);
        let facing = Vec2::new(s.pose.heading.cos() as f32, -s.pose.heading.sin() as f32);
        self.fitting = Some((Fitting::for_scan(sum, self.garage.at(log, s.time), facing), s.pose, s.time));
    }

    /// Goes on with the state of the last scan, by lines of so many `points`.
    fn fit(&mut self, log: &Log, points: usize) {
        let (Some(sum), Some((mut fitting, car, received))) = (&self.sum, self.fitting.take()) else { return };
        if !fitting.step(sum, points) {
            self.fitting = Some((fitting, car, received));
            return;
        }
        if std::mem::take(&mut self.skipped) {
            self.states.clear();
            self.recent = Recent::default();
            self.more = true;
        }
        let [x, y] = sum.corner.map(|c| metres(c + SIZE as i32 / 2));
        let origin = PoseSample { east: x, north: -y, heading: std::f64::consts::FRAC_PI_2, ..car };
        let axle = Vec2::new((car.east - x) as f32, (-car.north - y) as f32);
        let facing = Vec2::new(car.heading.cos() as f32, -car.heading.sin() as f32);
        self.recent.update(sum.corner, received, &mut fitting.lines);
        super::parking::constrain(log, &car, axle, facing, &mut fitting.lines);
        self.states.push_back(Rc::new(Roadside { origin, outline: fitting.finish(sum), axle, facing, received }));
    }

    pub fn replay_ease(&self, log: &Log, time: f64) -> f64 {
        let count = self.count(time);
        if count < 2 { return EASE; }
        let last = &self.states[count - 1];
        let t = last.received;
        if time - t >= SCAN_CLOSE + LEAD + REPLAY_EASE { return EASE; }
        let (Some(speed), Some(motion)) = (log.speed.sample(t), log.motion.sample(t)) else { return EASE };
        approach(last.origin.meters, last.facing.to_angle().into(), f64::from(*speed) / 3.6, motion.yaw_rate.into())
    }

    /// The roadside at `time` and the one it replaces, with their weights.
    /// `passed` is how far `time` came in the last [`EASE`] seconds of the
    /// viewer: looking ahead, it hardly moves while the car creeps.
    pub fn at(&self, time: f64, passed: f64) -> [Option<(Rc<Roadside>, f32)>; 2] {
        let count = self.count(time);
        let [old, new] = [2, 1].map(|back| count.checked_sub(back).map(|i| self.states[i].clone()));
        let t = new.as_ref().map_or(0., |n| {
            let age = time - (n.received + SCAN_CLOSE + LEAD);
            // At scan cadence a cubic fade packs most of the movement
            // into the middle two frames. Share it evenly across the scan.
            // Keep the eased entrance and variable-speed replay fades.
            if old.is_some() && (passed - EASE).abs() <= 1e-6 {
                (age / passed).clamp(0., 1.)
            } else {
                smoothstep(age, 0., passed)
            }
        }) as f32;
        [old.filter(|_| t < 1.).map(|r| (r, 1. - t)), new.map(|r| (r, t))]
    }
}

#[cfg(test)]
pub(crate) mod tests;
