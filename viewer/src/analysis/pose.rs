//! Pose interpolation and frame changes. Generic over [`Pose`], so GPS fixes and chained local
//! poses both work; callers pick `poses` when present, else `route`
//! ([`drive_poses`]).
use super::route::{pose, route_index, Fix, LocalPose, Pose};
use crate::log::{ape::{DRIVE, REVERSE}, Log};

/// An interpolated or copied pose.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PoseSample {
    pub time: f64,
    pub east: f64,
    pub north: f64,
    /// Radians; NaN when the record had none.
    pub heading: f64,
    pub meters: f64,
    pub gap: bool,
}

pose!(PoseSample);

impl PoseSample {
    pub fn of<P: Pose>(p: &P) -> Self {
        PoseSample { time: p.time(), east: p.east(), north: p.north(), heading: p.heading(), meters: p.meters(), gap: p.gap() }
    }

    /// For shaders that pin textures to the ground: the heading's cosine
    /// and sine, then east and north.
    pub fn ground(&self) -> [f32; 4] {
        [self.heading.cos(), self.heading.sin(), self.east, self.north].map(|v| v as f32)
    }

    /// A point east and north of the origin, as metres right of and behind
    /// the car (the scene's x and z).
    pub fn to_scene(&self, [e, n]: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.heading.sin_cos();
        let (e, n) = (e - self.east, n - self.north);
        [e * s - n * c, -e * c - n * s]
    }

    /// Blend inside one continuous interval. Callers keep the exact
    /// coordinate they searched for (time or travelled distance).
    pub(super) fn between<P: Pose>(a: &P, b: &P, k: f64) -> Self {
        Self {
            time: a.time() + (b.time() - a.time()) * k,
            east: a.east() + (b.east() - a.east()) * k,
            north: a.north() + (b.north() - a.north()) * k,
            heading: a.heading() + angle(b.heading() - a.heading()) * k,
            meters: a.meters() + (b.meters() - a.meters()) * k,
            gap: false,
        }
    }
}

/// The drive's pose track: chained local poses when the log has them,
/// else GPS fixes (`log.poses.length ? log.poses : log.route`).
#[derive(Clone, Copy, Debug)]
pub enum Poses<'a> {
    Local(&'a [LocalPose]),
    Gps(&'a [Fix]),
}

pub fn drive_poses<'a>(poses: &'a [LocalPose], route: &'a [Fix]) -> Poses<'a> {
    if poses.is_empty() {
        Poses::Gps(route)
    } else {
        Poses::Local(poses)
    }
}

/// Pose input for a driving frame. Slice before selecting a source or
/// filtering: a later local pose must not displace an earlier GPS fix.
pub fn through<P: Pose>(route: &[P], time: f64) -> &[P] {
    &route[..route.partition_point(|p| p.time() <= time)]
}

pub fn poses_at<'a>(poses: &'a [LocalPose], route: &'a [Fix], time: f64) -> Poses<'a> {
    drive_poses(through(poses, time), through(route, time))
}

/// Runs `$body` with `$p` bound to the slice inside a [`Poses`].
macro_rules! with_poses {
    ($poses:expr, $p:ident => $body:expr) => {
        match $poses {
            $crate::analysis::pose::Poses::Local($p) => $body,
            $crate::analysis::pose::Poses::Gps($p) => $body,
        }
    };
}
pub(crate) use with_poses;

/// Wraps to (-π, π].
pub fn angle(a: f64) -> f64 {
    if a.abs() <= std::f64::consts::PI { a } else { a.sin().atan2(a.cos()) }
}

/// Linear interpolation in one uninterrupted pose segment, including
/// headings that wrap through ±π. Never extrapolates through a dropout.
pub fn interpolate<P: Pose>(route: &[P], time: f64) -> Option<PoseSample> {
    interpolate_after(route, route_index(route, time)?, time)
}

/// [`interpolate`] with the index of the last pose at or before `time`.
#[inline]
fn interpolate_after<P: Pose>(route: &[P], i: usize, time: f64) -> Option<PoseSample> {
    let a = &route[i];
    if !a.heading().is_finite() || time - a.time() >= 0.5 {
        return None;
    }
    match route.get(i + 1) {
        Some(b) if !b.gap() && b.heading().is_finite() && b.time() - a.time() < 0.5 && a.time() != time => {
            let k = (time - a.time()) / (b.time() - a.time());
            Some(PoseSample { time, ..PoseSample::between(a, b, k) })
        }
        _ => Some(PoseSample::of(a)),
    }
}

pub const POSE_HALF_WINDOW: f64 = 0.04;

/// The pose at `time`, smoothed by a short symmetric kernel: consecutive
/// motion records often repeat a pose before jumping two samples.
pub fn pose_at<P: Pose>(route: &[P], time: f64) -> Option<PoseSample> {
    pose_after(route, route_index(route, time)?, time)
}

/// [`pose_at`] with the index of the last pose at or before `time`.
pub(super) fn pose_after<P: Pose>(route: &[P], i: usize, time: f64) -> Option<PoseSample> {
    let center = interpolate_after(route, i, time)?;
    if center.time != time || time + POSE_HALF_WINDOW > route[route.len() - 1].time() {
        return Some(center);
    }
    // Between the poses around the window, unless it spans more than MOST.
    const MOST: usize = 16;
    let (mut start, mut end) = (i, i);
    while route[start].time() > time - POSE_HALF_WINDOW {
        if start == 0 || end - start == MOST || route[start].gap() { return Some(center); }
        start -= 1;
    }
    while let Some(next) = route.get(end + 1).filter(|p| p.time() <= time + POSE_HALF_WINDOW) {
        if end - start == MOST || next.gap() { return Some(center); }
        end += 1;
    }
    let mut result = center;
    for offset in [-POSE_HALF_WINDOW, -0.02, 0.02, POSE_HALF_WINDOW] {
        let at = time + offset;
        while start < end && route[start + 1].time() <= at { start += 1; }
        match interpolate_after(route, start, at) {
            Some(p) if p.time == at => {
                let w = if offset.abs() == 0.02 { 2.0 / 9.0 } else { 1.0 / 9.0 };
                result.east += (p.east - center.east) * w;
                result.north += (p.north - center.north) * w;
                result.meters += (p.meters - center.meters) * w;
                result.heading += angle(p.heading - center.heading) * w;
            }
            _ => return Some(center),
        }
    }
    Some(result)
}

/// Local positions often advance in 20–30 ms steps while speed and yaw
/// keep updating. At the playhead there is no later sample for the
/// symmetric filter. Average the travel error over completed intervals
/// only, relative to the latest motion packet. Never integrate to wall time.
fn travel_correction(log: &Log, route: &[LocalPose], sampling: Sampling) -> Option<(f64, f64)> {
    // Use the same history on the car and in replay. Live has no buffer
    // to absorb late packets, so keep tighter limits on steps and gaps.
    const WINDOW: f64 = 0.360;
    const MOVING: f64 = 0.2;
    let (interval, tolerance) = match sampling {
        Sampling::Live => (0.080, 0.050),
        _ => (REPLAY_INTERVAL, REPLAY_INTERVAL),
    };
    let last = route.last()?;
    let speed = &log.speed;
    let end = speed.index_at(last.time)?;
    let gear = log.gears.index_at(last.time)?;
    let direction = match *log.gears.value(gear) {
        DRIVE => 1.,
        REVERSE => -1.,
        _ => return None,
    };
    // Speed is signed, distance travelled is not. Ignore a roll in the
    // opposite direction during a shift.
    let rate = |i| direction * f64::from(*speed.value(i)) / 3.6;
    let mut v = rate(end);
    if speed.time(end) != last.time || !(MOVING..=80.).contains(&v) {
        return None;
    }
    let mut anchor = v;
    let (mut integral, mut weight, mut error, mut covered) = (0., 0., 0., 0.);
    let mut moved = false;
    for (k, pair) in route.windows(2).rev().take(end.min(24)).enumerate() {
        let (a, b) = (&pair[0], &pair[1]);
        let dt = b.time - a.time;
        let j = end - k - 1;
        if b.gap || dt <= 0. || dt > interval || a.time < log.gears.time(gear) || a.time != speed.time(j) {
            break;
        }
        let before = rate(j);
        if !(MOVING..=80.).contains(&before) { break; }
        let mean = (before + v) * 0.5;
        let distance = b.meters - a.meters;
        let delta = mean * dt - distance;
        // A delayed copy is still the same position. Rejecting it as a
        // jump would drop the previous correction and rewind the car.
        if distance > 0. && delta.abs() > 0.04 + tolerance * mean { break; }
        moved |= distance > 0.;
        // Keep the same travel cap for every copy of a repeated pose.
        if !moved { anchor = before; }
        // Weight by time, so a burst of late packets has no extra votes.
        let span = dt.min(WINDOW - covered);
        let next = error + delta * (span / dt);
        let share = span * (1. - 0.6 * (covered + 0.5 * span) / WINDOW);
        integral += (error + next) * 0.5 * share;
        weight += share;
        error = next;
        covered += span;
        if covered >= WINDOW { break; }
        v = before;
    }
    // Taper near a stop. Like the cap, keep the taper fixed for every
    // copy of a position, even if the reported speed falls in between.
    let fade = ((anchor - MOVING) / 0.25).min(1.);
    // Require actual travel. At most one buffer of measured movement
    // (20 ms live), always capped at 60 cm.
    let limit = (sampling.delay().max(0.020) * anchor).min(0.6);
    moved.then(|| (fade * (integral / weight.max(0.030)).clamp(-limit, limit), direction * anchor))
}

/// Shared display pose for registered surfaces, cameras and landmarks.
/// Leave GPS, bracketed poses and inspection views at their recorded pose.
pub fn display_pose(log: &Log, poses: Poses<'_>, time: f64, raw: bool) -> Option<PoseSample> {
    let p = with_poses!(poses, route => pose_at(route, time))?;
    let Poses::Local(route) = poses else { return Some(p) };
    if raw || p.gap || route.last()?.time != p.time { return Some(p); }
    Some(corrected(log, route, p, Sampling::Live))
}

fn corrected(log: &Log, route: &[LocalPose], mut p: PoseSample, sampling: Sampling) -> PoseSample {
    let Some((ds, speed)) = travel_correction(log, route, sampling) else { return p };
    let (s, c) = p.heading.sin_cos();
    p.east += ds * speed.signum() * c;
    p.north += ds * speed.signum() * s;
    p.meters += ds;
    if let Some(i) = log.motion.index_at(p.time).filter(|&i| log.motion.time(i) == p.time) {
        let rate = f64::from(log.motion.value(i).yaw_rate);
        if rate.abs() <= 1. {
            p.heading = angle(p.heading + rate * (ds / speed.abs()));
        }
    }
    p
}

/// Longest packet interval we draw through, in seconds.
pub const REPLAY_INTERVAL: f64 = 0.1;
/// Playback rate while draining a backlog.
const CATCH_UP: f64 = 1.6;

/// Which observations the camera and traffic share. The default replay
/// can space out packets already received, even when the road is causal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sampling {
    Live,
    Replay,
    Hindsight,
}

impl Sampling {
    pub(super) fn delay(self) -> f64 {
        match self {
            Self::Live => 0.,
            // Usually 18 ms apart, but a recorder can deliver three together.
            Self::Replay => 0.056,
            // Can finish an interval with a packet beyond the playhead.
            Self::Hindsight => 0.024,
        }
    }

    /// Slice before selecting GPS or local positions. All layers receive
    /// that same history, including when more of the file is in memory.
    pub fn frame(self, log: &Log, time: f64, raw: bool) -> (Poses<'_>, Option<PoseSample>) {
        let poses = poses_at(&log.poses, &log.route, time);
        let pose = match poses {
            Poses::Local(route) if !raw && self != Self::Live => self.resample(log, route, time),
            _ => display_pose(log, poses, time, raw),
        };
        (poses, pose)
    }

    fn resample(self, log: &Log, route: &[LocalPose], time: f64) -> Option<PoseSample> {
        let last = route.last()?;
        if time - last.time >= 0.5 { return None; }
        // A normal buffer spans 3–4 reports. Bound even a burst with
        // thousands of reports packed into a few milliseconds.
        let start = route.len().saturating_sub(64);
        let delay = self.delay();
        let buffered = time - delay;
        let mut at = buffered;
        if self == Self::Replay {
            // If B arrived after the buffer ran dry, we held A until B
            // arrived. Resume there, even on a seek, then catch up to the
            // buffered clock. A subsequent packet must not end this early.
            for j in (start + 1..route.len()).rev() {
                let since = time - route[j].time;
                // Even the longest continuous interval has caught up.
                if (CATCH_UP - 1.) * since >= REPLAY_INTERVAL - delay || interrupted(&route[j - 1..=j]) { break; }
                if ran_dry(route, j) { at = at.min(route[j - 1].time + CATCH_UP * since); }
            }
        }
        let available = if self == Self::Hindsight { &log.poses[..] } else { route };
        let sample = |i: usize| {
            let p = PoseSample::of(&available[i]);
            if p.gap { p } else { corrected(log, &available[..=i], p, self) }
        };
        // Stay on the new side of a gap as the buffer fills. Falling back
        // to the newest pose here would make the next frame travel backwards.
        let mut i = route_index(route, at).unwrap_or(0).max(start);
        if let Some(j) = route[i..].windows(2).rposition(interrupted) { i += j + 1; }
        // Pace a burst on the original clock. Applying the catch-up rate
        // to an already accelerated clock would multiply the two rates.
        if let Some(p) = queued(log, route, i, buffered, self, sample).filter(|p| p.time <= at) { return Some(p); }
        let a = sample(i);
        if a.time >= at || i + 1 == available.len() || interrupted(&available[i..=i + 1]) { return Some(a); }
        let b = sample(i + 1);
        Some(PoseSample { time: at, ..PoseSample::between(&a, &b, (at - a.time) / (b.time - a.time)) })
    }
}

fn interrupted(pair: &[LocalPose]) -> bool {
    pair[1].gap || pair[1].time <= pair[0].time || pair[1].time - pair[0].time > REPLAY_INTERVAL
}

/// A late packet interrupted buffered travel. Regularly sparse positions
/// and heading-only updates have no buffered travel to recover.
fn ran_dry(route: &[LocalPose], i: usize) -> bool {
    let [.., before, held, late] = &route[..=i] else { return false };
    let delay = Sampling::Replay.delay();
    late.time - held.time > delay && late.meters > before.meters
        && !held.gap && held.time > before.time && held.time - before.time <= delay
}

/// After a stall the recorder can stamp hundreds of milliseconds of
/// movement only microseconds apart. Space those packets along their
/// measured path, then rejoin the normal clock. Bound the history even
/// if the recorder keeps repeating a timestamp.
fn queued(log: &Log, route: &[LocalPose], i: usize, at: f64, sampling: Sampling, sample: impl Fn(usize) -> PoseSample) -> Option<PoseSample> {
    let j = (i.saturating_sub(80) + 1..=i).rev().find(|&j| {
        interrupted(&route[j - 1..=j]) || (sampling == Sampling::Replay && ran_dry(route, j))
    })?;
    let first = &route[j];
    if first.gap || route.get(j + 1)?.time - first.time > 0.008 { return None; }
    let mut when = first.time;
    if !interrupted(&route[j - 1..=j]) {
        // The first late pose is reached only after drawing the interval
        // from the held pose. What follows must wait for it.
        let interval = first.time - route[j - 1].time;
        when += (interval / CATCH_UP - sampling.delay()).max(0.);
    }
    if when > at { return None; }
    let mut a = sample(j);
    for k in j..=i {
        if interrupted(route.get(k..=k + 1)?) { break; }
        let b = sample(k + 1);
        let speed = f64::from(log.speed.sample(a.time)?.abs()) / 3.6;
        // Catch up at a multiple of measured speed. A bad position or a stop
        // must not hold up the rest of the queue.
        let travel = ((b.meters - a.meters) / speed.max(0.5)).clamp(0., 0.08);
        let next = b.time.max(when + travel / CATCH_UP);
        if next > at {
            return (when > a.time || next > b.time).then(|| PoseSample::between(&a, &b, (at - when) / (next - when)));
        }
        if next == b.time && b.time - first.time > 0.04 { break; }
        (a, when) = (b, next);
    }
    None
}

/// Maps a local point from one camera frame to another in scene
/// coordinates: x' = x·c + z·s + dx, z' = z·c − x·s + dz.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Relative {
    pub dx: f64,
    pub dz: f64,
    pub c: f64,
    pub s: f64,
}

impl Default for Relative {
    fn default() -> Self {
        Relative { dx: 0.0, dz: 0.0, c: 1.0, s: 0.0 }
    }
}

pub fn relative<A: Pose, B: Pose>(from: Option<&A>, to: Option<&B>) -> Relative {
    let (Some(from), Some(to)) = (from, to) else { return Relative::default() };
    let (e, n) = (from.east() - to.east(), from.north() - to.north());
    let (sin, cos) = to.heading().sin_cos();
    let delta = from.heading() - to.heading();
    Relative { dx: e * sin - n * cos, dz: -e * cos - n * sin, c: delta.cos(), s: delta.sin() }
}

/// A gap between pose indices `start` (exclusive) and `end`, or too long
/// a stretch to check (> 128 poses). `None` indices (before the first
/// pose) count from the start.
pub fn crosses_pose_gap<P: Pose>(route: &[P], start: Option<usize>, end: Option<usize>) -> bool {
    let (s, e) = (start.map_or(-1, |i| i as i64), end.map_or(-1, |i| i as i64));
    if e - s > 128 {
        return true;
    }
    ((s + 1).max(0)..=e).any(|i| route[i as usize].gap())
}

#[cfg(test)]
pub(crate) fn test_pose(time: f64, east: f64, north: f64, heading: f64, gap: bool) -> PoseSample {
    PoseSample { time, east, north, heading, meters: east, gap }
}

#[cfg(test)]
pub(crate) fn test_stream<T: Copy>(items: &[(f64, T)]) -> crate::log::model::Stream<T> {
    let mut s = crate::log::model::Stream::default();
    for &(t, v) in items {
        s.push(t, v);
    }
    s
}

#[cfg(test)]
pub(crate) fn test_lists<T: Copy>(packets: &[(f64, Vec<T>)]) -> crate::log::model::Lists<T> {
    let mut s = crate::log::model::Lists::default();
    for (t, items) in packets {
        for &x in items { s.stage(x).unwrap(); }
        s.commit(*t, ());
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::route::add_pose;
    use crate::log::Motion;

    fn drive(samples: &[(f64, f32)], speed: f32) -> Log {
        let mut log = Log::default();
        log.gears.push(0., DRIVE);
        for &(t, meters) in samples {
            add_pose(&mut log.poses, t, 1, meters, 0., 0.);
            log.speed.push(t, speed);
            log.motion.push(t, Motion { yaw_rate: 0.25, ..Default::default() });
        }
        log
    }

    fn shown(log: &Log, t: f64) -> PoseSample {
        display_pose(log, poses_at(&log.poses, &log.route, t), t, false).unwrap()
    }

    #[test]
    fn replay_resamples_completed_intervals_and_holds_at_a_dropout() {
        let mut log = drive(&[(0., 0.), (0.02, 0.2), (0.04, 0.4), (0.06, 0.6), (0.08, 0.8)], 36.);
        let frame = |log: &Log, t| Sampling::Replay.frame(log, t, false).1.unwrap();
        let mid = frame(&log, 0.072);
        assert!((mid.east - 0.16).abs() < 1e-6);
        assert!((frame(&log, 0.078).east - mid.east - 0.06).abs() < 1e-6);
        let held = frame(&log, 0.21);
        assert_eq!(held.time, 0.08);
        assert!((held.east - 0.8).abs() < 1e-6);
        assert_eq!(held, frame(&log, 0.4));
        assert!(Sampling::Replay.frame(&log, 0.6, false).1.is_none());
        log.poses[4].east += 10.;
        assert_eq!(frame(&log, 0.072), mid);
        log.poses[3].gap = true;
        assert_eq!(frame(&log, 0.072), shown(&log, 0.06));
    }

    #[test]
    fn replay_advances_at_display_rate_without_reading_past_the_playhead() {
        let log = drive(&[(0., 0.), (0.018, 0.18), (0.036, 0.36), (0.089, 0.89), (0.105, 1.05), (0.123, 1.23)], 36.);
        let delay = Sampling::Replay.delay();
        for hz in [60., 120.] {
            let mut prev = 0.;
            for i in 1..=(0.08 * hz) as u32 {
                let t = delay + f64::from(i) / hz;
                let (Poses::Local(poses), Some(p)) = Sampling::Replay.frame(&log, t, false) else { panic!() };
                assert!(poses.last().unwrap().time <= t);
                assert!((p.east - prev - 10. / hz).abs() < 1e-6);
                prev = p.east;
            }
        }
        let (t, index) = (0.088, 2);
        let raw = PoseSample::of(&log.poses[index]);
        assert_eq!(Sampling::Replay.frame(&log, t, true).1, Some(raw));
        assert_eq!(Sampling::Live.frame(&log, t, false).1, Some(shown(&log, t)));
        let prefix = drive(&[(0., 0.), (0.018, 0.18), (0.036, 0.36)], 36.);
        assert_eq!(Sampling::Replay.frame(&prefix, t, false).1, Sampling::Replay.frame(&log, t, false).1);
        let end = Sampling::Replay.frame(&prefix, 0.1, false).1.unwrap();
        assert_eq!(end.time, raw.time);
        assert!((end.east - raw.east).abs() < 1e-6);
    }

    #[test]
    fn a_batch_of_late_positions_does_not_whip_the_camera_forward_or_back() {
        for (gear, direction) in [(DRIVE, 1.), (REVERSE, -1.)] {
            let mut samples: Vec<_> = (0..=20).map(|i| (f64::from(i) * 0.02, i as f32 * 0.06)).collect();
            samples.extend([(0.465, 1.2), (0.4653, 1.29), (0.466, 1.35), (0.48, 1.44), (0.5, 1.5)]);
            samples.iter_mut().for_each(|(_, x)| *x *= direction);
            let mut log = drive(&samples, 10.8 * direction);
            log.gears = test_stream(&[(0., gear)]);
            let mut previous = None::<PoseSample>;
            for i in 0..=10 {
                let t = 0.46 + f64::from(i) / 120.;
                let p = Sampling::Replay.frame(&log, t, false).1.unwrap();
                assert!((p.meters - p.east * f64::from(direction)).abs() < 1e-6);
                if let Some(last) = previous {
                    assert!((0.012..0.04).contains(&(p.meters - last.meters)), "{gear} {t} {last:?} {p:?}");
                }
                previous = Some(p);
            }
        }
    }

    #[test]
    fn a_backlog_after_a_stall_follows_the_recorded_path_and_catches_up() {
        let mut samples = vec![(0., 0.), (0.02, 0.2)];
        // A fifth of a second of motion delivered within 3 ms.
        samples.extend((0..=10).map(|i| (0.24 + 0.0003 * f64::from(i), 0.4 + i as f32 * 0.2)));
        samples.extend((13..=40).map(|i| (0.02 * f64::from(i), i as f32 * 0.2)));
        let log = drive(&samples, 36.);
        let frame = |log: &Log, t| Sampling::Replay.frame(log, t, false).1.unwrap();
        let mut prev = frame(&log, 0.24);
        for tick in 1..=64 {
            let t = 0.24 + f64::from(tick) / 120.;
            let p = frame(&log, t);
            assert!(p.time >= prev.time && p.time <= t);
            assert!((0. ..0.14).contains(&(p.east - prev.east)), "{t} {prev:?} {p:?}");
            let received = samples.partition_point(|&(time, _)| time <= t);
            assert_eq!(p, frame(&drive(&samples[..received], 36.), t));
            prev = p;
        }
        assert!((prev.time - (0.24 + 64. / 120. - Sampling::Replay.delay())).abs() < 1e-6);
    }

    #[test]
    fn replay_never_rewinds_while_refilling_after_a_break() {
        let log = drive(&[(0., 0.), (0.02, 0.2), (1., 3.), (1.02, 3.2), (1.04, 3.4), (1.06, 3.6), (1.08, 3.8)], 36.);
        assert_eq!(Sampling::Replay.frame(&log, 0.8, false).1, None);
        for start in [0., 1.] {
            let mut last = start * 3.;
            for i in 0..=100 {
                let t = start + f64::from(i) * 0.001;
                let p = Sampling::Replay.frame(&log, t, false).1.unwrap();
                assert!(p.east >= last && p.east - last < 0.011, "{t} {last} {p:?}");
                last = p.east;
            }
        }
    }

    #[test]
    fn replay_draws_through_a_late_packet_but_not_a_dropout() {
        for (late, moves) in [(0.095, true), (0.2, false)] {
            let log = drive(&[(0., 0.), (0.02, 0.2), (0.04, 0.4), (late, late as f32 * 10.), (late + 0.02, late as f32 * 10. + 0.2)], 36.);
            let frame = |t| Sampling::Hindsight.frame(&log, t, false).1.unwrap();
            let (a, b) = (frame(0.07), frame(0.09));
            assert_eq!(b.east > a.east + 0.1, moves);
            assert_eq!(b.time > log.poses[2].time, moves);
        }
    }

    #[test]
    fn a_late_packet_resumes_at_the_held_pose_even_if_another_follows_immediately() {
        let samples = [(0., 0.), (0.02, 0.2), (0.11, 1.1), (0.1104, 1.104), (0.12, 1.2), (0.13, 1.3), (0.15, 1.5), (0.17, 1.7)];
        let log = drive(&samples, 36.);
        let frame = |log: &Log, t| Sampling::Replay.frame(log, t, false).1.unwrap();
        let mut prev = frame(&log, 0.109);
        assert_eq!(prev.time, 0.02);
        assert_eq!(frame(&log, 0.11), prev);
        for tick in 1..=70 {
            let t = 0.11 + f64::from(tick) * 0.001;
            let p = frame(&log, t);
            assert!((0. ..=0.001601).contains(&(p.time - prev.time)), "{t} {prev:?} {p:?}");
            assert!((p.east - 10. * p.time).abs() < 1e-6);
            let received = samples.partition_point(|&(stamp, _)| stamp <= t);
            assert_eq!(p, frame(&drive(&samples[..received], 36.), t));
            prev = p;
        }
        assert!((prev.time - (0.18 - Sampling::Replay.delay())).abs() < 1e-9);
        // Hindsight had the second endpoint all along.
        let ahead = Sampling::Hindsight.frame(&log, 0.10, false).1.unwrap();
        assert!((ahead.time - (0.10 - Sampling::Hindsight.delay())).abs() < 1e-9);
        // A sparse stream never had a full buffer in the first place.
        let sparse = drive(&[(0., 0.), (0.09, 0.9), (0.18, 1.8)], 36.);
        assert!((frame(&sparse, 0.19).time - (0.19 - Sampling::Replay.delay())).abs() < 1e-9);
    }

    #[test]
    fn a_burst_after_a_short_stall_catches_up_only_once() {
        let mut samples: Vec<_> = (0..=20).map(|i| (0.02 * f64::from(i), 0.2 * i as f32)).collect();
        // A late, repeated position followed by several steps in 1 ms.
        samples.extend([(0.495, 4.), (0.4953, 4.3), (0.4956, 4.6), (0.496, 4.8)]);
        samples.extend((25..=40).map(|i| (0.02 * f64::from(i), 0.2 * i as f32)));
        let log = drive(&samples, 36.);
        let frame = |t| Sampling::Replay.frame(&log, t, false).1.unwrap();
        let mut previous = frame(0.495);
        for tick in 1..=200 {
            let t = 0.495 + f64::from(tick) * 0.001;
            let p = frame(t);
            assert!(p.time >= previous.time && p.time <= t);
            assert!((0. ..=0.01601).contains(&(p.meters - previous.meters)), "{t} {previous:?} {p:?}");
            previous = p;
        }
        assert!((previous.time - (0.695 - Sampling::Replay.delay())).abs() < 1e-9);
    }

    #[test]
    fn live_and_replay_space_repeated_poses_in_both_gears_through_the_heading_wrap() {
        for (gear, direction) in [(DRIVE, 1.), (REVERSE, -1.)] {
            // Facing west. A positive yaw rate turns left in either gear.
            let x = -0.03 * direction;
            let mut log = drive(&[(0., 0.), (0.02, x), (0.04, x)], 3.6 * direction);
            log.gears = test_stream(&[(0., gear)]);
            for p in &mut log.poses { p.heading = std::f32::consts::PI - 0.0005; }
            let before = shown(&log, 0.02);
            let p = shown(&log, 0.04);
            let step = p.meters - before.meters;
            assert!((0.014..0.022).contains(&step));
            assert!(((before.east - p.east) * f64::from(direction) - step).abs() < 1e-6);
            assert!(before.heading > 3. && p.heading < -3.);
            assert!((angle(p.heading - before.heading) - 0.25 * step).abs() < 1e-7);
            assert_eq!(Sampling::Replay.frame(&log, 0.12, false).1, Some(p));
            assert_eq!(shown(&log, 0.25), p);
            let raw = PoseSample::of(&log.poses[2]);
            assert_eq!(Sampling::Live.frame(&log, 0.04, true).1, Some(raw));
            log.gears = test_stream(&[(0., if gear == DRIVE { REVERSE } else { DRIVE })]);
            assert_eq!(shown(&log, 0.04), raw);
        }
    }

    #[test]
    fn delayed_or_slowing_copies_do_not_undo_measured_travel() {
        let late = drive(&[(0., 0.), (0.02, 0.16), (0.08, 0.16)], 36.);
        let before = shown(&late, 0.02);
        let after = shown(&late, 0.08);
        assert!(before.meters > 0.16 && after.meters >= before.meters);
        assert!(after.meters - late.poses[2].meters <= 0.200001);

        let mut slow = drive(&[(0., 0.), (0.02, 0.012), (0.04, 0.012), (0.0403, 0.012)], 1.44);
        slow.speed = test_stream(&[(0., 1.44), (0.02, 1.44), (0.04, 1.44), (0.0403, 1.08)]);
        for mode in [Sampling::Live, Sampling::Replay] {
            let frame = |t| mode.frame(&slow, t + mode.delay(), false).1.unwrap();
            let before = frame(0.04);
            let after = frame(0.0403);
            assert!(before.meters > 0.012 && after.meters >= before.meters);
        }
    }

    #[test]
    fn repeated_positions_move_with_measured_travel_only_until_the_latest_packet() {
        let mut log = drive(&[(0., 0.), (0.02, 0.2), (0.04, 0.5), (0.06, 0.5)], 36.);
        let before = shown(&log, 0.04);
        let after = shown(&log, 0.06);
        assert!((after.east - before.east - 0.2).abs() < 0.025);
        assert_eq!(after.meters, after.east);
        assert!((after.heading - 0.25 * (after.meters - 0.5) / 10.).abs() < 1e-8);
        assert_eq!(shown(&log, 0.30), after);
        let raw = PoseSample::of(&log.poses[3]);
        assert_eq!(display_pose(&log, Poses::Local(&log.poses), 0.06, true), Some(raw));
        assert_eq!(display_pose(&log, Poses::Local(&log.poses), 0.60, false), None);
        add_pose(&mut log.poses, 0.07, 1, 2., 0., 0.);
        log.speed.push(0.07, 0.);
        assert_eq!(shown(&log, 0.06), after);
        assert_eq!(shown(&log, 0.07), PoseSample::of(&log.poses[4]));
    }

    #[test]
    fn bursts_and_chained_frame_changes_do_not_reverse_motion() {
        let mut log = drive(&[(0., 0.), (0.02, 0.3), (0.04, 0.3), (0.06, 0.3)], 36.);
        for (t, x, v) in [(0.0602, 0., 35.), (0.0604, 0.1, 36.), (0.08, 0.4, 36.)] {
            add_pose(&mut log.poses, t, 2, x, 0., 0.);
            log.speed.push(t, v);
        }
        let mut prev = 0.;
        for p in &log.poses {
            let now = shown(&log, p.time).meters;
            assert!(now >= prev && (now - p.meters).abs() <= 0.200001);
            prev = now;
        }
    }

    #[test]
    fn no_travel_from_speed_alone_or_across_discontinuities() {
        for samples in [
            [(0., 1.), (0.02, 1.), (0.04, 1.)],
            [(0., 0.), (0.02, 0.3), (0.12, 0.3)],
            [(0., 0.), (0.02, 0.3), (0.04, 1.6)],
            [(0., 0.), (0.02, 0.3), (0.02, 0.5)],
        ] {
            let log = drive(&samples, 36.);
            assert_eq!(shown(&log, samples[2].0), PoseSample::of(&log.poses[2]));
        }
        let mut log = drive(&[(0., 0.), (0.02, 0.3), (0.04, 0.3)], 36.);
        let raw = PoseSample::of(&log.poses[2]);
        log.gears.push(0.04, REVERSE);
        assert_eq!(shown(&log, 0.04), raw);
        log.gears = test_stream(&[(0., DRIVE)]);
        log.poses[2].gap = true;
        assert_eq!(shown(&log, 0.04), PoseSample { gap: true, ..raw });
        log.poses[2].gap = false;
        for speed in [f32::NAN, 0., 360.] {
            log.speed = test_stream(&[(0., 36.), (0.02, 36.), (0.04, speed)]);
            assert_eq!(shown(&log, 0.04), raw);
        }
        log.speed = test_stream(&[(0., 36.), (0.02, 36.)]);
        assert_eq!(shown(&log, 0.04), raw);
    }

    #[test]
    fn interpolates_through_the_heading_wrap_and_never_across_gaps() {
        let mut route = vec![test_pose(0.0, 0.0, 0.0, 3.0, false), test_pose(0.1, 1.0, 0.0, -3.0, false)];
        let p = interpolate(&route, 0.05).unwrap();
        assert!((p.east - 0.5).abs() < 1e-12);
        assert!((p.heading.abs() - std::f64::consts::PI).abs() < 1e-9);
        assert!(interpolate(&route, -0.1).is_none());
        assert!(interpolate(&route, 0.7).is_none());
        route[1].gap = true;
        assert_eq!(interpolate(&route, 0.05).unwrap().east, 0.0);
    }

    #[test]
    fn smooths_a_repeated_pose_symmetrically() {
        let route: Vec<_> = (0..10).map(|i| test_pose(i as f64 * 0.02, [0., 0., 1., 1., 2., 2., 3., 3., 4., 4.][i], 0.0, 0.0, false)).collect();
        let p = pose_at(&route, 0.08).unwrap();
        assert!(p.east > 1.0 && p.east < 2.0);
        // At the end of the stream: no smoothing (time + window beyond it).
        assert_eq!(pose_at(&route, 0.18).unwrap().east, 4.0);
        let r = relative(Some(&test_pose(0.0, 0.0, 5.0, 0.0, false)), Some(&test_pose(0.0, 0.0, 0.0, 0.0, false)));
        assert!((r.dz + 0.0).abs() < 1e-12 && (r.dx + 5.0).abs() < 1e-12);
        assert!(crosses_pose_gap(&route, Some(0), Some(200)));
        assert!(!crosses_pose_gap(&route, Some(0), Some(9)));
    }

    #[test]
    fn smooths_the_same_from_any_length_of_route() {
        // Bursts, repeated stamps, dropouts and breaks.
        let steps = [0.02, 0.028, 0., 0.004, 0.036, 0.001, 0.05, 0.002, 0.001, 0.3, 0.02, 0.6];
        let mut time = 0.;
        let route: Vec<_> = (0..600).map(|i| {
            time += if (200..260).contains(&i) { 0.002 } else { steps[i * i % 11 + usize::from(i % 97 == 0)] };
            test_pose(time, i as f64 * 0.3, (i as f64 * 0.7).sin(), (i as f64 * 0.05).sin() * 4., i % 83 == 0)
        }).collect();
        let whole = |time: f64| {
            let center = interpolate(&route, time)?;
            let (Some(start), Some(end)) = (route_index(&route, time - POSE_HALF_WINDOW), route_index(&route, time + POSE_HALF_WINDOW)) else { return Some(center) };
            if center.time != time || end - start > 16 || time + POSE_HALF_WINDOW > route[route.len() - 1].time || route[start + 1..=end].iter().any(|p| p.gap) {
                return Some(center);
            }
            let mut result = center;
            for (offset, w) in [(-POSE_HALF_WINDOW, 1. / 9.), (-0.02, 2. / 9.), (0.02, 2. / 9.), (POSE_HALF_WINDOW, 1. / 9.)] {
                let Some(p) = interpolate(&route, time + offset).filter(|p| p.time == time + offset) else { return Some(center) };
                result.east += (p.east - center.east) * w;
                result.north += (p.north - center.north) * w;
                result.meters += (p.meters - center.meters) * w;
                result.heading += angle(p.heading - center.heading) * w;
            }
            Some(result)
        };
        let between = (0..5000).map(|i| i as f64 * time / 4900. - 0.05);
        let mut smoothed = 0;
        for t in route.iter().map(|p| p.time).chain(between) {
            assert_eq!(pose_at(&route, t), whole(t), "{t}");
            smoothed += usize::from(whole(t) != interpolate(&route, t));
        }
        assert!(smoothed > 100);
    }
}
