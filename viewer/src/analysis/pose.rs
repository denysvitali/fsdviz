//! Pose interpolation and frame changes. Generic over [`Pose`], so GPS fixes and chained local
//! poses both work; callers pick `poses` when present, else `route`
//! ([`drive_poses`]).
use super::route::{route_index, Fix, LocalPose, Pose, Timed};
use crate::log::{ape::DRIVE, Log};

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

impl Timed for PoseSample {
    fn time(&self) -> f64 {
        self.time
    }
}

impl Pose for PoseSample {
    fn heading(&self) -> f64 {
        self.heading
    }
    fn east(&self) -> f64 {
        self.east
    }
    fn north(&self) -> f64 {
        self.north
    }
    fn meters(&self) -> f64 {
        self.meters
    }
    fn gap(&self) -> bool {
        self.gap
    }
}

impl PoseSample {
    pub fn of<P: Pose>(p: &P) -> Self {
        PoseSample { time: p.time(), east: p.east(), north: p.north(), heading: p.heading(), meters: p.meters(), gap: p.gap() }
    }

    /// For shaders that pin textures to the ground: the heading's cosine
    /// and sine, then east and north.
    pub fn ground(&self) -> [f32; 4] {
        [self.heading.cos(), self.heading.sin(), self.east, self.north].map(|v| v as f32)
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
fn travel_correction(log: &Log, route: &[LocalPose]) -> Option<(f64, f64)> {
    const WINDOW: f64 = 0.160;
    let last = route.last()?;
    let speed = &log.speed;
    let end = speed.index_at(last.time)?;
    let gear = log.gears.index_at(last.time)?;
    let mut v = f64::from(*speed.value(end)) / 3.6;
    if speed.time(end) != last.time || *log.gears.value(gear) != DRIVE || !(0.5..=80.).contains(&v) {
        return None;
    }
    let mut anchor = v;
    let (mut integral, mut error, mut covered) = (0., 0., 0.);
    let mut moved = false;
    for (k, pair) in route.windows(2).rev().take(16.min(end)).enumerate() {
        let (a, b) = (&pair[0], &pair[1]);
        let dt = b.time - a.time;
        let j = end - k - 1;
        if b.gap || dt <= 0. || dt > 0.080 || a.time < log.gears.time(gear) || a.time != speed.time(j) {
            break;
        }
        let before = f64::from(*speed.value(j)) / 3.6;
        if !(0.5..=80.).contains(&before) { break; }
        let mean = (before + v) * 0.5;
        let distance = b.meters - a.meters;
        let delta = mean * dt - distance;
        if delta.abs() > 0.04 + 0.05 * mean { break; }
        moved |= distance > 0.;
        // Keep the same travel cap for every copy of a repeated pose.
        if !moved { anchor = before; }
        // Weight by time, so a burst of late packets has no extra votes.
        let span = dt.min(WINDOW - covered);
        let next = error + delta * (span / dt);
        integral += (error + next) * 0.5 * span;
        error = next;
        covered += span;
        if covered >= WINDOW { break; }
        v = before;
    }
    // Ease in after gaps and require actual travel. At most 20 ms of
    // measured motion or 60 cm, whichever is smaller.
    let limit = (0.020 * anchor).min(0.6);
    moved.then(|| ((integral / covered.max(0.030)).clamp(-limit, limit), anchor))
}

/// Shared display pose for registered surfaces, cameras and landmarks.
/// Leave GPS, bracketed poses and inspection views at their recorded pose.
pub fn display_pose(log: &Log, poses: Poses<'_>, time: f64, raw: bool) -> Option<PoseSample> {
    let mut p = with_poses!(poses, route => pose_at(route, time))?;
    let Poses::Local(route) = poses else { return Some(p) };
    if raw || p.gap || route.last()?.time != p.time { return Some(p); }
    let Some((ds, speed)) = travel_correction(log, route) else { return Some(p) };
    let (s, c) = p.heading.sin_cos();
    p.east += ds * c;
    p.north += ds * s;
    p.meters += ds;
    if let Some(i) = log.motion.index_at(p.time).filter(|&i| log.motion.time(i) == p.time) {
        let rate = f64::from(log.motion.value(i).yaw_rate);
        if rate.abs() <= 1. {
            p.heading = angle(p.heading + rate * (ds / speed));
        }
    }
    Some(p)
}

/// A replay frame can fall between packets. Draw slightly behind the
/// playhead, so a 60 Hz display advances between observations without
/// predicting motion. Inspection and live views use the latest sample.
pub const REPLAY_BUFFER: f64 = 0.024;
/// Longest interval between packets to draw through, seconds. The recorder
/// often writes one 50 ms late; a hold there reads as a stutter.
pub const REPLAY_INTERVAL: f64 = 0.1;

/// The pose `REPLAY_BUFFER` before `time`, between the packets around it.
/// The later one is past the playhead when a packet came late. Holds at a
/// gap and at the end of what is loaded.
pub fn replay_pose(log: &Log, poses: Poses<'_>, time: f64) -> Option<PoseSample> {
    let latest = display_pose(log, poses, time, false)?;
    let Poses::Local(route) = poses else { return Some(latest) };
    let at = time - REPLAY_BUFFER;
    if latest.gap || route.last()?.time != latest.time {
        return Some(latest);
    }
    let Some(i) = route_index(route, at) else { return Some(latest) };
    let Some(around) = log.poses.get(i..route.len().max(i + 2)) else { return Some(latest) };
    let broken = |w: &[LocalPose]| w[1].gap || w[1].time <= w[0].time || w[1].time - w[0].time > REPLAY_INTERVAL;
    if around.len() > 8 || around.windows(2).any(broken) {
        return Some(latest);
    }
    let sample = |j: usize| display_pose(log, Poses::Local(&log.poses[..=j]), log.poses[j].time, false);
    let (Some(a), Some(b)) = (sample(i), sample(i + 1)) else { return Some(latest) };
    if a.gap { return Some(latest); }
    Some(PoseSample { time: at, ..PoseSample::between(&a, &b, (at - a.time) / (b.time - a.time)) })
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
mod tests {
    use super::*;
    use crate::analysis::route::add_pose;
    use crate::log::{ape::REVERSE, Motion};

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
        let frame = |log: &Log, t| replay_pose(log, poses_at(&log.poses, &log.route, t), t).unwrap();
        let mid = frame(&log, 0.072);
        assert!((mid.east - 0.48).abs() < 1e-6);
        assert!((frame(&log, 0.078).east - mid.east - 0.06).abs() < 1e-6);
        assert_eq!(frame(&log, 0.21), shown(&log, 0.08));
        log.poses[4].east += 10.;
        assert_eq!(frame(&log, 0.072), mid);
        log.poses[3].gap = true;
        assert_eq!(frame(&log, 0.072), shown(&log, 0.06));
    }

    #[test]
    fn replay_draws_through_a_late_packet_but_not_a_dropout() {
        for (late, moves) in [(0.095, true), (0.2, false)] {
            let log = drive(&[(0., 0.), (0.02, 0.2), (0.04, 0.4), (late, late as f32 * 10.), (late + 0.02, late as f32 * 10. + 0.2)], 36.);
            let frame = |t| replay_pose(&log, poses_at(&log.poses, &log.route, t), t).unwrap();
            let (a, b) = (frame(0.07), frame(0.09));
            assert_eq!(b.east > a.east + 0.1, moves);
            assert_eq!(b.time > log.poses[2].time, moves);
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
