//! Track positions between observations.
use std::borrow::Cow;
use std::collections::HashMap;

use super::pose::{angle as wrap, crosses_pose_gap, pose_at, relative, PoseSample, Relative, Sampling, REPLAY_INTERVAL};
use super::route::{route_index, Pose};
use crate::log::model::{Lists, Track};

/// Most frames have small IDs. Keep those lookups on the stack and
/// fall back to a map for sparse IDs. Zero is a valid ID.
pub(super) struct Unique<'a> {
    frame: &'a [Track],
    slots: [usize; 64],
    extra: HashMap<u16, usize>,
}

impl<'a> Unique<'a> {
    pub(super) fn new(frame: &'a [Track]) -> Self {
        let mut index = Self { frame, slots: [0; 64], extra: HashMap::new() };
        for (i, t) in frame.iter().enumerate() {
            let slot = match index.slots.get_mut(t.id as usize) {
                Some(slot) => slot,
                None => index.extra.entry(t.id).or_default(),
            };
            *slot = if *slot == 0 { i + 1 } else { usize::MAX };
        }
        index
    }

    pub(super) fn duplicate(&self, id: u16) -> bool {
        self.slots.get(id as usize).or_else(|| self.extra.get(&id)) == Some(&usize::MAX)
    }

    pub(super) fn get(&self, id: u16) -> Option<&'a Track> {
        let slot = self.slots.get(id as usize).or_else(|| self.extra.get(&id))?;
        self.frame.get(slot.checked_sub(1)?)
    }
}

/// One transform per packet, including its change of heading.
#[derive(Clone, Copy)]
pub(super) struct Projection(Relative, f64);

impl From<Relative> for Projection {
    fn from(r: Relative) -> Self {
        Self(r, r.s.atan2(r.c))
    }
}

impl Projection {
    /// UISV positions are forward/left. Track yaw is clockwise, the opposite
    /// of the pose rotation used to align road samples.
    pub(super) fn project(self, t: &Track) -> (f64, f64, f64) {
        let (x, y) = (t.x as f64, t.y as f64);
        let Self(r, angle) = self;
        (x * r.c - y * r.s - r.dz, x * r.s + y * r.c - r.dx, t.yaw as f64 - angle)
    }
}

/// Whether two reports of one ID can be the same road user. A vehicle's class
/// and front flicker without the vehicle moving (settle.rs).
fn same(a: &Track, b: &Track) -> bool {
    let vehicle = |t| super::traffic_body::shape(t).vehicle().is_some();
    a.kind == b.kind || (vehicle(a) && vehicle(b))
}

/// Reduce position jitter without dragging a moving car behind its
/// reported motion. Average only the position residual after accounting
/// for the relative rates observed over each *completed* interval.
/// No synthetic tracks, changes to heading or lamps, or extrapolation.
fn steady(stream: &Lists<Track>, i: usize) -> Cow<'_, [Track]> {
    let current = stream.items(i);
    if current.is_empty() || i == 0 { return Cow::Borrowed(current); }
    const WINDOW: f64 = 0.08;
    let now = stream.time(i);
    let mut history = [None, None, None];
    for (slot, j) in history.iter_mut().zip((i.saturating_sub(3)..i).rev()) {
        if now - stream.time(j) >= WINDOW || stream.items(j).is_empty() { break; }
        *slot = Some((stream.time(j), Unique::new(stream.items(j))));
    }
    if history[0].is_none() { return Cow::Borrowed(current); }
    let ids = Unique::new(current);
    Cow::Owned(current.iter().map(|t| {
        if ids.get(t.id).is_none() || super::traffic_body::shape(t).vehicle().is_none() {
            return *t;
        }
        let (mut at, mut next) = (now, t);
        let (mut dx, mut dy) = (0., 0.);
        let (mut sx, mut sy, mut weight) = (0., 0., 1.);
        for (time, frame) in history.iter().flatten() {
            let Some(prev) = frame.get(t.id) else { break };
            let dt = (at - time) as f32;
            if dt <= 0. || dt > 0.055 || !same(prev, t) || (prev.yaw - t.yaw).cos().abs() < 0.97 { break; }
            let (Some((a, b)), Some((c, d))) = (prev.rates(), next.rates()) else { break };
            dx += (a + c) * (0.5 * dt);
            dy += (b + d) * (0.5 * dt);
            let (x, y) = (prev.x - t.x + dx, prev.y - t.y + dy);
            // A track jump, abrupt rate change or bad sample starts afresh.
            if !((a - c).hypot(b - d) < 5. && x.hypot(y) < 0.4) { break; }
            let w = (1. - (now - time) / WINDOW) as f32;
            sx += w * x;
            sy += w * y;
            weight += w;
            next = prev;
            at = *time;
        }
        // Never move a model more than 12 cm from its observation.
        let scale = weight.max(sx.hypot(sy) / 0.12);
        Track { x: t.x + sx / scale, y: t.y + sy / scale, ..*t }
    }).collect())
}

/// Match relative positions to the buffered replay pose. The current
/// packet still owns visibility, lights, dimensions and picking. IDs seen
/// on both sides are resampled; others follow their reported rates, or a
/// new road user would stand where the car is about to be.
fn buffered<'a, P: Pose>(
    stream: &'a Lists<Track>, route: &[P], i: usize, at: f64, sampling: Sampling, current: Cow<'a, [Track]>,
) -> Cow<'a, [Track]> {
    let Some(j) = stream.sample(at) else { return current };
    // Usually one or two packets. Allow a burst after a recording stall,
    // with a hard limit on the number of identity checks per frame.
    if j > i || i - j > 32 || current.is_empty() { return current; }
    if j == i && (sampling != Sampling::Hindsight || j + 1 >= stream.len()) { return current; }
    let (ta, tb, ti) = (stream.time(j), stream.time(j + 1), stream.time(i));
    let dt = tb - ta;
    if dt <= 0. || dt > REPLAY_INTERVAL || crosses_pose_gap(route, route_index(route, ta), route_index(route, ti.max(tb))) {
        return current;
    }
    let packet = |k: usize| if k == i { Cow::Borrowed(current.as_ref()) } else { steady(stream, k) };
    let (left, right) = (packet(j), packet(j + 1));
    let (a, b, now) = (Unique::new(&left), Unique::new(&right), Unique::new(&current));
    let between: Vec<_> = (j + 2..i).map(|k| Unique::new(stream.items(k))).collect();
    let k = ((at - ta) / dt) as f32;
    let drift = |t: &Track| {
        let (vx, vy) = t.rates().filter(|v| v.0.hypot(v.1) < 90.).unwrap_or_default();
        let dt = (at - ti).clamp(-REPLAY_INTERVAL, REPLAY_INTERVAL) as f32;
        Track { x: t.x + vx * dt, y: t.y + vy * dt, ..*t }
    };
    Cow::Owned(current.iter().map(|t| {
        let (Some(p), Some(q)) = (a.get(t.id), b.get(t.id)) else { return drift(t) };
        if now.get(t.id).is_none() || between.iter().any(|m| m.get(t.id).is_none_or(|s| !same(s, t)))
            || !same(p, t) || !same(q, t) {
            return drift(t);
        }
        let (dx, dy) = (q.x - p.x, q.y - p.y);
        if dx.hypot(dy) > 1. + 90. * dt as f32 || (t.x - q.x).hypot(t.y - q.y) > 1. + 90. * (ti - tb).abs() as f32 {
            return drift(t);
        }
        let turning = (p.yaw - t.yaw).cos() > 0.9 && (q.yaw - t.yaw).cos() > 0.9;
        Track {
            x: p.x + dx * k, y: p.y + dy * k,
            yaw: if turning { wrap(f64::from(p.yaw) + wrap(f64::from(q.yaw - p.yaw)) * f64::from(k)) as f32 } else { t.yaw },
            ..*t
        }
    }).collect())
}

/// All the layers, including camera lock, picks and annotations, use
/// these same tracks. Only hindsight can read one packet past the playhead.
/// Class, size and heading are settled (settle.rs) except in Signals only.
pub fn display_tracks<'a, P: Pose>(
    stream: &'a Lists<Track>, route: &[P], time: f64, pose: Option<&PoseSample>, sampling: Sampling, signals_only: bool,
) -> Cow<'a, [Track]> {
    let Some(i) = stream.sample(time) else { return Cow::Borrowed(&[]) };
    if signals_only { return Cow::Borrowed(stream.items(i)); }
    let a = steady(stream, i);
    let shown = match pose {
        Some(p) if sampling != Sampling::Live && !p.gap && p.time <= time - sampling.delay() && p.time != stream.time(i) => {
            buffered(stream, route, i, p.time, sampling, a)
        }
        _ => a,
    };
    let mut shown = super::settle::settle(stream, route, i, shown);
    // Track.4 gives rotation relative to the car, already including the
    // ego turn. Advance only to a received live pose, never to wall time.
    let (Sampling::Live, Some(p)) = (sampling, pose) else { return shown };
    let at = stream.time(i);
    if p.gap || p.time <= at || p.time > time || crosses_pose_gap(route, route_index(route, at), route_index(route, p.time)) {
        return shown;
    }
    let turning = |t: &Track| (0.05..=1.).contains(&t.yaw_rate.abs()) && super::traffic_body::shape(t).vehicle().is_some();
    if shown.iter().any(turning) {
        let dt = (p.time - at).min(0.08);
        for t in shown.to_mut().iter_mut().filter(|t| turning(t)) {
            t.yaw = wrap(f64::from(t.yaw) + f64::from(t.yaw_rate) * dt) as f32;
        }
    }
    shown
}

/// The tracks to draw at `time`, in the car frame of `pose` (the ego pose
/// at `time`). Interpolates between packets without predicting beyond the
/// streaming edge; membership, order and dimensions stay the current
/// packet's. `None` when the latest packet is 0.5 s or more old; borrowed
/// when nothing moved.
pub fn track_motion<'a, P: Pose>(
    stream: &'a Lists<Track>,
    route: &[P],
    time: f64,
    pose: Option<&PoseSample>,
) -> Option<Cow<'a, [Track]>> {
    let i = stream.sample(time)?;
    Some(interpolate(stream, route, time, pose, i, Cow::Borrowed(stream.items(i)), || Cow::Borrowed(stream.items(i + 1))))
}

fn interpolate<'a, P: Pose>(
    stream: &'a Lists<Track>, route: &[P], time: f64, pose: Option<&PoseSample>, i: usize,
    a: Cow<'a, [Track]>, after: impl FnOnce() -> Cow<'a, [Track]>,
) -> Cow<'a, [Track]> {
    let ta = stream.time(i);
    let Some(pose) = pose else { return a };
    if i + 1 >= stream.len() || time == ta || a.is_empty() || stream.items(i + 1).is_empty() {
        return a;
    }
    let tb = stream.time(i + 1);
    let dt = tb - ta;
    if dt > 0.1 || crosses_pose_gap(route, route_index(route, ta), route_index(route, tb)) {
        return a;
    }
    let (Some(start), Some(end)) = (pose_at(route, ta), pose_at(route, tb)) else { return a };
    if start.time != ta || end.time != tb {
        return a;
    }
    let from = Projection::from(relative(Some(&start), Some(pose)));
    let to = Projection::from(relative(Some(&end), Some(pose)));
    let b = after();
    let (old, next) = (Unique::new(&a), Unique::new(&b));
    let k = (time - ta) / dt;
    Cow::Owned(
        a.iter()
            .map(|track| {
                let Some(m) = next.get(track.id) else { return *track };
                if old.get(track.id).is_none() || m.kind != track.kind {
                    return *track;
                }
                let (p, q) = (from.project(track), to.project(m));
                let (dx, dy, turn) = (q.0 - p.0, q.1 - p.1, wrap(q.2 - p.2));
                // Reject ID reuse and heading flips, with the trails' allowance.
                if dx.hypot(dy) > 2.0 + 70.0 * dt || turn.abs() > std::f64::consts::FRAC_PI_2 {
                    return *track;
                }
                Track {
                    x: (p.0 + dx * k) as f32,
                    y: (p.1 + dy * k) as f32,
                    yaw: wrap(p.2 + turn * k) as f32,
                    ..*track
                }
            })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::{test_lists as lists, test_pose};

    fn car(id: u16, x: f32, y: f32, yaw: f32) -> Track {
        Track { length: 4.0, width: 2.0, height: 1.5, vx: 0.0, ..crate::analysis::velocity::test_track(id, 1, x, y, yaw) }
    }

    #[test]
    fn live_heading_uses_relative_rate_once_and_stops_at_the_pose() {
        let t = Track { yaw_rate: 0.5, ..car(1, 3., 2., 0.2) };
        let stream = lists(&[(0., vec![t, Track { kind: 7, id: 2, ..t }])]);
        let path = route();
        let show = |at, gap, raw| {
            let pose = test_pose(at, 0., 0., 0.1, gap);
            display_tracks(&stream, &path, 0.2, Some(&pose), Sampling::Live, raw).into_owned()
        };
        let shown = show(0.06, false, false);
        assert!((shown[0].yaw - 0.23).abs() < 1e-6);
        assert_eq!(shown[1].yaw, t.yaw);
        assert!((show(0.2, false, false)[0].yaw - 0.24).abs() < 1e-6);
        assert_eq!(show(0.06, false, true)[0].yaw, t.yaw);
        assert_eq!(show(0.06, true, false)[0].yaw, t.yaw);
    }

    #[test]
    fn sparse_and_duplicate_ids_use_the_same_matching_rules() {
        let cars = [0, 63, 64, 65, 65535, 0, 64, 64].map(|id| car(id, 0., 0., 0.));
        let ids = Unique::new(&cars);
        for id in [0, 1, 64, 66] { assert!(ids.get(id).is_none()); }
        for id in [63, 65, 65535] { assert_eq!(ids.get(id).unwrap().id, id); }
    }

    fn route() -> Vec<PoseSample> {
        vec![test_pose(0.0, 0.0, 0.0, 0.0, false), test_pose(0.06, 0.0, 0.0, 0.0, false)]
    }

    fn at(stream: &Lists<Track>, time: f64, path: &[PoseSample]) -> Option<Vec<Track>> {
        track_motion(stream, path, time, pose_at(path, time).as_ref()).map(|c| c.into_owned())
    }

    fn borrowed(stream: &Lists<Track>, time: f64, path: &[PoseSample]) -> bool {
        matches!(track_motion(stream, path, time, pose_at(path, time).as_ref()), Some(Cow::Borrowed(_)))
    }

    fn approx(a: &[Track], b: &[Track]) -> bool {
        a.len() == b.len()
            && a.iter().zip(b).all(|(a, b)| a.id == b.id && (a.x - b.x).abs() < 1e-5 && (a.y - b.y).abs() < 1e-5 && a.length == b.length)
    }

    #[test]
    fn steadying_uses_only_past_motion_and_keeps_the_current_packet() {
        use crate::log::model::Indicator;
        let exact = |x| Track { vx: -25., ..car(0, x, 0., 0.) };
        let noisy = Track { y: 0.1, indicator: Some(Indicator::Left), ..exact(9.) };
        let packets = [(0., vec![exact(10.)]), (0.02, vec![exact(9.5)]), (0.04, vec![noisy]), (0.06, vec![exact(85.)])];
        let stream = lists(&packets);
        let path = route();
        let raw = display_tracks(&stream, &path, 0.05, None, Sampling::Hindsight, true);
        assert_eq!(raw.as_ref(), &[noisy]);
        let filtered = display_tracks(&stream, &path, 0.05, None, Sampling::Hindsight, false);
        let prefix = lists(&packets[..3]);
        assert_eq!(filtered, display_tracks(&prefix, &path, 0.05, None, Sampling::Hindsight, false));
        assert_eq!(filtered[0].x, noisy.x);
        assert!((0.0..0.05).contains(&filtered[0].y));
        assert_eq!(filtered[0].indicator, noisy.indicator);
        assert_eq!(steady(&stream, 3).as_ref(), &[exact(85.)]);
        assert!(display_tracks(&stream, &path, 1., None, Sampling::Hindsight, false).is_empty());
    }

    #[test]
    fn buffered_positions_keep_current_membership_and_reject_reused_ids() {
        let at = 0.050 - Sampling::Hindsight.delay();
        let pose = test_pose(at, 0., 0., 0., false);
        let old = car(4, 6., 0., 0.);
        let new = car(7, 2., 0., 0.);
        let moving = |x| car(1, x, 0., 0.);
        let current = Track { width: 2.2, ..moving(8.) };
        let packets = [
            (0.01, vec![old, moving(10.)]),
            (0.03, vec![moving(9.)]),
            (0.05, vec![new, current]),
            (0.07, vec![moving(84.)]),
        ];
        let show = |stream: &Lists<Track>| display_tracks(stream, &route(), 0.05, Some(&pose), Sampling::Hindsight, false).into_owned();
        let drawn = show(&lists(&packets));
        assert_eq!(drawn, show(&lists(&packets[..3])));
        assert_eq!(drawn.len(), 2);
        assert_eq!(drawn[0], new);
        assert!(drawn[1].width > 2. && drawn[1].width < current.width, "settled");
        assert!((drawn[1].x - 9.2).abs() < 0.001);
        let mut reused = packets;
        reused[0].1[1].x = 95.;
        assert_eq!(show(&lists(&reused))[1].x, current.x);
    }

    #[test]
    fn default_replay_moves_only_between_received_traffic_reports() {
        let moving = |x| Track { vx: -10., ..car(7, x, 0., 0.) };
        let packets = [(0., vec![moving(10.)]), (0.02, vec![moving(9.8)]), (0.10, vec![moving(9.)])];
        let stream = lists(&packets);
        let prefix = lists(&packets[..2]);
        let show = |stream: &Lists<Track>, time, sampling: Sampling| {
            let p = test_pose(time - sampling.delay(), 0., 0., 0., false);
            display_tracks(stream, &route(), time, Some(&p), sampling, false)[0].x
        };
        let early = show(&stream, 0.066, Sampling::Replay);
        assert!((early - 9.9).abs() < 1e-4);
        assert_eq!(early, show(&prefix, 0.066, Sampling::Replay));
        assert_eq!(show(&stream, 0.09, Sampling::Replay), show(&prefix, 0.09, Sampling::Replay));
        assert_eq!(show(&stream, 0.09, Sampling::Replay), show(&stream, 0.09, Sampling::Live));
        assert!(show(&stream, 0.09, Sampling::Hindsight) < 9.5);
    }

    #[test]
    fn traffic_stays_with_the_camera_while_draining_a_burst() {
        let path = route();
        let packets: Vec<_> = (0..=10).map(|i| (f64::from(i) * 0.02, vec![Track {
            vx: -10., ..car(1, 10. - i as f32 * 0.2, 0., 0.)
        }])).collect();
        let stream = lists(&packets);
        let pose = test_pose(0.035, 0., 0., 0., false);
        let tracks = display_tracks(&stream, &path, 0.21, Some(&pose), Sampling::Replay, false);
        assert!((tracks[0].x - 9.65).abs() < 1e-4);
    }

    #[test]
    fn new_road_users_and_late_packets_match_the_buffered_pose() {
        let route: Vec<_> = [0., 0.02, 0.075, 0.095].map(|t| test_pose(t, 0., 0., 0., false)).into();
        let car = |id, x| Track { vx: -10., ..car(id, x, 0., 0.) };
        let stream = lists(&[(0., vec![car(1, 10.)]), (0.02, vec![car(1, 9.8), car(2, 5.)]), (0.075, vec![car(1, 9.25), car(2, 4.45)])]);
        let show = |time: f64| display_tracks(&stream, &route, time, Some(&test_pose(time - Sampling::Hindsight.delay(), 0., 0., 0., false)), Sampling::Hindsight, false).into_owned();
        for time in [0.03, 0.06, 0.074, 0.08] {
            let (drawn, at) = (show(time), (time - Sampling::Hindsight.delay()) as f32);
            assert!((drawn[0].x - (10. - 10. * at)).abs() < 1e-3, "{time}");
            assert!((drawn[1].x - (5.2 - 10. * at)).abs() < 1e-3, "{time}");
        }
    }

    #[test]
    fn missing_rates_ambiguous_ids_and_gaps_reset_smoothing() {
        let a = car(0, 10., 0., 0.);
        let b = car(0, 10.2, 0., 0.);
        for (first, time) in [
            (vec![a], 0.1), (vec![a, a], 0.02), (vec![Track { vx: f32::NAN, ..a }], 0.02),
            (vec![Track { kind: 7, ..a }], 0.02), (vec![Track { yaw: 2., ..a }], 0.02),
        ] {
            let stream = lists(&[(0., first), (time, vec![b])]);
            assert_eq!(steady(&stream, 1).as_ref(), &[b]);
        }
        let stream = lists(&[(0., vec![a]), (0.02, vec![b, b])]);
        assert_eq!(steady(&stream, 1).as_ref(), &[b, b]);
    }

    #[test]
    fn preserves_zero_ids_order_membership_and_dimensions_while_interpolating_matched_tracks() {
        let a = vec![car(0, 4.0, 0.0, 0.0), car(4, -1.0, 0.0, 0.0), car(1, 6.0, 0.0, 0.0)];
        let b = vec![car(1, 8.0, 0.0, 0.0), Track { length: 4.4, ..car(0, 5.0, 0.0, 0.0) }, car(2, 10.0, 0.0, 0.0)];
        let s = lists(&[(0.0, a.clone()), (0.06, b)]);
        let want = [car(0, 4.5, 0.0, 0.0), car(4, -1.0, 0.0, 0.0), car(1, 7.0, 0.0, 0.0)];
        assert!(approx(&at(&s, 0.03, &route()).unwrap(), &want));
        assert!(borrowed(&s, 0.0, &route()) && borrowed(&s, 0.06, &route()));
        assert_eq!(at(&s, 0.0, &route()).unwrap(), a);
    }

    #[test]
    fn keeps_a_stationary_track_anchored_through_ego_translation_and_rotation() {
        let path = vec![test_pose(0.0, 0.0, 0.0, 0.0, false), test_pose(0.06, 1.0, 0.0, std::f64::consts::FRAC_PI_2, false)];
        let s = lists(&[(0.0, vec![car(1, 9.0, 1.0, 0.0)]), (0.06, vec![car(1, 1.0, -8.0, std::f32::consts::FRAC_PI_2)])]);
        let mid = at(&s, 0.03, &path).unwrap()[0];
        assert!((mid.x as f64 - 9.5 / std::f64::consts::SQRT_2).abs() < 1e-4);
        assert!((mid.y as f64 + 7.5 / std::f64::consts::SQRT_2).abs() < 1e-4);
        assert!((mid.yaw as f64 - std::f64::consts::FRAC_PI_4).abs() < 1e-4);
    }

    #[test]
    fn crosses_the_heading_wrap_by_the_shortest_arc_without_turning_a_flipped_track() {
        let pi = std::f32::consts::PI;
        let s = lists(&[
            (0.0, vec![car(1, 9.0, 0.0, pi - 0.1), car(2, 2.0, 0.0, 0.0)]),
            (0.06, vec![car(1, 9.0, 0.0, -pi + 0.1), car(2, 3.0, 0.0, pi)]),
        ]);
        let mid = at(&s, 0.03, &route()).unwrap();
        assert!((mid[0].yaw.abs() - pi).abs() < 1e-4);
        assert_eq!(mid[1], car(2, 2.0, 0.0, 0.0));
    }

    #[test]
    fn respects_pose_gaps_stream_boundaries_and_sample_expiry() {
        let mut packets = vec![(0.0, vec![car(0, 2.0, 0.0, 0.0)])];
        let s = lists(&packets);
        assert!(borrowed(&s, 0.03, &route()));
        assert!(at(&s, -0.1, &route()).is_none());
        assert!(at(&s, 0.5, &route()).is_none());
        packets.push((0.06, vec![car(0, 3.0, 0.0, 0.0)]));
        let s = lists(&packets);
        assert!(borrowed(&s, 0.03, &[]));
        let gap = [test_pose(0.0, 0.0, 0.0, 0.0, false), test_pose(0.06, 0.0, 0.0, 0.0, true)];
        assert!(borrowed(&s, 0.03, &gap));
        assert_eq!(at(&s, 0.03, &route()).unwrap()[0].x, 2.5);
        packets[1].0 = 0.3;
        let late = [test_pose(0.0, 0.0, 0.0, 0.0, false), test_pose(0.3, 0.0, 0.0, 0.0, false)];
        assert!(borrowed(&lists(&packets), 0.03, &late));
    }

    #[test]
    fn does_not_connect_duplicate_ids_changed_types_or_impossible_jumps() {
        let c = |id, x| car(id, x, 0.0, 0.0);
        let a = vec![c(1, 4.0), c(1, 6.0), c(2, 3.0), c(3, 2.0), c(4, -1.0)];
        let b = vec![c(1, 5.0), c(2, 4.0), c(2, 5.0), Track { kind: 3, ..c(3, 3.0) }, c(4, 45.0)];
        assert_eq!(at(&lists(&[(0.0, a.clone()), (0.06, b)]), 0.03, &route()).unwrap(), a);
    }
}
