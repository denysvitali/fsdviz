//! APE trajectory forecast (type 23) and the recorded drive it compares
//! with.
use super::pose::{drive_poses, pose_at, relative, with_poses, PoseSample};
use super::route::{route_index, Pose};
use crate::log::model::{Forecast, Log, Status, FORECAST_STRIDE};

/// One forecast sample in the packet's camera frame (x right, z forward
/// negative), relative to the first sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ForecastPoint {
    pub x: f64,
    pub z: f64,
    pub meters: f64,
    /// km/h, negative in reverse.
    pub speed: f64,
    pub seconds: f64,
    /// Radians in (-π, π].
    pub heading: f64,
    /// m/s².
    pub acceleration: f64,
}

/// Where the car actually was at a forecast sample's time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RecordedPoint {
    pub x: f64,
    pub z: f64,
    pub seconds: f64,
    /// km/h, when a speed sample lies within 0.15 s.
    pub speed: Option<f64>,
}

/// Travel of the reference point (rear axle), in metres. The packet's
/// distance counter can already be nonzero at the first sample.
pub fn travel(plan: &Forecast) -> f64 {
    let d = &plan.data;
    (f64::from(d[d.len() - FORECAST_STRIDE + 2]) - f64::from(d[2])) / 100.
}

/// The driving readout needs only the last speed, in km/h. Without
/// a motion vector a path alone gives no timed speed target.
pub fn end_speed(plan: &Forecast) -> Option<f64> {
    (plan.duration > 0.).then(|| f64::from(plan.data[plan.data.len() - FORECAST_STRIDE + 3]) * 0.036)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Bumper {
    Front,
    Rear,
}

/// Which bumper leads the plan. A packet with positions alone has no
/// body headings. During a shift, don't swing the old plan round to the
/// other end of the car. Check the first meaningful displacement, as
/// even a forward plan can end behind the car on a hairpin.
pub fn leading(plan: &Forecast, gear: u8) -> Option<Bumper> {
    use crate::log::ape::{DRIVE, REVERSE};
    if plan.duration <= 0. { return None; }
    let start = i32::from(plan.data[0]);
    let first = plan.data.chunks_exact(FORECAST_STRIDE)
        .map(|row| i32::from(row[0]) - start).find(|x| x.abs() >= 10)?;
    match gear {
        DRIVE if first > 0 => Some(Bumper::Front),
        REVERSE if first < 0 => Some(Bumper::Rear),
        _ => None,
    }
}

pub fn samples(plan: &Forecast) -> Vec<ForecastPoint> {
    let d = |i: usize| plan.data[i] as f64;
    (0..plan.data.len() / FORECAST_STRIDE)
        .map(|i| {
            let p = i * FORECAST_STRIDE;
            let heading = if plan.duration < 0.0 {
                let a = p.saturating_sub(FORECAST_STRIDE);
                let b = (p + FORECAST_STRIDE).min(plan.data.len() - FORECAST_STRIDE);
                (d(b + 1) - d(a + 1)).atan2(d(b) - d(a))
            } else {
                d(p + 5) / 1000.0
            };
            ForecastPoint {
                x: -d(p + 1) / 100.0,
                z: -d(p) / 100.0,
                meters: (d(p + 2) - d(2)) / 100.0,
                speed: d(p + 3) * 0.036,
                seconds: if plan.duration < 0.0 { -1.0 } else { (d(p + 4) - d(4)) / 1000.0 },
                heading: if heading > std::f64::consts::PI { heading - 2.0 * std::f64::consts::PI } else { heading },
                acceleration: d(p + 6) / 100.0,
            }
        })
        .collect()
}

/// The plan shown at `time`: the latest forecast packet if younger than
/// 0.15 s, unless a later type 23 packet with missing or unsupported
/// arrays cancelled it. Returns the packet time and plan.
pub fn current_forecast(log: &Log, time: f64) -> Option<(f64, &Forecast)> {
    let i = log.forecasts.index_at(time)?;
    let plan_time = log.forecasts.time(i);
    if time - plan_time >= 0.15 {
        return None;
    }
    if let Some(c) = log.channel(23) {
        if let Some(latest) = c.index_at(time).map(|j| c.packets[j]) {
            if latest.time != plan_time || latest.status() != Status::Read {
                return None;
            }
        }
    }
    Some((plan_time, log.forecasts.value(i)))
}

/// The recorded drive at each forecast sample's time, in the packet's
/// frame. Compares only within one continuously observed pose segment:
/// never bridges the end of a live capture or a gap between frames.
pub fn recorded(log: &Log, plan_time: f64, path: &[ForecastPoint]) -> Vec<RecordedPoint> {
    if path.first().is_some_and(|p| p.seconds < 0.0) {
        return vec![];
    }
    with_poses!(drive_poses(&log.poses, &log.route), poses => recorded_on(poses, log, plan_time, path))
}

pub(crate) fn recorded_on<P: Pose>(poses: &[P], log: &Log, plan_time: f64, path: &[ForecastPoint]) -> Vec<RecordedPoint> {
    let mut result = vec![];
    let Some(mut i) = route_index(poses, plan_time) else { return result };
    let Some(origin) = pose_at(poses, plan_time).filter(|o| o.time == plan_time) else { return result };
    for &ForecastPoint { seconds, .. } in path {
        let stamp = plan_time + seconds;
        while i + 1 < poses.len() && poses[i + 1].time() <= stamp {
            if poses[i + 1].gap() || poses[i + 1].time() - poses[i].time() >= 0.5 {
                return result;
            }
            i += 1;
        }
        let Some(pose) = pose_at(poses, stamp).filter(|p| p.time == stamp) else { break };
        let o = relative::<PoseSample, PoseSample>(Some(&pose), Some(&origin));
        let speed = log.speed.index_at(stamp).filter(|&j| stamp - log.speed.time(j) < 0.15).map(|j| *log.speed.value(j) as f64);
        result.push(RecordedPoint { x: o.dx, z: o.dz, seconds, speed });
    }
    result
}

/// Subsample actual odometry for an explicitly requested replay overlay.
/// Use the display pose at the rear axle and stop at the first pose gap,
/// reversal or 36 m. A pause cannot create a loop around the stationary car.
#[cfg(any(test, feature = "capture"))]
pub fn driven<P: Pose>(poses: &[P], origin: &PoseSample) -> Vec<ForecastPoint> {
    let mut path = vec![ForecastPoint::default()];
    let mut direction = 0.;
    let first = poses.partition_point(|p| p.time() <= origin.time);
    for pose in &poses[first..] {
        if pose.gap() || pose.time() > origin.time + 12. || !pose.heading().is_finite() { break; }
        let last = path.last().unwrap();
        let m = relative(Some(pose), Some(origin));
        let (dx, dz) = (m.dx - last.x, m.dz - last.z);
        let step = dx.hypot(dz);
        if step < 0.85 { continue; }
        let forward = -dx * m.s - dz * m.c;
        if direction == 0. { direction = forward.signum(); }
        if forward * direction < 0.3 * step { break; }
        let meters = last.meters + step;
        if meters > 36. { break; }
        path.push(ForecastPoint {
            x: m.dx, z: m.dz, meters, heading: m.s.atan2(m.c), seconds: pose.time() - origin.time, ..Default::default()
        });
        if path.len() == crate::log::FORECAST_POINTS { break; }
    }
    path
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::test_stream;
    use crate::analysis::route::Fix;
    use crate::log::model::{Channel, Packet, FORECAST_POINTS};

    #[test]
    fn driven_turn_uses_the_car_frame_and_stops_at_a_gap_or_reversal() {
        use crate::analysis::pose::test_pose;
        let pose = |i: i32, x: f64, y: f64, h: f64| test_pose(i as f64 * 0.1, x, y, h, false);
        let origin = pose(0, 5., 4., 0.);
        let mut run = vec![origin, pose(1, 5.2, 4., 0.), pose(2, 6., 4., 0.), pose(3, 7., 3., -0.8),
            pose(4, 7.5, 2., -1.2), pose(5, 7., 3., -0.8)];
        let path = driven(&run, &origin);
        assert_eq!(path.len(), 4);
        assert_eq!((path[3].x, path[3].z), (2., -2.5));
        assert!(close(path[3].heading, -1.2));
        run[3].gap = true;
        assert_eq!(driven(&run, &origin).len(), 2);
        let long: Vec<_> = (0..100).map(|i| pose(i, 5. + i as f64, 4., 0.)).collect();
        assert_eq!(driven(&long, &origin).last().unwrap().meters, 36.);
    }

    /// The packet of forecast.test.ts after decoding: 40 points 0.2 m apart.
    fn plan() -> Forecast {
        let mut data = [0i16; FORECAST_STRIDE * FORECAST_POINTS];
        for i in 0..FORECAST_POINTS {
            let p = i * FORECAST_STRIDE;
            let row = [i as i16 * 20, -(i as i16) * 2, 35 + i as i16 * 20, 400, 170 + i as i16 * 50, 6183, -170];
            data[p..p + FORECAST_STRIDE].copy_from_slice(&row);
        }
        Forecast { duration: 1.95, data }
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 5e-3
    }

    #[test]
    fn the_leading_bumper_requires_timing_motion_and_agreement_with_gear() {
        use crate::log::ape::{DRIVE, PARK, REVERSE};
        let mut p = plan();
        assert!(close(travel(&p), 7.8));
        assert_eq!(leading(&p, DRIVE), Some(Bumper::Front));
        assert_eq!(leading(&p, REVERSE), None);
        assert_eq!(leading(&p, PARK), None);
        for row in p.data.chunks_exact_mut(FORECAST_STRIDE) { row[0] *= -1; }
        assert_eq!(leading(&p, DRIVE), None);
        assert_eq!(leading(&p, REVERSE), Some(Bumper::Rear));
        for duration in [-1., 0.] {
            p.duration = duration;
            assert_eq!(leading(&p, REVERSE), None);
        }
    }

    #[test]
    fn pairs_ape_geometry_and_kinematics_and_subtracts_the_elapsed_prefix() {
        let end = *samples(&plan()).last().unwrap();
        assert!(close(end.x, 0.78) && close(end.z, -7.8) && close(end.meters, 7.8) && close(end.seconds, 1.95));
        assert!(close(end.acceleration, -1.7) && close(end.speed, 14.4) && close(end.heading, -0.1));
        let mut log = Log { forecasts: test_stream(&[(1.0, plan())]), ..Log::default() };
        assert!(current_forecast(&log, 0.9).is_none());
        assert_eq!(current_forecast(&log, 1.02).map(|p| p.0), Some(1.0));
        assert!(current_forecast(&log, 1.16).is_none());
        let mut c = Channel { id: 23, ..Channel::default() };
        c.packets.push(Packet::new(1.04, 0, 0, Status::Unsupported));
        log.channels.push(c);
        assert!(current_forecast(&log, 1.05).is_none());
    }

    #[test]
    fn preserves_signed_speed() {
        let mut p = plan();
        p.data[3] = -85;
        assert!(close(samples(&p)[0].speed, -3.06));
    }

    #[test]
    fn rotates_the_recorded_track_into_the_packet_frame_and_stops_at_a_pose_gap_or_eof() {
        let fix = |i: usize| Fix {
            time: i as f64 * 0.05,
            lat: 1.0,
            lon: 1.0,
            heading: std::f32::consts::FRAC_PI_2,
            east: 0.0,
            north: i as f64 * 0.2,
            meters: i as f64 * 0.2,
            gap: false,
        };
        let mut log = Log { route: (0..41).map(fix).collect(), speed: test_stream(&[(0.0, 14.4f32)]), ..Log::default() };
        // Kinematics 0.05 s apart, matching the poses.
        let path = samples(&plan());
        let points = recorded(&log, 0.0, &path);
        assert_eq!(points.len(), 40);
        assert!(close(points[0].speed.unwrap(), 14.4));
        assert_eq!(points[39].speed, None);
        assert!(close(points[39].z, -7.8) && close(points[39].x, 0.0));
        log.route.truncate(25);
        assert_eq!(recorded(&log, 0.0, &path).len(), 25);
        log.route[12].gap = true;
        assert_eq!(recorded(&log, 0.0, &path).len(), 12);
    }
}
