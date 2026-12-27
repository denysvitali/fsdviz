//! Inferred track speeds, wheel travel and where pedestrians face.
use std::collections::HashMap;

use super::pose::angle;
use super::traffic_body::{shape, Shape};
use crate::log::model::Track;

/// Ground velocity (m/s, forward/left), compensating the rotating ego
/// frame with positive-left yaw in rad/s. `None` without rates or ego data.
pub(crate) fn ground_velocity(t: &Track, speed_kmh: Option<f64>, yaw_rate: Option<f64>) -> Option<(f64, f64)> {
    let (vx, vy) = t.rates()?;
    let (speed, yaw_rate) = (speed_kmh?, yaw_rate?);
    Some((vx as f64 + speed / 3.6 - yaw_rate * t.y as f64, vy as f64 + yaw_rate * t.x as f64))
}

/// km/h estimates for the inspector.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Velocity {
    /// Positive while the range decreases.
    pub closing: Option<f64>,
    /// Ground speed (needs ego speed and yaw rate).
    pub speed: Option<f64>,
}

/// Rotation cannot change range, so only ground speed needs ego motion.
pub fn velocity(track: &Track, ego_speed_kmh: Option<f64>, yaw_rate: Option<f64>) -> Velocity {
    let (x, y) = (track.x as f64, track.y as f64);
    let range = x.hypot(y);
    let Some((vx, vy)) = track.rates().map(|(a, b)| (a as f64, b as f64)) else { return Velocity::default() };
    let rate = vx.hypot(vy);
    if !range.is_finite() || rate.is_nan() || rate > 200.0 {
        return Velocity::default();
    }
    let closing = (range > 0.0).then(|| {
        let c = -(x * vx + y * vy) * 3.6 / range;
        // JavaScript `|| 0`: NaN and -0 read 0.
        if c.is_nan() || c == 0.0 {
            0.0
        } else {
            c
        }
    });
    let speed = ground_velocity(track, ego_speed_kmh, yaw_rate).map(|(f, l)| f.hypot(l) * 3.6).filter(|s| s.is_finite());
    Velocity { closing, speed }
}

/// Rolling state of one track's wheels, or where a pedestrian faces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Phase {
    pub kind: u8,
    /// Signed m/s along the track's heading (0 below 0.45 m/s).
    pub speed: f64,
    /// Metres rolled since the track appeared.
    pub distance: f64,
    /// Track yaw to draw. Pedestrians report only quarter turns, and flicker
    /// between them. They turn towards the way they walk instead, or after
    /// the report while they stand.
    pub yaw: f64,
}

/// Seconds a pedestrian takes for two thirds of a turn.
const TURN: f64 = 0.3;

/// The yaw a pedestrian turns to at this ground velocity.
pub(super) fn facing(yaw: f64, (forward, left): (f64, f64)) -> f64 {
    let speed = forward.hypot(left);
    let k = ((speed - 0.4) / 0.6).clamp(0., 1.);
    // Track yaw increases clockwise.
    let way = (-left).atan2(forward);
    let (x, y) = (yaw.cos() * (1. - k) + way.cos() * k, yaw.sin() * (1. - k) + way.sin() * k);
    y.atan2(x)
}

/// Integrates signed ground speed, not camera-relative motion. Keeps phase
/// with the track across pool swaps; drops it on seeks and ID reuse.
#[derive(Clone, Debug)]
pub struct WheelTravel {
    phase: HashMap<u16, Phase>,
    active: std::collections::HashSet<u16>,
    last: f64,
}

impl Default for WheelTravel {
    fn default() -> Self {
        WheelTravel { phase: HashMap::new(), active: Default::default(), last: f64::NEG_INFINITY }
    }
}

impl WheelTravel {
    pub fn update(&mut self, tracks: &[Track], time: f64, speed: Option<f64>, yaw_rate: Option<f64>) -> &HashMap<u16, Phase> {
        let dt = time - self.last;
        self.last = time;
        if !(0.0..=0.5).contains(&dt) {
            self.phase.clear();
        }
        self.active.clear();
        for t in tracks {
            if !self.active.insert(t.id) {
                self.phase.remove(&t.id);
                continue;
            }
            let Some((forward, left)) = ground_velocity(t, speed, yaw_rate) else {
                self.phase.remove(&t.id);
                continue;
            };
            // Track yaw increases clockwise from forward, opposite to positive-left.
            let yaw = t.yaw as f64;
            let along = forward * yaw.cos() - left * yaw.sin();
            let v = if along.abs() > 0.45 && along.abs() < 100.0 { along } else { 0.0 };
            let walks = shape(t) == Shape::Pedestrian;
            let aim = if walks { facing(yaw, (forward, left)) } else { yaw };
            let (distance, yaw) = match self.phase.get(&t.id) {
                Some(p) if p.kind == t.kind => {
                    // As seen from the turning car.
                    let from = p.yaw + yaw_rate.unwrap_or(0.) * dt;
                    let turn = angle(aim - from) * (1. - (-dt / TURN).exp());
                    (p.distance + 0.5 * (v + p.speed) * dt, if walks { angle(from + turn) } else { aim })
                }
                _ => (0.0, aim),
            };
            self.phase.insert(t.id, Phase { kind: t.kind, speed: v, distance, yaw });
        }
        self.phase.retain(|id, _| self.active.contains(id));
        &self.phase
    }
}

#[cfg(test)]
pub(crate) fn test_track(id: u16, kind: u8, x: f32, y: f32, yaw: f32) -> Track {
    Track { x, y, yaw, width: 2.0, height: 1.6, length: 4.8, vx: f32::NAN, vy: 0.0, yaw_rate: 0., id, kind, alert: Default::default(), indicator: None }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn moving(x: f32, y: f32, vx: f32, vy: f32) -> Track {
        Track { vx, vy, ..test_track(0, 1, x, y, 0.0) }
    }

    fn near(a: Option<f64>, b: f64) -> bool {
        a.is_some_and(|a| (a - b).abs() < 1e-4)
    }

    #[test]
    fn measures_signed_range_change_including_traffic_behind_or_beside_the_car() {
        let v = velocity(&moving(3.0, 4.0, -3.0, -4.0), None, None);
        assert!(near(v.closing, 18.0) && v.speed.is_none());
        assert!(near(velocity(&moving(-10.0, 0.0, -5.0, 0.0), None, None).closing, -18.0));
        let v = velocity(&moving(0.0, 10.0, 8.0, 0.0), Some(0.0), Some(0.0));
        assert!(near(v.closing, 0.0) && near(v.speed, 28.8));
    }

    #[test]
    fn removes_translation_and_leftward_yaw_from_a_stationary_objects_relative_motion() {
        let t = moving(10.0, -5.0, -11.0, -2.0);
        assert!(near(velocity(&t, Some(36.0), Some(0.2)).speed, 0.0));
        assert_eq!(velocity(&t, Some(36.0), Some(0.2)).closing, velocity(&t, None, None).closing);
        assert!(near(velocity(&moving(10.0, -5.0, 0.0, 0.0), Some(36.0), Some(0.0)).speed, 36.0));
    }

    #[test]
    fn omits_unsupported_estimates_without_interpreting_missing_values_as_zero() {
        let point = moving(0.0, 0.0, 1.0, 0.0);
        let v = velocity(&point, Some(36.0), Some(0.0));
        assert!(v.closing.is_none() && near(v.speed, 39.6));
        assert_eq!(velocity(&test_track(0, 1, 5.0, 0.0, 0.0), Some(36.0), Some(0.0)), Velocity::default());
        assert!(velocity(&point, Some(36.0), None).speed.is_none());
        assert!(velocity(&point, None, Some(0.0)).speed.is_none());
    }

    #[test]
    fn rolls_rims_by_signed_ground_travel_holding_parked_cars_still_and_resetting_on_seeks() {
        let mut travel = WheelTravel::default();
        let car = Track { width: 2.0, height: 1.5, length: 5.0, ..moving(10.0, -5.0, -11.0, -2.0) };
        let crossing = Track { id: 1, yaw: std::f32::consts::FRAC_PI_2, vy: -7.0, ..car };
        let mut read = |time: f64| travel.update(&[car, crossing], time, Some(36.0), Some(0.2)).clone();
        read(1.0);
        assert!(read(1.1)[&0].distance.abs() < 1e-5);
        assert!((read(1.2)[&1].distance - 1.0).abs() < 1e-4);
        assert!((read(1.2)[&1].distance - 1.0).abs() < 1e-4);
        assert_eq!(read(1.0)[&1].distance, 0.0);
        assert_eq!(read(5.0)[&1].distance, 0.0);
        assert!(travel.update(&[crossing, crossing], 5.1, Some(36.0), Some(0.2)).is_empty());
    }

    #[test]
    fn pedestrians_turn_to_where_they_walk_and_never_snap() {
        // The car drives at 10 m/s. The walker crosses to its left at 1.5 m/s
        // while the report flickers between ahead and behind.
        let mut travel = WheelTravel::default();
        let walker = |i: usize, vy: f32| Track {
            width: 0.6, height: 1.7, length: 0.5, vx: -10., vy,
            ..test_track(4, 7, 20., 3., if i % 7 < 3 { 0. } else { std::f32::consts::PI })
        };
        let mut yaw = travel.update(&[walker(0, 1.5)], 0., Some(36.), Some(0.))[&4].yaw;
        assert!((yaw + std::f64::consts::FRAC_PI_2).abs() < 1e-6, "{yaw}");
        for i in 1..200 {
            // They stop after two seconds.
            let vy = if i < 100 { 1.5 } else { 0. };
            let next = travel.update(&[walker(i, vy)], i as f64 * 0.02, Some(36.), Some(0.))[&4].yaw;
            assert!(angle(next - yaw).abs() < 0.25, "{yaw} to {next}");
            if i < 100 { assert!((next + std::f64::consts::FRAC_PI_2).abs() < 1e-6); }
            yaw = next;
        }
        // A seek starts from the report again. A vehicle keeps its own.
        let car = Track { yaw: 0.7, ..moving(10., 0., 0., 3.) };
        let wheels = travel.update(&[walker(0, 0.), Track { id: 5, ..car }], 60., Some(36.), Some(0.));
        assert!(wheels[&4].yaw.abs() < 1e-6 && (wheels[&5].yaw - 0.7).abs() < 1e-6);
    }
}
