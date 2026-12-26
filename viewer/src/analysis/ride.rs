//! How the car carries itself, which no message reports: its body leaning
//! under the accelerations on its springs, its axles climbing over a speed
//! bump, and its camera looking into a turn. Functions of the log and the
//! time alone, so a seek shows what playing does.
use super::obstacles::hump;
use super::pose::{angle, through, PoseSample, Sampling, REPLAY_INTERVAL};
use super::route::LocalPose;
use crate::log::model::{Log, Motion};
use glam::{Mat4, Vec3};

/// Slower than this it stands or creeps, km/h.
const MOVING: f32 = 3.;

pub fn driving(log: &Log, time: f64) -> bool {
    log.speed.sample(time).is_some_and(|v| v.abs() > MOVING)
}

/// Seconds of a turn ahead that the camera looks into, the past it averages
/// the turn over, and the most it turns, radians.
const LOOK: f32 = 0.45;
const RECENT: f32 = 0.8;
const MOST_LEAN: f32 = 0.16;

/// Adds up what was reported over the last `memory` seconds. `arrived`: how
/// much of a change shows so many seconds after it, 0 to 1. Every report
/// holds until the next, so the sum glides from one to the other.
fn recall(log: &Log, time: f64, memory: f32, arrived: impl Fn(f32) -> f32, pick: impl Fn(&Motion) -> f32) -> f32 {
    /// As long as [`crate::log::model::Stream::sample`] believes a report.
    const HOLDS: f64 = 0.5;
    let share = |since: f64| arrived(((time - since) as f32).clamp(0., memory));
    let (mut sum, mut until) = (0., time);
    for i in (0..log.motion.index_at(time).map_or(0, |i| i + 1)).rev() {
        let from = log.motion.time(i);
        let value = pick(log.motion.value(i));
        if value.is_finite() { sum += value * (share(from) - share(until.min(from + HOLDS))); }
        if time - from > f64::from(memory) { break; }
        until = from;
    }
    sum
}

/// How far to look left of straight ahead, radians.
pub fn lean(log: &Log, time: f64) -> f32 {
    let ease = |t: f32| { let x = t / RECENT; x * x * (3. - 2. * x) };
    let yaw = LOOK * recall(log, time, RECENT, ease, |m| m.yaw_rate);
    // Ignore lane keeping. Ease into the limit on a tight bend so the
    // camera doesn't stop turning and start again at a fixed yaw rate.
    // Start with zero slope. A hard cut into the turn was especially
    // visible as the steering crossed centre between two bends.
    let turn = (yaw.abs() - 0.005).max(0.);
    let start = turn.min(0.03);
    let turn = turn - start + 0.5 * start * start / 0.03;
    let ratio = turn / MOST_LEAN;
    yaw.signum() * turn / (1. + ratio.powi(4)).sqrt().sqrt()
}

/// Camera yaw relative to the car. Average the last 320 ms of heading
/// in the pose plane by weighting the changes since each report. A
/// constant turn then trails by 160 ms. Only the eye turns, so the plan,
/// the vehicle and the street retain their common display pose.
pub fn damping(route: &[LocalPose], pose: PoseSample, sampling: Sampling, time: f64) -> f32 {
    if pose.gap || sampling == Sampling::Live { return 0.; }
    // Let the weights age on the replay clock even when a packet is
    // late. Freezing them with the car magnifies the catch-up step.
    let now = (time - sampling.delay()).max(pose.time);
    let (mut then, mut heading) = (pose.time, pose.heading);
    let mut offset = 0.;
    for p in through(route, pose.time).iter().rev().take(48) {
        let delta = angle(f64::from(p.heading) - heading);
        if then - p.time > REPLAY_INTERVAL || !(-0.12..=0.12).contains(&delta) { break; }
        let age = (now - 0.5 * (then + p.time)) / 0.32;
        if age >= 1. { break; }
        offset += delta * (1. - age * age * (3. - 2. * age));
        if p.gap { break; }
        (then, heading) = (p.time, f64::from(p.heading));
    }
    offset.clamp(-0.12, 0.12) as f32
}

/// Undamped frequency of the springs, rad/s, their damping ratio, and how
/// long they remember, seconds.
const SPRING: f32 = 8.4;
const DAMPING: f32 = 0.4;
const MEMORY: f32 = 1.6;
/// Radians it pitches and rolls per m/s². A family car does two thirds of it.
const PITCH: f32 = 0.0058;
const ROLL: f32 = 0.0064;
/// Accelerations a passenger doesn't notice, m/s².
const UNFELT: f32 = 0.2;
/// How much of the push of a bump gets past the springs, more than in life so
/// that it shows from behind.
const PUSH: f32 = 2.;

/// How the body stands on its wheels.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ride {
    /// Nose up and leaning to the right, radians, and lifted, metres.
    pub pitch: f32,
    pub roll: f32,
    pub heave: f32,
    /// How high a bump lifts the front and rear axle.
    pub axles: [f32; 2],
}

/// How far the springs have given way `t` seconds after a push that stays, 1
/// in the end.
fn given(t: f32) -> f32 {
    let swing = SPRING * (1. - DAMPING * DAMPING).sqrt();
    let (sin, cos) = (swing * t).sin_cos();
    1. - (-DAMPING * SPRING * t).exp() * (cos + DAMPING * SPRING / swing * sin)
}

impl Ride {
    /// `wheelbase`: metres from the rear axle, where positions start, to the
    /// front one. `bumps`: metres ahead of the rear axle.
    pub fn at(log: &Log, time: f64, wheelbase: f32, bumps: &[f32]) -> Self {
        let felt = |a: f32| a.signum() * (a.abs() - UNFELT).clamp(0., 6.);
        let mut ride = Self {
            pitch: PITCH * recall(log, time, MEMORY, given, |m| felt(m.longitudinal)),
            roll: ROLL * recall(log, time, MEMORY, given, |m| felt(m.lateral)),
            ..Self::default()
        };
        let speed = log.speed.sample(time).map_or(0., |v| v / 3.6);
        let near = |x: &f32| (-1. - speed.max(0.) * MEMORY..wheelbase + 1. - speed.min(0.) * MEMORY).contains(x);
        let bumps: Vec<f32> = bumps.iter().copied().filter(near).collect();
        if !bumps.is_empty() {
            const STEP: f32 = 0.0125;
            let height = |ahead: f32| bumps.iter().map(|x| hump(x - ahead)).fold(0., f32::max);
            ride.axles = [height(wheelbase), height(0.)];
            for i in 0..(MEMORY / STEP) as u32 {
                let t = i as f32 * STEP;
                let w = PUSH * (given(t + STEP) - given(t));
                // How far it was from there then.
                let [front, rear] = [wheelbase, 0.].map(|axle| height(axle - speed * (t + STEP * 0.5)));
                ride.heave += w * (front + rear) * 0.5;
                ride.pitch += w * (front - rear) / wheelbase.max(1.);
            }
        }
        // Still while nothing happens: a body that holds is drawn once.
        let round = |v: f32, step: f32| (v / step).round() * step;
        Self { pitch: round(ride.pitch, 5e-4), roll: round(ride.roll, 5e-4), heave: round(ride.heave, 1e-3), ..ride }
    }

    /// Places the body around `middle`, between its axles.
    pub fn body(&self, middle: Vec3) -> Mat4 {
        if self.pitch == 0. && self.roll == 0. && self.heave == 0. { return Mat4::IDENTITY; }
        Mat4::from_translation(middle + Vec3::Y * self.heave) * Mat4::from_rotation_x(self.pitch)
            * Mat4::from_rotation_z(-self.roll) * Mat4::from_translation(-middle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::obstacles::BUMP;

    fn drive(kmh: f32, motion: impl Fn(f64) -> Motion) -> Log {
        let mut log = Log::default();
        for i in 0..200 {
            let t = f64::from(i) * 0.05;
            log.speed.push(t, kmh);
            log.motion.push(t, motion(t));
        }
        log
    }

    #[test]
    fn the_nose_dives_under_braking_and_settles_on_its_springs() {
        let log = drive(50., |t| Motion { longitudinal: if (2. ..5.).contains(&t) { -4. } else { 0. }, ..Default::default() });
        let pitch = |t: f64| Ride::at(&log, t, 2.9, &[]).pitch;
        assert_eq!(Ride::at(&log, 1.9, 2.9, &[]), Ride::default());
        let held = pitch(4.9);
        assert!((-0.026..-0.018).contains(&held), "{held}");
        // It overshoots a little both ways, and never jumps.
        let all: Vec<_> = (0..480).map(|i| pitch(1.8 + f64::from(i) * 0.0125)).collect();
        assert!(all.windows(2).all(|w| (w[1] - w[0]).abs() < 0.004));
        let deepest = all.iter().copied().fold(0., f32::min);
        assert!(deepest < 1.1 * held && deepest > 1.45 * held, "{deepest}");
        assert!(all.iter().any(|&p| p > 0.002) && pitch(7.5) == 0.);
        // Nose down: the front of the body, ahead on -z, sinks.
        let body = Ride::at(&log, 4.9, 2.9, &[]).body(Vec3::Y * 0.3);
        assert!(body.transform_point3(Vec3::new(0., 0.3, -2.)).y < 0.27);
    }

    #[test]
    fn it_leans_out_of_a_turn_and_the_camera_looks_into_it() {
        let left = drive(30., |t| if t > 3. { Motion { lateral: 3., yaw_rate: 0.36, ..Default::default() } } else { Motion { yaw_rate: 0.01, ..Default::default() } });
        let ride = Ride::at(&left, 6., 2.9, &[]);
        assert!(ride.roll > 0.012 && ride.pitch == 0.);
        assert!(ride.body(Vec3::ZERO).transform_point3(Vec3::X).y < -0.01);
        assert_eq!(lean(&left, 2.5), 0.);
        assert!((0.12..=MOST_LEAN).contains(&lean(&left, 6.)));
        let steps: Vec<_> = (0..200).map(|i| lean(&left, 2.8 + f64::from(i) * 0.0125)).collect();
        // Smoothly, though the reports are 50 ms apart.
        assert!(steps.windows(2).all(|w| (w[1] - w[0]).abs() < 0.004), "{steps:?}");
        assert_eq!(lean(&Log::default(), 1.), 0.);
    }

    #[test]
    fn camera_yaw_is_continuous_across_the_angle_wrap_and_a_late_packet() {
        use crate::analysis::route::add_pose;

        // Cross the heading wrap at a steady half radian per second.
        // The last packet comes after a pause of almost 100 ms.
        let mut log = Log::default();
        for t in (0..=20).map(|i| 0.02 * f64::from(i)).chain([0.499]) {
            add_pose(&mut log.poses, t, 1, 0., 0., angle(3.05 + 0.5 * t) as f32);
        }
        let at = |time: f64| {
            let p = Sampling::Replay.frame(&log, time, false).1.unwrap();
            let adjustment = damping(&log.poses, p, Sampling::Replay, time);
            (p, adjustment, p.heading + f64::from(adjustment))
        };
        let (pose, lag, heading) = at(0.456);
        assert!((lag + 0.08).abs() < 1e-5);
        assert_eq!(damping(&log.poses, pose, Sampling::Live, 0.456), 0.);
        assert_eq!(damping(&log.poses, PoseSample { gap: true, ..pose }, Sampling::Replay, 0.456), 0.);
        assert_eq!(damping(&log.poses[..21], pose, Sampling::Replay, 0.456), lag);
        let (held, _, before) = at(0.498);
        let (caught, _, after) = at(0.515);
        assert_eq!(held, pose);
        assert!(caught.heading - held.heading > 0.025);
        assert!(before > heading && (0.006..0.011).contains(&(after - before)));
        assert_eq!(at(0.456), (pose, lag, heading));
    }

    #[test]
    fn each_axle_climbs_a_bump_before_the_body_follows() {
        let log = drive(18., |_| Motion::default());
        // 5 m/s towards a bump that the front axle reaches after 1 s.
        let at = |t: f32| Ride::at(&log, f64::from(4. + t), 2.9, &[2.9 + 5. * (1. - t)]);
        assert_eq!(at(0.8), Ride::default());
        assert!((at(1.).axles[0] - BUMP[1]).abs() < 1e-3 && at(1.).axles[1] == 0.);
        assert!((at(1.58).axles[1] - BUMP[1]).abs() < 1e-3 && at(1.58).axles[0] == 0.);
        assert!(at(1.2).pitch > 0.008 && at(1.2).heave > 0.01, "{:?}", at(1.2));
        assert!(at(1.8).pitch < -0.008, "{:?}", at(1.8));
        assert_eq!(at(3.6), Ride::default());
        assert!(driving(&log, 4.) && !driving(&Log::default(), 4.));
    }
}
