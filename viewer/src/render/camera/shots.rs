//! Where each view and the automatic cameras stand.
use super::{Shot, View};
use glam::Vec3;

/// The fixed placement each view starts from (scene.ts `view`).
pub fn preset(view: View, aspect: f32) -> Shot {
    let target_z = match view {
        View::Overhead => -13.0,
        View::Follow => -5.4,
        _ => -5.0,
    };
    let mut shot = Shot::new([0.0, 0.0, 0.0], [0.0, 0.0, target_z]);
    match view {
        View::Overhead => shot.eye = Vec3::new(0.0, 54.0, -12.999),
        // Landscape: look past the roof with the horizon in the upper
        // third. On narrow screens lift the eye to keep adjacent lanes.
        View::Wide => {
            let portrait = ((1.35 - aspect) / 0.60).clamp(0., 1.);
            let lift = 1.1 * portrait;
            shot = Shot::new([0.0, 5.35 + lift, 12.8 + 1.3 * portrait], [0.0, 1.55 - 0.43 * portrait, -6.5 - 1.8 * portrait]);
            shot.zoom = 0.89 + 0.11 * portrait;
        }
        View::Orbit => shot.eye = Vec3::new(14.0, 10.0, 12.0),
        View::Driver => {
            shot = Shot::new([-0.34, 1.42, -0.32], [-0.34, 1.03, -12.0]);
            shot.zoom = 0.77;
        }
        View::Chase => {
            // Low and nearly level for a skyline above the roof. Back off
            // on phones so the rear still occupies about a quarter of the width.
            let portrait = ((1.1 - aspect) / 0.55).clamp(0., 1.);
            shot = Shot::new([0., 3.05, 13.2 + 1.5 * portrait], [0., 1.25 + 0.32 * portrait, -5.]);
            shot.zoom = 1.1;
        }
        View::Follow => {
            // A little more clearance over the roof on phones. Keep the
            // following car below the recording car in stop-and-go queues.
            let narrow = ((1.25 - aspect) / 0.55).clamp(0., 1.);
            shot.eye = Vec3::new(0., 3.3 + 0.55 * narrow, 11.4);
            shot.target.y = 0.88 * narrow;
        }
        View::Director | View::Roadside => shot.eye = Vec3::new(0.0, 3.3, 11.4),
        View::Detail => {
            // Front quarter keeps the steering axle and both headlamps in view.
            shot = Shot::new([4.1, 1.65, -4.85], [0., 0.72, -0.38]);
            shot.focus = Vec3::new(0.44, 0.65, -1.28);
            shot.eye *= (1.0 / aspect).max(1.0);
        }
    }
    shot
}

/// What the director needs from a drive, so the camera stays independent
/// of the log types.
pub trait Drive {
    /// Recording length in seconds.
    fn duration(&self) -> f64;
    /// Speed (km/h, any sign) at `t`, None where the log has none.
    fn speed(&self, t: f64) -> Option<f64>;
    /// Heading (radians, track convention) of the newest pose at or before
    /// `t`, reached from the pose at `from` without crossing a pose gap.
    /// None when there is no such pose, it is 0.5 s old or older, or its
    /// heading is unknown. `heading(t, t)` is the origin check.
    fn heading(&self, from: f64, t: f64) -> Option<f64>;
}

/// The Director view's shot at replay time `time` (director.ts): eases
/// into a turn using only headings already observed.
/// Sampled from replay time so seeks and slow motion repeat the camera.
pub fn director(drive: &impl Drive, time: f64, aspect: f32) -> Shot {
    let origin = drive.heading(time, time);
    let (mut bend, mut speed, mut n, mut weight) = (0.0f64, 0.0f64, 0u32, 0.0f64);
    for i in 0i32..=16 {
        let t = time - f64::from(i) * 0.2;
        if let Some(v) = drive.speed(t).filter(|_| t <= drive.duration()) {
            speed += v.abs();
            n += 1;
        }
        let Some(origin) = origin.filter(|_| i > 0) else { continue };
        // Stop at the most recent gap, even when seeking in a full drive.
        if drive.heading(t, time).is_none() {
            break;
        }
        let Some(fix) = drive.heading(t, t) else { break };
        // Positive is a right turn, in keeping with track yaw.
        let diff = fix - origin;
        let w = f64::from(i.min(17 - i));
        bend += diff.sin().atan2(diff.cos()).clamp(-1.25, 1.25) * w;
        weight += w;
    }
    let fast = (speed / f64::from(n.max(1)) / 85.0).clamp(0.0, 1.0);
    let turn = bend / weight.max(1.0);
    let sweep = 0.58 * (time * 0.152).sin() + 0.2 * (time * 0.057).sin();
    let angle = (-turn * 0.94 + sweep * (1.0 - fast * 0.26)).clamp(-1.02, 1.02);
    let distance = (11.8 - 3.6 * fast + turn.abs() * 5.0) * (1.0 / f64::from(aspect)).clamp(1.0, 1.26);
    let eye = [
        distance * angle.sin(),
        3.5 - 1.34 * fast + 4.35 * turn.abs() + 0.72 * (time * 0.23).sin(),
        distance * angle.cos(),
    ];
    let target = [turn * 2.0, 0.78, -3.5 - fast * 2.0];
    Shot::new(eye.map(|v| v as f32), target.map(|v| v as f32))
}

/// A tracked object as the chase camera sees it: position in track
/// coordinates (x forward, y left), yaw and box size in metres.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TrackBox {
    pub x: f32,
    pub y: f32,
    pub yaw: f32,
    pub length: f32,
    pub height: f32,
}

/// The camera locked onto a selected track (director.ts `chase`).
pub fn chase(o: &TrackBox) -> Shot {
    let distance = (7.0 + o.length).max(10.0);
    let (sin, cos) = o.yaw.sin_cos();
    Shot {
        eye: Vec3::new(-o.y - distance * sin, (o.height + 3.4).max(5.0), -o.x + distance * cos),
        target: Vec3::new(-o.y + 2.0 * sin, o.height * 0.5, -o.x - 2.0 * cos),
        focus: Vec3::new(-o.y, o.height * 0.5, -o.x),
        zoom: 1.,
    }
}

/// The ego pose relative to a roadside anchor pose (terrain.ts `relative`):
/// the anchor's heading as cos/sin and the car's offset from it in scene
/// axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Relative {
    pub c: f32,
    pub s: f32,
    pub dx: f32,
    pub dz: f32,
}

/// A pose on the ground plane: metres east and north, heading in radians
/// (the log's pose convention).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GroundPose {
    pub east: f64,
    pub north: f64,
    pub heading: f64,
}

impl Relative {
    /// `from` seen from `to` (terrain.ts `relative`).
    pub fn between(from: GroundPose, to: GroundPose) -> Relative {
        let (e, n) = (from.east - to.east, from.north - to.north);
        let (sin, cos) = to.heading.sin_cos();
        let delta = from.heading - to.heading;
        Relative {
            dx: (e * sin - n * cos) as f32,
            dz: (-e * cos - n * sin) as f32,
            c: delta.cos() as f32,
            s: delta.sin() as f32,
        }
    }
}

/// Index of the pose anchoring the current roadside pass: the first pose
/// of the 48 m stretch containing `index`, never across a pose gap.
/// `meters(i)` is the odometer of pose i (non-decreasing), `gap(i)` marks
/// a discontinuity before pose i. Uses only recorded history, so a live
/// tail and a complete drive give the same camera after a seek.
pub fn roadside_anchor(meters: impl Fn(usize) -> f64, gap: impl Fn(usize) -> bool, index: usize) -> usize {
    let start = (meters(index) / 48.0).floor() * 48.0;
    let (mut lo, mut hi) = (0usize, index);
    while lo < hi {
        let mid = (lo + hi) / 2;
        if meters(mid) < start {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    // A long wait at the lights can produce thousands of equivalent poses.
    (lo + 1..=index).rev().find(|&i| gap(i)).unwrap_or(lo)
}

/// The fixed roadside camera of the current pass (director.ts `roadside`).
pub fn roadside(rel: Relative, aspect: f32) -> Shot {
    let Relative { c, s, dx, dz } = rel;
    let side = 9.0 * (1.0 / aspect).clamp(1.0, 1.6);
    let x = dx + side * c - 30.0 * s;
    let z = dz - side * s - 30.0 * c;
    let distance = x.hypot(z);
    // Lift above the vehicle when a bend cuts across the camera site.
    let lift = ((9.0 - distance) / 8.0).clamp(0.0, 1.0);
    let y = 2.05 + 8.0 * lift * lift * (3.0 - 2.0 * lift);
    Shot {
        eye: Vec3::new(x, y, z),
        target: Vec3::new(0.0, 0.86, 0.0),
        focus: Vec3::new(0.0, 0.8, 0.0),
        zoom: (distance / (5.8 / aspect).max(9.5)).clamp(1.0, 2.7),
    }
}
