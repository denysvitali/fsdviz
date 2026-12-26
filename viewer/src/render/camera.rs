//! Cameras: the replay's eight views, OrbitControls-style input and the
//! projection. Pure math on glam types, tested natively.
//!
//! Scene frame: the recording car's rear axle sits at the origin,
//! facing -Z, +X is to its right, +Y up, metres. A track at
//! (x forward, y left) is drawn at (-y, 0, -x).
use crate::analysis::clearance::ParkView;
use glam::{Mat4, Quat, Vec2, Vec3, Vec3Swizzles};
use std::f32::consts::PI;

/// The camera views, named as in the replay's view picker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum View {
    Driver,
    Roadside,
    Director,
    Wide,
    Follow,
    Overhead,
    Orbit,
    Detail,
}

impl View {
    pub const ALL: [View; 8] = [
        View::Driver,
        View::Roadside,
        View::Director,
        View::Wide,
        View::Follow,
        View::Overhead,
        View::Orbit,
        View::Detail,
    ];

    pub fn name(self) -> &'static str {
        match self {
            View::Driver => "Driver",
            View::Roadside => "Roadside",
            View::Director => "Director",
            View::Wide => "Wide",
            View::Follow => "Follow",
            View::Overhead => "Overhead",
            View::Orbit => "Orbit",
            View::Detail => "Detail",
        }
    }

    pub fn parse(name: &str) -> Option<View> {
        View::ALL.into_iter().find(|v| v.name().eq_ignore_ascii_case(name))
    }

    /// Views whose camera follows replay time (re-aimed on every new time).
    pub fn automatic(self) -> bool {
        matches!(self, View::Director | View::Roadside)
    }
}

/// A camera placement: eye, look-at target and a lens zoom (three.js
/// `camera.zoom`: >1 narrows the field of view).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shot {
    pub eye: Vec3,
    pub target: Vec3,
    /// Vehicle centre for a close-up, distinct from the look-ahead point.
    pub focus: Vec3,
    pub zoom: f32,
}

impl Shot {
    fn new(eye: [f32; 3], target: [f32; 3]) -> Shot {
        Shot { eye: Vec3::from(eye), target: Vec3::from(target), focus: Vec3::new(0., 0.8, 0.), zoom: 1.0 }
    }
}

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

/// Perspective lens: three.js PerspectiveCamera(44°, aspect, 0.2, 740)
/// with the replay's aspect-dependent field of view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lens {
    pub aspect: f32,
    pub zoom: f32,
}

impl Lens {
    pub const NEAR: f32 = 0.2;
    pub const FAR: f32 = 740.0;

    fn base_fov(aspect: f32) -> f32 {
        (44.0 / aspect).clamp(44.0, 62.0)
    }

    fn half_width(aspect: f32) -> f32 {
        aspect * (0.5 * Self::base_fov(aspect).to_radians()).tan()
    }

    /// Vertical field of view in radians, zoom applied: portrait screens
    /// widen it to keep the road in frame (scene.ts `resize`).
    pub fn fov_y(&self) -> f32 {
        let fov = Self::base_fov(self.aspect).to_radians();
        2.0 * ((fov * 0.5).tan() / self.zoom).atan()
    }

    /// Right-handed projection with wgpu's 0..1 depth range.
    pub fn projection(&self) -> Mat4 {
        glam::camera::rh::proj::directx::perspective(self.fov_y(), self.aspect, Lens::NEAR, Lens::FAR)
    }
}

/// OrbitControls' state: a target and spherical offset (three.js
/// convention: theta around +Y from +Z, phi down from +Y), with the
/// replay's limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orbit {
    // Preset framing in camera space, so it turns with the eye.
    look_ahead: Vec3,
    focus: Vec3,
    /// Pan in units of the current radius. A symmetric pinch cancels the
    /// two pointer motions even when the spread changes between events.
    pan: Vec3,
    lens: Lens,
    fit_car: bool,
    home_radius: f32,
    min_radius: f32,
    /// How far down the eye goes.
    max_polar: f32,
    /// 0 at the closest framing, 1 at the preset. Keep this value
    /// across resizes, rotations and subject motion.
    scale: f32,
    pub theta: f32,
    pub phi: f32,
}

impl Orbit {
    pub const MAX_POLAR: f32 = PI * 0.49;
    /// The chase camera stays above the roofs around it: from any lower the
    /// road ahead disappears behind them.
    const ABOVE_ROOFS: f32 = PI * 0.44;
    /// Radians a drag over the height of the canvas turns the view, and
    /// what it turns the car's cameras. A thumb travels far on a phone.
    const TURN: f32 = 2. * PI;
    const SWING: f32 = 1.1 * PI;
    pub const MIN_DISTANCE: f32 = 4.0;
    pub const MAX_DISTANCE: f32 = 130.0;
    const EPS: f32 = 1e-6;

    /// Aims at a shot the way `camera.position.set; controls.update()` does:
    /// the result is clamped to the orbit limits.
    fn framed(shot: &Shot, view: View, aspect: f32, scale: f32) -> Self {
        let offset = shot.eye - shot.target;
        let radius = offset.length();
        let (theta, phi) = if radius == 0.0 {
            (0.0, 0.0)
        } else {
            (offset.x.atan2(offset.z), (offset.y / radius).clamp(-1.0, 1.0).acos())
        };
        let mut orbit = Orbit {
            look_ahead: Vec3::ZERO, focus: shot.focus, pan: Vec3::ZERO,
            lens: Lens { aspect, zoom: shot.zoom },
            fit_car: !matches!(view, View::Driver | View::Detail),
            home_radius: radius.clamp(Self::MIN_DISTANCE, Self::MAX_DISTANCE),
            min_radius: Self::MIN_DISTANCE, max_polar: Self::MAX_POLAR, scale, theta, phi,
        };
        orbit.refit();
        orbit.look_ahead = orbit.orientation().inverse() * (shot.target - shot.focus);
        orbit
    }

    fn refit(&mut self) {
        self.phi = self.phi.clamp(Self::EPS, self.max_polar);
        if !self.fit_car {
            return;
        }
        // Project the corners of a 5 × 2.1 m car onto each side of the
        // camera frustum. The limiting side changes as the user orbits.
        let back = self.direction();
        let right = Vec3::Y.cross(back).normalize();
        let up = back.cross(right);
        let y = 0.92 * (self.lens.fov_y() * 0.5).tan();
        let size = Vec3::new(1.05, 0.8, 2.5);
        let mut near = Self::MIN_DISTANCE;
        for axis in [right / (y * self.lens.aspect), up / y] {
            for side in [back + axis, back - axis] {
                near = near.max(side.abs().dot(size));
            }
        }
        self.min_radius = near.min(self.home_radius);
    }

    fn radius(&self) -> f32 {
        if self.scale < 1. {
            self.min_radius + self.scale * (self.home_radius - self.min_radius)
        } else {
            (self.home_radius * self.scale).min(Self::MAX_DISTANCE)
        }
    }

    fn orientation(&self) -> Quat {
        Quat::from_rotation_y(self.theta) * Quat::from_rotation_x(self.phi - PI * 0.5)
    }

    fn direction(&self) -> Vec3 {
        self.orientation() * Vec3::Z
    }

    /// Gradually give up the preset's look-ahead as we approach the car.
    /// Derive this from distance so reversing a zoom restores the framing.
    pub fn target(&self) -> Vec3 {
        let t = self.scale.min(1.);
        self.focus + self.orientation() * self.look_ahead * (t * t.sqrt()) + self.pan * self.radius()
    }

    pub fn eye(&self) -> Vec3 {
        self.target() + self.radius() * self.direction()
    }

    /// Left-drag by (dx, dy) CSS pixels on a canvas `height` pixels tall:
    /// a full canvas height turns 2π (OrbitControls, rotateSpeed 1).
    pub fn rotate(&mut self, dx: f32, dy: f32, height: f32) {
        self.turn(dx, dy, Self::TURN / height.max(1.0));
    }

    /// The same for the car's cameras, on the page and in its pane.
    pub fn swing(&mut self, dx: f32, dy: f32, height: f32) {
        self.turn(dx, dy, Self::SWING / height.max(1.0));
    }

    fn turn(&mut self, dx: f32, dy: f32, k: f32) {
        self.theta -= dx * k;
        self.phi -= dy * k;
        self.refit();
    }

    /// Wheel by `delta_y` (pixels; positive zooms out), OrbitControls'
    /// 0.95 per 100 px.
    pub fn wheel(&mut self, delta_y: f32) {
        let scale = 0.95f32.powf((delta_y * 0.01).abs());
        self.dolly(if delta_y > 0.0 { 1.0 / scale } else { scale });
    }

    /// Multiplies the distance (pinch: previous / current finger spread).
    pub fn dolly(&mut self, factor: f32) {
        if factor.is_finite() && factor > 0.0 {
            let radius = (self.radius() * factor).clamp(self.min_radius, Self::MAX_DISTANCE);
            self.scale = if radius < self.home_radius {
                (radius - self.min_radius) / (self.home_radius - self.min_radius)
            } else {
                radius / self.home_radius
            };
        }
    }

    /// Right-drag (or two-finger move) by (dx, dy) CSS pixels: moves the
    /// target in the screen plane so the ground follows the pointer.
    pub fn pan(&mut self, dx: f32, dy: f32, height: f32, fov_y: f32) {
        let forward = -self.direction();
        let right = forward.cross(Vec3::Y).normalize_or_zero();
        let up = right.cross(forward);
        let scale = 2.0 * (fov_y * 0.5).tan() / height.max(1.0);
        self.pan += (-dx * right + dy * up) * scale;
    }
}

/// What the drawn camera still lags behind the gestures. It catches up
/// smoothly, so a drag that stops or turns around never jolts the view.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Lag {
    /// Yaw, polar angle and log distance.
    orbit: Vec3,
    pan: Vec3,
    orbit_rate: Vec3,
    pan_rate: Vec3,
}

impl Lag {
    fn after(self, seconds: f32) -> Self {
        // Exact critically damped response. A new touch changes the goal
        // without jumping the velocity, even on uneven display intervals.
        // Two 45 ms stages give the same 90 ms lag under a steady drag.
        const TAU: f32 = 0.045;
        let left = (-seconds / TAU).exp();
        let step = |x: Vec3, rate: Vec3| {
            let change = (rate + x / TAU) * seconds;
            ((x + change) * left, (rate - change / TAU) * left)
        };
        let (orbit, orbit_rate) = step(self.orbit, self.orbit_rate);
        let (pan, pan_rate) = step(self.pan, self.pan_rate);
        // A few hundredths of a pixel.
        let still = orbit.length().max(pan.length()).max(TAU * orbit_rate.length().max(pan_rate.length())) < 5e-5;
        if still { Self::default() } else { Self { orbit, orbit_rate, pan, pan_rate } }
    }
}

/// The active camera: view, orbit, lens and the automatic shots.
#[derive(Clone, Debug)]
pub struct CameraRig {
    view: View,
    /// Where the gestures and shots put it. Drawn `lag` behind.
    orbit: Orbit,
    lag: Lag,
    /// When it last caught up, ms.
    caught: Option<f64>,
    /// Radians the chase camera looks into a turn, positive to the left.
    lean: f32,
    /// On a page nothing covers the bottom, as QtCar's cards do in the car.
    page: bool,
    /// Presets are relative to the car centre. Track cameras already use
    /// scene coordinates. Store the translation separately from orbit input.
    center_z: f32,
    /// Driver view uses the preset unclamped (controls disabled).
    fixed: Option<Shot>,
    /// Replay time of the last automatic shot (NaN: re-aim).
    auto_time: f64,
    /// World bearing when the replay pulled out into an overview.
    overview: Option<Overview>,
    live_aspect: Option<f32>,
    /// Visible share of the surface width, centred (1 = all of it). QtCar
    /// keeps the AP surface full width and crops it when the pane collapses.
    crop: f32,
    /// How far live Follow has eased into the park view (0…1).
    park: ParkView,
    /// What is left of the opening glide (1 high above … 0 done).
    glide: f32,
    /// Metres up from the level scene to the slope it is drawn on: what the
    /// camera looks at, and the camera.
    slope: [f32; 2],
}

#[derive(Clone, Copy, Debug)]
struct Overview {
    time: f64,
    heading: f64,
    map_rotation: Option<f64>,
    weight: f32,
    correction: f32,
}

impl CameraRig {
    pub fn new(view: View, aspect: f32) -> CameraRig {
        let shot = preset(view, aspect);
        CameraRig {
            view,
            orbit: Orbit::framed(&shot, view, aspect, 1.),
            lag: Lag::default(),
            caught: None,
            lean: 0.,
            page: false,
            center_z: 0.,
            fixed: (view == View::Driver).then_some(shot),
            auto_time: f64::NAN,
            overview: None,
            live_aspect: None,
            crop: 1.,
            park: ParkView::default(),
            glide: 0.,
            slope: [0.; 2],
        }
    }

    pub fn view(&self) -> View {
        self.view
    }

    pub fn lens(&self) -> Lens {
        self.orbit.lens
    }

    /// Frames live views for a page of their own instead of QtCar's pane.
    pub fn on_page(mut self) -> Self {
        self.page = true;
        self
    }

    /// Switches view and resets to its preset, as picking it in the UI does.
    pub fn set_view(&mut self, view: View) {
        *self = Self { center_z: self.center_z, crop: self.crop, page: self.page, ..Self::new(view, self.lens().aspect) };
    }

    pub fn crop(&self) -> f32 {
        self.crop
    }

    /// Frames live views for the centred `crop` of the surface width.
    /// Returns whether the camera moved.
    pub fn set_crop(&mut self, crop: f32) -> bool {
        let crop = if crop.is_finite() { crop.clamp(0.1, 1.) } else { 1. };
        if crop == self.crop {
            return false;
        }
        self.crop = crop;
        let Some(aspect) = self.live_aspect.take() else { return false };
        self.frame_live(aspect);
        true
    }

    /// The visible aspect, and the zoom that makes the full-surface lens
    /// show inside the crop what a lens of that aspect would show.
    fn cropped(&self, aspect: f32) -> (f32, f32) {
        let visible = aspect * self.crop;
        let half = |a: f32| (0.5 * Lens::base_fov(a).to_radians()).tan();
        (visible, half(aspect) / half(visible))
    }

    /// Live has to share the screen with QtCar. Lift the camera to
    /// separate successive rows of traffic and keep the car above the
    /// lower cards. Compensate for the lens change on wide panels.
    pub fn frame_live(&mut self, aspect: f32) {
        // Adaptive resolution rebuilds the render targets. Keep the user's
        // orbit unless the actual panel shape or camera mode changed.
        if self.live_aspect == Some(aspect) {
            return;
        }
        self.live_aspect = Some(aspect);
        if self.view == View::Orbit {
            self.orbit = self.park_preset(aspect);
            return;
        }
        self.orbit = self.live_follow(aspect);
    }

    /// Live Follow, eased towards the park view by `self.park`.
    fn live_follow(&self, full: f32) -> Orbit {
        self.follow_at(full, self.park)
    }

    fn follow_at(&self, full: f32, view: ParkView) -> Orbit {
        let (aspect, zoom) = self.cropped(full);
        let portrait = (Lens::base_fov(aspect) - 44.) / 18.;
        let mut drive = Shot::new([0., 3.72 + 0.98 * portrait, 9.85], [0., 0., -3.86]);
        drive.zoom = 0.90 + 0.20 * portrait;
        if self.page {
            // Even where the vertical FOV tops out, keep lateral room
            // for the outside front corner on a tight turn. Raise the
            // eye with the field of view to hold the horizon and bumper
            // at the same heights. The lens never follows the steering.
            let narrow = (0.48 / Lens::half_width(aspect) - 1.).clamp(0., 0.56);
            drive = Shot::new([0., 4.6 + 2.5 * portrait, 10. + portrait], [0., 0., -5.3 - 1.9 * portrait]);
            drive.eye += Vec3::new(0., 7.5, 2.) * narrow;
            drive.target.z -= 6. * narrow;
            drive.zoom = 0.94 + 0.10 * portrait - 0.46 * narrow;
        }
        // Reversing (firmware ParkAssistP2Reverse): steeply down from
        // high behind, the car in the upper part of the frame and the
        // ground it backs into below. Wide panes need more height.
        let wide = ((aspect - 0.8) / 0.8).clamp(0., 1.);
        let pan = view.forward;
        let mut park = Shot::new([0., 10.2 + 2.4 * wide - pan, 4.9], [0., 0., 1.25 - 2.6 * pan]);
        if self.page {
            // See past the bonnet during a forward correction. Sit a
            // little further back even in reverse, so changing direction
            // doesn't require a bigger swing through the pitch range.
            park.eye.y += 0.35 * portrait * pan;
            park.eye.z += (1.15 + 0.95 * pan) * portrait;
            park.target.z -= 1.35 * portrait * pan;
        }
        let t = view.lift;
        let shot = Shot {
            eye: drive.eye.lerp(park.eye, t),
            target: drive.target.lerp(park.target, t),
            focus: drive.focus.lerp(park.focus, t),
            zoom: (drive.zoom + (park.zoom - drive.zoom) * t) * zoom,
        };
        Orbit { max_polar: Orbit::ABOVE_ROOFS, ..Orbit::framed(&shot, View::Follow, full, 1.) }
    }

    /// Move the preset under the user's orbit. Both presets face forward,
    /// but have different pitches and distances. Carry the fraction of the
    /// available pitch above or below home, just as scale carries the zoom.
    /// Otherwise the first change of speed after a drag cuts to a new shot.
    pub fn frame_park(&mut self, w: ParkView) -> bool {
        let Some(aspect) = self.live_aspect.filter(|_| self.view == View::Follow && w != self.park) else { return false };
        let home = self.live_follow(aspect);
        let leaving = w.forward >= 0.999 && w.lift < self.park.lift;
        self.park = w;
        let mut next = self.live_follow(aspect);
        let offset = self.orbit.phi - home.phi;
        let limit = if offset <= 0. {
            Orbit::EPS
        } else if leaving {
            // A drag towards the horizon has already covered some or
            // all of the pitch change on departure. Only travel the
            // remainder. A still lower angle stays until release.
            self.follow_at(aspect, ParkView::default()).phi.max(self.orbit.phi)
        } else {
            home.max_polar
        };
        next.phi += offset * ((limit - next.phi) / (limit - home.phi));
        next.theta = self.orbit.theta;
        next.scale = self.orbit.scale;
        next.refit();
        self.orbit = next;
        true
    }

    fn park_preset(&self, full: f32) -> Orbit {
        // Low front three-quarter view, nose left and trunk right,
        // under QtCar's fixed Park controls. Fit narrow panes too.
        // Preserve horizontal coverage through the portrait FOV transition.
        let (aspect, zoom) = self.cropped(full);
        let distance = (5.22 / Lens::half_width(aspect)).max(9.5);
        let back = Vec3::new(-1., 0.08, -1.18).normalize();
        let target = Vec3::new(0.18, 0.75, -0.16);
        let mut shot = Shot::new((target + back * distance).into(), target.into());
        shot.zoom = 1.85 * zoom;
        Orbit::framed(&shot, View::Orbit, full, 1.)
    }

    /// Angular travel back behind the car, in radians. A drag may have
    /// wound around the car more than once.
    pub(super) fn turn_home(&self) -> f32 {
        let yaw = self.orbit.theta;
        let pitch = self.orbit.phi - self.live_follow(self.lens().aspect).phi;
        yaw.sin().atan2(yaw.cos()).hypot(pitch)
    }

    /// Returns to the live framing by `fraction` of what is left, along the
    /// shortest arc even after a drag that winds all the way around the
    /// vehicle. In Park all of it, under QtCar's fixed labels. The chase
    /// camera keeps the distance it was given.
    pub fn settle(&mut self, fraction: f32) {
        let aspect = self.lens().aspect;
        let mut home = match self.view {
            View::Orbit => self.park_preset(aspect),
            View::Follow => self.live_follow(aspect),
            _ => return,
        };
        if self.view == View::Follow {
            home.scale = self.orbit.scale;
            // During the descent frame_park already carries us to the
            // driving angle. Don't lift back to a passing park preset.
            if self.park.forward >= 0.999 && self.park.lift > 0. && self.park.lift < 1. && self.orbit.phi > home.phi {
                home.phi = self.orbit.phi.min(self.follow_at(aspect, ParkView::default()).phi);
                home.refit();
            }
        }
        if fraction >= 1. {
            self.orbit = home;
            return;
        }
        let yaw = home.theta - self.orbit.theta;
        self.orbit.theta += yaw.sin().atan2(yaw.cos()) * fraction;
        self.orbit.scale += (home.scale - self.orbit.scale) * fraction;
        self.orbit.phi += (home.phi - self.orbit.phi) * fraction;
        self.orbit.refit();
    }

    /// The orbit on its way to where the gestures put it.
    fn trailed(&self) -> Orbit {
        let mut orbit = self.orbit;
        if self.lag != Lag::default() {
            orbit.theta += self.lag.orbit.x;
            orbit.phi += self.lag.orbit.y;
            orbit.pan += self.lag.pan;
            orbit.refit();
            orbit.dolly(self.lag.orbit.z.exp());
        }
        orbit
    }

    fn drawn(&self) -> Orbit {
        let mut orbit = self.trailed();
        orbit.theta += self.lean * (1. - self.overview.map_or(0., |o| o.weight));
        orbit
    }

    /// Draws on from `old`, from where [`Self::catch_up`] moves on.
    fn trail(&mut self, old: Orbit) {
        let yaw = old.theta - self.orbit.theta;
        self.lag.orbit = Vec3::new(yaw.sin().atan2(yaw.cos()), old.phi - self.orbit.phi, (old.radius() / self.orbit.radius()).ln());
        self.lag.pan = old.pan - self.orbit.pan;
    }

    /// Applies pointer input. Returns whether the view takes any.
    pub fn gesture(&mut self, input: impl FnOnce(&mut Orbit)) -> bool {
        if self.fixed.is_some() { return false; }
        let old = self.trailed();
        input(&mut self.orbit);
        self.trail(old);
        true
    }

    /// Back to the live framing of the view, in a short glide.
    pub fn reset_live(&mut self) {
        let (old, caught, park) = (self.trailed(), self.caught, self.park);
        self.set_view(self.view);
        self.park = park;
        self.frame_live(old.lens.aspect);
        self.caught = caught;
        self.trail(old);
    }

    /// Moves the drawn camera on to `now` (ms). Returns whether it moved.
    /// Call once per frame.
    pub fn catch_up(&mut self, now: f64) -> bool {
        let seconds = self.caught.replace(now).map_or(0., |last| (now - last).clamp(0., 100.) / 1000.);
        let next = self.lag.after(seconds as f32);
        std::mem::replace(&mut self.lag, next) != next
    }

    pub fn trailing(&self) -> bool {
        self.lag != Lag::default()
    }

    /// A gesture and the camera where it ends up.
    #[cfg(test)]
    pub fn jump(&mut self, input: impl FnOnce(&mut Orbit)) {
        assert!(self.gesture(input));
        self.lag = Lag::default();
    }

    /// Looks `yaw` radians to the left of straight ahead, into a turn, on a
    /// page. Returns whether the camera moved.
    pub fn lean(&mut self, yaw: f32) -> bool {
        let yaw = if self.page && self.view == View::Follow && self.live_aspect.is_some() { yaw } else { 0. };
        std::mem::replace(&mut self.lean, yaw) != yaw
    }

    /// A resize re-aims automatic views and preserves manual framing.
    pub fn set_aspect(&mut self, aspect: f32) {
        let old = self.lens().aspect;
        if aspect.is_finite() && aspect > 0.0 && aspect != old {
            if matches!(self.view, View::Wide | View::Follow)
                && self.orbit == Orbit::framed(&preset(self.view, old), self.view, old, 1.) {
                *self = Self { center_z: self.center_z, page: self.page, ..Self::new(self.view, aspect) };
            } else {
                self.orbit.lens.aspect = aspect;
                self.orbit.refit();
                self.auto_time = f64::NAN;
            }
        }
    }

    /// Applies an automatic shot for replay `time` once per new time
    /// (Director, Roadside, or a chase lock). Returns whether the camera
    /// moved; orbit input between replay steps stays until the next one.
    pub fn aim(&mut self, time: f64, shot: impl FnOnce(&Lens) -> Option<Shot>) -> bool {
        if time == self.auto_time {
            return false;
        }
        self.auto_time = time;
        let Some(shot) = shot(&self.lens()) else { return false };
        self.orbit = Orbit::framed(&shot, self.view, self.lens().aspect, self.orbit.scale);
        true
    }

    // A heading change sweeps a whole neighbourhood across the screen
    // when zoomed out. Counter-rotate the camera, leaving the user's
    // orbit alone so zooming back in restores the original chase angle.
    pub fn overview(&mut self, time: f64, heading: Option<f64>, map_rotation: Option<f64>) -> bool {
        let previous = self.overview.map_or(0., |o| o.correction);
        let t = ((self.trailed().radius() - 30.) / 24.).clamp(0., 1.);
        let weight = t * t * (3. - 2. * t);
        self.overview = heading.filter(|h| h.is_finite() && weight > 0.).map(|heading| {
            // Integrate short arcs. Scaling the total change in heading
            // would flip the view at a half turn during a partial zoom.
            let correction = self.overview.filter(|o| (time - o.time).abs() <= 1.).map_or(0., |o| {
                // Registration can slowly rotate the map even on a
                // straight. Ignore changes of reference at gaps, first
                // lock and manual adjustments to a paused frame.
                let drift = map_rotation.zip(o.map_rotation)
                    .map(|(a, b)| crate::analysis::pose::angle(a - b))
                    .filter(|d| d.abs() <= 0.035 * (time - o.time).abs())
                    .unwrap_or(0.);
                let turn = crate::analysis::pose::angle(o.heading - heading + drift);
                let release = (weight / o.weight).min(1.);
                crate::analysis::pose::angle(f64::from(o.correction * release) + turn * f64::from(weight)) as f32
            });
            Overview { time, heading, map_rotation, weight, correction }
        });
        previous != self.overview.map_or(0., |o| o.correction)
    }

    /// The opening shot: from high behind the car down into its preset.
    /// `t` runs 0…1. Returns whether the camera moved.
    pub fn glide(&mut self, t: f32) -> bool {
        // Quintic: no jolt when the glide hands over to the chase camera.
        let t = t.clamp(0., 1.);
        let left = 1. - t * t * t * (t * (t * 6. - 15.) + 10.);
        std::mem::replace(&mut self.glide, left) != left
    }

    pub fn gliding(&self) -> bool {
        self.glide > 0.
    }

    fn centred(&self, p: Vec3) -> Vec3 {
        let point = self.overview.map_or(p, |o| Quat::from_rotation_y(o.correction) * p);
        point + Vec3::Z * self.center_z
    }

    pub fn center_z(&self) -> f32 { self.center_z }

    pub fn set_center_z(&mut self, z: f32) {
        if self.center_z != z {
            self.center_z = z;
            self.auto_time = f64::NAN;
        }
    }

    /// Follows the slope of the road, `height` at a scene (x, z), to whatever
    /// the camera looks at away from the car, and keeps the road out of the
    /// line of sight. Returns whether the camera moved.
    pub fn climb(&mut self, height: impl Fn(Vec2) -> f32) -> bool {
        /// Metres the line of sight keeps clear of the road, at the camera.
        const CLEAR: f32 = 1.5;
        let was = std::mem::take(&mut self.slope);
        if self.fixed.is_none() {
            let (eye, target) = (self.eye(), self.target());
            let away = target.xz().length();
            let share = ((away - 10.) / 20.).clamp(0., 1.);
            let share = share * share * (3. - 2. * share);
            let up = share * height(target.xz());
            let foot = target.xz() * share;
            let from = foot.extend(height(foot) + 1.).xzy();
            let to = eye + Vec3::Y * up;
            let over = (1..=8).map(|i| i as f32 / 8.).map(|t| {
                let p = from.lerp(to, t);
                (height(p.xz()) + CLEAR * t - p.y) / t
            }).fold(0., f32::max);
            self.slope = [up, up + over];
        }
        self.slope != was
    }

    pub fn eye(&self) -> Vec3 {
        self.level_eye() + Vec3::Y * self.slope[1]
    }

    fn level_eye(&self) -> Vec3 {
        let eye = self.centred(self.fixed.map_or_else(|| self.drawn().eye(), |s| s.eye));
        if !self.gliding() {
            return eye;
        }
        let target = self.level_target();
        let out = Quat::from_rotation_y(0.95 * self.glide) * (eye - target) * (1. + 2.3 * self.glide);
        target + out + Vec3::Y * 30. * self.glide * self.glide
    }

    pub fn target(&self) -> Vec3 {
        self.level_target() + Vec3::Y * self.slope[0]
    }

    fn level_target(&self) -> Vec3 {
        self.centred(self.fixed.map_or_else(|| self.drawn().target(), |s| s.target))
    }

    pub fn view_matrix(&self) -> Mat4 {
        glam::camera::rh::view::look_at_mat4(self.eye(), self.target(), Vec3::Y)
    }

    pub fn view_projection(&self) -> Mat4 {
        self.lens().projection() * self.view_matrix()
    }
}

/// Side planes of the camera frustum, normalized for a conservative
/// sphere test. Keep a margin for shadows cast by off-screen traffic.
pub struct Frustum([glam::Vec4; 4]);

impl Frustum {
    pub fn new(vp: Mat4) -> Self {
        let (x, y, w) = (vp.row(0), vp.row(1), vp.row(3));
        Self([w + x, w - x, w + y, w - y].map(|p| p / p.truncate().length()))
    }

    pub fn visible(&self, centre: Vec3, radius: f32) -> bool {
        self.0.iter().all(|p| p.dot(centre.extend(1.0)) >= -radius)
    }

    /// Test a local box without inflating it as a long vehicle turns.
    /// Each plane's projected radius includes the instance's scale.
    pub fn intersects(&self, model: Mat4, centre: Vec3, half: Vec3) -> bool {
        let at = model * centre.extend(1.);
        let axes = glam::Mat3::from_mat4(model).transpose();
        self.0.iter().all(|&p| p.dot(at) + (axes * p.truncate()).abs().dot(half) >= -0.01)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_camera_stays_above_a_crest_and_flat_roads_leave_it_alone() {
        for view in [View::Follow, View::Wide, View::Orbit] {
            let mut rig = CameraRig::new(view, 0.6);
            let level = (rig.eye(), rig.target());
            assert!(!rig.climb(|_| 0.) && (rig.eye(), rig.target()) == level);
            // The road behind the car is higher than the car.
            let hill = |p: Vec2| 0.5 * p.y;
            rig.climb(hill);
            assert!(rig.eye().y > hill(rig.eye().xz()) + 1., "{view:?}");
            rig.climb(|_| 0.);
            assert_eq!((rig.eye(), rig.target()), level);
        }
    }

    #[test]
    fn long_vehicle_only_reaches_the_view_when_turned() {
        let view = Frustum::new(Mat4::IDENTITY);
        let body = Mat4::from_translation(Vec3::X * 4.);
        let half = Vec3::new(1., 1., 2.);
        let turned = body * Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2);
        assert!(!view.intersects(body, Vec3::ZERO, half));
        assert!(!view.intersects(turned, Vec3::ZERO, half));
        assert!(view.intersects(turned * Mat4::from_scale(Vec3::new(1., 1., 1.6)), Vec3::ZERO, half));
        assert!(view.intersects(turned, -Vec3::Z, half));
    }

    #[test]
    fn keep_partly_visible_traffic() {
        let f = Frustum::new(Mat4::IDENTITY);
        assert!(f.visible(Vec3::ZERO, 0.1));
        assert!(f.visible(Vec3::X * 1.5, 0.6));
        assert!(!f.visible(-Vec3::Y * 1.5, 0.4));
    }

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).length() < 1e-3
    }

    struct Straight {
        speed: f64,
        turn_rate: f64,
    }

    impl Drive for Straight {
        fn duration(&self) -> f64 {
            100.0
        }
        fn speed(&self, t: f64) -> Option<f64> {
            (0.0..=100.0).contains(&t).then_some(self.speed)
        }
        fn heading(&self, _from: f64, t: f64) -> Option<f64> {
            Some(t * self.turn_rate)
        }
    }

    #[test]
    fn view_names_round_trip() {
        for v in View::ALL {
            assert_eq!(View::parse(v.name()), Some(v));
        }
        assert_eq!(View::parse("overhead"), Some(View::Overhead));
        assert_eq!(View::parse("nope"), None);
    }

    #[test]
    fn glides_from_above_into_the_untouched_preset() {
        let mut rig = CameraRig::new(View::Follow, 1.6);
        rig.frame_live(1.6);
        let home = (rig.eye(), rig.target());
        assert!(rig.glide(0.));
        let mut last = rig.eye();
        assert!(last.y > 30. && rig.target() == home.1);
        for i in 1..=200 {
            assert!(rig.glide(i as f32 / 200.) || i > 195);
            let eye = rig.eye();
            assert!(eye.y <= last.y + 1e-4 && (eye - last).length() < 1.2);
            last = eye;
        }
        assert_eq!((rig.eye(), rig.target()), home);
        assert!(!rig.glide(1.));
        // Picking a view ends it.
        rig.glide(0.3);
        rig.set_view(View::Wide);
        assert_eq!(rig.eye(), CameraRig::new(View::Wide, 1.6).eye());
    }

    #[test]
    fn wide_reframes_on_rotation_until_the_user_moves_it() {
        let mut rig = CameraRig::new(View::Wide, 1.6);
        rig.set_aspect(0.65);
        let portrait = CameraRig::new(View::Wide, 0.65);
        assert_eq!(rig.view_projection(), portrait.view_projection());
        rig.jump(|o| o.rotate(70., 0., 500.));
        let eye = rig.eye();
        rig.set_aspect(1.6);
        assert_eq!(rig.eye(), eye);
    }

    #[test]
    fn camera_presets() {
        for aspect in [0.65, 1.6, 2.1] {
            let camera = CameraRig::new(View::Wide, aspect);
            let screen = |z| (1.0 - camera.view_projection().project_point3(Vec3::new(0., 0., z)).y) * 0.5;
            assert!((0.64..0.78).contains(&screen(0.0)));
            assert!(screen(2.5) < 0.86);
            assert!(screen(-40.0) > 0.26);
            assert!(screen(0.0) - screen(-40.0) > 0.21);
            if aspect >= 1.35 {
                assert!((0.29..0.34).contains(&screen(-500.)));
                let roof = camera.view_projection().project_point3(Vec3::new(0., 1.42, 0.));
                assert!((0.58..0.64).contains(&((1. - roof.y) * 0.5)));
            }
        }
        let driver = preset(View::Driver, 1.6);
        assert_eq!(driver.zoom, 0.77);
        assert_eq!(preset(View::Follow, 1.6).target.z, -5.4);
        let portrait = CameraRig::new(View::Follow, 0.69);
        let rear = portrait.view_projection().project_point3(Vec3::new(0., 0., 2.4));
        assert!((0.65..0.76).contains(&((1. - rear.y) * 0.5)));
        // Portrait screens back the detail camera off.
        assert!(close(preset(View::Detail, 0.5).eye, Vec3::new(8.2, 3.3, -9.7)));
        assert_eq!(preset(View::Detail, 2.0).eye, Vec3::new(4.1, 1.65, -4.85));
    }

    #[test]
    fn park_frames_the_car_under_the_controls_and_keeps_drag_across_scaling() {
        let aspect = 1920. / 1100.;
        let mut rig = CameraRig::new(View::Orbit, aspect);
        rig.frame_live(aspect);
        // Normalized leader endpoints measured on the full-width QtCar
        // pane. Allow space between each line and the bodywork.
        let check_labels = |rig: &CameraRig| {
            for (point, x, y) in [
                (Vec3::new(0., 0.77, -2.), 0.323, 0.479), // frunk
                (Vec3::new(0., 1.44, 0.), 0.530, 0.325), // roof lock
                (Vec3::new(0., 1., 2.), 0.682, 0.400), // trunk
            ] {
                let p = rig.view_projection().project_point3(point);
                assert!(((1. + p.x) * 0.5 - x).abs() < 0.02);
                assert!(((1. - p.y) * 0.5 - y).abs() < 0.05);
            }
        };
        check_labels(&rig);
        // A rear three-quarter shot also puts the nose on the left.
        // Check the driver's front wheel is closer and the lens is low.
        let initial = rig.eye();
        assert!(initial.x < -5. && initial.z < -6.);
        assert!((1.1..1.5).contains(&initial.y));
        rig.jump(|o| o.rotate(100., 20., 1100.));
        let turned = rig.eye();
        assert_ne!(initial, turned);
        rig.frame_live(aspect);
        assert_eq!(turned, rig.eye());
        rig.settle(0.5);
        assert!(rig.eye().distance(initial) < turned.distance(initial));
        rig.settle(1.);
        check_labels(&rig);
        rig.set_view(View::Follow);
        rig.frame_live(aspect);
        let mut driving = CameraRig::new(View::Follow, aspect);
        driving.frame_live(aspect);
        assert_eq!(rig.view_projection(), driving.view_projection());
    }

    #[test]
    fn reversing_looks_down_on_the_car_and_the_ground_behind_it() {
        for aspect in [0.55, 0.85, 1.25, 1.9] {
            let mut rig = CameraRig::new(View::Follow, aspect);
            rig.frame_live(aspect);
            let drive = rig.eye();
            let reverse = ParkView { lift: 1., forward: 0. };
            assert!(rig.frame_park(reverse) && !rig.frame_park(reverse));
            let vp = rig.view_projection();
            // Nose to 2.5 m behind the bumper, mirrors included, on screen.
            for x in [-1.1, 1.1] {
                for z in [-2.4, 2.4 + 2.5] {
                    let p = vp.project_point3(Vec3::new(x, 0., z));
                    assert!(p.x.abs() < 0.95 && p.y.abs() < 0.95, "{aspect}: {z} {p}");
                }
            }
            // Steep: the eye sits well above its distance behind the target.
            let offset = rig.eye() - rig.target();
            assert!(offset.y > 2.0 * offset.z.abs(), "{aspect}: {offset}");
            // Only the return after release takes back a dragged angle.
            rig.jump(|o| o.rotate(40., 0., 800.));
            let turned = rig.eye();
            rig.frame_park(reverse);
            assert_eq!(rig.eye(), turned);
            rig.frame_park(ParkView::default());
            assert!(rig.eye().x.abs() > 1.);
            rig.settle(1.);
            assert!(rig.eye().distance(drive) < 1e-4);
        }
    }

    #[test]
    fn parking_transition_keeps_a_drag_and_zoom_until_release() {
        let mut rig = CameraRig::new(View::Follow, 0.66).on_page();
        rig.frame_live(0.66);
        rig.frame_park(ParkView { lift: 1., forward: 1. });
        rig.jump(|o| { o.swing(45., -75., 640.); o.dolly(1.4); });
        let (yaw, scale) = (rig.orbit.theta, rig.orbit.scale);
        let mut last = rig.eye();
        for i in 1..=120 {
            rig.frame_park(ParkView { lift: 1. - i as f32 / 120., forward: 1. });
            assert_eq!((rig.orbit.theta, rig.orbit.scale), (yaw, scale));
            assert!(rig.eye().distance(last) < 0.15);
            last = rig.eye();
        }
        rig.settle(1.);
        assert_eq!((rig.orbit.theta, rig.orbit.scale), (0., scale));
    }

    #[test]
    fn forward_correction_frames_the_rear_and_three_metres_ahead() {
        for aspect in [0.55, 0.85, 1.25, 1.9] {
            let mut rig = CameraRig::new(View::Follow, aspect);
            rig.frame_live(aspect);
            rig.frame_park(ParkView { lift: 1., forward: 1. });
            for z in [-5.4, 2.4] {
                let p = rig.view_projection().project_point3(Vec3::new(1.1, 0., z));
                assert!(p.x.abs() < 0.95 && p.y.abs() < 0.95, "{aspect}: {z} {p}");
            }
        }
    }

    #[test]
    fn portrait_replay_leaves_room_for_cross_traffic_and_the_manoeuvre() {
        let mut rig = CameraRig::new(View::Follow, 0.66).on_page();
        rig.frame_live(0.66);
        let project = |r: &CameraRig, x, z| r.view_projection().project_point3(Vec3::new(x, 0., z));
        for lift in [0., 0.25, 0.5, 0.75, 1.] {
            rig.frame_park(ParkView { lift, forward: 1. });
            assert!(project(&rig, 4.5, 0.).x < 1.);
            assert!(project(&rig, 5.8, -5.).x < 1.);
            assert!(project(&rig, 1.1, 2.4).y > -0.7);
        }
        assert!(project(&rig, 0., -15.).y < 0.8);
        rig.frame_park(ParkView { lift: 1., forward: 0. });
        assert!(project(&rig, 1.1, 4.9).y > -0.95);
        assert!(project(&rig, 1.1, -2.4).y < 0.85);
    }

    #[test]
    fn a_turning_bumper_fits_inside_the_portrait_view_without_panning() {
        for aspect in [0.5, 0.55, 0.6, 0.66, 0.72, 0.8, 0.9, 1.] {
            let mut rig = CameraRig::new(View::Follow, aspect).on_page();
            rig.frame_live(aspect);
            let vp = rig.view_projection();
            for x in [-7.5, 7.5] {
                // Include a steep uphill bend. A corner on higher
                // ground projects closer to the edge of the screen.
                for y in [0.05, 1.56] {
                    let point = vp.project_point3(Vec3::new(x, y, -6.));
                    assert!(point.x.abs() < 0.96, "{aspect} {point:?}");
                }
            }
            let side = vp.project_point3(Vec3::new(1., 0.8, 0.));
            assert!(side.x > 0.16, "car too small at {aspect}");
        }
    }

    #[test]
    fn a_cropped_wide_surface_shows_the_narrow_pane_framing() {
        // QtCar shows the middle 740 px of the 1920 px AP surface when
        // the pane collapses. That middle must match a real 740 px pane.
        let (wide, narrow) = (1920. / 1100., 740. / 1100.);
        for view in [View::Orbit, View::Follow] {
            let mut pane = CameraRig::new(view, narrow);
            pane.frame_live(narrow);
            let mut rig = CameraRig::new(view, wide);
            rig.frame_live(wide);
            let expanded = rig.view_projection();
            assert!(rig.set_crop(740. / 1920.));
            assert!(!rig.set_crop(740. / 1920.));
            rig.set_view(View::Follow);
            rig.set_view(view);
            rig.frame_live(wide);
            for point in [Vec3::new(0., 0.77, -2.), Vec3::new(1., 1.44, 0.), Vec3::new(-1., 0.3, 2.4), Vec3::new(3., 0., -20.)] {
                let a = pane.view_projection().project_point3(point);
                let b = rig.view_projection().project_point3(point);
                assert!((a.x * 740. / 1920. - b.x).abs() < 1e-3 && (a.y - b.y).abs() < 1e-3, "{view:?} {point}: {a} {b}");
            }
            assert!(rig.set_crop(1.));
            assert_eq!(rig.view_projection(), expanded);
        }
    }

    #[test]
    fn narrow_studio_fills_the_pane_without_clipping_the_body() {
        for aspect in [0.5, 740. / 1100., 0.85, 1.] {
            let mut rig = CameraRig::new(View::Orbit, aspect);
            rig.frame_live(aspect);
            let vp = rig.view_projection();
            let mut bounds = (1_f32, -1_f32);
            for x in [-1., 1.] {
                for z in [-2.4, 2.4] {
                    let p = vp.project_point3(Vec3::new(x, 0.75, z));
                    bounds = (bounds.0.min(p.x), bounds.1.max(p.x));
                }
            }
            assert!(bounds.0 > -1. && bounds.1 < 1. && bounds.1 - bounds.0 > 1.3, "{aspect}: {bounds:?}");
        }
    }

    #[test]
    fn live_framing_keeps_traffic_and_car_clear_of_screen_edges() {
        let mut rig = CameraRig::new(View::Follow, 1.);
        for aspect in [740. / 1100., 0.85, 1., 1920. / 1100.] {
            rig.frame_live(aspect);
            let vp = rig.view_projection();
            let y = |z| (1. - vp.project_point3(Vec3::Z * z).y) * 0.5;
            assert!((0.65..0.73).contains(&y(2.4)));
            assert!((0.22..0.31).contains(&y(-80.)));
            assert!(y(-6.) - y(-30.) > 0.13);
            assert!(vp.project_point3(Vec3::new(4.55, 0., -3.)).x < 1.);
        }
    }

    /// On a phone's page most of the picture is the road ahead.
    #[test]
    fn a_page_shows_little_behind_the_car_and_spreads_the_road_ahead() {
        for aspect in [0.55, 432. / 640., 1., 1.78] {
            let (mut rig, mut pane) = (CameraRig::new(View::Follow, aspect).on_page(), CameraRig::new(View::Follow, aspect));
            for rig in [&mut rig, &mut pane] {
                rig.set_center_z(-1.42);
                rig.frame_live(aspect);
            }
            let y = |rig: &CameraRig, z: f32| (1. - rig.view_projection().project_point3(Vec3::new(0., 0., -1.42 + z)).y) * 0.5;
            assert!((0.77..0.84).contains(&y(&rig, 2.4)), "{aspect}: {}", y(&rig, 2.4));
            assert!((0.12..0.2).contains(&y(&rig, -400.)), "{aspect}: {}", y(&rig, -400.));
            let ahead = |rig: &CameraRig| y(rig, -20.) - y(rig, -80.);
            assert!(ahead(&rig) > 1.2 * ahead(&pane), "{aspect}: {} {}", ahead(&rig), ahead(&pane));
        }
    }

    #[test]
    fn a_touch_starts_gently_and_catches_up_at_the_same_time_on_fast_displays() {
        let sample = |hz: i32| {
            let mut rig = CameraRig::new(View::Follow, 0.7).on_page();
            rig.frame_live(0.7);
            rig.catch_up(0.);
            let start = rig.eye();
            rig.gesture(|o| o.swing(115., 32., 640.));
            let distance = start.distance(rig.orbit.eye());
            let mut previous = start;
            for i in 1..=hz / 10 {
                rig.catch_up(f64::from(i) * 1000. / f64::from(hz));
                if i == 1 { assert!(previous.distance(rig.eye()) < 0.07 * distance); }
                previous = rig.eye();
            }
            assert!(previous.distance(start) > 0.6 * distance);
            previous
        };
        assert!(sample(60).distance(sample(120)) < 1e-4);
    }

    #[test]
    fn a_drag_eases_and_never_drops_below_the_roofs() {
        let mut rig = CameraRig::new(View::Follow, 0.7).on_page();
        rig.frame_live(0.7);
        rig.catch_up(0.);
        // Back and forth, a move every other frame.
        let (mut eyes, mut now) = (vec![rig.eye()], 0.);
        for i in 0..40 {
            if i % 2 == 0 { rig.gesture(|o| o.swing(if i < 20 { 24. } else { -36. }, -30., 640.)); }
            now += 16.7;
            assert!(rig.catch_up(now));
            eyes.push(rig.eye());
        }
        let moves: Vec<_> = eyes.windows(2).map(|w| w[1] - w[0]).collect();
        let jolt = moves.windows(2).map(|w| (w[1] - w[0]).length()).fold(0., f32::max);
        let most = moves.iter().map(|m| m.length()).fold(0., f32::max);
        assert!(jolt < 0.45 * most, "{jolt} {most}");
        // Above a van beside it, however far down the finger goes.
        assert!(eyes.iter().all(|e| e.y > 2.3), "{:?}", eyes.iter().map(|e| e.y).fold(9., f32::min));
        // Let go of, it comes to rest where the finger left it.
        let end = rig.orbit.eye();
        for _ in 0..90 { now += 16.7; rig.catch_up(now); }
        assert!(!rig.trailing() && rig.eye() == end && !rig.catch_up(now + 16.7));
        // A reset glides back the short way instead of cutting.
        rig.reset_live();
        assert!(rig.trailing() && close(rig.eye(), end));
        for _ in 0..90 { now += 16.7; rig.catch_up(now); }
        assert!(close(rig.eye(), eyes[0]));
    }

    #[test]
    fn the_chase_camera_looks_into_turns_on_a_page_only() {
        let mut rig = CameraRig::new(View::Follow, 0.7);
        rig.frame_live(0.7);
        assert!(!rig.lean(0.1));
        let mut rig = rig.on_page();
        assert!(rig.lean(0.1) && !rig.lean(0.1));
        // To the left, with the car where it was.
        let ahead = rig.view_projection().project_point3(Vec3::new(0., 0., -40.));
        let car = rig.view_projection().project_point3(Vec3::new(0., 0.8, 0.));
        assert!(ahead.x > 0.1 && car.x.abs() < 1e-4, "{ahead} {car}");
        rig.set_view(View::Wide);
        assert!(!rig.lean(0.1));
    }

    #[test]
    fn dragging_keeps_body_centre_fixed_on_screen() {
        let mut rig = CameraRig::new(View::Follow, 0.67);
        rig.set_center_z(-1.42);
        let centre = Vec3::new(0., 0.8, -1.42);
        for live in [false, true] {
            if live { rig.frame_live(0.67); }
            let before = rig.view_projection().project_point3(centre);
            for (dx, dy) in [(150., 0.), (0., 65.), (300., -40.)] {
                rig.jump(|o| o.rotate(dx, dy, 600.));
                assert!(close(rig.view_projection().project_point3(centre), before));
            }
        }
    }

    #[test]
    fn axle_placement_preserves_zoom_and_resize_and_leaves_track_coordinates_alone() {
        let mut rig = CameraRig::new(View::Wide, 0.66);
        let offset = Vec3::Z * -1.42;
        rig.set_center_z(offset.z);
        rig.set_aspect(1.6);
        for view in [View::Wide, View::Follow, View::Detail, View::Driver] {
            rig.set_view(view);
            let base = CameraRig::new(view, 1.6);
            assert!(close(rig.eye(), base.eye() + offset));
            assert!(close(rig.target(), base.target() + offset));
        }
        rig.set_view(View::Wide);
        rig.jump(|o| o.dolly(0.01));
        assert!(close(rig.target(), offset + Vec3::Y * 0.8));
        rig.set_center_z(0.);
        let target = chase(&TrackBox { x: 15., y: 4., height: 1.6, ..Default::default() });
        rig.aim(0.5, |_| Some(target));
        assert!(close(rig.target(), target.focus));
    }

    #[test]
    fn orbit_reproduces_presets_within_limits() {
        for v in View::ALL {
            let shot = preset(v, 1.6);
            let orbit = Orbit::framed(&shot, v, 1.6, 1.);
            assert!(close(orbit.eye(), shot.eye), "{v:?}: {:?} vs {:?}", orbit.eye(), shot.eye);
        }
    }

    fn assert_car_in_frame(rig: &CameraRig) {
        let vp = rig.view_projection();
        for x in [-1.05, 1.05] {
            for y in [0., 1.6] {
                for z in [-2.5, 2.5] {
                    let p = vp.project_point3(Vec3::new(x, y, z));
                    assert!(p.x.abs().max(p.y.abs()) <= 0.921, "{rig:?} {p:?}");
                }
            }
        }
    }

    #[test]
    fn wide_replay_holds_bearing_across_north_and_releases_it_on_zoom_or_seek() {
        let mut rig = CameraRig::new(View::Follow, 0.5);
        let home = rig.eye();
        rig.jump(|o| o.dolly(5.));
        let wide = rig.eye();
        rig.overview(0., Some(3.1), None);
        assert!(rig.overview(0.2, Some(-3.1), None));
        let turned = Quat::from_rotation_y(-6.2) * rig.eye();
        assert!(wide.distance(turned) < 0.0001);
        assert!(!rig.overview(0.2, Some(-3.1), None));
        assert!(rig.overview(8., Some(1.), None));
        assert!(wide.distance(rig.eye()) < 0.0001);
        rig.overview(8.1, Some(1.2), None);
        rig.jump(|o| o.dolly(0.2));
        rig.overview(8.1, Some(1.2), None);
        assert!(home.distance(rig.eye()) < 0.0001);
    }

    #[test]
    fn overview_holds_geographic_bearing_through_small_changes_of_registration() {
        let mut rig = CameraRig::new(View::Overhead, 0.5);
        let eye = rig.eye();
        rig.overview(0., Some(1.), Some(0.));
        rig.overview(0.5, Some(1.1), Some(0.01));
        assert!(eye.distance(Quat::from_rotation_y(0.09) * rig.eye()) < 1e-4);
        assert!(!rig.overview(0.5, Some(1.1), Some(0.02)));
        assert!(!rig.overview(0.6, Some(1.1), None));
        assert!(!rig.overview(0.7, Some(1.1), Some(-0.6)));
    }

    #[test]
    fn intermediate_zoom_does_not_flip_at_a_half_turn() {
        let mut rig = CameraRig::new(View::Follow, 0.5);
        let factor = 42. / rig.orbit.radius();
        rig.jump(|o| o.dolly(factor));
        for i in 0..=80 {
            let previous = rig.eye();
            rig.overview(f64::from(i) / 10., Some(f64::from(i) / 20.), None);
            assert!(previous.distance(rig.eye()) < 1.2);
        }
    }

    #[test]
    fn zoom_brings_the_car_into_focus_and_reverses_without_drift() {
        for aspect in [0.5, 0.75, 1.0, 1.6, 2.1] {
            for view in [View::Wide, View::Follow, View::Overhead, View::Orbit] {
                let mut rig = CameraRig::new(view, aspect);
                let (eye, target) = (rig.eye(), rig.target());
                for _ in 0..6 {
                    rig.jump(|o| o.wheel(-100.));
                }
                assert!(rig.target().z.abs() < target.z.abs());
                for _ in 0..6 {
                    rig.jump(|o| o.wheel(100.));
                }
                assert!(close(rig.eye(), eye) && close(rig.target(), target));
                rig.jump(|o| o.dolly(0.01));
                assert!(close(rig.target(), Vec3::new(0., 0.8, 0.)));
                assert_car_in_frame(&rig);
                rig.set_aspect(0.5);
                assert_car_in_frame(&rig);
                rig.jump(|o| o.rotate(150., 0., 600.));
                assert_car_in_frame(&rig);
            }
        }
    }

    #[test]
    fn pinch_does_not_pan_and_chase_keeps_zoom_on_the_selected_track() {
        let mut rig = CameraRig::new(View::Wide, 1.6);
        let track = |x| chase(&TrackBox { x, y: -4., height: 1.4, length: 4.7, yaw: 0.4 });
        rig.aim(1., |_| Some(track(30.)));
        let lens = rig.lens();
        for dx in [-60., 60.] {
            rig.jump(|orbit| {
                orbit.dolly(0.25);
                orbit.pan(dx, 0., 600., lens.fov_y());
            });
        }
        assert!(close(rig.target(), Vec3::new(4., 0.7, -30.)));
        rig.aim(2., |_| Some(track(34.)));
        assert!(close(rig.target(), Vec3::new(4., 0.7, -34.)));
        rig.set_view(View::Wide);
        assert!(close(rig.target(), preset(View::Wide, 1.6).target));
    }

    #[test]
    fn orbit_clamps_polar_and_distance() {
        let mut orbit = CameraRig::new(View::Orbit, 1.6).orbit;
        orbit.rotate(0.0, -10_000.0, 800.0);
        assert!(orbit.phi <= Orbit::MAX_POLAR + 1e-6);
        assert!(orbit.eye().y >= orbit.target().y);
        orbit.rotate(0.0, 10_000.0, 800.0);
        assert!(orbit.phi > 0.0);
        for _ in 0..200 {
            orbit.wheel(500.0);
        }
        assert!((orbit.radius() - Orbit::MAX_DISTANCE).abs() < 1e-3);
        for _ in 0..200 {
            orbit.wheel(-500.0);
        }
        assert!((orbit.radius() - orbit.min_radius).abs() < 1e-3);
        // Below the ground is clamped to just above the horizon.
        let low = Orbit::framed(&Shot::new([0.0, -5.0, 10.0], [0.0, 0.0, 0.0]), View::Orbit, 1.6, 1.);
        assert!((low.phi - Orbit::MAX_POLAR).abs() < 1e-6);
    }

    #[test]
    fn drag_right_turns_like_orbit_controls() {
        let mut orbit = CameraRig::new(View::Wide, 1.6).orbit;
        let before = orbit.theta;
        orbit.rotate(100.0, 0.0, 800.0);
        assert!((before - orbit.theta - 2.0 * PI * 100.0 / 800.0).abs() < 1e-5);
        // One wheel notch out is 1/0.95 farther.
        let r = orbit.radius();
        orbit.wheel(100.0);
        assert!((orbit.radius() - r / 0.95).abs() < 1e-3);
    }

    #[test]
    fn pan_moves_target_in_screen_plane() {
        let mut orbit = CameraRig::new(View::Overhead, 1.0).orbit;
        let t = orbit.target();
        orbit.pan(100.0, 0.0, 800.0, 0.8);
        // Looking straight down from the north-facing preset: drag right
        // moves the target left (-X), height unchanged.
        assert!(orbit.target().x < t.x);
        assert!((orbit.target().y - t.y).abs() < 1e-4);
    }

    #[test]
    fn lens_widens_on_portrait() {
        let land = Lens { aspect: 1.6, zoom: 1.0 };
        assert!((land.fov_y() - 44f32.to_radians()).abs() < 1e-5);
        let portrait = Lens { aspect: 0.5, zoom: 1.0 };
        assert!((portrait.fov_y() - 62f32.to_radians()).abs() < 1e-5);
        let zoomed = Lens { aspect: 1.6, zoom: 0.77 };
        assert!(zoomed.fov_y() > land.fov_y());
        // A point straight ahead projects to the centre, near plane to depth 0.
        let p = land.projection() * glam::Vec4::new(0.0, 0.0, -Lens::NEAR, 1.0);
        assert!((p.z / p.w).abs() < 1e-5);
    }

    #[test]
    fn director_matches_typescript() {
        // Reference values from director.ts with speed 50 km/h, no turn,
        // aspect 1.6 at t = 10 s.
        let drive = Straight { speed: 50.0, turn_rate: 0.0 };
        let shot = director(&drive, 10.0, 1.6);
        let fast = 50.0 / 85.0;
        let sweep = 0.58 * (10.0f64 * 0.152).sin() + 0.2 * (10.0f64 * 0.057).sin();
        let angle = (sweep * (1.0 - fast * 0.26)).clamp(-1.02, 1.02);
        let distance = 11.8 - 3.6 * fast;
        assert!((f64::from(shot.eye.x) - distance * angle.sin()).abs() < 1e-4);
        assert!((f64::from(shot.eye.z) - distance * angle.cos()).abs() < 1e-4);
        let y = 3.5 - 1.34 * fast + 0.72 * (10.0f64 * 0.23).sin();
        assert!((f64::from(shot.eye.y) - y).abs() < 1e-4);
        assert!((f64::from(shot.target.z) - (-3.5 - fast * 2.0)).abs() < 1e-5);
    }

    #[test]
    fn director_never_queries_future_motion() {
        struct Live;
        impl Drive for Live {
            fn duration(&self) -> f64 { 100.0 }
            fn speed(&self, t: f64) -> Option<f64> {
                assert!(t <= 10.0);
                Some(50.0)
            }
            fn heading(&self, from: f64, t: f64) -> Option<f64> {
                assert!(from <= t && t <= 10.0);
                Some(t * 0.2)
            }
        }
        director(&Live, 10.0, 1.6);
    }

    #[test]
    fn director_leans_into_turns() {
        // Heading increasing = turning left in track yaw: camera swings right
        // of the sweep and lifts.
        let straight = director(&Straight { speed: 30.0, turn_rate: 0.0 }, 20.0, 1.6);
        let left = director(&Straight { speed: 30.0, turn_rate: 0.3 }, 20.0, 1.6);
        assert!(left.eye.x > straight.eye.x);
        assert!(left.eye.y > straight.eye.y);
        assert!(left.target.x < 0.0);
    }

    #[test]
    fn chase_sits_behind_the_track() {
        let shot = chase(&TrackBox { x: 20.0, y: 0.0, yaw: 0.0, length: 4.5, height: 1.5 });
        assert!(close(shot.eye, Vec3::new(0.0, 5.0, -20.0 + 11.5)));
        assert!(close(shot.target, Vec3::new(0.0, 0.75, -22.0)));
    }

    #[test]
    fn roadside_anchor_and_shot() {
        let meters = |i: usize| i as f64 * 2.0;
        // Pose 30 is at 60 m: its pass starts at 48 m, pose 24.
        assert_eq!(roadside_anchor(meters, |_| false, 30), 24);
        // A gap at pose 27 starts the pass there instead.
        assert_eq!(roadside_anchor(meters, |i| i == 27, 30), 27);
        // An anchor 10 m behind on a straight road sits 10 m down +Z.
        let (h, d) = (0.7f64, 10.0);
        let car = GroundPose { east: 100.0, north: 50.0, heading: h };
        let anchor = GroundPose { east: 100.0 - d * h.cos(), north: 50.0 - d * h.sin(), heading: h };
        let rel = Relative::between(anchor, car);
        assert!(rel.dx.abs() < 1e-4 && (rel.dz - 10.0).abs() < 1e-4 && (rel.c - 1.0).abs() < 1e-6);
        let shot = roadside(Relative { c: 1.0, s: 0.0, dx: 0.0, dz: 0.0 }, 1.6);
        assert!(close(shot.eye, Vec3::new(9.0, 2.05, -30.0)));
        assert!(shot.zoom > 1.0 && shot.zoom <= 2.7);
    }

    #[test]
    fn rig_aims_once_per_time_and_keeps_driver_fixed() {
        let mut rig = CameraRig::new(View::Driver, 1.6);
        assert!(!rig.gesture(|orbit| orbit.dolly(2.)));
        assert!(close(rig.eye(), Vec3::new(-0.34, 1.42, -0.32)));
        assert_eq!(rig.lens().zoom, 0.77);
        rig.set_view(View::Director);
        let drive = Straight { speed: 40.0, turn_rate: 0.0 };
        assert!(rig.aim(5.0, |lens| Some(director(&drive, 5.0, lens.aspect))));
        assert!(!rig.aim(5.0, |_| unreachable!()));
        let eye = rig.eye();
        rig.jump(|o| o.rotate(50.0, 0.0, 800.0));
        assert!(!close(rig.eye(), eye));
        assert!(rig.aim(5.1, |lens| Some(director(&drive, 5.1, lens.aspect))));
        rig.set_aspect(0.8);
        assert!(rig.aim(5.1, |lens| Some(director(&drive, 5.1, lens.aspect))));
        let vp = rig.view_projection();
        assert!(vp.is_finite());
    }
}
