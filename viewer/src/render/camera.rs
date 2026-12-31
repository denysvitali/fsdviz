//! Cameras: the replay's views, OrbitControls-style input and the
//! projection. Pure math on glam types, tested natively.
//!
//! Scene frame: the recording car's rear axle sits at the origin,
//! facing -Z, +X is to its right, +Y up, metres. A track at
//! (x forward, y left) is drawn at (-y, 0, -x).
use crate::analysis::clearance::ParkView;
use glam::{Mat4, Quat, Vec2, Vec3, Vec3Swizzles};
use junction::JunctionView;
use shots::preset;
use std::f32::consts::PI;

pub mod junction;
pub mod shots;

/// The camera views, named as in the replay's view picker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum View {
    Driver,
    Roadside,
    Director,
    Wide,
    Follow,
    Chase,
    Overhead,
    Orbit,
    Detail,
}

impl View {
    pub const ALL: [View; 9] = [
        View::Driver,
        View::Roadside,
        View::Director,
        View::Wide,
        View::Follow,
        View::Chase,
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
            View::Chase => "Chase",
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
    /// To the hills around the map (render/world.rs).
    pub const HILLS: f32 = 30_000.0;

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
        self.reaching(Lens::FAR)
    }

    fn reaching(&self, far: f32) -> Mat4 {
        glam::camera::rh::proj::directx::perspective(self.fov_y(), self.aspect, Lens::NEAR, far)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Framing {
    Standard,
    Park,
    Explore,
}

/// OrbitControls' state: a target and spherical offset (three.js
/// convention: theta around +Y from +Z, phi down from +Y), with the
/// replay's limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orbit {
    // Preset framing in camera space, so it turns with the eye.
    look_ahead: Vec3,
    focus: Vec3,
    framing: Framing,
    /// Ground metres in Explore, otherwise units of the current radius. A symmetric pinch cancels the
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
    pub const MAX_DISTANCE: f32 = 260.0;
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
            framing: Framing::Standard, look_ahead: Vec3::ZERO, focus: shot.focus, pan: Vec3::ZERO,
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
        if self.framing == Framing::Explore {
            return self.focus + self.pan;
        }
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
        if self.framing == Framing::Explore {
            // Keep the target inside nearby scenery, which loads around the car.
            let metres = 2. * self.radius() * (0.5 * self.lens.fov_y()).tan() / height.max(1.);
            self.pan = (self.pan + Vec3::new(-dx, 0., -dy / self.phi.cos()) * metres).clamp_length_max(180.);
        } else {
            self.turn(dx, dy, Self::SWING / height.max(1.0));
        }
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
    charging: bool,
    /// How far live Follow has eased into the park view (0…1).
    park: ParkView,
    /// How far it pulls out for a junction, less what the user's zoom does.
    junction: JunctionView,
    /// What is left of the opening glide (1 high above … 0 done).
    glide: f32,
    /// Nothing farther is drawn.
    far: f32,
    /// Adjustments for the road and ceiling to the target and eye.
    slope: [Vec3; 2],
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
            charging: false,
            park: ParkView::default(),
            junction: JunctionView::default(),
            glide: 0.,
            far: Lens::FAR,
            slope: [Vec3::ZERO; 2],
        }
    }

    pub fn view(&self) -> View {
        self.view
    }

    pub fn charging(&self) -> bool { self.charging }

    pub fn exploring(&self) -> bool {
        self.orbit.framing == Framing::Explore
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
        *self = Self { center_z: self.center_z, crop: self.crop, page: self.page, far: self.far, ..Self::new(view, self.lens().aspect) };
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
        if self.exploring() {
            self.orbit.lens = Lens { aspect, zoom: self.cropped(aspect).1 };
            self.orbit.refit();
            return;
        }
        if self.view == View::Orbit {
            self.orbit = self.park_preset(aspect);
            return;
        }
        self.orbit = self.live_follow(aspect);
    }

    /// Live Follow, eased towards the park view by `self.park` and out for a
    /// junction by `self.junction`.
    fn live_follow(&self, full: f32) -> Orbit {
        self.follow_at(full, self.park, self.junction)
    }

    fn follow_at(&self, full: f32, view: ParkView, junction: JunctionView) -> Orbit {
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
        let out = junction.pull * (1. - view.lift);
        if out > 0. {
            // Back and up around what it looks at, evenly in the logarithm
            // of the distance as with a pinch.
            let back = drive.eye - drive.target;
            let (near, pitch) = (back.length(), (back.y / back.length()).asin());
            let far = near * (Self::farthest(aspect, drive.zoom) / near).max(1.).powf(out);
            let pitch = pitch + (Self::STEEP - pitch) * out;
            // Never so far from the car that it leaves the middle of the
            // picture: `SHARE` of the way to the edges.
            const SHARE: f32 = 0.6;
            let (sin, cos) = pitch.sin_cos();
            let slope = SHARE * (0.5 * Lens::base_fov(aspect).to_radians()).tan() / drive.zoom;
            let soft = |v: f32, most: f32| v / (1. + (v / most).powi(4)).sqrt().sqrt();
            let aim = Vec3::new(soft(junction.aim.x, slope * aspect * far), 0., soft(junction.aim.y - self.center_z, slope * far / (sin + slope * cos)));
            drive.target = drive.target.lerp(aim, out * (2. - out));
            drive.eye = drive.target + far * Vec3::new(0., sin, cos);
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

    /// Pitch of the view of a junction, radians below the horizon.
    const STEEP: f32 = 0.95;

    /// The distance at which our car still takes up 7.5 % of the height, or
    /// 11 % of the width of a narrower view.
    fn farthest(aspect: f32, zoom: f32) -> f32 {
        4.7 / (0.11 * aspect.clamp(0.5, 0.68)) * 0.5 * zoom / (0.5 * Lens::base_fov(aspect).to_radians()).tan()
    }

    /// How far out the camera has to be to show `points` and the car while it
    /// looks at `aim`, all in the scene's x and z.
    pub fn fit(&self, points: &[Vec2], aim: Vec2) -> f32 {
        let aspect = self.lens().aspect;
        let shows = |pull: f32| {
            let orbit = self.follow_at(aspect, ParkView::default(), JunctionView { pull, aim });
            let by = Vec3::Z * self.center_z;
            let see = orbit.lens.projection() * glam::camera::rh::view::look_at_mat4(orbit.eye() + by, orbit.target() + by, Vec3::Y);
            // QtCar's cards cover the bottom of its pane.
            let bottom = if self.page { -0.92 } else { -0.7 };
            points.iter().chain(&[Vec2::new(-1., 1.), Vec2::new(1., 1.)]).all(|p| {
                let clip = see * p.extend(0.).xzy().extend(1.);
                clip.w > 0. && clip.x.abs() < 0.9 * self.crop * clip.w && (bottom * clip.w..0.94 * clip.w).contains(&clip.y)
            })
        };
        // The next step out that will do.
        (0..=10).map(|i| i as f32 / 10.).find(|&pull| shows(pull)).unwrap_or(1.)
    }

    /// How many times farther off it is for a junction.
    fn pulled(&self, aspect: f32, junction: JunctionView) -> f32 {
        let radius = |junction| self.follow_at(aspect, self.park, junction).home_radius;
        radius(junction) / radius(JunctionView::default())
    }

    /// Pulls out for a junction. A user who has already zoomed out sees it,
    /// and one who zoomed in wants to see the car.
    pub fn frame_junction(&mut self, w: JunctionView) -> bool {
        let Some(aspect) = self.live_aspect.filter(|_| self.view == View::Follow) else { return false };
        let scale = self.orbit.scale;
        let range = self.pulled(aspect, JunctionView { pull: 1., ..w }).ln().max(0.1);
        let w = JunctionView { pull: if scale > 1. { (w.pull - scale.ln() / range).max(0.) } else { w.pull * scale }, ..w };
        if w == self.junction || w.pull == 0. && self.junction.pull == 0. { return false; }
        self.reframe(aspect, false, |rig| rig.junction = w);
        true
    }

    pub fn frame_park(&mut self, w: ParkView) -> bool {
        let Some(aspect) = self.live_aspect.filter(|_| self.view == View::Follow && w != self.park) else { return false };
        self.reframe(aspect, w.forward >= 0.999 && w.lift < self.park.lift, |rig| rig.park = w);
        true
    }

    /// Move the preset under the user's orbit. All presets face forward,
    /// but have different pitches and distances. Carry the fraction of the
    /// available pitch above or below home, just as scale carries the zoom.
    /// Otherwise the first change of speed after a drag cuts to a new shot.
    fn reframe(&mut self, aspect: f32, leaving: bool, change: impl FnOnce(&mut Self)) {
        let home = self.live_follow(aspect);
        change(self);
        let mut next = self.live_follow(aspect);
        let offset = self.orbit.phi - home.phi;
        let limit = if offset <= 0. {
            Orbit::EPS
        } else if leaving {
            // A drag towards the horizon has already covered some or
            // all of the pitch change on departure. Only travel the
            // remainder. A still lower angle stays until release.
            self.follow_at(aspect, ParkView::default(), self.junction).phi.max(self.orbit.phi)
        } else {
            home.max_polar
        };
        next.phi += offset * ((limit - next.phi) / (limit - home.phi));
        next.theta = self.orbit.theta;
        next.scale = self.orbit.scale;
        next.refit();
        self.orbit = next;
    }

    /// Reframe on connection changes only, so drags and zoom survive a refresh.
    pub fn frame_charger(&mut self, connected: bool) {
        if self.charging != connected {
            self.charging = connected;
            if let Some(full) = self.live_aspect.filter(|_| self.view == View::Orbit && !self.exploring()) {
                self.orbit = self.park_preset(full);
                self.lag = Lag::default();
            }
        }
    }

    fn park_preset(&self, full: f32) -> Orbit {
        if self.charging {
            let (aspect, zoom) = self.cropped(full);
            let target = Vec3::new(-0.35, 0.69, 0.62);
            let distance = (3.94 / Lens::half_width(aspect)).max(6.35) * 1.52;
            let eye = target + Vec3::new(-1., 0.77, 0.78).normalize() * distance;
            let mut shot = Shot::new(eye.into(), target.into());
            shot.focus = target;
            shot.zoom = 1.52 * zoom;
            return Orbit { framing: Framing::Park, ..Orbit::framed(&shot, View::Orbit, full, 1.) };
        }
        // Low front three-quarter view, nose left and trunk right,
        // under QtCar's fixed Park controls. Fit narrow panes too.
        // Preserve horizontal coverage through the portrait FOV transition.
        let (aspect, zoom) = self.cropped(full);
        let distance = (5.22 / Lens::half_width(aspect)).max(9.5);
        let back = Vec3::new(-1., 0.08, -1.18).normalize();
        let target = Vec3::new(0.18, 0.75, -0.16);
        let mut shot = Shot::new((target + back * distance).into(), target.into());
        shot.zoom = 1.85 * zoom;
        Orbit { framing: Framing::Park, ..Orbit::framed(&shot, View::Orbit, full, 1.) }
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
                home.phi = self.orbit.phi.min(self.follow_at(aspect, ParkView::default(), self.junction).phi);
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
        // A deliberate zoom out of either Park preset opens the local map.
        // Cut between scenes so the low studio angle never shows the map.
        if self.orbit.framing == Framing::Park && self.orbit.scale >= 1.6 {
            let aspect = self.lens().aspect;
            let mut shot = Shot::new([0., 60., 15.], [0., 0., 0.]);
            shot.zoom = self.cropped(aspect).1;
            self.orbit = Orbit { framing: Framing::Explore, ..Orbit::framed(&shot, View::Orbit, aspect, 1.) };
            self.lag = Lag::default();
        } else {
            self.trail(old);
        }
        true
    }

    /// Back to the live framing of the view, in a short glide.
    pub fn reset_live(&mut self) {
        let (old, caught, park, junction, charging) = (self.trailed(), self.caught, self.park, self.junction, self.charging);
        self.set_view(self.view);
        (self.park, self.junction, self.charging) = (park, junction, charging);
        self.frame_live(old.lens.aspect);
        self.caught = caught;
        if old.framing != Framing::Explore {
            self.trail(old);
        }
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
        let follows = self.view == View::Chase || (self.view == View::Follow && self.live_aspect.is_some());
        let yaw = if self.page && follows { yaw } else { 0. };
        std::mem::replace(&mut self.lean, yaw) != yaw
    }

    /// A resize re-aims automatic views and preserves manual framing.
    pub fn set_aspect(&mut self, aspect: f32) {
        let old = self.lens().aspect;
        if aspect.is_finite() && aspect > 0.0 && aspect != old {
            if matches!(self.view, View::Wide | View::Follow | View::Chase)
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
        // The user's own zoom, not that for a junction.
        let pulled = if self.junction.pull > 0. { self.pulled(self.lens().aspect, self.junction) } else { 1. };
        let t = ((self.trailed().radius() / pulled - 30.) / 24.).clamp(0., 1.);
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
    pub fn climb(&mut self, cover: f32, height: impl Fn(Vec2) -> f32) -> bool {
        /// Metres the line of sight keeps clear of the road, at the camera.
        const CLEAR: f32 = 1.5;
        let was = std::mem::take(&mut self.slope);
        if self.fixed.is_none() {
            let (start, aim) = (self.eye(), self.target());
            // A junction can lift the automatic camera through a tunnel roof.
            // Keep it near the car and below even a shallow street bore (4.3 m).
            // Leave deliberate overhead and orbit views to the map cutaway.
            let under = if matches!(self.view, View::Follow | View::Chase | View::Wide) && !self.gliding() {
                cover * (1. - (self.orbit.scale - 1.).max(0.) * 4.).max(0.)
            } else { 0. };
            let mut eye = start;
            let mut target = aim;
            if under > 0. {
                let back = start.xz().clamp_length_max(10.);
                let ahead = aim.xz().clamp_length_max(6.);
                let low = (height(back) + 3.2).min(start.y);
                eye = start.lerp(back.extend(low).xzy(), under);
                target = aim.lerp(ahead.extend(height(ahead) + 0.8).xzy(), under);
            }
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
            self.slope = [target - aim + Vec3::Y * up, eye - start + Vec3::Y * (up + over)];
        }
        self.slope != was
    }

    pub fn eye(&self) -> Vec3 {
        self.level_eye() + self.slope[1]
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
        self.level_target() + self.slope[0]
    }

    fn level_target(&self) -> Vec3 {
        self.centred(self.fixed.map_or_else(|| self.drawn().target(), |s| s.target))
    }

    pub fn view_matrix(&self) -> Mat4 {
        glam::camera::rh::view::look_at_mat4(self.eye(), self.target(), Vec3::Y)
    }

    /// Unit vector into the picture.
    pub fn forward(&self) -> Vec3 {
        (self.target() - self.eye()).normalize_or(Vec3::NEG_Z)
    }

    /// The vehicle that has to stay in sight. None from within it.
    pub fn subject(&self) -> Option<Vec3> {
        self.fixed.is_none().then(|| self.centred(self.orbit.focus))
    }

    pub fn view_projection(&self) -> Mat4 {
        self.lens().reaching(self.far) * self.view_matrix()
    }

    /// Returns whether that changes the picture.
    pub fn see(&mut self, far: f32) -> bool {
        std::mem::replace(&mut self.far, far) != far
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
mod tests;
