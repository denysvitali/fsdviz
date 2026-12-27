//! Moving through the map. Pure: no input events, no clock.
use crate::ground::Ground;
use crate::place::Place;
use crate::roads::{wrap, Aim};
use glam::DVec3;
use map_format::geo;
use map_render::{Pose, View};
use std::f64::consts::{FRAC_PI_2, TAU};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Drive = 1,
    Street = 2,
    Fly = 3,
    Aerial = 4,
}

impl Mode {
    pub const ALL: [Self; 4] = [Self::Drive, Self::Street, Self::Fly, Self::Aerial];

    /// Metres of the eye above what it stands on.
    pub fn eye(self) -> f64 {
        match self {
            Self::Drive => 1.45,
            _ => 1.6,
        }
    }
}

/// What the keys, buttons and fingers ask for, each from -1 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Input {
    pub right: f64,
    pub up: f64,
    pub ahead: f64,
    pub fast: bool,
}

impl Input {
    pub fn idle(&self) -> bool {
        self.right == 0. && self.up == 0. && self.ahead == 0.
    }
}

/// Never closer to the ground than this.
const CLEARANCE: f64 = 0.6;
const CEILING: f64 = 40_000.;
/// The WGS84 ellipsoid.
const A: f64 = 6_378_137.;
const E2: f64 = 6.694_379_990_141e-3;

#[derive(Clone, Debug)]
pub struct Camera {
    pub mode: Mode,
    /// Stay at eye height above the ground.
    pub follow: bool,
    /// Radians, and metres above sea level.
    pub lat: f64,
    pub lon: f64,
    pub height: f64,
    pub heading: f64,
    pub pitch: f64,
    /// The wheel's factor on the mode's own speed.
    pub pace: f64,
    /// Metres per second east, up and south.
    velocity: DVec3,
    /// From the aerial view's middle to the eye.
    distance: f64,
    glide: Option<Glide>,
    /// The height is still to come from the ground below.
    drop: bool,
}

#[derive(Clone, Debug)]
struct Glide {
    from: [f64; 3],
    to: [f64; 3],
    t: f64,
}

impl Camera {
    pub fn new(place: &Place, drop: bool) -> Self {
        let mut camera = Self {
            mode: Mode::Street, follow: true, lat: 0., lon: 0., height: 0., heading: 0., pitch: 0., pace: 1.,
            velocity: DVec3::ZERO, distance: 400., glide: None, drop: false,
        };
        camera.go(place, drop);
        camera
    }

    pub fn go(&mut self, p: &Place, drop: bool) {
        (self.lat, self.lon, self.height) = (p.lat.to_radians(), p.lon.to_radians(), p.height);
        (self.heading, self.pitch) = (p.heading.to_radians(), p.pitch.to_radians().clamp(-FRAC_PI_2, FRAC_PI_2));
        (self.velocity, self.glide, self.drop) = (DVec3::ZERO, None, drop);
        // Without knowing the ground, high enough to be above any.
        if drop { self.height = 9000.; }
    }

    /// Picks what suits a place from a link once its ground is known.
    pub fn settle(&mut self, above: f64) {
        self.mode = if above > 250. && self.pitch < -0.5 { Mode::Aerial } else if above > 6. { Mode::Fly } else { Mode::Street };
        self.follow = self.mode == Mode::Street;
        self.distance = (above / (-self.pitch.sin()).max(0.2)).clamp(20., CEILING);
    }

    pub fn waiting(&self) -> bool {
        self.drop
    }

    pub fn place(&self) -> Place {
        Place { lat: self.lat.to_degrees(), lon: self.lon.to_degrees(), height: self.height, heading: self.heading.to_degrees(), pitch: self.pitch.to_degrees() }
    }

    fn forward(&self) -> DVec3 {
        let ((sh, ch), (sp, cp)) = (self.heading.sin_cos(), self.pitch.sin_cos());
        DVec3::new(sh * cp, sp, -ch * cp)
    }

    pub fn eye(&self) -> DVec3 {
        geo::ecef(self.lat, self.lon, self.height)
    }

    /// Earth-centred.
    pub fn direction(&self) -> DVec3 {
        let (f, [e, u, s]) = (self.forward(), geo::axes(self.lat, self.lon));
        e * f.x + u * f.y + s * f.z
    }

    pub fn view(&self, size: [u32; 2], ground: Option<f64>) -> View {
        // Portrait screens get a taller view, not a keyhole.
        let aspect = f64::from(size[0]) / f64::from(size[1]);
        let fov = if aspect < 1. { 1.22 } else { 1.05 };
        View {
            pose: Pose::new(self.lat, self.lon, self.height),
            heading: self.heading as f32, pitch: self.pitch as f32, fov: fov as f32, size,
            above: (self.height - ground.unwrap_or(self.height - 50.)).max(0.3) as f32,
        }
    }

    /// The Earth-centred ray through a point of the picture, -1 to 1 right
    /// and up.
    pub fn ray(&self, view: &View, [x, y]: [f64; 2]) -> DVec3 {
        let tall = (f64::from(view.fov) / 2.).tan();
        let wide = tall * f64::from(view.size[0]) / f64::from(view.size[1]);
        let forward = self.forward();
        let right = DVec3::new(self.heading.cos(), 0., self.heading.sin());
        let d = (forward + right * (x * wide) + right.cross(forward) * (y * tall)).normalize();
        let [e, u, s] = geo::axes(self.lat, self.lon);
        e * d.x + u * d.y + s * d.z
    }

    fn step(&mut self, east: f64, south: f64) {
        let w = 1. - E2 * self.lat.sin().powi(2);
        let across = A / w.sqrt() + self.height;
        self.lat = (self.lat - south / (A * (1. - E2) / w.powf(1.5) + self.height)).clamp(-1.48, 1.48);
        self.lon = (self.lon + east / (across * self.lat.cos()) + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
    }

    /// The middle of the aerial view, or back to the eye from there.
    fn swing(&mut self, sign: f64) {
        let f = self.forward() * self.distance * sign;
        self.step(f.x, f.z);
        self.height += f.y;
    }

    pub fn set_mode(&mut self, mode: Mode, ground: &Ground) {
        if mode == self.mode { return; }
        self.glide = None;
        self.velocity = DVec3::ZERO;
        let above = ground.top(self.lat, self.lon).map_or(self.height, |g| self.height - g);
        let ahead = ground.hit(self.eye(), self.direction(), 6000.);
        match mode {
            Mode::Aerial => {
                self.follow = false;
                if let Some((lat, lon, h)) = ahead.filter(|_| above > 40.) {
                    self.distance = geo::ecef(lat, lon, h).distance(self.eye()).clamp(60., CEILING);
                } else {
                    // Rise from where we stand, and look back at it.
                    self.pitch = -0.75;
                    self.distance = 380.;
                    self.swing(-1.);
                }
            }
            Mode::Fly => {
                self.follow = false;
                if above < 12. { self.glide_to([self.lat, self.lon, self.height + 14. - above.max(0.)]); }
            }
            Mode::Street | Mode::Drive => {
                self.follow = true;
                if above > 6. {
                    // Down to what we were looking at.
                    let (lat, lon) = ahead.map_or((self.lat, self.lon), |h| (h.0, h.1));
                    self.pitch = -0.03;
                    self.glide_to([lat, lon, ground.top(lat, lon).unwrap_or(0.) + mode.eye()]);
                }
            }
        }
        self.mode = mode;
    }

    fn glide_to(&mut self, to: [f64; 3]) {
        self.velocity = DVec3::ZERO;
        self.glide = Some(Glide { from: [self.lat, self.lon, self.height], to, t: 0. });
    }

    /// Goes to what was double-clicked.
    pub fn approach(&mut self, (lat, lon, height): (f64, f64, f64)) {
        match self.mode {
            Mode::Street | Mode::Drive => self.glide_to([lat, lon, height + self.mode.eye()]),
            Mode::Fly => {
                // Most of the way there, not lower than a storey.
                let k = 0.8;
                let h = (self.height + (height - self.height) * k).max(height + 4.);
                self.glide_to([self.lat + (lat - self.lat) * k, self.lon + (lon - self.lon) * k, h]);
            }
            Mode::Aerial => {
                let f = self.forward() * -self.distance;
                let mut there = Self { lat, lon, height, ..self.clone() };
                there.step(f.x, f.z);
                self.glide_to([there.lat, there.lon, height + f.y]);
            }
        }
    }

    /// Turns by radians. In the aerial view about its middle.
    pub fn look(&mut self, right: f64, up: f64) {
        let orbit = self.mode == Mode::Aerial && self.glide.is_none();
        if orbit { self.swing(1.); }
        self.heading = (self.heading + right).rem_euclid(TAU);
        self.pitch = (self.pitch + up).clamp(-FRAC_PI_2 + 1e-3, if orbit { -0.08 } else { FRAC_PI_2 - 1e-3 });
        if orbit { self.swing(-1.); }
    }

    /// Shifts by shares of what a finger covers, for touch.
    pub fn drag(&mut self, right: f64, ahead: f64, above: f64) {
        let reach = match self.mode {
            Mode::Aerial => self.distance,
            _ => above.clamp(4., 4000.) * 1.5,
        };
        self.shift(right * reach, ahead * reach);
    }

    fn shift(&mut self, right: f64, ahead: f64) {
        let (s, c) = self.heading.sin_cos();
        self.step(c * right + s * ahead, s * right - c * ahead);
    }

    /// The wheel or a pinch: closer below 1. Elsewhere it sets the pace.
    pub fn zoom(&mut self, by: f64) {
        if self.mode == Mode::Aerial {
            self.swing(1.);
            self.distance = (self.distance * by).clamp(15., CEILING);
            self.swing(-1.);
        } else {
            self.pace = (self.pace / by).clamp(0.15, 12.);
        }
    }

    pub fn level(&mut self) {
        self.pitch = if self.mode == Mode::Aerial { return } else { -0.03 };
        self.pace = 1.;
    }

    /// Metres per second.
    pub fn speed(&self, above: f64, fast: bool) -> f64 {
        let own = match self.mode {
            Mode::Drive => 12.,
            Mode::Street => 3.2,
            Mode::Fly => (above * 0.7).clamp(9., 3000.),
            Mode::Aerial => self.distance * 0.7,
        };
        own * self.pace * if fast { 4. } else { 1. }
    }

    /// Moves on by `dt` seconds. `aim` is where the road goes, for driving.
    /// Returns whether anything changed.
    pub fn update(&mut self, dt: f64, input: &Input, ground: &Ground, aim: Option<Aim>) -> bool {
        let before = (self.lat, self.lon, self.height, self.heading);
        let dt = dt.clamp(0., 0.1);
        if self.drop {
            let Some(g) = ground.top(self.lat, self.lon) else { return false };
            self.height = g + self.mode.eye();
            self.drop = false;
            return true;
        }
        if let Some(mut glide) = self.glide.take() {
            glide.t = (glide.t + dt / 0.9).min(1.);
            let k = glide.t * glide.t * (3. - 2. * glide.t);
            [self.lat, self.lon, self.height] = std::array::from_fn(|i| glide.from[i] + (glide.to[i] - glide.from[i]) * k);
            if glide.t < 1. { self.glide = Some(glide); }
        }
        let under = ground.below(self.lat, self.lon, self.height + 0.7);
        let above = under.map_or(100., |g| self.height - g);
        let speed = self.speed(above, input.fast);
        let mut wish = DVec3::ZERO;
        if self.glide.is_none() {
            let (s, c) = self.heading.sin_cos();
            let steering = self.mode == Mode::Drive && self.follow;
            let right = if steering { 0. } else { input.right };
            // Only flying goes where it looks.
            let ahead = if self.mode == Mode::Fly && !self.follow { self.forward() } else { DVec3::new(s, 0., -c) };
            wish = (DVec3::new(c, 0., s) * right + ahead * input.ahead + DVec3::Y * input.up).clamp_length_max(1.) * speed;
            if self.follow { wish.y = 0.; }
            if steering && (input.ahead != 0. || self.velocity.length() > 0.5) {
                let rate = match aim {
                    Some(aim) if input.ahead >= 0. => wrap(aim.heading - self.heading) * 2.6,
                    // No road: like any car.
                    _ => input.right * 0.9,
                };
                self.heading = (self.heading + rate.clamp(-1.1, 1.1) * dt).rem_euclid(TAU);
                // The velocity turns with the car.
                let flat = self.velocity.x.hypot(self.velocity.z) * input.ahead.signum();
                if input.ahead != 0. { (self.velocity.x, self.velocity.z) = (s * flat, -c * flat); }
            }
        }
        let ease = 1. - (-dt * if self.mode == Mode::Drive { 2.2 } else { 9. }).exp();
        self.velocity += (wish - self.velocity) * ease;
        if wish == DVec3::ZERO && self.velocity.length() < speed * 0.01 { self.velocity = DVec3::ZERO; }
        self.step(self.velocity.x * dt, self.velocity.z * dt);
        self.height = (self.height + self.velocity.y * dt).min(CEILING);
        if let (Some(g), true) = (ground.below(self.lat, self.lon, self.height + 0.7), self.glide.is_none()) {
            if self.follow {
                let gap = g + self.mode.eye() - self.height;
                // Kerbs and steps are climbed, not jumped.
                self.height += if gap.abs() < 1e-4 { gap } else { gap * (1. - (-dt * 9.).exp()) };
            }
            self.height = self.height.max(g + CLEARANCE);
        }
        before != (self.lat, self.lon, self.height, self.heading) || self.glide.is_some()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ground::tests::{slope, TILE};

    fn camera(u: f64, v: f64, height: f64) -> Camera {
        let (lat, lon) = TILE.at(u, v);
        Camera::new(&Place { lat: lat.to_degrees(), lon: lon.to_degrees(), height, heading: 90., pitch: -10. }, false)
    }

    fn run(c: &mut Camera, seconds: f64, input: Input, g: &Ground) {
        for _ in 0..(seconds * 60.) as usize { c.update(1. / 60., &input, g, None); }
    }

    const AHEAD: Input = Input { right: 0., up: 0., ahead: 1., fast: false };

    #[test]
    fn walks_uphill_at_eye_height_and_stops() {
        let g = slope();
        let mut c = camera(0.5, 0.5, 281.);
        run(&mut c, 10., AHEAD, &g);
        let [u, _] = TILE.fraction(c.lat, c.lon);
        assert!(((u - 0.5) * TILE.metres() - 32.).abs() < 1.5, "{}", (u - 0.5) * TILE.metres());
        assert!((c.height - g.top(c.lat, c.lon).unwrap() - 1.6).abs() < 0.02);
        run(&mut c, 2., Input::default(), &g);
        assert!(!c.update(1. / 60., &Input::default(), &g, None), "still moving");
    }

    #[test]
    fn never_dives_below_the_ground() {
        let g = slope();
        let mut c = camera(0.6, 0.5, 300.);
        (c.mode, c.follow, c.pitch) = (Mode::Fly, false, -1.2);
        run(&mut c, 10., Input { fast: true, ..AHEAD }, &g);
        assert!(c.height >= g.top(c.lat, c.lon).unwrap() + CLEARANCE - 1e-9);
    }

    #[test]
    fn waits_for_the_ground_then_stands_on_it() {
        let g = slope();
        let mut c = camera(0.8, 0.5, 0.);
        c.go(&c.place(), true);
        assert!(!c.update(0.1, &Input::default(), &Ground::default(), None) && c.waiting());
        assert!(c.update(0.1, &Input::default(), &g, None) && !c.waiting());
        assert!((c.height - 279.6).abs() < 1e-3);
    }

    #[test]
    fn orbits_about_the_middle() {
        let g = slope();
        let mut c = camera(0.5, 0.5, 276.6);
        c.set_mode(Mode::Aerial, &g);
        let middle = |c: &Camera| c.eye() + c.direction() * c.distance;
        let before = middle(&c);
        c.look(1.3, -0.3);
        c.zoom(0.5);
        assert!(middle(&c).distance(before) < 0.2, "{}", middle(&c).distance(before));
        assert!((c.distance - 190.).abs() < 1e-9 && c.height > 400.);
        // And back down to it.
        c.set_mode(Mode::Street, &g);
        run(&mut c, 1.5, Input::default(), &g);
        assert!(c.eye().distance(before) < 5. && (c.height - 276.6).abs() < 0.3, "{}", c.eye().distance(before));
    }

    #[test]
    fn rays_go_through_the_picture() {
        let c = camera(0.5, 0.5, 300.);
        let v = c.view([1600, 900], Some(275.));
        assert_eq!(v.above, 25.);
        assert!(c.ray(&v, [0., 0.]).distance(c.direction()) < 1e-9);
        let p = v.clip() * v.pose.direction(c.ray(&v, [0.5, -0.4])).extend(1.);
        assert!((p.x / p.w - 0.5).abs() < 1e-5 && (p.y / p.w + 0.4).abs() < 1e-5);
    }

    #[test]
    fn a_car_follows_its_road() {
        let g = slope();
        let mut c = camera(0.6, 0.5, 277.);
        (c.mode, c.heading) = (Mode::Drive, 0.4);
        for _ in 0..300 { c.update(1. / 60., &AHEAD, &g, Some(Aim { heading: 1.2, offset: 0. })); }
        assert!((c.heading - 1.2).abs() < 0.02);
        // Nearly at full speed, along the road.
        assert!((c.velocity.x / c.velocity.length() - 1.2f64.sin()).abs() < 0.02 && c.velocity.length() > 11.);
    }
}
