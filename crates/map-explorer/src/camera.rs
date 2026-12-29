//! Moving through the map: one camera from standing on a street to a bird's
//! view. Pure: no input events, no clock.
use map_runtime::ground::Ground;
use crate::place::Place;
use crate::roads::{aim, wrap, Aim};
use crate::town::{Site, Town};
use glam::DVec3;
use map_format::geo;
use map_render::{Pose, View};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// What the keys, buttons and fingers ask for, each from -1 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Input {
    pub right: f64,
    /// Zooms out, or in below 0.
    pub up: f64,
    pub ahead: f64,
    pub fast: bool,
}

impl Input {
    pub fn idle(&self) -> bool {
        self.right == 0. && self.up == 0. && self.ahead == 0.
    }
}

/// What the camera moves in.
#[derive(Clone, Copy)]
pub struct World<'a> {
    pub ground: &'a Ground,
    pub town: &'a Town,
}

/// Metres of the eye above a street, on foot and in a car.
pub const EYE: f64 = 1.6;
const SEAT: f64 = 1.45;
/// Up to here one stands. Nothing stays between this and `LOW` by itself.
const STANDING: f64 = 2.2;
const LOW: f64 = 5.;
/// Between houses the way is straight up and down.
const ROOFS: f64 = 22.;
/// From here on the map sticks to the fingers. In between one trades that for
/// a street to land on.
const SKY: f64 = 90.;
/// Where "Bird's eye" goes.
pub const BIRD: f64 = 700.;
const TOP: f64 = 12_000.;
const CEILING: f64 = 40_000.;
/// Where a link to a street begins, and how far ahead one looks there.
const OVERLOOK: f64 = 350.;
const GAZE: f64 = 48.;
/// The sine of the angle down below which a point is as good as at the horizon.
const LEVEL: f64 = 0.15;
/// Never closer to the ground than this.
const CLEARANCE: f64 = 0.6;
/// The WGS84 ellipsoid.
const A: f64 = 6_378_137.;
const E2: f64 = 6.694_379_990_141e-3;

/// How far down one looks by itself from `h` metres: level on the street, and
/// up to the roofs at the same spot 50 m ahead.
fn tilt(h: f64) -> f64 {
    let (near, far) = ((h / 40.).atan(), 0.5 + 0.107 * (h / ROOFS).ln());
    -((-12. * near).exp() + (-12. * far).exp()).ln() / 12.
}

/// 0 at `lo` metres and less to 1 at `hi`, evenly for each doubling.
fn between(h: f64, lo: f64, hi: f64) -> f64 {
    ((h.max(0.1) / lo).ln() / (hi / lo).ln()).clamp(0., 1.)
}

/// How much faster the height grows than fingers spread. Near the ground
/// nothing in the picture tells a metre from ten, so one pinch does both.
fn grip(h: f64) -> f64 {
    let t = between(h, ROOFS, 150.);
    2.56 - 1.56 * t * t * (3. - 2. * t)
}

/// The zoom, as a logarithm, from one height to another.
fn apart(from: f64, to: f64) -> f64 {
    let long = (to / from).ln();
    (0..64).map(|i| long / 64. / grip(from * (long * (f64::from(i) + 0.5) / 64.).exp())).sum()
}

/// Of fingers and what they leave behind: zoom, pan right and up, twist, and
/// turns right and up. In logarithms, half pictures and radians.
type Flow = [f64; 6];

/// One zoom gesture, or what is left of it.
#[derive(Clone, Debug, Default)]
struct Touch {
    down: bool,
    /// Where in the picture, -1 to 1 right and up.
    at: [f64; 2],
    /// What on the ground is held there, and how far below: a finger in the
    /// sky holds the ground under it.
    anchor: Option<((f64, f64, f64), f64)>,
    /// Where it comes down.
    land: Option<Site>,
    /// Since the last frame, and per second.
    flow: Flow,
    speed: Flow,
    coasting: bool,
    /// Zoom still to come, and the share of it per second.
    pull: f64,
    haste: f64,
    /// A height to go to: sets `pull`.
    target: Option<f64>,
    /// Sinks to the street from just above it.
    settles: bool,
}

/// Along the roads. The camera sits in the car or follows it from above.
#[derive(Clone, Debug)]
struct Ride {
    lat: f64,
    lon: f64,
    ground: f64,
    heading: f64,
    speed: f64,
    over: f64,
    /// Of the view against the car's.
    yaw: f64,
    /// Turns ahead by itself, until a drag.
    turning: bool,
    /// Metres east, up and south that the camera is still off its place.
    lag: DVec3,
    lift: f64,
    /// Seconds without a road ahead.
    lost: f64,
}

#[derive(Clone, Debug)]
pub struct Camera {
    /// Radians, and metres above sea level.
    pub lat: f64,
    pub lon: f64,
    pub height: f64,
    pub heading: f64,
    pub pitch: f64,
    /// Pixels of the picture.
    pub size: [u32; 2],
    /// Metres per second east and south.
    velocity: [f64; 2],
    /// The ground below when last known.
    floor: f64,
    /// Metres to climb that the ground already has.
    owed: f64,
    touch: Touch,
    /// Where on the street the way up began.
    home: Option<Site>,
    ride: Option<Ride>,
    glide: Option<Glide>,
    /// The height is still to come from the ground below.
    drop: bool,
    arrival: Option<Arrival>,
    /// Zooms to what is pointed at rather than to a street, and pans, twists
    /// and tilts alike at any height. Only shortcuts still land on a street.
    pub free: bool,
    /// Somebody chose the pitch from above, so zooming leaves it alone.
    tilted: bool,
}

#[derive(Clone, Copy, Debug)]
enum Arrival {
    /// Wait above a street for its details.
    Street,
    /// A precise link can point below a bridge or into a tunnel.
    Altitude(f64),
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
            lat: 0., lon: 0., height: 0., heading: 0., pitch: 0., size: [960, 540], velocity: [0.; 2], floor: 0., owed: 0.,
            touch: Touch::default(), home: None, ride: None, glide: None, drop: false, arrival: None, free: false, tilted: false,
        };
        camera.go(place, drop);
        camera
    }

    /// To a place. With `drop` it is a street's, seen from above until
    /// [`Self::arrive`].
    pub fn go(&mut self, p: &Place, drop: bool) {
        (self.lat, self.lon, self.height) = (p.lat.to_radians(), p.lon.to_radians(), p.height);
        (self.heading, self.pitch) = (p.heading.to_radians(), p.pitch.to_radians().clamp(-FRAC_PI_2, FRAC_PI_2));
        (self.touch, self.ride, self.glide, self.home, self.owed, self.drop) = (Touch::default(), None, None, None, 0., drop);
        self.velocity = [0.; 2];
        self.tilted = false;
        self.arrival = (!drop).then_some(Arrival::Altitude(p.height));
        // Until the ground is known, near enough to want all it will need.
        if drop { self.height = 1500.; }
        self.floor = self.height - 50.;
    }

    pub fn waiting(&self) -> bool {
        self.drop
    }

    /// A coarse tile can have only the upper surface. If it raised the
    /// camera, honour the link's altitude once the lower floor arrives.
    /// As with street arrival, any interaction cancels this adjustment.
    pub fn detailed(&mut self, ground: &Ground) -> bool {
        let Some(Arrival::Altitude(h)) = self.arrival else { return false };
        self.arrival = None;
        if self.height <= h || !ground.storeys(self.lat, self.lon) { return false; }
        let Some(floor) = ground.below(self.lat, self.lon, h + 0.7) else { return false };
        if h < floor + CLEARANCE { return false; }
        self.floor = floor;
        self.height = h;
        self.owed = 0.;
        true
    }

    /// The street it is about to come down to.
    pub fn destination(&self) -> Option<(f64, f64)> {
        if self.drop { return Some((self.lat, self.lon)); }
        self.home.filter(|_| matches!(self.arrival, Some(Arrival::Street))).map(|h| (h.lat, h.lon))
    }

    /// Glides down to it.
    pub fn arrive(&mut self, world: World) {
        if !matches!(self.arrival, Some(Arrival::Street)) { return; }
        self.reach(EYE, world);
        self.touch.haste = 1.6;
    }

    /// Where a street begins to be seen: above and behind it, so that what is
    /// ahead of it is in the middle.
    fn overlook(&mut self, ground: f64, world: World) {
        self.home = Some(Site { lat: self.lat, lon: self.lon, heading: self.heading });
        let back = OVERLOOK / tilt(OVERLOOK).tan();
        let (s, c) = self.heading.sin_cos();
        self.step(s * (GAZE - back), -c * (GAZE - back));
        // A hill may stand behind.
        self.floor = world.ground.top(self.lat, self.lon).unwrap_or(ground);
        self.height = (ground + OVERLOOK).max(self.floor + SKY);
        self.pitch = -((self.height - ground) / back).atan();
        (self.drop, self.arrival) = (false, Some(Arrival::Street));
    }

    pub fn riding(&self) -> bool {
        self.ride.is_some()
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
        self.outward(self.forward())
    }

    fn outward(&self, d: DVec3) -> DVec3 {
        let [e, u, s] = geo::axes(self.lat, self.lon);
        e * d.x + u * d.y + s * d.z
    }

    /// Vertical, radians. Portrait screens get a taller view, not a keyhole.
    fn fov(&self) -> f64 {
        if self.size[0] < self.size[1] { 1.22 } else { 1.05 }
    }

    /// Metres above the ground, or above where it was last known: beyond the
    /// map's edge there is none.
    pub fn above(&self, ground: &Ground) -> f64 {
        self.height - ground.below(self.lat, self.lon, self.height + 0.7).unwrap_or(self.floor)
    }

    pub fn view(&self, ground: &Ground) -> View {
        View {
            pose: Pose::new(self.lat, self.lon, self.height),
            heading: self.heading as f32, pitch: self.pitch as f32, fov: self.fov() as f32, size: self.size,
            above: self.above(ground).max(0.3) as f32,
        }
    }

    /// East, up and south through a point of the picture.
    fn aim(&self, [x, y]: [f64; 2]) -> DVec3 {
        let tall = (self.fov() / 2.).tan();
        let wide = tall * f64::from(self.size[0]) / f64::from(self.size[1].max(1));
        let (forward, right) = (self.forward(), DVec3::new(self.heading.cos(), 0., self.heading.sin()));
        (forward + right * (x * wide) + right.cross(forward) * (y * tall)).normalize()
    }

    /// The Earth-centred ray through a point of the picture, -1 to 1 right
    /// and up.
    pub fn ray(&self, at: [f64; 2]) -> DVec3 {
        self.outward(self.aim(at))
    }

    /// Metres to a radian northward and eastward.
    fn scale(&self) -> [f64; 2] {
        let w = 1. - E2 * self.lat.sin().powi(2);
        [A * (1. - E2) / w.powf(1.5) + self.height, (A / w.sqrt() + self.height) * self.lat.cos()]
    }

    fn step(&mut self, east: f64, south: f64) {
        let [north, across] = self.scale();
        self.lat = (self.lat - south / north).clamp(-1.48, 1.48);
        self.lon = wrap(self.lon + east / across);
    }

    /// Metres east and south to a place nearby.
    fn to(&self, lat: f64, lon: f64) -> [f64; 2] {
        let [north, across] = self.scale();
        [wrap(lon - self.lon) * across, (self.lat - lat) * north]
    }

    /// Metres above the ground.
    fn over(&mut self, world: World) -> f64 {
        if let Some(g) = world.ground.below(self.lat, self.lon, self.height + 0.7) { self.floor = g; }
        self.height - self.floor
    }

    // ---------------------------------------------------------------- zoom

    /// The ground at a point of the picture. In the sky it looks further down.
    fn pick(&self, at: [f64; 2], world: World) -> ((f64, f64, f64), f64) {
        let mut low = 0.;
        while self.aim([at[0], at[1] - low]).y > -LEVEL && low < 4. { low += 0.05; }
        let d = self.aim([at[0], at[1] - low]);
        let hit = world.ground.hit(self.eye(), self.outward(d), 60_000.);
        (hit.unwrap_or_else(|| {
            let far = (self.height - self.floor).max(1.) / (-d.y).max(0.05);
            let mut there = self.clone();
            there.step(d.x * far, d.z * far);
            (there.lat, there.lon, self.floor)
        }), low)
    }

    /// Fingers on the glass or a new wheel turn: what still moved, rests.
    pub fn grab(&mut self) {
        self.glide = None;
        self.touch = Touch { down: true, settles: self.touch.settles, ..Default::default() };
        self.velocity = [0.; 2];
        self.arrival = None;
    }

    /// Fingers went from one point to another, both -1 to 1 right and up,
    /// and spread by `ln`, a logarithm. `twist` is clockwise.
    pub fn pinch(&mut self, from: [f64; 2], to: [f64; 2], ln: f64, twist: f64, world: World) {
        let pan = [to[0] - from[0], to[1] - from[1]];
        for (sum, v) in self.touch.flow.iter_mut().zip([-ln, pan[0], pan[1], twist, 0., 0.]) { *sum += v; }
        self.touch.settles = true;
        self.zoom(from, to, -ln, twist, world);
    }

    /// Let drags coast, but keep the scale and bearing the fingers chose.
    pub fn release(&mut self) {
        let t = &mut self.touch;
        t.down = false;
        t.speed[0] = 0.;
        t.speed[3] = 0.;
        t.coasting = t.speed.iter().zip(REST).any(|(v, rest)| v.abs() > rest * 12.);
    }

    /// A wheel's turn at a point: out above 0.
    pub fn wheel(&mut self, at: [f64; 2], ln: f64) {
        self.arrival = None;
        let t = &mut self.touch;
        // The other way, or elsewhere: a new zoom.
        if t.pull * ln <= 0. || (t.at[0] - at[0]).hypot(t.at[1] - at[1]) > 0.02 { *t = Touch { at, ..Default::default() }; }
        (t.pull, t.haste, t.target, t.settles) = ((t.pull + ln).clamp(-7., 7.), 11., None, true);
        self.glide = None;
    }

    /// To a height, by the same way as fingers would.
    pub fn reach(&mut self, height: f64, world: World) {
        self.glide = None;
        self.arrival = None;
        self.velocity = [0.; 2];
        self.tilted = false;
        let pull = apart(self.over(world).max(EYE), height);
        self.touch = Touch { pull, target: Some(height), haste: 2.6, settles: true, ..Default::default() };
    }

    /// One step closer to a point, or along the street to it. False if there
    /// is nothing.
    pub fn approach(&mut self, at: [f64; 2], world: World) -> bool {
        if self.over(world) > STANDING || self.riding() {
            self.wheel(at, -std::f64::consts::LN_2);
            self.touch.haste = 7.;
            return true;
        }
        let Some((lat, lon, _)) = world.ground.hit(self.eye(), self.ray(at), 400.) else { return false };
        let ([x, y], from) = (self.to(lat, lon), self.clone());
        let long = x.hypot(y).max(1e-6);
        // As far as no wall is in the way.
        let mut there = None;
        for i in 1..=(long.ceil() as usize) {
            let mut c = from.clone();
            let t = (i as f64 / long).min(1.);
            c.step(x * t, y * t);
            if world.town.solid(c.lat, c.lon, EYE) { break; }
            there = Some([c.lat, c.lon]);
        }
        let Some([lat, lon]) = there else { return false };
        let floor = world.ground.below(lat, lon, self.height + long * 0.2).unwrap_or(self.floor);
        self.velocity = [0.; 2];
        self.arrival = None;
        self.glide = Some(Glide { from: [self.lat, self.lon, self.height], to: [lat, lon, floor + EYE], t: 0. });
        true
    }

    /// The pitch goes from what suits one height to what suits another. What
    /// a drag chose besides wears off on the way.
    fn lean(&mut self, from: f64, to: f64) {
        let (from, to) = (from.max(EYE), to.max(EYE));
        let own = (self.pitch + tilt(from)) * (-0.9 * (to / from).ln().abs()).exp();
        self.pitch = (own - tilt(to)).clamp(-FRAC_PI_2 + 1e-3, FRAC_PI_2 - 1e-3);
    }

    /// Everything that zooms, pans and twists ends here. `ln` is above 0 to
    /// go out.
    fn zoom(&mut self, from: [f64; 2], to: [f64; 2], ln: f64, twist: f64, world: World) {
        if self.drop { return; }
        self.glide = None;
        self.touch.at = to;
        let over = self.over(world);
        let free = between(over, ROOFS, SKY);
        if let Some(ride) = &mut self.ride {
            let next = (ride.over * (grip(ride.over) * ln).exp()).clamp(SEAT, TOP.max(ride.over));
            ride.yaw -= twist * free;
            let last = std::mem::replace(&mut ride.over, next);
            self.lean(last, next);
            return;
        }
        if self.free && self.touch.target.is_none() { return self.fly(from, to, ln, twist, world); }
        let ln = if ln > 0. && over >= TOP || ln < 0. && over <= EYE + 0.01 { 0. } else { ln };
        let still = ln == 0. && from == to && twist == 0.;
        if still { return; }
        if over < ROOFS || over < SKY && ln < 0. {
            if free > 0. { self.shift(from, to, twist, free); }
            if ln != 0. { self.climb(over, ln, world); }
        } else {
            self.hold(from, to, ln, twist * free, world);
        }
    }

    /// All of [`Self::free`]: the pan keeps the height, and the zoom goes
    /// along the line to the point under the fingers.
    fn fly(&mut self, from: [f64; 2], to: [f64; 2], ln: f64, twist: f64, world: World) {
        let was = self.clone();
        if from != to || twist != 0. { self.shift(from, to, twist, 1.); }
        if ln != 0. && (ln < 0. || self.height - self.floor < TOP) {
            let (anchor, low) = self.touch.anchor.unwrap_or_else(|| self.pick(to, world));
            self.touch.anchor = Some((anchor, low));
            let tall = (self.height - anchor.2).max(0.1);
            // Off the street a little faster, or it would take many pinches.
            let next = tall * (if ln > 0. { grip(tall).sqrt() * ln } else { ln }).exp();
            if !self.tilted { self.lean(tall, next); }
            let d = self.aim([to[0], to[1] - low]);
            let back = next / (-d.y).max(LEVEL);
            (self.lat, self.lon, self.height) = (anchor.0, anchor.1, anchor.2 + next);
            self.step(-d.x * back, -d.z * back);
        }
        self.stay_out(&was, world);
    }

    /// Not into the ground or a house: along the wall, up or down it, or not
    /// at all. Who is inside may leave.
    fn stay_out(&mut self, was: &Self, world: World) {
        let wish = self.clone();
        let places = [(wish.lat, wish.lon), (wish.lat, was.lon), (was.lat, wish.lon), (was.lat, was.lon)];
        let inside = world.town.solid(was.lat, was.lon, was.height - was.floor);
        for (lat, lon) in places {
            (self.lat, self.lon) = (lat, lon);
            let [x, y] = was.to(lat, lon);
            // A slope may have risen above the eye on the way.
            let top = wish.height.max(was.height) + 0.7 + x.hypot(y) * 0.3;
            if let Some(g) = world.ground.below(lat, lon, top) { self.floor = g; }
            self.height = wish.height.max(self.floor + EYE).min(CEILING);
            // Down on the ground the next bit goes on from there.
            if self.height > wish.height { self.touch.anchor = None; }
            if inside || !world.town.solid(lat, lon, self.height - self.floor) { break; }
            (self.height, self.floor) = (was.height, was.floor);
        }
        if self.height - self.floor <= STANDING { self.tilted = false; }
    }

    /// Pans and twists by a share, about what lies there at the ground's level.
    fn shift(&mut self, from: [f64; 2], to: [f64; 2], twist: f64, share: f64) {
        let tall = self.height - self.floor;
        let below = |c: &Self, at| {
            let d = c.aim(at);
            [d.x, d.z].map(|v| v / (-d.y).max(LEVEL) * tall)
        };
        let (a, b) = (below(self, from), below(self, to));
        self.step((a[0] - b[0]) * share, (a[1] - b[1]) * share);
        self.heading = (self.heading - twist * share).rem_euclid(TAU);
        let c = below(self, to);
        self.step(b[0] - c[0], b[1] - c[1]);
        self.touch.anchor = None;
    }

    /// The point under the fingers stays there, whatever else changes.
    fn hold(&mut self, from: [f64; 2], to: [f64; 2], ln: f64, twist: f64, world: World) {
        let (anchor, low) = self.touch.anchor.unwrap_or_else(|| self.pick(from, world));
        self.touch.anchor = Some((anchor, low));
        let at = [to[0], to[1] - low];
        let point = geo::ecef(anchor.0, anchor.1, anchor.2);
        let (tall, steep) = ((self.height - anchor.2).max(1.), -self.aim(at).y);
        let k = (grip(tall) * ln).exp();
        let distance = point.distance(self.eye()) * k;
        let true_to_fingers = between(tall, ROOFS, 150.);
        self.heading = (self.heading - twist).rem_euclid(TAU);
        self.lean(tall, tall * k);
        // One can't come closer to a point near the horizon by looking level.
        let least = steep.clamp(0.08, 0.3);
        for _ in 0..4 { self.pitch -= (least + self.aim(at).y).max(0.); }
        // Lower down the height counts, or one would back off over the roofs.
        let lower = tall * k / -self.aim(at).y.min(-0.08);
        let distance = distance.powf(true_to_fingers) * lower.powf(1. - true_to_fingers);
        // The way up turns a little with the place.
        for _ in 0..3 { (self.lat, self.lon, self.height) = geo::geographic(point - self.ray(at) * distance); }
        let free = self.floor_below(world) + world.town.roofs(self.lat, self.lon).max(ROOFS);
        if self.height < free { (self.height, self.touch.anchor) = (free, None); }
        self.height = self.height.min(CEILING);
        if ln > 0. { self.touch.land = None; }
    }

    fn floor_below(&mut self, world: World) -> f64 {
        self.over(world);
        self.floor
    }

    /// Between the street and the sky: straight up, and down to a street.
    fn climb(&mut self, over: f64, ln: f64, world: World) {
        if ln > 0. {
            if over <= STANDING { self.home = Some(Site { lat: self.lat, lon: self.lon, heading: self.heading }); }
            let next = over * (grip(over) * ln).exp();
            self.touch.land = None;
            self.touch.anchor = None;
            self.height += next - over;
            return self.lean(over, next);
        }
        if self.touch.land.is_none() { self.touch.land = self.seek(over, world); }
        let Some(site) = self.touch.land else {
            // Not before it is known where there is room.
            let next = (over * (grip(over) * ln).exp()).max(over.min(ROOFS));
            self.height += next - over;
            return self.lean(over, next);
        };
        let base = world.ground.top(site.lat, site.lon).unwrap_or(self.floor);
        let tall = (self.height - base).max(EYE + 1e-3);
        let next = (tall * (grip(tall) * ln).exp()).max(EYE);
        // All of the way there above the roofs.
        let share = |h: f64| if tall > ROOFS { ((h - ROOFS) / (SKY - ROOFS)).clamp(0., 1.) } else { h - EYE };
        let left = share(next) / share(tall);
        let [x, y] = self.to(site.lat, site.lon);
        self.step(x * (1. - left), y * (1. - left));
        let turned = 1. - (next / EYE).ln() / (tall / EYE).ln();
        self.heading = (self.heading + wrap(site.heading - self.heading) * turned).rem_euclid(TAU);
        let roofs = world.town.roofs(self.lat, self.lon) * (x.hypot(y) * left / 10.).min(1.);
        self.height = base + next.max(roofs);
        self.lean(tall, next);
        self.touch.anchor = None;
        if next <= EYE { (self.touch.land, self.touch.pull, self.touch.coasting) = (None, 0., false); }
    }

    /// Where to come down: back where one was, else on the street next to
    /// what the fingers point at.
    fn seek(&self, over: f64, world: World) -> Option<Site> {
        let (lat, lon) = if over <= ROOFS { (self.lat, self.lon) } else {
            let (lat, lon, _) = self.touch.anchor.unwrap_or_else(|| self.pick(self.touch.at, world)).0;
            (lat, lon)
        };
        if let Some(home) = self.home {
            let [x, y] = Self { lat: home.lat, lon: home.lon, ..self.clone() }.to(lat, lon);
            let (s, c) = home.heading.sin_cos();
            let ahead = if over <= ROOFS { 0. } else { GAZE };
            if (x - s * ahead).hypot(y + c * ahead) < 30. { return Some(home); }
        }
        if !world.town.knows(lat, lon) { return None; }
        world.town.land(lat, lon, self.heading, world.ground)
            .or_else(|| (!world.town.solid(lat, lon, EYE)).then_some(Site { lat, lon, heading: self.heading }))
    }

    /// Whether a shortcut or the wheel still moves it.
    pub fn moving(&self) -> bool {
        self.touch.pull != 0. || self.touch.coasting || self.glide.is_some()
    }

    /// Around where the map should know its streets, besides the camera.
    pub fn goal(&self) -> Option<(f64, f64)> {
        let t = &self.touch;
        t.land.map(|l| (l.lat, l.lon)).or(t.anchor.map(|a| (a.0.0, a.0.1))).or(self.ride.as_ref().map(|r| (r.lat, r.lon)))
    }

    // ---------------------------------------------------------------- look

    /// Turns by radians: the head on the street, from above around what is in
    /// the middle.
    pub fn look(&mut self, right: f64, up: f64, world: World) {
        for (sum, v) in self.touch.flow.iter_mut().zip([0., 0., 0., 0., right, up]) { *sum += v; }
        self.turn(right, up, world);
    }

    fn turn(&mut self, right: f64, up: f64, world: World) {
        let over = self.over(world);
        let was = self.free.then(|| self.clone());
        let mut orbit = between(over, 8., 60.);
        let mut level = (FRAC_PI_2 - 1e-3) * (1. - orbit) - 0.1 * orbit;
        if self.free {
            // Towards the horizon there is no middle to go around.
            orbit *= (-self.pitch / 0.3).clamp(0., 1.);
            level = FRAC_PI_2 - 1e-3;
            self.tilted |= up != 0. && over > ROOFS / 2.;
        }
        let pitch = (self.pitch + up).clamp(-FRAC_PI_2 + 1e-3, level.max(self.pitch));
        if let Some(ride) = &mut self.ride {
            (ride.yaw, ride.turning) = (wrap(ride.yaw + right), false);
            self.pitch = pitch;
            return;
        }
        let reach = orbit * over / (-self.forward().y).max(0.15);
        let middle = self.forward() * reach;
        self.heading = (self.heading + right).rem_euclid(TAU);
        self.pitch = pitch;
        let off = middle - self.forward() * reach;
        self.step(off.x, off.z);
        self.height += off.y;
        if orbit > 0. {
            self.touch.anchor = None;
            let floor = self.floor_below(world);
            let least = if over > LOW { world.town.roofs(self.lat, self.lon).clamp(LOW, over) } else { CLEARANCE };
            self.height = self.height.max(floor + least);
            if let Some(was) = was { self.stay_out(&was, world); }
        }
    }

    pub fn level(&mut self, world: World) {
        self.tilted = false;
        self.pitch = -tilt(self.over(world).max(EYE));
        if let Some(ride) = &mut self.ride { ride.yaw = 0.; }
    }

    // ---------------------------------------------------------------- move

    /// Drives off along the nearest street, or stops. False without a street.
    pub fn set_ride(&mut self, on: bool, world: World) -> bool {
        if on == self.riding() { return true; }
        self.touch = Touch::default();
        self.glide = None;
        self.arrival = None;
        self.velocity = [0.; 2];
        if !on {
            self.ride = None;
            return true;
        }
        let over = self.over(world);
        let (lat, lon) = if over <= ROOFS { (self.lat, self.lon) } else {
            let (lat, lon, _) = self.pick([0.; 2], world).0;
            (lat, lon)
        };
        let Some(site) = world.town.land(lat, lon, self.heading, world.ground) else { return false };
        let ground = world.ground.top(site.lat, site.lon).unwrap_or(self.floor);
        // Away from a dead end.
        let open = |h: &f64| aim(world.town.tiles(), (site.lat, site.lon), *h, 7., 0.).is_some();
        let heading = [site.heading, site.heading + PI].into_iter().find(open).unwrap_or(site.heading);
        let mut ride = Ride { lat: site.lat, lon: site.lon, ground, heading, speed: 0., over: over.max(SEAT), yaw: wrap(self.heading - heading), turning: over < ROOFS, lag: DVec3::ZERO, lift: 0., lost: 0. };
        let eye = self.clone();
        self.sit(&ride);
        let [x, y] = self.to(eye.lat, eye.lon);
        ride.lag = DVec3::new(x, eye.height - self.height, y);
        self.sit(&ride);
        self.ride = Some(ride);
        true
    }

    /// Where the camera belongs on a ride: in the car, straight above it, and
    /// from the roofs on so far back that it is in the middle.
    fn sit(&mut self, r: &Ride) {
        (self.lat, self.lon, self.height) = (r.lat, r.lon, r.ground + r.over + r.lift + r.lag.y);
        self.heading = (r.heading + r.yaw).rem_euclid(TAU);
        let back = r.over / tilt(r.over).tan() * between(r.over, ROOFS, SKY);
        let (s, c) = self.heading.sin_cos();
        self.step(r.lag.x - s * back, r.lag.z + c * back);
    }

    /// From where, where to and how fast a ride goes.
    pub fn course(&self) -> Option<(f64, f64, f64, f64)> {
        self.ride.as_ref().map(|r| (r.lat, r.lon, r.heading, r.speed))
    }

    fn drive(&mut self, dt: f64, input: &Input, aim: Option<Aim>, world: World) {
        let Some(mut r) = self.ride.take() else { return };
        // The car is where the camera would be with nothing in between.
        let mut car = Self { lat: r.lat, lon: r.lon, height: r.ground, ..self.clone() };
        let known = world.town.knows(r.lat, r.lon);
        let wish = if aim.is_some() { 12. * if input.fast || input.ahead > 0. { 2.5 } else { 1. } } else { 0. };
        r.lost = if aim.is_none() && known { r.lost + dt } else { 0. };
        if let Some(aim) = aim { r.heading = (r.heading + (wrap(aim.heading - r.heading) * 2.6).clamp(-1.1, 1.1) * dt).rem_euclid(TAU); }
        r.speed += (wish - r.speed) * (1. - (-dt * if wish > 0. { 1.4 } else { 4. }).exp());
        let (s, c) = r.heading.sin_cos();
        car.step(s * r.speed * dt, -c * r.speed * dt);
        (r.lat, r.lon) = (car.lat, car.lon);
        if let Some(g) = world.ground.below(r.lat, r.lon, r.ground + 2.) { r.ground += (g - r.ground) * (1. - (-dt * 9.).exp()); }
        r.lag *= (-dt * 2.5).exp();
        if r.turning { r.yaw *= (-dt * 2.5).exp(); }
        if r.over < STANDING { r.over += (SEAT - r.over) * (1. - (-dt * 4.).exp()); }
        self.sit(&r);
        let want = if r.over < ROOFS { 0. } else {
            let (floor, roofs) = (self.floor_below(world), world.town.roofs(self.lat, self.lon));
            (floor + roofs.max(ROOFS * 0.5) - (self.height - r.lift)).max(0.)
        };
        r.lift += (want - r.lift) * (1. - (-dt * 5.).exp());
        self.sit(&r);
        if r.lost < 1.5 && input.ahead >= 0. { self.ride = Some(r); }
    }

    /// Metres per second.
    pub fn speed(&self, above: f64, fast: bool) -> f64 {
        self.ride.as_ref().map_or((above * 0.7).clamp(3.2, 3000.) * if fast { 4. } else { 1. }, |r| r.speed)
    }

    /// What fingers left behind, the wheel and the shortcuts.
    fn flow(&mut self, dt: f64, world: World) {
        let t = &mut self.touch;
        if dt <= 0. { return; }
        if t.down {
            let new = 1. - (-dt * 28.).exp();
            for (v, sum) in t.speed.iter_mut().zip(&mut t.flow) { *v += (std::mem::take(sum) / dt - *v) * new; }
        } else if t.coasting {
            let (at, v) = (t.at, t.speed.map(|v| v.clamp(-6., 6.) * dt));
            for v in &mut t.speed { *v *= (-dt * 4.5).exp(); }
            t.coasting = t.speed.iter().zip(REST).any(|(v, rest)| v.abs() > rest);
            self.zoom(at, [at[0] + v[1], at[1] + v[2]], v[0], v[3], world);
            if v[4] != 0. || v[5] != 0. { self.turn(v[4], v[5], world); }
        } else if t.pull != 0. {
            if let Some(height) = t.target {
                // More than enough: the street ends it.
                t.pull = apart((self.height - self.floor).max(EYE), height) - if height <= EYE { 0.5 } else { 0. };
            }
            let most = (t.haste * 0.9).min(3.) * dt;
            let part = (t.pull * (1. - (-dt * t.haste).exp())).clamp(-most, most);
            let part = if t.pull.abs() < 0.004 { t.pull } else { part };
            let (at, before) = (t.at, self.height);
            self.zoom(at, at, part, 0., world);
            let t = &mut self.touch;
            // Waits for the streets to load, but not at either end.
            let waits = (!self.free || t.target.is_some()) && part < 0. && self.ride.is_none() && t.land.is_none() && t.pull != 0. && self.height == before;
            if t.pull != 0. && !waits { t.pull -= part; }
            if waits && before - self.floor <= EYE + 0.05 { t.pull = 0.; }
            if t.pull == 0. { t.anchor = None; }
        } else if t.settles {
            t.settles = false;
            let over = self.height - self.floor;
            if !self.free && self.ride.is_none() && over > EYE + 0.05 && over < LOW { (self.touch.pull, self.touch.haste, self.touch.target) = (-1., 5., None); }
        }
    }

    /// Moves on by `dt` seconds. `aim` is where the road goes, for a ride.
    /// Returns whether anything changed.
    pub fn update(&mut self, dt: f64, input: &Input, world: World, aim: Option<Aim>) -> bool {
        let before = (self.lat, self.lon, self.height, self.heading, self.pitch);
        let dt = dt.clamp(0., 0.1);
        if self.drop {
            let Some(g) = world.ground.top(self.lat, self.lon) else { return false };
            self.overlook(g, world);
            return true;
        }
        if !input.idle() { self.arrival = None; }
        self.over(world);
        self.flow(dt, world);
        if input.up != 0. { self.lift(input.up * dt, world); }
        if self.riding() {
            self.drive(dt, input, aim, world);
        } else if let Some(mut glide) = self.glide.take() {
            glide.t = (glide.t + dt / 0.9).min(1.);
            let k = glide.t * glide.t * (3. - 2. * glide.t);
            [self.lat, self.lon, self.height] = std::array::from_fn(|i| glide.from[i] + (glide.to[i] - glide.from[i]) * k);
            if glide.t < 1. { self.glide = Some(glide); }
        } else {
            self.walk(dt, input, world);
        }
        before != (self.lat, self.lon, self.height, self.heading, self.pitch) || self.glide.is_some()
    }

    /// The keys zoom about the middle, and into the street below.
    fn lift(&mut self, by: f64, world: World) {
        if !self.touch.settles { self.touch = Touch { settles: true, ..Default::default() }; }
        self.touch.pull = 0.;
        self.zoom([0.; 2], [0.; 2], by * 1.3, 0., world);
    }

    fn walk(&mut self, dt: f64, input: &Input, world: World) {
        let over = self.over(world);
        let speed = self.speed(over, input.fast);
        let (s, c) = self.heading.sin_cos();
        let long = input.right.hypot(input.ahead).max(1.);
        let wish = [c * input.right + s * input.ahead, s * input.right - c * input.ahead].map(|v| v / long * speed);
        let ease = 1. - (-dt * 9.).exp();
        for (v, wish) in self.velocity.iter_mut().zip(wish) { *v += (wish - *v) * ease; }
        if wish == [0.; 2] && self.velocity[0].hypot(self.velocity[1]) < speed * 0.01 { self.velocity = [0.; 2]; }
        if self.velocity != [0.; 2] {
            let was = self.clone();
            // Along a wall rather than through it. Who is inside may leave.
            let free = |c: &Self| !world.town.solid(c.lat, c.lon, over) || world.town.solid(was.lat, was.lon, over);
            for v in [self.velocity, [self.velocity[0], 0.], [0., self.velocity[1]], [0.; 2]] {
                (self.lat, self.lon) = (was.lat, was.lon);
                self.step(v[0] * dt, v[1] * dt);
                if free(self) { break; }
            }
            let floor = self.floor;
            // Low flight follows the land, high flight keeps its height.
            self.owed += (self.floor_below(world) - floor) * (1. - between(over, ROOFS, 400.));
            (self.touch.land, self.touch.anchor) = (None, None);
            if over > ROOFS { self.home = None; }
        }
        let still = !self.touch.down && !self.touch.coasting && self.touch.pull == 0. && input.up == 0.;
        if over <= STANDING && still {
            self.owed = 0.;
            let gap = self.floor + EYE - self.height;
            // Kerbs and steps are climbed, not jumped.
            self.height += if gap.abs() < 1e-4 { gap } else { gap * ease };
        } else {
            let part = if self.owed.abs() < 1e-3 { self.owed } else { self.owed * ease };
            self.owed -= part;
            self.height += part;
        }
        self.height = self.height.max(self.floor + CLEARANCE).min(CEILING);
    }
}

/// Slower than this per second is standing still.
const REST: Flow = [0.02, 0.01, 0.01, 0.01, 0.01, 0.01];

#[cfg(test)]
mod tests {
    use super::*;
    use map_runtime::ground::sample::{slope, TILE};
    use crate::town::tests::town;

    fn camera(u: f64, v: f64, height: f64) -> Camera {
        let (lat, lon) = TILE.at(u, v);
        Camera::new(&Place { lat: lat.to_degrees(), lon: lon.to_degrees(), height, heading: 90., pitch: -2. }, false)
    }

    /// From above, looking the way one does there.
    fn above(u: f64, v: f64, over: f64) -> Camera {
        let mut c = camera(u, v, 270. + 10. * u + over);
        c.pitch = -tilt(over);
        c
    }

    struct Place3(Ground, Town);

    impl Place3 {
        fn new() -> Self {
            Self(slope(), town())
        }

        fn world(&self) -> World<'_> {
            World { ground: &self.0, town: &self.1 }
        }

        fn run(&self, c: &mut Camera, seconds: f64, input: Input) {
            for _ in 0..(seconds * 60.) as usize {
                let was = c.clone();
                c.update(1. / 60., &input, self.world(), None);
                self.sane(&was, c);
            }
        }

        /// No jump, not underground and not in a wall.
        fn sane(&self, was: &Camera, c: &Camera) {
            let over = c.height - self.0.below(c.lat, c.lon, c.height + 0.7).unwrap_or(c.floor);
            assert!(over >= CLEARANCE - 1e-6, "{over} m");
            assert!(!self.1.solid(c.lat, c.lon, over), "in a wall at {over} m");
            let far = c.eye().distance(was.eye());
            assert!(far < 0.3 + over * 0.27, "jumped {far} m at {over} m");
            assert!(wrap(c.heading - was.heading).abs() < 0.12 && (c.pitch - was.pitch).abs() < 0.08, "spun at {over} m");
        }
    }

    const AHEAD: Input = Input { right: 0., up: 0., ahead: 1., fast: false };
    const STILL: Input = Input { right: 0., up: 0., ahead: 0., fast: false };

    #[test]
    fn looks_level_on_the_street_and_steeper_with_height() {
        let mut last = tilt(EYE);
        assert!((0.02..0.05).contains(&last));
        for i in 1..200 {
            let h = EYE * 1.05f64.powi(i);
            let now = tilt(h);
            assert!(now > last && now - last < 0.03, "{h} m");
            last = now;
        }
        assert!((0.7..0.9).contains(&tilt(400.)) && (1.0..1.3).contains(&tilt(TOP)));
        assert!((apart(EYE, BIRD) + apart(BIRD, EYE)).abs() < 1e-9 && (3.0..4.5).contains(&apart(EYE, BIRD)));
    }

    #[test]
    fn the_ground_sticks_to_the_fingers() {
        let p = Place3::new();
        let mut c = above(0.05, 0.5, 300.);
        c.grab();
        let from = [0.3, -0.35];
        let (held, _) = c.pick(from, p.world());
        let mut at = from;
        for i in 0..36 {
            let to = [from[0] - 0.01 * f64::from(i), from[1] + 0.012 * f64::from(i)];
            let before = c.eye().distance(geo::ecef(held.0, held.1, held.2));
            c.pinch(at, to, 0.012, 0.01, p.world());
            let after = c.eye().distance(geo::ecef(held.0, held.1, held.2));
            // Twice the spread, half the distance.
            assert!(((before / after).ln() - 0.012).abs() < 1e-4, "{i}");
            at = to;
            let now = c.pick(at, p.world()).0;
            assert!(geo::ecef(now.0, now.1, now.2).distance(geo::ecef(held.0, held.1, held.2)) < 0.5, "{i}");
        }
        assert!(wrap(c.heading - FRAC_PI_2 + 0.36).abs() < 1e-6);
    }

    #[test]
    fn rises_to_a_birds_view_and_returns_to_the_same_spot() {
        let p = Place3::new();
        let mut c = camera(0.35, 0.505, 275.1);
        p.run(&mut c, 0.5, STILL);
        let start = c.clone();
        c.reach(BIRD, p.world());
        p.run(&mut c, 5., STILL);
        assert!((c.height - 274. - BIRD).abs() < 60., "{}", c.height);
        // The eye is off the map by now, and still knows how high it is.
        assert!(p.0.top(c.lat, c.lon).is_none() && (c.above(&p.0) - BIRD).abs() < 60.);
        // What was ahead is in the middle.
        let middle = c.pick([0.; 2], p.world()).0;
        let [x, y] = start.to(middle.0, middle.1);
        assert!((x - 48.).abs() < 15. && y.abs() < 5., "{x} {y}");
        c.reach(EYE, p.world());
        p.run(&mut c, 6., STILL);
        assert!(c.eye().distance(start.eye()) < 0.5 && wrap(c.heading - start.heading).abs() < 0.02, "{}", c.eye().distance(start.eye()));
        assert!((c.pitch + tilt(EYE)).abs() < 0.03);
        assert!(!c.update(1. / 60., &STILL, p.world(), None), "still moving");
    }

    #[test]
    fn comes_down_on_a_street_and_not_in_the_house_pointed_at() {
        let p = Place3::new();
        for over in [120., 400., 1500.] {
            let mut c = above(0.15, 0.45, over);
            c.heading = 1.2;
            // The middle of the house.
            let (lat, lon) = TILE.at(0.5, 0.4);
            let d = geo::ecef(lat, lon, 275.) - c.eye();
            let mut at = [0.; 2];
            for _ in 0..60 {
                let r = c.ray(at);
                let off = d.normalize() - r;
                let axes = [c.ray([at[0] + 0.01, at[1]]) - r, c.ray([at[0], at[1] + 0.01]) - r];
                at = [0, 1].map(|k| (at[k] + off.dot(axes[k]) / axes[k].length_squared() * 0.01).clamp(-3., 3.));
            }
            for _ in 0..14 {
                c.wheel(at, -0.5);
                p.run(&mut c, 0.3, STILL);
            }
            p.run(&mut c, 2., STILL);
            let [u, v] = TILE.fraction(c.lat, c.lon);
            let off = [(u - 0.5) * TILE.metres(), (v - 0.5) * TILE.metres() - 2.];
            assert!(off[0].hypot(off[1]) < 25. && off[1].abs() < 0.3, "from {over} m: {off:?}");
            assert!((c.heading - FRAC_PI_2).abs() < 0.03);
            assert!((c.height - p.0.top(c.lat, c.lon).unwrap() - EYE).abs() < 0.05);
        }
    }

    #[test]
    fn fingers_bring_it_down_too_and_a_touch_stops_it() {
        let p = Place3::new();
        let mut c = above(0.3, 0.55, 300.);
        for _ in 0..4 {
            c.grab();
            for _ in 0..20 {
                let was = c.clone();
                c.pinch([0.1, 0.], [0.1, 0.], 0.05, 0., p.world());
                c.update(1. / 60., &STILL, p.world(), None);
                p.sane(&was, &c);
            }
            c.release();
            p.run(&mut c, 0.2, STILL);
        }
        p.run(&mut c, 2., STILL);
        assert!((c.height - p.0.top(c.lat, c.lon).unwrap() - EYE).abs() < 0.05);
        // Zoom stops at release, even after a fast pinch.
        c.grab();
        for _ in 0..12 {
            c.pinch([0.; 2], [0.; 2], -0.06, 0., p.world());
            c.update(1. / 60., &STILL, p.world(), None);
        }
        c.release();
        let released = c.height;
        p.run(&mut c, 0.1, STILL);
        assert!((c.height - released).abs() < 0.01);
        c.grab();
        c.look(0.1, 0., p.world());
        c.update(1. / 60., &STILL, p.world(), None);
        c.release();
        let heading = c.heading;
        p.run(&mut c, 0.1, STILL);
        assert_ne!(c.heading, heading);
        c.grab();
        let stopped = c.eye();
        p.run(&mut c, 0.5, STILL);
        assert!(c.eye().distance(stopped) < 1e-6);
    }

    fn free(mut c: Camera) -> Camera {
        c.free = true;
        c
    }

    #[test]
    fn free_it_comes_down_where_it_is_pointed_and_not_on_a_street() {
        let p = Place3::new();
        let mut c = free(above(0.3, 0.55, 120.));
        for _ in 0..12 {
            c.wheel([0.; 2], -0.4);
            p.run(&mut c, 0.3, STILL);
        }
        p.run(&mut c, 2., STILL);
        let v = TILE.fraction(c.lat, c.lon)[1];
        assert!((v - 0.55).abs() * TILE.metres() < 2., "{v}");
        assert!(wrap(c.heading - FRAC_PI_2).abs() < 1e-6);
        assert!((c.height - p.0.top(c.lat, c.lon).unwrap() - EYE).abs() < 0.05);
        assert!(!c.update(1. / 60., &STILL, p.world(), None), "still moving");
        // A tap on the shortcut is what asks for one.
        c.reach(120., p.world());
        p.run(&mut c, 4., STILL);
        assert!(c.height - c.floor > 100.);
    }

    #[test]
    fn free_it_stays_at_any_height_and_pans_there() {
        let p = Place3::new();
        for over in [3.5, 12., 60.] {
            // East of the bridge.
            let mut c = free(above(0.45, 0.55, over));
            c.grab();
            let (start, held) = (c.clone(), c.pick([0., -0.5], p.world()).0);
            c.pinch([0., -0.5], [0.3, -0.4], 0., 0.2, p.world());
            c.touch.flow = Flow::default();
            c.release();
            p.run(&mut c, 2., STILL);
            assert!((c.height - start.height).abs() < 0.3 + over * 0.1, "{over} m: {}", c.height - start.height);
            assert!(wrap(c.heading - start.heading + 0.2).abs() < 1e-6);
            let now = c.pick([0.3, -0.4], p.world()).0;
            let [x, y] = c.to(held.0, held.1);
            let [u, v] = c.to(now.0, now.1);
            assert!((x - u).hypot(y - v) < 0.5 + over * 0.2, "{over} m: {x} {y}, {u} {v}");
        }
    }

    #[test]
    fn free_it_tilts_past_the_horizon_and_zooming_leaves_that_alone() {
        let p = Place3::new();
        let mut c = free(above(0.3, 0.55, 200.));
        c.look(0., -0.4, p.world());
        let pitch = c.pitch;
        for _ in 0..30 { c.pinch([0.; 2], [0.; 2], 0.05, 0., p.world()); }
        assert!((c.pitch - pitch).abs() < 1e-9 && c.height - c.floor < 60.);
        for _ in 0..20 { c.look(0., 0.1, p.world()); }
        assert!(c.pitch > 0.5);
        c.level(p.world());
        assert!(c.pitch < 0.);
    }

    #[test]
    fn free_it_rises_from_a_street_and_never_enters_a_house() {
        let p = Place3::new();
        let mut c = free(camera(0.5, 0.47, 276.6));
        // The house is ahead, then behind.
        for heading in [0., PI] {
            c.heading = heading;
            for ln in [0.05, -0.05] {
                for _ in 0..90 {
                    c.pinch([0.; 2], [0.; 2], ln, 0., p.world());
                    c.update(1. / 60., &STILL, p.world(), None);
                    assert!(!p.1.solid(c.lat, c.lon, c.height - c.floor), "{heading} {ln}");
                }
            }
            assert!(c.height - c.floor > 40., "{}", c.height - c.floor);
        }
    }

    #[test]
    fn a_twitch_on_the_street_changes_nothing() {
        let p = Place3::new();
        let mut c = camera(0.35, 0.505, 275.1);
        p.run(&mut c, 0.5, STILL);
        let start = c.eye();
        c.grab();
        c.pinch([0.; 2], [0.1, 0.1], -0.1, 0.1, p.world());
        c.update(1. / 60., &STILL, p.world(), None);
        for _ in 0..20 { c.update(1. / 60., &STILL, p.world(), None); }
        c.release();
        p.run(&mut c, 2., STILL);
        assert!(c.eye().distance(start) < 0.1, "{}", c.eye().distance(start));
    }

    #[test]
    fn turns_the_head_below_and_orbits_above() {
        let p = Place3::new();
        let mut c = camera(0.35, 0.505, 275.1);
        let at = c.eye();
        c.look(1., 0.4, p.world());
        assert!(c.eye().distance(at) < 1e-6 && c.pitch > 0.3);
        let mut c = above(0.3, 0.55, 300.);
        let middle = c.pick([0.; 2], p.world()).0;
        c.look(1.3, -0.3, p.world());
        let now = c.pick([0.; 2], p.world()).0;
        assert!(geo::ecef(now.0, now.1, now.2).distance(geo::ecef(middle.0, middle.1, middle.2)) < 8.);
    }

    #[test]
    fn walks_uphill_at_eye_height_and_stops() {
        let p = Place3::new();
        let mut c = camera(0.5, 0.5, 276.6);
        p.run(&mut c, 10., AHEAD);
        let [u, _] = TILE.fraction(c.lat, c.lon);
        assert!(((u - 0.5) * TILE.metres() - 32.).abs() < 1.5, "{}", (u - 0.5) * TILE.metres());
        assert!((c.height - p.0.top(c.lat, c.lon).unwrap() - EYE).abs() < 0.02);
        p.run(&mut c, 2., STILL);
        assert!(!c.update(1. / 60., &STILL, p.world(), None), "still moving");
        // Against the house one stays outside.
        let mut c = camera(0.5, 0.47, 276.6);
        c.heading = 0.1;
        p.run(&mut c, 15., AHEAD);
        assert!(TILE.fraction(c.lat, c.lon)[1] > 0.45);
    }

    #[test]
    fn a_link_under_a_bridge_survives_a_late_lower_floor_until_the_first_input() {
        let ground = slope();
        let mut c = camera(0.10, 0.7, 273.);
        c.height = 276. + CLEARANCE;
        let mut held = c.clone();
        assert!(c.detailed(&ground));
        assert_eq!(c.height, 273.);
        assert!((c.floor - 271.).abs() < 0.01);
        assert!(!c.detailed(&ground));
        held.grab();
        assert!(!held.detailed(&ground));
        assert_eq!(held.height, 276. + CLEARANCE);
        let mut underground = camera(0.10, 0.7, 267.);
        underground.height = 276. + CLEARANCE;
        assert!(!underground.detailed(&ground));
    }

    #[test]
    fn arrives_from_above_once_the_street_is_there() {
        let p = Place3::new();
        let mut c = camera(0.8, 0.5, 0.);
        c.go(&c.place(), true);
        assert!(!c.update(0.1, &STILL, World { ground: &Ground::default(), town: &p.1 }, None) && c.waiting());
        assert!(c.update(0.1, &STILL, p.world(), None) && !c.waiting());
        assert!((c.height - 278. - OVERLOOK).abs() < 1e-6 && c.destination().is_some());
        p.run(&mut c, 1., STILL);
        assert!(c.height > 278. + OVERLOOK - 1.);
        c.arrive(p.world());
        p.run(&mut c, 8., STILL);
        let [x, y] = c.to(TILE.at(0.8, 0.5).0, TILE.at(0.8, 0.5).1);
        assert!((c.height - 279.6).abs() < 0.02 && x.hypot(y) < 0.3, "{} m, off by {x} {y}", c.height);
        assert!(wrap(c.heading - FRAC_PI_2).abs() < 0.02 && !c.moving());
    }

    #[test]
    fn rays_go_through_the_picture() {
        let mut c = camera(0.5, 0.5, 300.);
        c.size = [1600, 900];
        let v = c.view(&slope());
        assert_eq!(v.above, 25.);
        assert!(c.ray([0., 0.]).distance(c.direction()) < 1e-9);
        let p = v.clip() * v.pose.direction(c.ray([0.5, -0.4])).extend(1.);
        assert!((p.x / p.w - 0.5).abs() < 1e-5 && (p.y / p.w + 0.4).abs() < 1e-5);
    }

    #[test]
    fn a_ride_leaves_a_dead_end() {
        let p = Place3::new();
        let mut c = camera(0.975, 0.503, 281.35);
        p.run(&mut c, 0.5, STILL);
        assert!(c.set_ride(true, p.world()));
        assert!(wrap(c.course().unwrap().2 + FRAC_PI_2).abs() < 0.01);
    }

    #[test]
    fn rides_on_from_any_height() {
        let p = Place3::new();
        let mut c = camera(0.32, 0.505, 274.8);
        c.heading = 0.9;
        p.run(&mut c, 0.5, STILL);
        assert!(c.set_ride(true, p.world()));
        let go = |c: &mut Camera, seconds: f64| for _ in 0..(seconds * 60.) as usize {
            let (lat, lon, heading, _) = c.course().unwrap();
            let aim = crate::roads::aim(p.1.tiles(), (lat, lon), heading, 12., 0.);
            let was = c.clone();
            c.update(1. / 60., &STILL, p.world(), aim);
            p.sane(&was, c);
        };
        go(&mut c, 3.);
        assert!((c.height - p.0.top(c.lat, c.lon).unwrap() - SEAT).abs() < 0.1 && c.speed(1., false) > 11.);
        assert!(wrap(c.heading - FRAC_PI_2).abs() < 0.03, "looks ahead by now");
        c.reach(300., p.world());
        go(&mut c, 4.);
        // The car is in the middle.
        let (lat, lon, ..) = c.course().unwrap();
        let middle = c.pick([0.; 2], p.world()).0;
        assert!(geo::ecef(middle.0, middle.1, middle.2).distance(geo::ecef(lat, lon, middle.2)) < 25.);
        c.reach(EYE, p.world());
        go(&mut c, 4.);
        assert!(c.height - p.0.top(c.lat, c.lon).unwrap() < 2.);
    }
}
