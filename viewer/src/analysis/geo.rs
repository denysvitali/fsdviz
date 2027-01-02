//! Geographic registration: where a latitude/longitude sits in the scene
//! at time t (docs/scenery.md). Real scenery (`crate::scenery`) uses
//! it to place OSM buildings and aerial imagery around the car.
//!
//! # API
//!
//! ```ignore
//! let mut reg = Registration::default();        // or the shared `Renderer.scenery.geo(..)`
//! let geo = reg.at(&log.route, f.poses, f.pose.as_ref(), f.time)?;  // None: no GPS or pose
//! let p: Vec3 = geo.to_scene(lat, lon);         // radians → scene metres, y = 0 (road level)
//! let m: Mat4 = geo.enu_to_scene(anchor);       // (east, north, up) metres at `anchor` → scene
//! let (lat, lon) = geo.car();                   // registered car position: pick tiles around it
//! let fade = geo.quality;                       // 0..1, fade photos in and out with it
//! let shown = geo.presence;                     // same for the 3D map, which tolerates metres
//! ```
//!
//! The scene follows the local pose track (`analysis::pose`); GPS only
//! orients and anchors it. Each knot (one per [`KNOT`] seconds) fits a
//! 2-D similarity transform from a local tangent plane at its newest fix to the
//! pose plane over the trailing [`WINDOW`]: recency-weighted Procrustes
//! with Cauchy reweighting (GPS jumps lose their vote), plus GPS heading
//! pairs while moving. A frame blends the two knots before `t`, so the
//! result is continuous, depends only on data at or before `t` (seeking
//! and a rolling live window agree) and never spans a pose gap. A
//! recording is solved as a whole instead ([`drive`]). With GPS
//! but no local poses the pose plane is the route's tangent plane and the
//! fit is exact.
use super::pose::{angle, interpolate, through, PoseSample, Poses};
use super::route::{geographic, local_position, route_index, Fix, LocalPose};
use glam::{Mat4, Vec3, Vec4};

pub mod drive;

/// Knot spacing, seconds.
pub const KNOT: f64 = 1.0;
/// Fixes older than this (seconds before the knot) don't vote.
pub const WINDOW: f64 = 60.0;
/// Recency weight time constant, seconds.
const TAU: f64 = 20.0;
/// Heading and translation follow recent motion faster than scale.
const TRACKING_TAU: f64 = TAU / 6.;
/// Shrink distance corrections towards unity on short or noisy tracks.
const PRIOR_METRES: f64 = 40.0;
const MAX_BIAS: f64 = 0.02;
/// At most this many fixes per knot (10 Hz × WINDOW).
const MAX_FIXES: usize = 600;
/// Bound each backwards scan of the pose or GPS stream.
const MAX_STEPS: usize = 8192;
/// Fixes lie this far ahead of the rear axle, metres, and this many seconds
/// of travel further (docs/scenery.md § Registration).
const AHEAD: f64 = 0.8;
const LEAD: f64 = 0.04;
/// Cauchy scale for position residuals, metres.
const SCALE: f64 = 4.0;
/// Cauchy scale for heading residuals, radians.
const HEADING_SCALE: f64 = 0.2;
/// A heading pair weighs like two points this far apart (metres).
const LEVER: f64 = 10.0;
/// Assumed GPS heading noise while moving, radians.
const HEADING_NOISE: f64 = 0.05;
/// The car keeps its heading at rest, but it can be off by this much for
/// minutes, so repeating it proves nothing. Radians.
const RESTING_NOISE: f64 = 0.07;
/// A resting heading's vote on the rotation, against a moving one's.
const RESTING_WEIGHT: f64 = 0.02;
/// Residuals below this are overfitting, not accuracy (metres).
const MIN_NOISE: f64 = 1.5;
/// Quality is judged by the expected error this far from the car.
const REACH: f64 = 200.0;
/// Expected errors (metres at [`REACH`]) between which the map fades out.
const LOST: [f64; 2] = [18.0, 30.0];
/// Moving: headings are independent from this speed (m/s).
const MOVING: f64 = 2.0;
/// Pair each GPS fix with the distance travelled in this many seconds.
const SPEED_SPAN: f64 = 0.5;
/// Some receivers report a filtered course this far behind the fix, seconds.
const HEADING_LAG: f64 = 0.58;
/// A live rollover must still be able to fit both knots of the next
/// frame, including the motion before their oldest fix.
pub const HISTORY: f64 = WINDOW + 2. * KNOT + HEADING_LAG;

/// The registered transform at one time. Cheap to copy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeoFrame {
    /// Tangent-plane origin (lat, lon radians) of the transform.
    anchor: (f64, f64),
    /// Anchor plane → pose plane rotation and translation.
    cos: f64,
    sin: f64,
    tx: f64,
    ty: f64,
    /// Car position in the pose plane, east and north.
    car: (f64, f64),
    /// Sine and cosine of the heading, shared by every projected point.
    heading: (f64, f64),
    /// 0 (unusable) … 1 (expected error ≤ 2 m at 200 m).
    pub quality: f32,
    /// Expected position error at 200 m from the car, metres.
    pub error: f32,
    /// 0 (lost) … 1: how much of the drawn map to show. A map a few
    /// metres off beats an empty scene.
    pub presence: f32,
    /// Scene-frame refinement on top of the fit (the imagery road snap
    /// and the manual nudge): rotation about the car, then lateral and
    /// forward metres.
    fix: Fix2,
}

/// A small rigid correction in the scene frame around the car.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Fix2 {
    sin: f64,
    cos: f64,
    right: f64,
    forward: f64,
}

impl GeoFrame {
    /// The same frame refined by `yaw` radians (counterclockwise seen from
    /// above, about the car), then `right` and `forward` metres.
    pub fn corrected(self, right: f64, forward: f64, yaw: f64) -> GeoFrame {
        let (sin, cos) = yaw.sin_cos();
        GeoFrame { fix: Fix2 { sin, cos, right, forward }, ..self }
    }

    /// Shows only this share of the map.
    pub fn faded(self, share: f32) -> GeoFrame {
        GeoFrame { presence: self.presence * share, ..self }
    }

    /// The map moved by so many metres east and north.
    pub fn moved(self, e: f64, n: f64) -> GeoFrame {
        GeoFrame { tx: self.tx + self.cos * e - self.sin * n, ty: self.ty + self.sin * e + self.cos * n, ..self }
    }

    /// Rotation of the registered map relative to the pose plane, before
    /// turning into the car's local frame.
    pub fn map_rotation(&self) -> f64 {
        self.sin.atan2(self.cos) + self.fix.sin.atan2(self.fix.cos)
    }

    /// Spend GPS corrections in proportion to local travel when creeping
    /// or catching up. A newly recovered fix can also shift a moving car's
    /// map by many metres during one knot. Give it the same motion cap.
    pub(crate) fn follow(self, previous: Self, dt: f64, speed: f64, catching_up: bool) -> Self {
        if self.presence.min(previous.presence) < 0.3 { return self; }
        // Compare both fits at the same geographic point, under the
        // current car. Their tangent-plane origins can be far apart.
        let anchor = self.car();
        let (x, y) = previous.plane(anchor.0, anchor.1);
        let (dx, dy) = (self.car.0 - x, self.car.1 - y);
        let angle0 = previous.sin.atan2(previous.cos);
        let turn = angle(self.sin.atan2(self.cos) - angle0);
        let distance = dx.hypot(dy);
        if !catching_up && speed >= MOVING && distance <= SCALE * dt / KNOT && turn.abs() <= HEADING_NOISE * dt / KNOT {
            return self;
        }
        let travel = (self.car.0 - previous.car.0).hypot(self.car.1 - previous.car.1);
        // A visible map can still have no reliable heading. In that
        // case odometry alone carries it through the manoeuvre.
        if travel == 0. || self.quality == 0. {
            return Self { anchor: previous.anchor, cos: previous.cos, sin: previous.sin,
                tx: previous.tx, ty: previous.ty, ..self };
        }
        // How many metres of travel it would take to recover at parking
        // speed. After a GPS outage that can be several blocks. As we
        // accelerate, catch up faster until the last few metres of error.
        let needed = (distance / 0.09).max(turn.abs() / 0.002);
        let catch_up = super::terrain::smoothstep(speed, MOVING, 6.)
            * super::terrain::smoothstep(needed, 20., 50.);
        // Cap queued motion even if it arrives in one packet.
        let budget = travel.min(6. * dt) * f64::from(self.quality) * (1. + 2. * catch_up);
        if needed <= budget { return self; }
        let share = budget / needed;
        let (sin, cos) = (angle0 + turn * share).sin_cos();
        Self { anchor, cos, sin, tx: x + dx * share, ty: y + dy * share, ..self }
    }

    /// The correction (right, forward, yaw) that makes `other` place the
    /// map like this frame, both for the same car pose.
    pub fn relative(&self, other: &GeoFrame) -> (f64, f64, f64) {
        let (lat, lon) = other.car();
        let (x, z) = self.scene64(lat, lon);
        (x, -z, angle(self.map_rotation() - other.map_rotation()))
    }

    /// Pose-plane position of a geographic point.
    fn plane(&self, lat: f64, lon: f64) -> (f64, f64) {
        let (e, n) = local_position(self.anchor, (lat, lon));
        (self.cos * e - self.sin * n + self.tx, self.sin * e + self.cos * n + self.ty)
    }

    /// Scene (x, z) in f64.
    fn scene64(&self, lat: f64, lon: f64) -> (f64, f64) {
        let (e, n) = self.plane(lat, lon);
        let (de, dn) = (e - self.car.0, n - self.car.1);
        let (s, c) = self.heading;
        let (x, z) = (de * s - dn * c, -de * c - dn * s);
        let f = &self.fix;
        // Scene x is right, −z forward: counterclockwise from above turns
        // forward (−z) toward left (−x).
        (f.cos * x + f.sin * z + f.right, -f.sin * x + f.cos * z - f.forward)
    }

    /// Scene position (y = 0) of `lat`/`lon` in radians.
    pub fn to_scene(&self, lat: f64, lon: f64) -> Vec3 {
        let (x, z) = self.scene64(lat, lon);
        Vec3::new(x as f32, 0.0, z as f32)
    }

    /// Maps local east/north/up metres around `anchor` (lat, lon radians)
    /// into the scene: mesh a tile once around its centre, then place it
    /// with this matrix every frame. Columns: east, north, up, origin.
    pub fn enu_to_scene(&self, anchor: (f64, f64)) -> Mat4 {
        const STEP: f64 = 100.0;
        let (ox, oz) = self.scene64(anchor.0, anchor.1);
        let axis = |e: f64, n: f64| {
            let (lat, lon) = geographic(anchor, e, n);
            let (x, z) = self.scene64(lat, lon);
            Vec4::new(((x - ox) / STEP) as f32, 0.0, ((z - oz) / STEP) as f32, 0.0)
        };
        Mat4::from_cols(axis(STEP, 0.0), axis(0.0, STEP), Vec4::Y, Vec4::new(ox as f32, 0.0, oz as f32, 1.0))
    }

    /// What the map shows at a point of the pose plane, (lat, lon) radians.
    pub fn ground(&self, east: f64, north: f64) -> (f64, f64) {
        let (de, dn) = (east - self.car.0, north - self.car.1);
        let (s, c) = self.heading;
        let f = &self.fix;
        let (x, z) = (de * s - dn * c - f.right, -de * c - dn * s + f.forward);
        let (x, z) = (f.cos * x - f.sin * z, f.sin * x + f.cos * z);
        let (x, y) = (x * s - z * c + self.car.0 - self.tx, -x * c - z * s + self.car.1 - self.ty);
        geographic(self.anchor, self.cos * x + self.sin * y, -self.sin * x + self.cos * y)
    }

    /// The car's registered position (lat, lon radians).
    pub fn car(&self) -> (f64, f64) {
        let (x, y) = (self.car.0 - self.tx, self.car.1 - self.ty);
        geographic(self.anchor, self.cos * x + self.sin * y, -self.sin * x + self.cos * y)
    }
}

/// One knot's fit. The anchor is its newest fix.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Knot {
    anchor: (f64, f64),
    theta: f64,
    /// Geographic metres per metre of local motion.
    scale: f64,
    t: (f64, f64),
    quality: f64,
    /// Of the map, while this knot is alone at a gap.
    presence: f64,
    error: f64,
    newest: f64,
    /// The oldest fix that voted.
    oldest: f64,
}

impl Knot {
    /// The same mapping expressed from another anchor nearby.
    fn rebased(&self, anchor: (f64, f64)) -> Knot {
        let (dx, dy) = local_position(self.anchor, anchor);
        let (s, c) = self.theta.sin_cos();
        Knot { anchor, t: ((c * dx - s * dy) / self.scale + self.t.0, (s * dx + c * dy) / self.scale + self.t.1), ..*self }
    }
}

/// What a knot was computed from: a rolled or growing live window
/// invalidates it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Signature {
    fixes: usize,
    first: u64,
    poses: usize,
    local: bool,
}

fn signature(route: &[Fix], poses: Poses<'_>, time: f64) -> Signature {
    let fixes = route.partition_point(|f| f.time <= time);
    let first = route.first().map_or(0, |f| f.time.to_bits() ^ f.lat.to_bits());
    let (poses, local) = match poses {
        Poses::Local(p) => (p.partition_point(|p| p.time <= time), true),
        Poses::Gps(_) => (0, false),
    };
    Signature { fixes, first, poses, local }
}

/// One fix matched with the pose plane.
#[derive(Clone, Copy, Debug)]
struct Pair {
    /// Anchor tangent plane, metres.
    a: (f64, f64),
    /// Pose plane, metres.
    b: (f64, f64),
    /// Map rotation implied by GPS course, paired with the current
    /// local heading or the one earlier by HEADING_LAG.
    heading: Option<[f64; 2]>,
    /// Whether the car moved.
    moving: bool,
    weight: f64,
}

impl Pair {
    fn residual(&self, c: f64, s: f64, t: (f64, f64)) -> f64 {
        let (x, y) = self.a;
        (c * x - s * y + t.0 - self.b.0).hypot(s * x + c * y + t.1 - self.b.1)
    }

    /// A fix and its distance along one continuous local pose segment.
    /// Position, speed and antenna offset always belong to the fix time.
    fn local(poses: &[LocalPose], f: &Fix, a: (f64, f64), weight: f64) -> Option<(Self, f64)> {
        let p = interpolate(poses, f.time)?;
        let speed = interpolate(poses, f.time - SPEED_SPAN)
            .map_or(0., |b| (p.meters - b.meters).max(0.) / SPEED_SPAN);
        let moving = speed >= MOVING;
        let heading = f.heading.is_finite().then(|| {
            let earlier = if moving {
                interpolate(poses, f.time - HEADING_LAG).map_or(p.heading, |b| b.heading)
            } else {
                p.heading
            };
            [p.heading, earlier].map(|h| angle(h - f64::from(f.heading)))
        });
        Some((Pair { a, b: antenna(&p, speed), heading, moving, weight }, p.meters))
    }
}

/// Compare changes across five distinct fixes (about half a second).
/// This cancels the unknown rotation of the local plane. Stick with
/// synchronous course unless the earlier heading clearly fits better.
fn heading_vote(pairs: &[Pair]) -> usize {
    let mut error = [0.; 2];
    for (a, b) in pairs.iter().zip(pairs.iter().skip(5)) {
        if !a.moving || !b.moving { continue; }
        let (Some(x), Some(y)) = (a.heading, b.heading) else { continue };
        for i in 0..2 {
            error[i] += angle(x[i] - y[i]).abs().min(0.1);
        }
    }
    usize::from(error[1] + 0.1 < 0.8 * error[0])
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Fit {
    theta: f64,
    /// RMS distance of the local poses from their weighted centre, metres.
    baseline: f64,
    /// Geographic metres per metre of local motion.
    scale: f64,
    t: (f64, f64),
    quality: f64,
    error: f64,
    /// By at least three fixes, or one and the heading of a car at rest.
    supported: bool,
}

/// Weighted 2-D Procrustes with three Cauchy reweighting rounds.
fn fit(pairs: &[Pair], fixed_scale: Option<f64>) -> Option<Fit> {
    let vote = heading_vote(pairs);
    let mut robust = vec![1.0; pairs.len()];
    let mut heading_robust = vec![1.0; pairs.len()];
    let mut result = None;
    for _ in 0..3 {
        let (mut w, mut w2, mut a, mut b) = (0.0, 0.0, (0.0, 0.0), (0.0, 0.0));
        for (p, r) in pairs.iter().zip(&robust) {
            let k = p.weight * r;
            w += k;
            w2 += k * k;
            a = (a.0 + k * p.a.0, a.1 + k * p.a.1);
            b = (b.0 + k * p.b.0, b.1 + k * p.b.1);
        }
        if w <= 0.0 {
            return None;
        }
        let (a, b) = ((a.0 / w, a.1 / w), (b.0 / w, b.1 / w));
        let (mut cross, mut dot, mut spread) = (0.0, 0.0, 0.0);
        let mut motion = 0.;
        for (p, r) in pairs.iter().zip(&robust) {
            let k = p.weight * r;
            let (ax, ay, bx, by) = (p.a.0 - a.0, p.a.1 - a.1, p.b.0 - b.0, p.b.1 - b.1);
            cross += k * (ax * by - ay * bx);
            dot += k * (ax * bx + ay * by);
            motion += k * (bx * bx + by * by);
            spread += k * (ax * ax + ay * ay);
        }
        // Regress geographic distance on local motion. Heading samples
        // contribute to rotation only. GPS-only tracks already use metres.
        let scale = fixed_scale.unwrap_or_else(|| {
            let prior = w * PRIOR_METRES.powi(2);
            ((cross.hypot(dot) + prior) / (motion + prior)).clamp(1. - MAX_BIAS, 1. + MAX_BIAS)
        });
        let (mut hw, mut hw2) = (0.0, 0.0);
        let mut resting = false;
        for (p, r) in pairs.iter().zip(&heading_robust) {
            if let Some(heading) = p.heading {
                let k = p.weight * r * if p.moving { 1. } else { RESTING_WEIGHT };
                if p.moving {
                    hw += k;
                    hw2 += k * k;
                } else {
                    resting = true;
                }
                let d = heading[vote];
                cross += k * LEVER * LEVER * d.sin();
                dot += k * LEVER * LEVER * d.cos();
            }
        }
        if cross.hypot(dot) < 1e-9 {
            return None;
        }
        let theta = cross.atan2(dot);
        let (s, c) = theta.sin_cos();
        let (s, c) = (s / scale, c / scale);
        let t = (b.0 - (c * a.0 - s * a.1), b.1 - (s * a.0 + c * a.1));
        let mut sq = 0.0;
        for (p, r) in pairs.iter().zip(robust.iter_mut()) {
            let res = p.residual(c, s, t);
            sq += p.weight * *r * res * res;
            *r = 1.0 / (1.0 + (res / SCALE).powi(2));
        }
        for (p, r) in pairs.iter().zip(heading_robust.iter_mut()) {
            if let Some(heading) = p.heading {
                *r = 1.0 / (1.0 + (angle(heading[vote] - theta) / HEADING_SCALE).powi(2));
            }
        }
        // Expected error at REACH: translation noise plus the lever of
        // the rotation's uncertainty (positions' spread, then headings).
        let n = w * w / w2;
        let noise = (sq / w).sqrt().max(MIN_NOISE);
        let spread = (spread / w).sqrt();
        let info = (spread * spread * n) / (noise * noise) + if hw > 0.0 { hw * hw / hw2 / (HEADING_NOISE * HEADING_NOISE) } else { 0.0 }
            + if resting { RESTING_NOISE.powi(-2) } else { 0.0 };
        let sigma_theta = if info > 0.0 { info.sqrt().recip() } else { f64::INFINITY };
        let error = (noise * noise / n + (REACH * sigma_theta).powi(2)).sqrt();
        let quality = if n < 3.0 { 0.0 } else { ((8.0 - error) / 6.0).clamp(0.0, 1.0) };
        result = Some(Fit { theta, baseline: (motion / w).sqrt(), scale, t, quality, error, supported: n >= 3.0 || resting });
    }
    result
}

/// After a GPS outage the old track can still outvote a sustained run of
/// good fixes. If recent motion independently supports the shorter fit,
/// limit the pull of the old translation to one position noise scale.
fn recovery(pairs: &[Pair], long: &Fit, recent: &Fit) -> f64 {
    use super::terrain::smoothstep;
    let shift = (recent.t.0 - long.t.0).hypot(recent.t.1 - long.t.1);
    if shift <= SCALE { return 0.; }
    let (s, c) = recent.theta.sin_cos();
    let (s, c) = (s / recent.scale, c / recent.scale);
    // Newest first. After reweighting, a weight of 1/e marks one
    // tracking time constant. A GPS jump cannot add local travel.
    let mut moving = pairs.iter().take_while(|p| p.weight >= (-1_f64).exp()).filter(|p| p.moving);
    let Some(first) = moving.next() else { return 0. };
    let mut square = first.residual(c, s, recent.t).powi(2);
    let (mut count, mut reach) = (1, 0_f64);
    for p in moving {
        reach = reach.max((p.b.0 - first.b.0).hypot(p.b.1 - first.b.1));
        square += p.residual(c, s, recent.t).powi(2);
        count += 1;
    }
    if count < 4 { return 0.; }
    let noise = (square / f64::from(count)).sqrt();
    (1. - SCALE / shift) * smoothstep(reach, LEVER, 2. * LEVER) * (1. - smoothstep(noise, 0.5 * SCALE, SCALE))
}

/// Estimate distance over a long baseline. Refit at that scale with
/// recent evidence so a bend or heading drift does not drag the map.
/// At low speed the short baseline cannot reliably determine rotation.
fn track(pairs: &mut [Pair]) -> Option<Fit> {
    let long = fit(pairs, None)?;
    for p in pairs.iter_mut() {
        p.weight = p.weight.powf(TAU / TRACKING_TAU);
    }
    let Some(recent) = fit(pairs, Some(long.scale)) else { return Some(long) };
    if recent.quality <= 0.5 { return Some(long); }
    // Repeated headings can make a short, slow manoeuvre look as
    // reliable as a long drive. Keep the long fit until the positions
    // themselves carry more leverage than a heading. Measure that in
    // local odometry so a GPS jump cannot manufacture a baseline.
    let spread = super::terrain::smoothstep(recent.baseline, LEVER, PRIOR_METRES);
    let k = super::terrain::smoothstep(recent.quality, 0.5, 0.9) * spread.max(recovery(pairs, &long, &recent));
    let mix = |a: f64, b: f64| a + k * (b - a);
    Some(Fit {
        theta: long.theta + k * angle(recent.theta - long.theta),
        baseline: mix(long.baseline, recent.baseline),
        scale: long.scale,
        t: (mix(long.t.0, recent.t.0), mix(long.t.1, recent.t.1)),
        quality: mix(long.quality, recent.quality),
        error: mix(long.error, recent.error),
        supported: long.supported,
    })
}

/// Start of the continuous pose segment containing `time` (the gap
/// sample's time), or −∞ when none within the window.
fn segment_start(poses: &[LocalPose], time: f64) -> f64 {
    let Some(mut i) = route_index(poses, time) else { return f64::INFINITY };
    for _ in 0..MAX_STEPS {
        let p = &poses[i];
        if p.gap {
            return p.time;
        }
        if i == 0 || p.time < time - WINDOW - HEADING_LAG {
            return f64::NEG_INFINITY;
        }
        i -= 1;
    }
    // Too dense to check: only trust the walked stretch.
    poses[i].time
}

/// Where a fix taken at `p` belongs in the pose plane.
fn antenna(p: &PoseSample, speed: f64) -> (f64, f64) {
    if !p.heading.is_finite() { return (p.east, p.north); }
    let (ahead, (sin, cos)) = (AHEAD + LEAD * speed, p.heading.sin_cos());
    (p.east + ahead * cos, p.north + ahead * sin)
}

fn presence(fit: &Fit) -> f64 {
    if fit.supported { 1. - super::terrain::smoothstep(fit.error, LOST[0], LOST[1]) } else { 0. }
}

/// The fit at `time` from the evidence before it.
fn knot(route: &[Fix], poses: Poses<'_>, time: f64) -> Option<Knot> {
    let fixes = &route[..route.partition_point(|f| f.time <= time)];
    let newest = fixes.last()?;
    let anchor = (newest.lat, newest.lon);
    // Only data up to `time`: the same in every frame and live window.
    let (poses, floor) = match poses {
        Poses::Local(p) => {
            let floor = segment_start(p, time);
            let p = through(p, time);
            (Poses::Local(&p[p.partition_point(|q| q.time < floor)..]), floor)
        }
        gps => (gps, f64::NEG_INFINITY),
    };
    let mut pairs = Vec::with_capacity(fixes.len().min(MAX_FIXES));
    let mut oldest = newest.time;
    // A 10 Hz GPS fix can repeat in several pose packets. Pair it with
    // its first timestamp, before the car moves past it.
    for (i, f) in fixes.iter().enumerate().rev().take(MAX_STEPS) {
        if f.time < floor || f.time < time - WINDOW || pairs.len() == MAX_FIXES { break; }
        if matches!(poses, Poses::Local(_)) && i > 0 && fixes[i - 1].time >= floor
            && (f.lat, f.lon) == (fixes[i - 1].lat, fixes[i - 1].lon)
        {
            continue;
        }
        oldest = f.time;
        let a = local_position(anchor, (f.lat, f.lon));
        let weight = (-(time - f.time).abs() / TAU).exp();
        let pair = match poses {
            Poses::Local(p) => {
                let Some((pair, _)) = Pair::local(p, f, a, weight) else { continue };
                pair
            }
            // The pose plane is the route's own tangent plane.
            Poses::Gps(_) => Pair { a, b: (f.east, f.north), heading: None, moving: true, weight },
        };
        pairs.push(pair);
    }
    let fit = match poses {
        Poses::Gps(_) => fit(&pairs, Some(1.))?,
        Poses::Local(_) => track(&mut pairs)?,
    };
    Some(Knot { anchor, theta: fit.theta, scale: fit.scale, t: fit.t, quality: fit.quality, presence: presence(&fit), error: fit.error, newest: newest.time, oldest })
}

/// Knot cache and blending. Keep one per consumer, or share one.
#[derive(Clone, Debug, Default)]
pub struct Registration {
    knots: Vec<(i64, Signature, Option<Knot>)>,
}

impl Registration {
    /// Forget cached knots (a replaced live history).
    pub fn reset(&mut self) {
        self.knots.clear();
    }

    fn knot(&mut self, route: &[Fix], poses: Poses<'_>, k: i64, time: f64) -> Option<Knot> {
        let sig = signature(route, poses, time);
        if let Some((_, _, cached)) = self.knots.iter().find(|(key, s, _)| *key == k && *s == sig) {
            return *cached;
        }
        let fresh = knot(route, poses, time);
        if self.knots.len() >= 4 {
            self.knots.remove(0);
        }
        self.knots.retain(|(key, _, _)| *key != k);
        self.knots.push((k, sig, fresh));
        fresh
    }

    /// The registered frame at `time` for the scene drawn at `pose` (the
    /// frame's display pose over `poses`). Uses only data up to `time`.
    pub fn at(&mut self, route: &[Fix], poses: Poses<'_>, pose: Option<&PoseSample>, time: f64) -> Option<GeoFrame> {
        let pose = pose.filter(|p| p.heading.is_finite() && p.east.is_finite() && p.north.is_finite())?;
        if !time.is_finite() {
            return None;
        }
        let k = (time / KNOT).floor() as i64;
        let frac = time / KNOT - k as f64;
        // Only knots fitted entirely within the pose segment drawn now.
        let floor = match poses {
            Poses::Local(p) => segment_start(p, time),
            Poses::Gps(_) => f64::NEG_INFINITY,
        };
        let usable = |k: Option<Knot>| k.filter(|k| k.oldest >= floor);
        let [old, new] = [k - 1, k].map(|k| usable(self.knot(route, poses, k, k as f64 * KNOT)));
        let knot = match (old, new) {
            (Some(o), Some(n)) => {
                let o = o.rebased(n.anchor);
                let mix = |a: f64, b: f64| a + (b - a) * frac;
                Knot {
                    anchor: n.anchor,
                    theta: o.theta + angle(n.theta - o.theta) * frac,
                    scale: mix(o.scale, n.scale),
                    t: (mix(o.t.0, n.t.0), mix(o.t.1, n.t.1)),
                    quality: mix(o.quality, n.quality),
                    presence: mix(o.presence, n.presence),
                    error: mix(o.error, n.error),
                    ..n
                }
            }
            // Fade in after a gap, out before losing registration.
            (None, Some(n)) => Knot { quality: n.quality * frac, presence: n.presence * frac, ..n },
            (Some(o), None) => Knot { quality: o.quality * (1.0 - frac), presence: o.presence * (1.0 - frac), ..o },
            (None, None) => return None,
        };
        // Odometry holds the fit through an outage; it drifts slowly.
        let age = time - knot.newest;
        let hold = 1.0 - super::terrain::smoothstep(age, 10.0, WINDOW);
        let map_hold = 1.0 - super::terrain::smoothstep(age, 0.75 * WINDOW, WINDOW);
        let (sin, cos) = knot.theta.sin_cos();
        Some(GeoFrame {
            anchor: knot.anchor,
            cos,
            sin,
            // Correct only the car-to-anchor displacement. Imagery and
            // building meshes keep their geographic size.
            tx: pose.east + knot.scale * (knot.t.0 - pose.east),
            ty: pose.north + knot.scale * (knot.t.1 - pose.north),
            car: (pose.east, pose.north),
            heading: pose.heading.sin_cos(),
            quality: (knot.quality * hold) as f32,
            error: knot.error as f32,
            presence: (knot.presence * map_hold) as f32,
            fix: Fix2 { sin: 0.0, cos: 1.0, right: 0.0, forward: 0.0 },
        })
    }
}

#[cfg(test)]
pub(crate) mod tests;
