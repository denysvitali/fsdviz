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
use super::pose::{angle, interpolate, through, with_poses, PoseSample, Poses};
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
/// A live rollover must still be able to fit both knots of the next
/// frame, including the speed sample before their oldest fix.
pub const HISTORY: f64 = WINDOW + 2. * KNOT + SPEED_SPAN;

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

    /// Rotation of the registered map relative to the pose plane, before
    /// turning into the car's local frame.
    pub fn map_rotation(&self) -> f64 {
        self.sin.atan2(self.cos) + self.fix.sin.atan2(self.fix.cos)
    }

    /// The displayed map in a continuous replay, before the road snap.
    /// GPS pairs ageing out of the fit can turn a whole street while the
    /// wheels are stopped. Spend corrections in proportion to travel in
    /// the *local* plane. Keep the current pose and quality in all cases.
    pub(crate) fn leaving_stop(self, previous: Self, dt: f64) -> Self {
        if self.presence.min(previous.presence) < 0.3 { return self; }
        let travel = (self.car.0 - previous.car.0).hypot(self.car.1 - previous.car.1);
        if travel == 0. {
            return Self { anchor: previous.anchor, cos: previous.cos, sin: previous.sin,
                tx: previous.tx, ty: previous.ty, ..self };
        }
        // Compare both fits at the same geographic point, under the
        // current car. Their tangent-plane origins can be far apart.
        let anchor = self.car();
        let (x, y) = previous.plane(anchor.0, anchor.1);
        let (dx, dy) = (self.car.0 - x, self.car.1 - y);
        let angle0 = previous.sin.atan2(previous.cos);
        let turn = angle(self.sin.atan2(self.cos) - angle0);
        // A queued packet can account for more than one frame's
        // travel. Bound the release by elapsed time as well.
        let budget = travel.min(3. * dt);
        let needed = (dx.hypot(dy) / 0.18).max(turn.abs() / 0.004);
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
    /// GPS and pose headings when both exist.
    heading: Option<(f64, f64)>,
    /// Whether the car moved.
    moving: bool,
    weight: f64,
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
            if let Some((gps, pose)) = p.heading {
                let k = p.weight * r * if p.moving { 1. } else { RESTING_WEIGHT };
                if p.moving {
                    hw += k;
                    hw2 += k * k;
                } else {
                    resting = true;
                }
                let d = angle(pose - gps);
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
            let res = (c * p.a.0 - s * p.a.1 + t.0 - p.b.0).hypot(s * p.a.0 + c * p.a.1 + t.1 - p.b.1);
            sq += p.weight * *r * res * res;
            *r = 1.0 / (1.0 + (res / SCALE).powi(2));
        }
        for (p, r) in pairs.iter().zip(heading_robust.iter_mut()) {
            if let Some((gps, pose)) = p.heading {
                *r = 1.0 / (1.0 + (angle(pose - gps - theta) / HEADING_SCALE).powi(2));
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
    let k = super::terrain::smoothstep(recent.quality, 0.5, 0.9)
        * super::terrain::smoothstep(recent.baseline, LEVER, PRIOR_METRES);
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
        if i == 0 || p.time < time - WINDOW {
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

/// Pose-plane position, heading and speed at `time`, within one segment.
fn plane_at(poses: Poses<'_>, time: f64) -> Option<(PoseSample, f64)> {
    with_poses!(poses, p => {
        let now = interpolate(p, time)?;
        let speed = interpolate(p, time - SPEED_SPAN).filter(|b| !now.gap && b.meters <= now.meters).map_or(0.0, |b| (now.meters - b.meters) / SPEED_SPAN);
        Some((now, speed))
    })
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
    let poses = match poses {
        Poses::Local(p) => Poses::Local(through(p, time)),
        gps => gps,
    };
    let floor = match poses {
        Poses::Local(p) => segment_start(p, time),
        Poses::Gps(_) => f64::NEG_INFINITY,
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
        let (b, heading, moving) = match poses {
            Poses::Local(_) => {
                let Some((p, speed)) = plane_at(poses, f.time) else { continue };
                let heading = (f.heading.is_finite() && p.heading.is_finite()).then_some((f64::from(f.heading), p.heading));
                (antenna(&p, speed), heading, speed >= MOVING)
            }
            // The pose plane is the route's own tangent plane.
            Poses::Gps(_) => ((f.east, f.north), None, true),
        };
        pairs.push(Pair { a, b, heading, moving, weight: (-(time - f.time).abs() / TAU).exp() });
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
pub(crate) mod tests {
    use super::*;
    use crate::analysis::pose::pose_at;
    use crate::analysis::route::{add_fix, add_pose};

    pub(super) const ORIGIN: (f64, f64) = (0.826_878, 0.149_051); // ≈ 47.377° N, 8.540° E
    const THETA: f64 = 0.7;
    const OFFSET: (f64, f64) = (5.0, -3.0);

    struct Rng(u64);
    impl Rng {
        fn uniform(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn normal(&mut self) -> f64 {
            (-2.0 * self.uniform().max(1e-12).ln()).sqrt() * (std::f64::consts::TAU * self.uniform()).cos()
        }
    }

    /// Truth east/north/heading in the geographic tangent plane at ORIGIN.
    pub(super) fn truth(t: f64) -> (f64, f64, f64) {
        // 15 m/s on a slowly tightening left curve, integrated finely.
        let (mut e, mut n, mut h) = (0.0_f64, 0.0_f64, 0.3_f64);
        let steps = (t / 0.01).round() as usize;
        for _ in 0..steps {
            e += 15.0 * h.cos() * 0.01;
            n += 15.0 * h.sin() * 0.01;
            h += 0.02 * 0.01;
        }
        (e, n, h)
    }

    pub(super) fn to_local((e, n): (f64, f64)) -> (f64, f64) {
        let (s, c) = THETA.sin_cos();
        (c * e - s * n + OFFSET.0, s * e + c * n + OFFSET.1)
    }

    /// 50 Hz local poses (rotated, offset) and 10 Hz noisy GPS with jumps,
    /// ahead of the rear axle as in a car.
    pub(super) fn drive(seconds: f64, noise: f64) -> (Vec<LocalPose>, Vec<Fix>) {
        let (mut poses, mut route, mut rng) = (vec![], vec![], Rng(0x9e37_79b9_7f4a_7c15));
        let mut path = (0.0_f64, 0.0_f64, 0.3_f64);
        for i in 0..=(seconds * 100.0) as usize {
            let t = i as f64 * 0.01;
            if i > 0 {
                path.0 += 15.0 * path.2.cos() * 0.01;
                path.1 += 15.0 * path.2.sin() * 0.01;
                path.2 += 0.02 * 0.01;
            }
            if i % 2 == 0 {
                let (x, y) = to_local((path.0, path.1));
                add_pose(&mut poses, t, 1, x as f32, y as f32, angle(path.2 + THETA) as f32);
            }
            if i % 10 == 0 {
                let jump = if i % 370 == 0 && i > 0 { 60.0 } else { 0.0 };
                let ahead = AHEAD + LEAD * 15.;
                let (e, n) = (path.0 + ahead * path.2.cos() + noise * rng.normal() + jump, path.1 + ahead * path.2.sin() + noise * rng.normal());
                let (lat, lon) = geographic(ORIGIN, e, n);
                add_fix(&mut route, t, lat, lon, (path.2 + 0.02 * rng.normal()) as f32);
            }
        }
        (poses, route)
    }

    fn frame(reg: &mut Registration, poses: &[LocalPose], route: &[Fix], t: f64) -> Option<GeoFrame> {
        let pose = pose_at(poses, t);
        reg.at(route, Poses::Local(poses), pose.as_ref(), t)
    }

    /// Where a geographic truth point should appear in the scene at `t`.
    pub(super) fn expected(t: f64, point: (f64, f64)) -> Vec3 {
        let (e, n, h) = truth(t);
        let (de, dn) = (point.0 - e, point.1 - n);
        let (s, c) = h.sin_cos();
        Vec3::new((de * s - dn * c) as f32, 0.0, (-de * c - dn * s) as f32)
    }

    #[test]
    fn learns_odometry_scale_without_resizing_the_map() {
        let mut poses = vec![];
        let mut route = vec![];
        for i in 0..=3000 {
            let t = i as f64 / 50.;
            let (lat, lon) = geographic(ORIGIN, (i / 5) as f64 * 2. + AHEAD + LEAD * 20., 0.);
            add_pose(&mut poses, t, 1, (t * 20.2) as f32, 0., 0.);
            add_fix(&mut route, t, lat, lon, 0.);
        }
        let local = Poses::Local(&poses);
        let k = knot(&route, local, 60.).unwrap();
        assert!((k.scale - 1. / 1.01).abs() < 0.0005);
        let geo = frame(&mut Registration::default(), &poses, &route, 60.).unwrap();
        let at = |x| {
            let (lat, lon) = geographic(ORIGIN, x, 0.);
            geo.to_scene(lat, lon)
        };
        assert!(at(1200.).length() < 0.1);
        assert!((at(1300.).distance(at(1200.)) - 100.).abs() < 0.001);
        route.dedup_by(|a, b| a.lon == b.lon);
        assert_eq!(knot(&route, local, 60.), Some(k));
    }

    /// Around blocks with stops. The fixes run ahead of the car, whichever
    /// way it drives: an offset in the map could not absorb that.
    #[test]
    fn the_car_stands_behind_its_fixes_live_and_in_a_recording() {
        let (mut poses, mut route, mut cars) = (vec![], vec![], vec![]);
        let (mut e, mut n, mut h) = (0_f64, 0_f64, 0.3_f64);
        for i in 0..=6000 {
            let t = f64::from(i) * 0.02;
            let (speed, turn) = match t % 30. { p if p < 16. => (12., 0.), p if p < 22. => (5., 0.2618), p if p < 26. => (0., 0.), _ => (8., 0.) };
            h += turn * 0.02;
            (e, n) = (e + speed * 0.02 * h.cos(), n + speed * 0.02 * h.sin());
            let (x, y) = to_local((e, n));
            add_pose(&mut poses, t, 1, x as f32, y as f32, angle(h + THETA) as f32);
            if i % 5 == 0 {
                let ahead = AHEAD + LEAD * speed;
                let (lat, lon) = geographic(ORIGIN, e + ahead * h.cos(), n + ahead * h.sin());
                add_fix(&mut route, t, lat, lon, angle(h) as f32);
            }
            cars.push((e, n));
        }
        let solved = drive::Drive::new(&route, &poses);
        for t in [40., 57., 71., 90., 110.] {
            let live = frame(&mut Registration::default(), &poses, &route, t).unwrap();
            let replay = solved.at(&route, &pose_at(&poses, t).unwrap(), t).unwrap();
            for geo in [live, replay] {
                let (x, y) = local_position(ORIGIN, geo.car());
                let car = cars[(t * 50.) as usize];
                assert!((x - car.0).hypot(y - car.1) < 0.2, "t={t}: {:.2} {:.2}", x - car.0, y - car.1);
            }
        }
    }

    #[test]
    fn a_short_burst_of_biased_headings_cannot_turn_a_slow_street() {
        let mut pairs: Vec<_> = (0..600).map(|i| {
            let t = -f64::from(i) / 10.;
            Pair {
                a: (2.2 * t, 0.), b: (2.2 * t, 0.),
                heading: Some((if t > -2. { 0.22 } else { 0. }, 0.)),
                moving: true, weight: (t / TAU).exp(),
            }
        }).collect();
        let now = track(&mut pairs).unwrap();
        assert!(now.theta.abs().to_degrees() < 0.25, "{now:?}");
        assert!(now.t.0.hypot(now.t.1) < 0.15);
    }

    #[test]
    fn recent_motion_tracks_accumulating_heading_error() {
        let mut pairs = vec![];
        // Straight GPS track, local heading drifts by 0.05° per second.
        let rate = 0.05_f64.to_radians();
        let radius = 20. / rate;
        for i in 0..600 {
            let t = -(i as f64) / 10.;
            let (s, c) = (t * rate).sin_cos();
            pairs.push(Pair {
                a: (20. * t, 0.),
                b: (radius * s, radius * (1. - c)),
                heading: Some((0., t * rate)),
                moving: true,
                weight: (t / TAU).exp(),
            });
        }
        let long = fit(&pairs, None).unwrap();
        let now = track(&mut pairs).unwrap();
        assert!(now.theta.abs() < long.theta.abs() * 0.5);
        assert!(now.t.0.hypot(now.t.1) < 0.5);
    }

    #[test]
    fn registers_noisy_gps_with_jumps_to_the_local_track() {
        let (poses, route) = drive(90.0, 2.0);
        let mut reg = Registration::default();
        for t in [20.0, 45.5, 89.9] {
            let geo = frame(&mut reg, &poses, &route, t).unwrap();
            let (e, n, _) = truth(t);
            // A landmark 150 m ahead-left of the car's true position.
            let mark = (e + 100.0, n + 110.0);
            let (lat, lon) = geographic(ORIGIN, mark.0, mark.1);
            let got = geo.to_scene(lat, lon);
            let want = expected(t, mark);
            assert!(got.distance(want) < 2.0, "t={t}: {got} vs {want}");
            assert!(geo.quality > 0.7, "t={t}: quality {}", geo.quality);
            let (clat, clon) = geo.car();
            let (ce, cn) = local_position(ORIGIN, (clat, clon));
            assert!((ce - e).hypot(cn - n) < 1.5);
            // The ENU matrix agrees with point mapping.
            let m = geo.enu_to_scene((lat, lon));
            let (lat2, lon2) = geographic((lat, lon), 30.0, -40.0);
            let p = m.transform_point3(Vec3::new(30.0, -40.0, 5.0));
            assert!((p - geo.to_scene(lat2, lon2)).distance(Vec3::Y * 5.0) < 0.05);
        }
    }

    #[test]
    fn replay_holds_the_map_at_rest_then_recovers_by_distance() {
        let (poses, route) = drive(30., 0.);
        let first = frame(&mut Registration::default(), &poses, &route, 29.).unwrap();
        let (sin, cos) = (first.map_rotation() + 0.025).sin_cos();
        let mark = geographic(first.car(), 120., 50.);
        let anchor = geographic(first.car(), 15., -10.);
        let (x, y) = first.plane(anchor.0, anchor.1);
        let mut fit = GeoFrame { anchor, sin, cos, tx: x + 1., ty: y - 0.2, quality: 0.6, ..first };
        let mut shown = first;
        for _ in 0..300 {
            shown = fit.leaving_stop(shown, 1. / 60.);
            assert_eq!(shown.to_scene(mark.0, mark.1), first.to_scene(mark.0, mark.1));
            assert_eq!(shown.quality, 0.6);
        }
        for i in 1..=220 {
            fit.car.0 = first.car.0 + f64::from(i) * 0.1;
            let next = fit.leaving_stop(shown, 1. / 60.);
            let (x, y) = shown.plane(next.car().0, next.car().1);
            assert!((x - fit.car.0).hypot(y - fit.car.1) < 0.0091);
            assert!((shown.map_rotation() - next.map_rotation()).abs() < 0.00021);
            shown = next;
        }
        assert_eq!(shown, fit);
        assert_eq!(first.leaving_stop(GeoFrame { presence: 0., ..fit }, 0.1), first);
    }

    #[test]
    fn a_correction_turns_about_the_car_then_shifts() {
        let (poses, route) = drive(30.0, 0.5);
        let geo = frame(&mut Registration::default(), &poses, &route, 29.0).unwrap();
        let (e, n, h) = truth(29.0);
        // A point 100 m straight ahead of the car.
        let (lat, lon) = geographic(ORIGIN, e + 100.0 * h.cos(), n + 100.0 * h.sin());
        let p = geo.to_scene(lat, lon);
        let yaw = 0.01;
        let q = geo.corrected(2.0, 0.5, yaw).to_scene(lat, lon);
        // Counterclockwise from above: ahead moves left by yaw × distance.
        assert!((q.x - (p.x - 100.0 * yaw as f32 + 2.0)).abs() < 0.05, "{p} → {q}");
        assert!((q.z - (p.z - 0.5)).abs() < 0.05, "{p} → {q}");
        assert_eq!(geo.corrected(0.0, 0.0, 0.0).to_scene(lat, lon), p);
        // And back: what lies 100 m ahead of the car in the pose plane.
        let geo = geo.corrected(2.0, 0.5, yaw);
        let ahead = geo.ground(geo.car.0 + 100.0 * geo.heading.1, geo.car.1 + 100.0 * geo.heading.0);
        assert!(geo.to_scene(ahead.0, ahead.1).distance(Vec3::new(0.0, 0.0, -100.0)) < 1e-3);
    }

    #[test]
    fn transform_is_continuous_and_seek_independent() {
        let (poses, route) = drive(60.0, 2.0);
        let mark = geographic(ORIGIN, 400.0, 300.0);
        let mut playing = Registration::default();
        let mut last: Option<(f64, f64)> = None;
        for i in 2000..4000 {
            let t = i as f64 * 0.01;
            let geo = frame(&mut playing, &poses, &route, t).unwrap();
            // The landmark in the pose plane moves only with the fit.
            let p = geo.plane(mark.0, mark.1);
            if let Some(q) = last {
                assert!((p.0 - q.0).hypot(p.1 - q.1) < 0.05, "t={t} jumped");
            }
            last = Some(p);
            if i % 397 == 0 {
                let mut fresh = Registration::default();
                assert_eq!(frame(&mut fresh, &poses, &route, t), Some(geo));
            }
        }
    }

    #[test]
    fn a_rolling_window_matches_the_full_recording() {
        let (poses, route) = drive(40.0, 1.0);
        let t = 33.37;
        // The display pose comes from the caller: the same for both.
        let pose = pose_at(&poses, t);
        let at = |reg: &mut Registration, p: &[LocalPose], r: &[Fix]| reg.at(r, Poses::Local(p), pose.as_ref(), t);
        let a = at(&mut Registration::default(), &poses, &route).unwrap();
        let (p, r) = (&poses[..poses.partition_point(|p| p.time <= t)], &route[..route.partition_point(|f| f.time <= t)]);
        assert_eq!(at(&mut Registration::default(), p, r), Some(a));
        // Growing data invalidates a knot computed from a shorter window.
        let mut growing = Registration::default();
        let early = &route[..route.partition_point(|f| f.time <= 32.5)];
        let _ = at(&mut growing, p, early);
        assert_eq!(at(&mut growing, p, r), Some(a));
    }

    #[test]
    fn gps_only_drives_map_fixes_onto_their_own_poses() {
        let (_, route) = drive(30.0, 0.0);
        let mut reg = Registration::default();
        let t = 25.05;
        let pose = pose_at(&route, t);
        let geo = reg.at(&route, Poses::Gps(&route), pose.as_ref(), t).unwrap();
        let f = &route[200];
        let rel = crate::analysis::pose::relative(Some(f), pose.as_ref());
        let got = geo.to_scene(f.lat, f.lon);
        assert!((got.x as f64 - rel.dx).abs() < 0.01 && (got.z as f64 - rel.dz).abs() < 0.01);
        assert!(geo.quality > 0.9);
    }

    #[test]
    fn never_fits_across_a_pose_gap_and_fades_without_gps() {
        let (mut poses, route) = drive(60.0, 1.0);
        // The chained plane jumps 40 m at t = 30 (a frame reset).
        let at = poses.partition_point(|p| p.time < 30.0);
        for p in &mut poses[at..] {
            p.east += 40.0;
        }
        poses[at].gap = true;
        let mut reg = Registration::default();
        let t = 40.0;
        let geo = frame(&mut reg, &poses, &route, t).unwrap();
        let mark = (truth(t).0 + 50.0, truth(t).1);
        let (lat, lon) = geographic(ORIGIN, mark.0, mark.1);
        assert!(geo.to_scene(lat, lon).distance(expected(t, mark)) < 2.0);
        // Right after the gap: too little evidence, faded out.
        assert!(frame(&mut reg, &poses, &route, 30.3).is_none_or(|g| g.quality < 0.2));
        // GPS lost after 45 s: odometry holds, then fades.
        let cut = &route[..route.partition_point(|f| f.time <= 45.0)];
        assert!(frame(&mut reg, &poses, cut, 50.0).unwrap().quality > 0.7);
        assert!(frame(&mut reg, &poses, cut, 59.0).unwrap().quality < frame(&mut reg, &poses, cut, 50.0).unwrap().quality);
        assert_eq!(frame(&mut reg, &poses, &[], 50.0), None);
    }

    #[test]
    fn a_car_that_never_moved_has_no_orientation() {
        let mut route = vec![];
        let mut poses = vec![];
        for i in 0..200 {
            let t = i as f64 * 0.1;
            add_pose(&mut poses, t, 1, 0.0, 0.0, 0.0);
            add_fix(&mut route, t, ORIGIN.0, ORIGIN.1, f32::NAN);
        }
        let mut reg = Registration::default();
        assert_eq!(frame(&mut reg, &poses, &route, 15.0), None);
        // Its own heading is enough for a map, not for a photo.
        for f in &mut route {
            f.heading = 0.6;
        }
        let geo = frame(&mut Registration::default(), &poses, &route, 15.0).unwrap();
        assert!(geo.presence > 0.9 && geo.quality < 0.1, "{geo:?}");
        let (lat, lon) = geographic(ORIGIN, 100. * 0.6_f64.cos(), 100. * 0.6_f64.sin());
        assert!(geo.to_scene(lat, lon).distance(Vec3::new(0., 0., -100.)) < 1.);
    }
}
