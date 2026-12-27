//! Fits the mapped buildings to the road that was driven. GPS and the map
//! can be metres off, but the house beside the road is there. So a wall
//! only gives way to measured bodies: the recording car's own, and traffic
//! that keeps passing through. It moves aside, square to the driving
//! direction and no further than [`MOST`], and stays there. What the car
//! drove right through goes, and so does an outline with open road under
//! much of it: a house below a viaduct, or a canopy the map doesn't call
//! one. Lane estimates alone move nothing: in a turn they swing across whole
//! blocks.
//!
//! A recording tests its whole route ([`Driven`]) with the registration its
//! map comes to rest at, each place as the car will pass it. So every wall
//! stands before the car gets there, and nothing depends on which tile came
//! first or where the replay started. Live tests the path so far. In both
//! views an engaged plan can temporarily displace a wall.
pub mod cover;

use super::barriers::Tube;
use super::buildings_mesh::{Part, Plan};
use crate::analysis::forecast::{current_forecast, leading, samples, Bumper};
use crate::analysis::open_road::{agreed, TRUSTED};
use crate::analysis::geo::GeoFrame;
use crate::analysis::pose::{drive_poses, pose_at, with_poses, PoseSample, Poses};
use crate::analysis::route::{local_position, Pose};
use crate::analysis::velocity::velocity;
use crate::log::{Log, Track};
use crate::scenery::snap::Nudge;
use glam::{Vec2, Vec3};
use std::collections::BTreeMap;

/// The furthest a wall moves, metres. The registration is rarely worse.
pub const MOST: f32 = 3.;
/// Air left between a wall and a car.
const GAP: f32 = 0.3;
/// The recording car: half width, and discs along it ahead of the rear axle.
const HALF: f32 = 1.;
const BODY: [f64; 3] = [0., 1.9, 3.6];
/// Metres between tested poses.
const STEP: f64 = 0.4;
/// Parts starting this high bridge the road (passages, skyways).
const OVERHEAD: f32 = 4.5;

/// The road runs below this part, so nothing on it proves the map wrong.
fn overhead(part: &Part) -> bool {
    part.min_height >= OVERHEAD || part.canopy()
}

/// Tested behind the car live, where the registration still moves, metres.
const TRAIL: f64 = 40.;
/// Registration shift that tests the route again, metres: live, and in a
/// recording that only has GPS, whose map keeps moving to the streets.
const DRIFT: f64 = 0.15;
const LOOSE: f64 = 0.5;
/// Traffic is measured well this near, metres.
const TRAFFIC: f32 = 30.;
/// Slower vehicles may be parked anywhere, km/h.
const MOVING: f64 = 8.;
/// Seconds of traffic in a wall before it moves, and before it goes.
const SUSTAINED: [f64; 2] = [0.8, 3.];
/// Traffic missing this long starts over, seconds.
const LAPSE: f64 = 2.;
/// Share of a footprint with open road that no building has. On recorded
/// drives canopies over a road show 45 to 80 percent. Buildings beside one
/// stay below 25, registration errors included.
const OPEN: f32 = 0.4;
/// Points looked at in a footprint.
const POINTS: f32 = 100.;
/// Seconds to move aside (time constant), its top speed, m/s, and seconds
/// to fade out.
const EASE: f32 = 0.35;
const PACE: f32 = 3.;
const FADE: f32 = 0.6;

/// p' = M p + t in 2-D.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine2 {
    pub m: [f64; 4],
    pub t: [f64; 2],
}

impl Affine2 {
    /// The map sending (0, 0), (1, 0) and (0, 1) to `o`, `x` and `y`.
    pub fn from_points(o: [f64; 2], x: [f64; 2], y: [f64; 2]) -> Self {
        Affine2 { m: [x[0] - o[0], y[0] - o[0], x[1] - o[1], y[1] - o[1]], t: o }
    }

    pub fn apply(&self, p: [f64; 2]) -> [f64; 2] {
        [self.m[0] * p[0] + self.m[1] * p[1] + self.t[0], self.m[2] * p[0] + self.m[3] * p[1] + self.t[1]]
    }

    pub fn inverse(&self) -> Option<Self> {
        let [a, b, c, d] = self.m;
        let det = a * d - b * c;
        if det.abs() < 1e-12 || !det.is_finite() {
            return None;
        }
        let m = [d / det, -b / det, -c / det, a / det];
        let t = [-(m[0] * self.t[0] + m[1] * self.t[1]), -(m[2] * self.t[0] + m[3] * self.t[1])];
        Some(Affine2 { m, t })
    }
}

/// A disc of the road in use, in the pose plane, and the way it moves.
#[derive(Clone, Copy, Debug)]
pub struct Disc {
    at: [f64; 2],
    along: [f64; 2],
    radius: f32,
}

impl Disc {
    /// Where it lies on a tile, and square to the way it moves.
    fn on(&self, to_local: &Affine2) -> (Vec2, Vec2) {
        let at = |k: f64| Vec2::from(to_local.apply([self.at[0] + k * self.along[0], self.at[1] + k * self.along[1]]).map(|v| v as f32));
        (at(0.), (at(1.) - at(0.)).normalize_or_zero().perp())
    }
}

/// Three discs inscribed along a vehicle's footprint. Work in the pose
/// plane so a tile can use its own registration and any previous shift.
fn footprint(pose: &PoseSample, t: &Track) -> [Disc; 3] {
    let (s, c) = (pose.heading - f64::from(t.yaw)).sin_cos();
    let centre = to_plane(pose, f64::from(t.x), f64::from(t.y));
    let reach = f64::from((t.length - t.width).max(0.)) * 0.5;
    [-1., 0., 1.].map(|k| Disc { at: [centre[0] + k * reach * c, centre[1] + k * reach * s], along: [c, s], radius: 0.5 * t.width })
}

fn nearby(t: &Track) -> bool {
    super::lane_road::vehicle(t) && t.x.hypot(t.y) < TRAFFIC
}

/// Only moving vehicles can displace a wall. A parked car can be in a
/// carport, or the map can be off by a few metres.
pub fn traffic(log: &Log, pose: &PoseSample, tracks: &[Track], time: f64) -> Vec<Disc> {
    let speed = log.speed.sample(time).copied().map(f64::from);
    let turn = log.motion.sample(time).map(|m| f64::from(m.yaw_rate));
    let moving = |t: &&Track| velocity(t, speed, turn).speed.is_some_and(|kmh| kmh > MOVING);
    tracks.iter().filter(|t| nearby(t)).filter(moving).flat_map(|t| footprint(pose, t)).collect()
}

pub struct Body {
    id: u16,
    centre: Disc,
    half: Vec3,
    ground: f32,
    slack: f32,
}

/// Parked vehicles only. Leave more room for the position error of a
/// distant report so the opening can stay where it was first seen.
pub fn occupied<'a>(pose: &PoseSample, tracks: impl Iterator<Item = &'a Track>, ground: impl Fn(Vec2) -> f32) -> Vec<Body> {
    tracks.filter(|t| nearby(t) && t.height < 3. && t.length < 8.).map(|t| Body {
        id: t.id, centre: footprint(pose, t)[1], ground: ground(Vec2::new(-t.y, -t.x)),
        half: 0.5 * Vec3::new(t.length.max(t.width), t.height.max(1.), t.width),
        // Distant boxes can move several metres along the street as
        // range improves. Reserve up to a double bay from the outset.
        slack: ((t.x.hypot(t.y) - 10.) * 0.10).clamp(0., 2.),
    }).collect()
}

#[derive(Default)]
pub struct Ahead {
    sweep: Vec<Disc>,
    /// Edges with uncertain style or beyond the nose need a matching mapped street.
    further: Vec<Disc>,
}

/// Reserve the rear axle path and the strip swept by the leading
/// bumper. Only extend beyond the immediate manoeuvre when timing,
/// displacement and gear all describe forward travel.
pub fn planned(log: &Log, poses: Poses<'_>, time: f64, body: Option<crate::analysis::clearance::Footprint>, stripe: impl Fn([f64; 2]) -> bool) -> Ahead {
    let Some((stamp, plan)) = current_forecast(log, time) else { return Ahead::default() };
    let at = with_poses!(poses, r => pose_at(r, stamp)).filter(|at| at.heading.is_finite() && (at.time - stamp).abs() <= 0.15);
    let Some(at) = at else { return Ahead::default() };
    let forward = leading(plan, log.gear_at(time)) == Some(Bumper::Front);
    let reach = if forward { f64::from(TRUSTED) } else { 12. };
    let front = body.map_or(BODY[2], |b| -b.front);
    let radius = body.map_or(HALF, |b| HALF.max(b.half_width as f32));
    let mut out = Ahead::default();
    for p in samples(plan) {
        if p.z > 0.1 || p.x.hypot(p.z) > reach { break; }
        let (s, c) = (at.heading + p.heading).sin_cos();
        let axle = to_plane(&at, -p.z, -p.x);
        out.sweep.push(Disc { at: axle, along: [c, s], radius });
        if forward {
            let nose = [axle[0] + front * c, axle[1] + front * s];
            if (nose[0] - at.east).hypot(nose[1] - at.north) <= reach {
                out.sweep.push(Disc { at: nose, along: [c, s], radius });
            }
        }
    }
    if forward { painted_lane(log, poses, time, &mut out, stripe); }
    out
}

/// Only trust painted edges when both follow and bracket the engaged plan.
/// Append these after the body so the car gets priority under the shift cap.
fn painted_lane(log: &Log, poses: Poses<'_>, time: f64, ahead: &mut Ahead, stripe: impl Fn([f64; 2]) -> bool) {
    let packets = &log.lanes.packets;
    let Some(i) = packets.sample(time) else { return };
    let stamp = packets.time(i);
    if time - stamp > 0.15 { return; }
    let Some(lane) = packets.items(i).iter().find(|l| {
        let paint = l.styles.map(crate::log::Lane::paint);
        l.ego && paint.contains(&Some(true))
    }) else { return };
    let Some(at) = with_poses!(poses, r => pose_at(r, stamp)).filter(|p| !p.gap && (p.time - stamp).abs() <= 0.15) else { return };
    let [_, a, b] = log.lanes.lines(lane);
    let edges = [a, b].map(|edge| super::road_wear::curve(edge).into_iter()
        .map(|[x, z]| to_plane(&at, -z, -x)).collect::<Vec<_>>());
    let painted = |disc: Disc| {
        let [c, s] = disc.along;
        let local = |[e, n]: [f64; 2]| {
            let (x, y) = (e - disc.at[0], n - disc.at[1]);
            (c * x + s * y, c * y - s * x)
        };
        let [Some(a), Some(b)] = edges.each_ref().map(|edge| edge.windows(2).find_map(|pair| {
            let ((x, y), (u, v)) = (local(pair[0]), local(pair[1]));
            if x > 0. || u <= 0. || (v - y).abs() > 0.25 * (u - x) { return None; }
            Some(y - x * (v - y) / (u - x))
        })) else { return None };
        let mid = (a + b) * 0.5;
        let half = (a - b).abs() * 0.5;
        if mid.abs() <= 0.6 && (1.4..=2.8).contains(&half) && half - mid.abs() >= f64::from(disc.radius) {
            Some(Disc { at: [disc.at[0] - s * mid, disc.at[1] + c * mid], radius: half as f32, ..disc })
        } else { None }
    };
    let Some(&last) = ahead.sweep.last() else { return };
    let uncertain = lane.styles.map(crate::log::Lane::paint).contains(&None);
    let body = ahead.sweep.len();
    for i in 0..body {
        if let Some(disc) = painted(ahead.sweep[i]) {
            // A sustained BEV pair can confirm an unclassified edge
            // inside the bumper sweep. Beyond it always require a street.
            let [x, y] = disc.at;
            let [c, s] = disc.along;
            let r = f64::from(disc.radius);
            if uncertain && !(stripe([x - s * r, y + c * r]) && stripe([x + s * r, y - c * r])) {
                ahead.further.push(disc);
            } else {
                ahead.sweep.push(disc);
            }
        }
    }
    // Do not extend a stopped plan or bridge a gap in the observation.
    let start = ahead.sweep[0].at;
    let range = |p: [f64; 2]| (p[0] - start[0]).hypot(p[1] - start[1]);
    if range(last.at) < 15. || painted(last).is_none() { return; }
    for step in 1..=12 {
        let at = [0, 1].map(|j| last.at[j] + f64::from(step) * last.along[j]);
        if range(at) > f64::from(TRUSTED) { break; }
        let Some(next) = painted(Disc { at, ..last }) else { break };
        ahead.further.push(next);
    }
}

/// Car frame (x forward, y left) at `p` → pose plane.
fn to_plane(p: &PoseSample, x: f64, y: f64) -> [f64; 2] {
    let (s, c) = p.heading.sin_cos();
    [p.east + x * c - y * s, p.north + x * s + y * c]
}

/// Where a recording's car passes, on the ground.
#[derive(Default)]
pub struct Driven {
    /// The rear and front disc of its body, (lat, lon) radians.
    bodies: Vec<[(f64, f64); 2]>,
    /// What placed them: solution, correction by hand and poses. Without a
    /// solution, what the map looked like.
    solution: Option<(u64, Nudge, usize)>,
    drawn: Option<GeoFrame>,
    /// Changes with them.
    pub version: u64,
}

impl Driven {
    /// The way it drives, (lat, lon) radians, at least `spacing` metres apart.
    pub fn way(&self, spacing: f64) -> impl Iterator<Item = (f64, f64)> + '_ {
        let mut last = None;
        self.bodies.iter().map(|b| b[0]).filter(move |&at| {
            let far = last.is_none_or(|old| { let (e, n) = local_position(old, at); e.hypot(n) >= spacing });
            if far { last = Some(at); }
            far
        })
    }

    /// `at_rest` places the map around a pose, `drawn` around the car now:
    /// GPS alone has one plane for the whole route.
    pub fn follow(&mut self, log: &Log, solution: Option<(u64, Nudge)>, drawn: &GeoFrame, pose: &PoseSample, at_rest: impl Fn(&PoseSample) -> Option<GeoFrame>) {
        let solution = solution.map(|(n, by_hand)| (n, by_hand, log.poses.len()));
        let still = |old: &GeoFrame| [[0., 0.], [60., 0.], [0., 60.]].iter().all(|d| {
            let [a, b] = [old, drawn].map(|g| g.ground(pose.east + d[0], pose.north + d[1]));
            let (e, n) = local_position(a, b);
            e.hypot(n) < LOOSE
        });
        if self.version > 0 && self.solution == solution && (solution.is_some() || self.drawn.as_ref().is_some_and(still)) { return; }
        (self.solution, self.drawn, self.version) = (solution, Some(*drawn), self.version + 1);
        self.bodies.clear();
        let mut last = f64::NEG_INFINITY;
        let mut visit = |p: PoseSample| {
            if p.meters - last < STEP && !p.gap || !p.heading.is_finite() { return; }
            let Some(frame) = (if solution.is_some() { at_rest(&p) } else { Some(*drawn) }) else { return };
            last = p.meters;
            self.bodies.push([BODY[0], BODY[2]].map(|x| { let [e, n] = to_plane(&p, x, 0.); frame.ground(e, n) }));
        };
        with_poses!(drive_poses(&log.poses, &log.route), r => r.iter().for_each(|p| visit(PoseSample::of(p))));
    }
}

/// The car's body from `from` metres driven up to `time`, since the last
/// gap. Returns how far it got.
fn driven<P: Pose>(route: &[P], time: f64, from: f64, mut visit: impl FnMut(Disc)) -> f64 {
    let here = route.partition_point(|p| p.time() <= time).saturating_sub(1);
    let mut i = route.partition_point(|p| p.meters() < from).min(route.len());
    if let Some(gap) = (i..=here).rev().find(|&k| route[k].gap()) { i = gap; }
    let mut last = f64::NEG_INFINITY;
    let mut end = from;
    for p in route.iter().take(here + 1).skip(i) {
        end = p.meters();
        if end - last < STEP || !p.heading().is_finite() { continue; }
        last = end;
        let (s, c) = p.heading().sin_cos();
        for x in BODY {
            visit(Disc { at: [p.east() + x * c, p.north() + x * s], along: [c, s], radius: HALF });
        }
    }
    end
}

/// Furthest horizontal contact of a road disc with an edge. In the
/// outward-facing frame, minimise x - sqrt(r² - (z - centre)²) on
/// the segment. The minimum is at a tangent or a clamped endpoint.
fn contact(a: Vec2, b: Vec2, z: f32, radius: f32) -> f32 {
    let (a, b) = if a.y < b.y { (a, b) } else { (b, a) };
    if z + radius < a.y || z - radius > b.y {
        return f32::INFINITY;
    }
    let delta = b - a;
    let p = if delta.y < 1e-5 {
        Vec2::new(a.x.min(b.x), z.clamp(a.y, b.y))
    } else {
        let y = (z - radius * delta.x / delta.length()).clamp(a.y, b.y);
        a.lerp(b, (y - a.y) / delta.y)
    };
    p.x - (radius * radius - (p.y - z).powi(2)).max(0.).sqrt()
}

/// How far to move a part along `across` (either way) until it clears a
/// disc at `p`. None when it does already.
fn aside(plan: &Plan, id: u32, p: Vec2, across: Vec2, radius: f32) -> Option<f32> {
    if plan.distance(id, p.to_array()) >= radius { return None; }
    let ring = &plan.points[plan.rings[plan.parts[id as usize].rings.start].clone()];
    let need = |sign: f32| {
        let turned = |q: [f32; 2]| (Vec2::from(q) - p).rotate(Vec2::new(across.x, -across.y)) * Vec2::new(sign, 1.);
        -ring.iter().enumerate().map(|(i, &a)| contact(turned(a), turned(ring[(i + 1) % ring.len()]), 0., radius)).fold(f32::INFINITY, f32::min)
    };
    let (right, left) = (need(1.), need(-1.));
    Some(if right <= left { right } else { -left })
}

/// Where a part stands, in tile metres off the map.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Stand {
    shift: Vec2,
    /// Speculative displacement from the current plan only.
    predicted: Option<Vec2>,
    gone: bool,
    /// Gone for the open road under it, whatever drove there.
    open: bool,
    /// Drawn now, on the way there. `faded` is 1 when gone.
    shown: Vec2,
    faded: f32,
    /// Seconds of traffic through the wall, and when it was last there.
    against: f64,
    seen: f64,
    /// Scans that found it open, less those that did not.
    votes: u8,
}

/// A possible covered bay. Its posts, lintel and roof are fixed to the
/// building. Neither camera motion nor a wobbling track can move them.
#[derive(Clone, Copy, Debug)]
pub struct Opening {
    pub part: u32,
    pub centre: Vec2,
    pub along: Vec2,
    /// Half length, headroom and half width, in metres.
    pub size: Vec3,
    pub canopy: bool,
    pub ground: f32,
    pub weight: f32,
    track: u16,
    seen: f64,
}

/// Matched by BuildingsTile in buildings.wgsl.
pub const OPENINGS: usize = 8;
/// Allow for the car leaving view as we pass, including a slow turn.
const KEEP_BAY: f64 = 10.;

impl Stand {
    fn target(&self) -> Vec2 {
        self.predicted.unwrap_or(self.shift)
    }

    fn away(&self) -> bool {
        self.gone || self.open
    }
}

/// The parts of a tile that give way. All others stand as mapped.
#[derive(Clone, Debug, Default)]
pub struct TileFit {
    stands: BTreeMap<u32, Stand>,
    pub openings: Vec<Opening>,
    /// Live: pose plane → tile metres of the last test, and the metres
    /// driven it reached.
    tested: Option<(Affine2, f64)>,
    /// The [`Driven::version`] a recording was tested with.
    version: u64,
    /// What is drawn changed. The owner clears it after uploading.
    pub changed: bool,
    /// Shown before. The first time nothing is on its way.
    eased: bool,
    /// The tunnels it knows.
    buried: Option<u64>,
}

impl TileFit {
    /// Tested against the route at least once.
    pub fn settled(&self) -> bool {
        self.tested.is_some() || self.version > 0
    }

    /// Not shown yet, or starting over: its walls go where they belong at once.
    pub fn fresh(&self) -> bool {
        !self.eased
    }

    /// Where the outline of `part` stands at ground level, in tile metres.
    pub fn outline(&self, plan: &Plan, part: u32) -> Option<impl Iterator<Item = [f32; 2]> + '_> {
        let (stand, base) = (self.stands.get(&part), &plan.parts[part as usize]);
        if overhead(base) || plan.has_passage(part) || stand.is_some_and(Stand::away) { return None; }
        let shift = stand.map_or(Vec2::ZERO, Stand::target);
        let ring: Vec<_> = plan.points[plan.rings[base.rings.start].clone()].to_vec();
        Some(ring.into_iter().map(move |[e, n]| [e + shift.x, n + shift.y]))
    }

    /// After a seek. What a recording's route says holds at any time.
    pub fn restart(&mut self) {
        if self.version == 0 { self.stands.clear(); (self.tested, self.buried) = (None, None); }
        self.stands.values_mut().for_each(|s| (s.open, s.votes, s.predicted) = (false, 0, None));
        self.openings.clear();
        (self.changed, self.eased) = (true, false);
    }

    /// Metres driven start over in a new live window. The walls stay.
    pub fn renew(&mut self) {
        if let Some((_, reached)) = &mut self.tested { *reached = f64::NAN; }
    }

    /// Moves a recording's walls off its whole route. A new solution starts
    /// over, but what the road looked like stays unless `cut`. By GPS alone
    /// the map moves all the time, so there everything stays.
    pub fn settle(&mut self, plan: &Plan, route: &Driven, cut: bool) {
        if self.version == route.version { return; }
        (self.version, self.buried) = (route.version, None);
        for s in self.stands.values_mut() {
            if cut || route.solution.is_some() { (s.shift, s.gone) = (Vec2::ZERO, false); }
            if cut { (s.open, s.votes) = (false, 0); }
        }
        let centre = plan.tile.center();
        // Most of a long drive runs elsewhere. Outlines may cross the edge.
        let (corner, margin) = (plan.tile.lat_lon(0., 0.), 1.2);
        let half = [(corner.0 - centre.0).abs() * margin, (corner.1 - centre.1).abs() * margin];
        let here = |p: (f64, f64)| (p.0 - centre.0).abs() < half[0] && (p.1 - centre.1).abs() < half[1];
        for body in route.bodies.iter().filter(|b| here(b[0])) {
            let [rear, front] = body.map(|p| { let (e, n) = local_position(centre, p); Vec2::new(e as f32, n as f32) });
            let across = (front - rear).normalize_or_zero().perp();
            for x in BODY { self.drive(plan, rear.lerp(front, (x / BODY[2]) as f32), across); }
        }
    }

    /// Moves walls off the way driven so far, live. A gap in the poses
    /// starts a new stretch.
    pub fn follow(&mut self, plan: &Plan, to_local: &Affine2, poses: Poses<'_>, pose: &PoseSample) {
        let car = [pose.east, pose.north];
        let moved = |basis: &Affine2| [[0., 0.], [60., 0.], [0., 60.]].iter().any(|d| {
            let p = [car[0] + d[0], car[1] + d[1]];
            let (a, b) = (basis.apply(p), to_local.apply(p));
            (a[0] - b[0]).hypot(a[1] - b[1]) > DRIFT
        });
        let old = self.tested.filter(|(basis, _)| !moved(basis));
        let from = old.map(|t| t.1).filter(|m| m.is_finite()).unwrap_or(pose.meters - TRAIL);
        let end = with_poses!(poses, r => driven(r, pose.time, from, |disc| {
            let (p, across) = disc.on(to_local);
            self.drive(plan, p, across);
        }));
        self.tested = Some((old.map_or(*to_local, |t| t.0), end));
    }

    fn drive(&mut self, plan: &Plan, p: Vec2, across: Vec2) {
        self.press(plan, p, across, HALF, false, |stand, push| {
            let to = stand.shift + push;
            // Further off, the map is wrong here and not just inexact.
            if to.length() > MOST { stand.gone = true; } else { stand.shift = to; }
        });
    }

    /// Traffic of a new packet, `dt` seconds after the one before. It may
    /// be off for a moment.
    pub fn traffic(&mut self, plan: &Plan, to_local: &Affine2, traffic: &[Disc], time: f64, dt: f64) {
        for disc in traffic {
            let (p, across) = disc.on(to_local);
            self.press(plan, p, across, disc.radius, false, |stand, push| {
                if stand.seen < time {
                    let since = if stand.seen > 0. { time - stand.seen } else { f64::INFINITY };
                    stand.against = if since > LAPSE { 0. } else { stand.against + dt };
                    stand.seen = time;
                }
                let to = stand.shift + push;
                if to.length() > MOST {
                    stand.gone |= stand.against > SUSTAINED[1];
                } else if stand.against > SUSTAINED[0] {
                    stand.shift = to;
                }
            });
        }
    }

    /// A grazing box isn't enough to open a house. Keep the bay where
    /// it was, even if the tracker changes its mind about the ID.
    pub fn reveal(&mut self, plan: &Plan, to_local: &Affine2, bodies: &[Body], time: f64, dt: Option<f64>) {
        let step = dt.filter(|_| self.eased).map_or(1., |dt| dt as f32 / FADE);
        for body in bodies {
            let (p, across) = body.centre.on(to_local);
            let along = -across.perp();
            let reach = body.half.x - body.centre.radius;
            plan.near(p.to_array(), body.half.x + MOST + GAP, |id| {
                let part = &plan.parts[id as usize];
                if overhead(part) || plan.has_passage(id) { return; }
                let stand = self.stands.get(&id).copied().unwrap_or_default();
                if stand.away() { return; }
                let centre = p - stand.shown;
                if let Some(old) = self.openings.iter_mut().find(|o| {
                    o.part == id && (o.canopy || o.along.dot(along).abs() > 0.85
                        && o.centre.distance(centre) < if o.track == body.id { 2.8 } else { 1.1 })
                }) {
                    old.seen = time;
                    return;
                }
                if self.openings.len() >= OPENINGS { return; }
                if ![-reach, 0., reach].into_iter().any(|d| plan.distance(id, (centre + d * along).to_array()) < body.centre.radius - 0.2) { return; }
                let span = Vec2::from(part.max) - Vec2::from(part.min);
                let canopy = part.height < 4.5 && span.length() < 14. && plan.inside(id, centre.to_array());
                let size = Vec3::new(body.half.x + body.slack.max(1.25), (2. * body.half.y + 0.55).max(2.25), body.half.z + 0.65 + body.slack);
                self.openings.push(Opening { part: id, centre, along, size, canopy,
                    ground: body.ground, weight: 0., track: body.id, seen: time });
                self.changed = true;
            });
        }
        self.openings.retain_mut(|o| {
            let present = (0. ..=KEEP_BAY).contains(&(time - o.seen));
            o.weight = (o.weight + if present { step } else { -step }).clamp(0., 1.);
            let keep = present || o.weight > 0.;
            self.changed |= !keep;
            keep
        });
    }

    /// Plans change: they move a wall, but never take it away.
    pub fn plan(&mut self, plan: &Plan, to_local: &Affine2, ahead: &Ahead) {
        // The far end can lose a street match for a few scans, and a
        // corner drops out of the forecast as we pass. Hold a correction
        // near either end of the active sweep through both transitions.
        let ends = [ahead.sweep.first(), ahead.sweep.last()].map(|d| d.map(|d| d.on(to_local).0));
        for (&id, stand) in &mut self.stands {
            stand.predicted = stand.predicted.filter(|&old| {
                (old - stand.shift).dot(stand.shift) >= 0. && ends.iter().flatten().any(|&p|
                    plan.distance(id, (p - old).to_array()) < 12.)
            });
        }
        let mut reserve = |disc: &Disc| {
            let (p, across) = disc.on(to_local);
            self.press(plan, p, across, disc.radius, true, |stand, push| {
                let to = stand.target() + push;
                // Never let a prediction undo measured clearance.
                if to.length() <= MOST && stand.shift.dot(push) >= 0. {
                    stand.predicted = Some(to);
                }
            });
        };
        for disc in &ahead.sweep { reserve(disc); }
        // At the far end both detected lines must still follow the same
        // ground-level street. A junction crossing the plan cannot extend it.
        let Some(end) = ahead.further.last() else { return };
        let (p, across) = end.on(to_local);
        let matches = plan.streets.iter().any(|line| {
            let [a, b] = line.ends;
            let d = b - a;
            let t = (p - a).dot(d) / d.length_squared();
            line.in_town(true) && (0. ..=1.).contains(&t)
                && d.dot(across).abs() <= 0.25 * d.length()
                && (a + t * d).distance(p) <= end.radius
        });
        if matches { for disc in &ahead.further { reserve(disc); } }
    }

    /// The last scans will be shown again: a tile arrived after them.
    pub fn recount(&mut self) {
        self.stands.values_mut().for_each(|s| s.votes = 0);
    }

    /// One look at where the road is open near a place in the pose plane:
    /// the car, or a stretch of a recording's own pavement, which is
    /// `certain` and needs no second look.
    pub fn under(&mut self, plan: &Plan, to_local: &Affine2, place: [f64; 2], certain: bool, open: impl Fn([f64; 2]) -> Option<bool>) {
        let Some(to_plane) = to_local.inverse() else { return };
        let place = to_local.apply(place).map(|v| v as f32);
        let mut near = vec![];
        plan.near(place, TRUSTED, |id| if !near.contains(&id) { near.push(id); });
        for id in near {
            let part = &plan.parts[id as usize];
            let mut votes = self.stands.get(&id).map_or(0, |s| if s.away() { u8::MAX } else { s.votes });
            if votes == u8::MAX || overhead(part) || plan.distance(id, place) > TRUSTED { continue; }
            let size = Vec2::from(part.max) - Vec2::from(part.min);
            let step = (size.x * size.y / POINTS).sqrt().max(0.75);
            let (mut all, mut clear) = (0, 0);
            for i in 0..(size.x / step).ceil() as usize {
                for j in 0..(size.y / step).ceil() as usize {
                    let p = Vec2::from(part.min) + Vec2::new(i as f32 + 0.5, j as f32 + 0.5) * step;
                    if plan.distance(id, p.to_array()) > 0. || plan.passes(id, p.to_array(), 0.) { continue; }
                    all += 1;
                    clear += i32::from(open(to_plane.apply([p.x.into(), p.y.into()])) == Some(true));
                }
            }
            let found = all > 0 && clear as f32 > OPEN * all as f32;
            if !found && votes == 0 { continue; }
            let open = agreed(&mut votes, found) || certain && found;
            let stand = self.stands.entry(id).or_default();
            (stand.votes, stand.open) = (votes, open);
        }
    }

    /// Takes away the houses and roofs on top of the tunnels we drive through. The
    /// ground is that of our road here, so they would stand inside. `version`
    /// changes with the tunnels.
    pub fn bury(&mut self, plan: &Plan, to_local: &Affine2, version: u64, tubes: &[Tube]) {
        if self.buried == Some(version) { return; }
        self.buried = Some(version);
        for tube in tubes {
            let line: Vec<_> = tube.line.iter().map(|&p| to_local.apply(p).map(|v| v as f32)).collect();
            let half = tube.half as f32;
            for w in line.windows(2) {
                let [a, b] = [w[0], w[1]].map(Vec2::from);
                let steps = (a.distance(b) / half).ceil().max(1.);
                let mut start = a;
                for k in 1..=steps as u32 {
                    let end = a.lerp(b, k as f32 / steps);
                    let mid = (start + end) * 0.5;
                    plan.near(mid.into(), half + start.distance(mid), |id| {
                        if !plan.has_passage(id) && plan.in_tube(id, start, end, half) {
                            self.stands.entry(id).or_default().gone = true;
                        }
                    });
                    start = end;
                }
            }
        }
    }

    fn press(&mut self, plan: &Plan, p: Vec2, across: Vec2, radius: f32, predicted: bool, mut push: impl FnMut(&mut Stand, Vec2)) {
        let radius = radius + GAP;
        let mut near = vec![];
        plan.near(p.to_array(), radius + MOST, |id| if !near.contains(&id) { near.push(id); });
        for id in near.into_iter().filter(|&id| !overhead(&plan.parts[id as usize]) && !plan.passes(id, p.to_array(), MOST)) {
            let old = self.stands.get(&id).copied().unwrap_or_default();
            if old.away() { continue; }
            // Rounding: a wall that just moved clears the disc.
            let shift = if predicted { old.target() } else { old.shift };
            let Some(amount) = aside(plan, id, p - shift, across, radius).filter(|a| a.abs() > 0.01) else { continue };
            push(self.stands.entry(id).or_default(), across * amount);
        }
    }

    /// Eases towards where the walls stand by replay time. None jumps
    /// there, after a seek.
    pub fn ease(&mut self, dt: Option<f64>) {
        let dt = dt.filter(|_| self.eased);
        self.eased = true;
        for s in self.stands.values_mut() {
            let (k, most, step) = dt.map(|dt| dt as f32).map_or((1., MOST, 1.), |dt| (1. - (-dt / EASE).exp(), dt * PACE, dt / FADE));
            let before = (s.shown, s.faded);
            // A forecast can gain clearance as quickly as a slanted
            // facade approaches. Let it lead, easing back normally.
            let (k, most) = if s.predicted.is_some() {
                (1. - (1. - k).powi(2), most * 1.5)
            } else { (k, most) };
            let left = s.target() - s.shown;
            s.shown = if left.length() < 0.02 { s.target() } else { s.shown + (left * k).clamp_length_max(most) };
            let target = if s.away() { 1_f32 } else { 0. };
            s.faded = target.clamp(s.faded - step, s.faded + step);
            self.changed |= before != (s.shown, s.faded);
        }
    }

    /// The parts on their way out, or back.
    pub fn fading(&self) -> impl Iterator<Item = u32> + '_ {
        self.stands.iter().filter(|(_, s)| s.faded > 0. && s.faded < 1.).map(|(&id, _)| id)
            .chain(self.openings.iter().map(|o| o.part))
    }

    /// Four bytes a part for buildings.wgsl: the shift east and north in
    /// steps of 1/[`UNIT`] metres about 128, and how much of it shows.
    pub fn texels(&self, out: &mut [u8]) {
        out.chunks_exact_mut(4).for_each(|t| t.copy_from_slice(&STANDING));
        for (&id, s) in &self.stands {
            let step = |v: f32| (128. + (v * UNIT).round()).clamp(0., 255.) as u8;
            out[id as usize * 4..][..4].copy_from_slice(&[step(s.shown.x), step(s.shown.y), (255. * (1. - s.faded)).round() as u8, 0]);
        }
    }

    /// Metres each wall gave way, infinite for those gone.
    #[cfg(test)]
    pub fn moved(&self) -> impl Iterator<Item = f64> + '_ {
        self.stands.values().filter(|s| s.away() || s.shift != Vec2::ZERO).map(|s| if s.away() { f64::INFINITY } else { s.shift.length().into() })
    }

    pub fn shifted(&self) -> bool {
        self.stands.values().any(|s| s.shown != Vec2::ZERO)
    }
}

/// Steps per metre of a stored shift (buildings.wgsl).
const UNIT: f32 = 40.;
/// A part as mapped.
pub const STANDING: [u8; 4] = [128, 128, 255, 0];

#[cfg(test)]
mod tests;
