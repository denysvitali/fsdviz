//! Fits the mapped buildings to the road that was driven. GPS and the map
//! can be metres off, but the house beside the road is there. So a wall
//! only gives way to measured bodies: the recording car's own, and traffic
//! that keeps passing through. It moves aside, square to the driving
//! direction and no further than [`MOST`], and stays there. What the car
//! drove right through goes, and so does an outline with open road under
//! much of it: a house below a viaduct, or a canopy the map doesn't call
//! one. Lane estimates move nothing: in a turn they swing across whole
//! blocks.
//!
//! A recording tests its whole route ([`Driven`]) with the registration its
//! map comes to rest at, each place as the car will pass it. So every wall
//! stands before the car gets there, and nothing depends on which tile came
//! first or where the replay started. Live tests the path so far and the
//! first metres of an engaged plan. Pure and tested natively.
use super::barriers::Tube;
use super::buildings_mesh::{Part, Plan};
use crate::analysis::forecast::{current_forecast, samples};
use crate::analysis::open_road::{agreed, TRUSTED};
use crate::analysis::geo::GeoFrame;
use crate::analysis::pose::{drive_poses, pose_at, with_poses, PoseSample, Poses};
use crate::analysis::route::{local_position, Pose};
use crate::analysis::velocity::velocity;
use crate::log::{Log, Track};
use crate::scenery::{snap::Nudge, TileId};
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

/// The engaged plan's first metres. Walls make room before the car swings
/// out of a parking space or into a yard.
pub fn planned(log: &Log, poses: Poses<'_>, time: f64) -> Vec<Disc> {
    let Some((stamp, plan)) = current_forecast(log, time) else { return vec![] };
    let at = with_poses!(poses, r => pose_at(r, stamp)).filter(|at| at.heading.is_finite() && (at.time - stamp).abs() <= 0.15);
    let Some(at) = at else { return vec![] };
    samples(plan).into_iter().take_while(|p| p.z <= 0. && p.x.hypot(p.z) <= 12.).map(|p| {
        let (s, c) = (at.heading + p.heading).sin_cos();
        Disc { at: to_plane(&at, -p.z, -p.x), along: [c, s], radius: HALF }
    }).collect()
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
        let shift = stand.map_or(Vec2::ZERO, |s| s.shift);
        let ring: Vec<_> = plan.points[plan.rings[base.rings.start].clone()].to_vec();
        Some(ring.into_iter().map(move |[e, n]| [e + shift.x, n + shift.y]))
    }

    /// After a seek. What a recording's route says holds at any time.
    pub fn restart(&mut self) {
        if self.version == 0 { self.stands.clear(); (self.tested, self.buried) = (None, None); }
        self.stands.values_mut().for_each(|s| (s.open, s.votes) = (false, 0));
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
        self.press(plan, p, across, HALF, |stand, push| {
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
            self.press(plan, p, across, disc.radius, |stand, push| {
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
    pub fn plan(&mut self, plan: &Plan, to_local: &Affine2, ahead: &[Disc]) {
        for disc in ahead {
            let (p, across) = disc.on(to_local);
            self.press(plan, p, across, disc.radius, |stand, push| {
                let to = stand.shift + push;
                if to.length() <= MOST { stand.shift = to; }
            });
        }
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
                for k in 0..=steps as u32 {
                    let p = a.lerp(b, k as f32 / steps).to_array();
                    plan.near(p, half, |id| if !plan.has_passage(id) && plan.distance(id, p) < half {
                        self.stands.entry(id).or_default().gone = true;
                    });
                }
            }
        }
    }

    fn press(&mut self, plan: &Plan, p: Vec2, across: Vec2, radius: f32, mut push: impl FnMut(&mut Stand, Vec2)) {
        let radius = radius + GAP;
        let mut near = vec![];
        plan.near(p.to_array(), radius + MOST, |id| if !near.contains(&id) { near.push(id); });
        for id in near.into_iter().filter(|&id| !overhead(&plan.parts[id as usize]) && !plan.passes(id, p.to_array(), MOST)) {
            let old = self.stands.get(&id).copied().unwrap_or_default();
            if old.away() { continue; }
            // Rounding: a wall that just moved clears the disc.
            let Some(amount) = aside(plan, id, p - old.shift, across, radius).filter(|a| a.abs() > 0.01) else { continue };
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
            let left = s.shift - s.shown;
            s.shown = if left.length() < 0.02 { s.shift } else { s.shown + (left * k).clamp_length_max(most) };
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

/// Where real building tiles settled (drawn, or OSM has none there),
/// in the pose plane: the illustrative town and farmhouses stay out.
#[derive(Clone, Debug, Default)]
pub struct Cover {
    tiles: Vec<Covered>,
    /// Bumps when tiles join or leave, or one moved by more than [`COVER_SLACK`].
    pub version: u64,
}

/// A settled tile: pose plane → tile metres, and its bounds in those metres.
pub type Covered = (TileId, Affine2, ([f32; 2], [f32; 2]));

/// Registration shift that re-filters the illustrative buildings, metres.
const COVER_SLACK: f64 = 2.0;

pub type CoverLink = std::rc::Rc<std::cell::RefCell<Cover>>;

impl Cover {
    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty()
    }

    pub fn covers(&self, east: f64, north: f64) -> bool {
        self.tiles.iter().any(|(_, a, (lo, hi))| {
            let p = a.apply([east, north]);
            (f64::from(lo[0])..f64::from(hi[0])).contains(&p[0]) && (f64::from(lo[1])..f64::from(hi[1])).contains(&p[1])
        })
    }

    pub fn set(&mut self, tiles: Vec<Covered>) {
        let moved = tiles.len() != self.tiles.len()
            || tiles.iter().zip(&self.tiles).any(|(a, b)| {
                let (p, q) = (a.1.inverse().map(|i| i.apply([0.0, 0.0])), b.1.inverse().map(|i| i.apply([0.0, 0.0])));
                a.0 != b.0 || p.zip(q).is_none_or(|(p, q)| (p[0] - q[0]).hypot(p[1] - q[1]) > COVER_SLACK)
            });
        if moved {
            self.tiles = tiles;
            self.version += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::route::add_pose;
    use crate::scenery::mvt::{Buildings, Footprint};

    const TILE: TileId = TileId { z: 14, x: 8549, y: 5810 };

    /// A plan with axis-aligned boxes given in tile metres (min, max, min_height).
    fn plan(boxes: &[([f32; 2], [f32; 2], f32)]) -> Plan {
        let w = TILE.width_m() as f32;
        let mut b = Buildings::default();
        for &(lo, hi, base) in boxes {
            // East/north metres → tile units (v down), clockwise from above.
            let uv = |e: f32, n: f32| [0.5 + e / w, 0.5 - n / w];
            let at = b.points.len();
            b.points.extend_from_slice(&[uv(lo[0], hi[1]), uv(hi[0], hi[1]), uv(hi[0], lo[1]), uv(lo[0], lo[1])]);
            b.rings.push(at..at + 4);
            b.footprints.push(Footprint { rings: b.rings.len() - 1..b.rings.len(), height: 10.0, min_height: base, colour: None, design: Default::default() });
        }
        Plan::new(TILE, &b)
    }

    fn drive(log: &mut Log, seconds: usize) {
        // East along north = 0 at 10 m/s.
        for i in 0..=seconds * 10 {
            add_pose(&mut log.poses, i as f64 * 0.1, 0, i as f32, 0.0, 0.0);
        }
    }

    /// Pose plane = tile metres, `north` metres off.
    fn off(north: f64) -> Affine2 {
        Affine2::from_points([0., north], [1., north], [0., 1. + north])
    }

    fn followed(fit: &mut TileFit, plan: &Plan, at: &Affine2, log: &Log, time: f64) {
        let pose = pose_at(&log.poses, time).unwrap();
        fit.follow(plan, at, Poses::Local(crate::analysis::pose::through(&log.poses, time)), &pose);
    }

    /// Where each part stands: metres north, NaN when gone.
    fn north(fit: &TileFit, parts: usize) -> Vec<f32> {
        (0..parts as u32).map(|i| fit.stands.get(&i).map_or(0., |s| if s.away() { f32::NAN } else { s.shift.y })).collect()
    }

    #[test]
    fn a_parked_vehicle_remains_visible_without_moving_the_building() {
        let plan = plan(&[
            ([10., 4.], [25., 14.], 0.),
            ([10., 4.], [25., 14.], 6.), // an upper storey
            ([10., -8.], [25., 3.], 0.), // other side of the yard
        ]);
        let mut fit = TileFit::default();
        let car = |y| Body {
            id: 7, centre: Disc { at: [16., y], along: [1., 0.], radius: 1. },
            half: Vec3::new(2., 0.8, 1.), ground: 0., slack: 0.,
        };
        fit.reveal(&plan, &off(0.), &[car(5.)], 2., None);
        fit.ease(None);
        assert!(fit.fading().eq([0]) && !fit.shifted() && fit.moved().next().is_none());
        assert_eq!(fit.openings.len(), 1);
        assert_eq!(fit.openings[0].weight, 1.);
        let mut texels = [0; 12];
        fit.texels(&mut texels);
        assert_eq!(texels[2], 255); // the house and its shadow are whole
        for i in 0..=120 {
            let t = 2. + f64::from(i) / 60.;
            fit.reveal(&plan, &off(0.), &[], t, Some(1. / 60.));
            fit.ease(Some(1. / 60.));
            assert_eq!(fit.openings[0].weight, 1.);
            let mut next = [0; 12];
            fit.texels(&mut next);
            assert_eq!(texels, next);
        }
        fit.reveal(&plan, &off(0.), &[], 2.1 + KEEP_BAY, Some(0.1));
        assert!((0.8..0.9).contains(&fit.openings[0].weight));
        fit.reveal(&plan, &off(0.), &[], 2.8 + KEEP_BAY, None);
        fit.ease(None);
        assert!(fit.fading().next().is_none());
        fit.restart();
        fit.reveal(&plan, &off(0.), &[car(14.9)], 0., None);
        assert!(fit.openings.is_empty());
        fit.reveal(&plan, &off(0.), &[car(6.), car(6.)], 0.1, None);
        assert_eq!(fit.openings.len(), 1);
        fit.restart();
        assert!(fit.openings.is_empty());
    }

    #[test]
    fn a_distant_box_has_room_to_settle_without_cutting_a_second_door() {
        use crate::analysis::velocity::test_track;
        let plan = plan(&[([18., 4.], [36., 15.], 0.)]);
        let mut fit = TileFit::default();
        let body = |east, x| {
            let pose = PoseSample { east, ..Default::default() };
            let car = test_track(3, 1, x, 5., std::f32::consts::FRAC_PI_2);
            occupied(&pose, [&car].into_iter(), |_| 0.)
        };
        fit.reveal(&plan, &off(0.), &body(0., 29.), 0., None);
        let bay = fit.openings[0];
        fit.reveal(&plan, &off(0.), &body(20., 6.8), 6., Some(0.1));
        assert_eq!(fit.openings.len(), 1);
        assert_eq!(fit.openings[0].centre, bay.centre);
        assert_eq!(fit.openings[0].size, bay.size);
        assert!((3.25..3.7).contains(&bay.size.z));
    }

    #[test]
    fn a_bay_stays_in_the_building_when_the_reports_drift_or_change_id() {
        let mut plan = plan(&[
            ([-3., -3.], [3., 3.], 0.),
            ([-3., 7.], [3., 13.], 0.),
        ]);
        plan.parts[0].height = 3.5;
        let mut fit = TileFit::default();
        let car = |id, y| Body {
            id, centre: Disc { at: [0., y], along: [1., 0.], radius: 1. },
            half: Vec3::new(2., 0.8, 1.), ground: 0., slack: 0.,
        };
        fit.ease(None);
        for i in 1..=180 {
            let time = f64::from(i) / 60.;
            let wobble = 0.5 * time.sin();
            let id = if time < 1. { 3 } else { 11 };
            let vehicles = [car(5, wobble), car(id, 10. + wobble)];
            fit.reveal(&plan, &off(-0.1 * time), &vehicles, time, Some(1. / 60.));
            assert_eq!(fit.openings.len(), 2);
            for (index, o) in fit.openings.iter().enumerate() {
                assert_eq!(o.canopy, index == 0);
                assert!(o.centre.distance(Vec2::Y * (10. * index as f32)) < 0.01);
                assert!((o.weight - (time as f32 / FADE).min(1.)).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn a_wall_moves_aside_just_enough_and_only_what_was_driven_through_goes() {
        let plan = plan(&[
            ([20., 0.5], [30., 12.], 0.),    // over the lane by GPS error
            ([40., 1.5], [50., 15.], 0.),    // beside the car: stays
            ([60., -20.], [70., 20.], 0.),   // right across the road
            ([80., -20.], [90., 20.], 6.),   // a skyway
            ([200., -4.], [210., 4.], 0.),   // not reached live
        ]);
        let mut log = Log::default();
        drive(&mut log, 10);
        let mut fit = TileFit::default();
        for i in 0..=100 {
            followed(&mut fit, &plan, &off(0.), &log, f64::from(i) * 0.1);
            if i == 0 {
                assert!(fit.fresh());
                fit.ease(None);
            }
        }
        let at = north(&fit, 5);
        assert!((at[0] - 0.8).abs() < 0.02 && fit.stands[&0].shift.x.abs() < 0.01, "{at:?}");
        assert!(at[1] == 0. && at[2].is_nan() && at[3] == 0. && at[4] == 0.);
        // It then fades, it doesn't pop, and stays away.
        fit.ease(Some(0.1));
        assert!(fit.fading().eq([2]) && fit.changed && (0.1..0.3).contains(&fit.stands[&2].faded));
        for _ in 0..30 { fit.ease(Some(0.1)); }
        fit.changed = false;
        fit.ease(Some(0.1));
        let mut texels = [0; 20];
        fit.texels(&mut texels);
        assert!(!fit.changed && !fit.fresh() && fit.fading().next().is_none());
        assert_eq!(texels[..4], [128, 160, 255, 0]);
        assert_eq!((texels[10], &texels[12..16]), (0, &STANDING[..]));
    }

    /// A paused replay at `time` of a drive east along a street that crosses
    /// from [`TILE`] into the next, with GPS 5 m too far north and local
    /// poses that bend 5 m aside. Only the next tile maps the street. Each
    /// arrives some seconds after the seek. Returns where the houses of
    /// both stand, and how far north of the truth the map is drawn.
    fn loaded(arrival: [f64; 2], time: f64) -> ([Vec<f32>; 2], f64) {
        use crate::analysis::route::{add_fix, geographic};
        use crate::scenery::{snap::{Clock, Observation}, street::Line, Scenery};
        let east = TileId { x: TILE.x + 1, ..TILE };
        // The street runs along north = 0 of the first tile.
        let ground = |e: f64, n: f64| geographic(TILE.center(), 550. + e, n);
        let mut log = Log::default();
        for i in 0..=600 {
            let (e, bend) = (i as f32, 2.8e-5);
            add_pose(&mut log.poses, f64::from(i) * 0.1, 0, e, 0.5 * bend * e * e, bend * e);
            let (lat, lon) = ground(f64::from(i), 5.);
            add_fix(&mut log.route, f64::from(i) * 0.1, lat, lon, 0.);
        }
        let tiles = [(TILE, 550.), (east, 550. - local_position(TILE.center(), east.center()).0)].map(|(id, from)| {
            let from = from as f32;
            // Beside the street and over it by a metre in the first tile,
            // beside it and right across it in the next.
            let houses = [([40., 2.], [60., 12.], 0.), ([90., 0.3], [110., 12.], 0.), ([450., 2.], [470., 12.], 0.), ([500., -9.], [510., 9.], 0.)];
            let houses = houses.map(|(a, b, h): ([f32; 2], [f32; 2], f32)| ([from + a[0], a[1]], [from + b[0], b[1]], h));
            let mut plan = plan(&houses);
            plan.tile = id;
            let at = |e: usize| Vec2::new(from + e as f32, 0.);
            (id, plan, (0..if id == TILE { 0 } else { 60 }).map(|i| Line { ends: [at(i * 10), at(i * 10 + 10)], oneway: false, raised: false, residential: false }).collect::<Vec<_>>())
        });
        let pose = pose_at(&log.poses, time).unwrap();
        let poses = Poses::Local(crate::analysis::pose::through(&log.poses, time));
        let (mut scenery, mut driven, mut fits) = (Scenery::offline(), Driven::default(), [TileFit::default(), TileFit::default()]);
        for i in 0..500 {
            let now = f64::from(i) * 0.04;
            scenery.look_ahead(&log, time);
            scenery.begin_replay(time, now * 1000., true);
            let geo = scenery.geo(&log.route, poses, Some(&pose), time).unwrap();
            for (_, (id, _, lines)) in arrival.iter().zip(&tiles).filter(|(t, _)| now >= **t) { scenery.survey(*id, lines, &log, |_| Some([[-0.1, 0.1]; 2])); }
            scenery.settle(&log.route, &pose, time, None);
            driven.follow(&log, Some((scenery.solutions(), Nudge::default())), &geo, &pose, |p| scenery.at_rest(&log.route, p));
            for (k, fit) in fits.iter_mut().enumerate().filter(|(k, _)| now >= arrival[*k]) { fit.settle(&tiles[k].1, &driven, true); }
            scenery.step_snap(time, now * 1000., 1., Observation::measured(None, scenery.road), Clock::Replay);
        }
        let geo = scenery.geo(&log.route, poses, Some(&pose), time).unwrap();
        let shown = local_position(TILE.center(), geo.ground(pose.east, pose.north));
        (fits.map(|f| north(&f, 2)), shown.1)
    }

    #[test]
    fn a_paused_recording_ends_alike_whatever_order_its_tiles_arrive_in() {
        for time in [5., 45.] {
            let (at_once, shown) = loaded([0., 0.], time);
            assert!(shown.abs() < 0.5, "{time}: drawn {shown} m off");
            let [near, far] = &at_once;
            assert!(near[0] == 0. && (near[1] - 1.).abs() < 0.3 && far[0] == 0. && far[1].is_nan(), "{at_once:?}");
            // Long after the map may still glide into place, too.
            for arrival in [[0., 2.], [2., 0.], [0., 12.], [12., 0.], [12., 12.]] {
                let (stands, drawn) = loaded(arrival, time);
                assert!((drawn - shown).abs() < 0.01, "{time} {arrival:?}: drawn {:.2} m elsewhere", drawn - shown);
                let alike = |a: &f32, b: &f32| (a - b).abs() < 1e-3 || a.is_nan() && b.is_nan();
                assert!(stands.iter().flatten().zip(at_once.iter().flatten()).all(|(a, b)| alike(a, b)), "{time} {arrival:?}: {stands:?} {at_once:?}");
            }
        }
    }

    #[test]
    fn by_gps_alone_a_playing_recording_keeps_what_it_learned() {
        use crate::analysis::route::{add_fix, geographic};
        let plan = plan(&[([20., 0.3], [30., 15.], 0.)]);
        let mut log = Log::default();
        for i in 0..=100 {
            let (lat, lon) = geographic(TILE.center(), f64::from(i), 0.);
            add_fix(&mut log.route, f64::from(i) * 0.1, lat, lon, 0.);
        }
        let pose = PoseSample::of(&log.route[50]);
        let geo = crate::scenery::Scenery::offline().geo(&log.route, Poses::Gps(&log.route), Some(&pose), 5.).unwrap();
        let (mut fit, mut driven) = (TileFit::default(), Driven::default());
        let mut stand = |right: f64, cut: bool| {
            driven.follow(&log, None, &geo.corrected(right, 0., 0.), &pose, |_| None);
            fit.settle(&plan, &driven, cut);
            north(&fit, 1)[0]
        };
        let first = stand(0., false);
        assert!((first - 1.).abs() < 0.05, "{first}");
        // The map moves left of the car, so the car drives further right.
        assert_eq!(stand(-0.3, false), first);
        assert_eq!(stand(-1., false), first);
        assert_eq!(stand(-1.6, true), 0.);
    }

    #[test]
    fn walls_never_return_when_the_registration_or_the_live_window_moves() {
        let plan = plan(&[([20., 2.], [30., 15.], 0.)]);
        let mut log = Log::default();
        drive(&mut log, 5);
        let mut fit = TileFit::default();
        // The first registration has the road 2 m further north.
        followed(&mut fit, &plan, &off(2.), &log, 4.);
        let moved = north(&fit, 1)[0];
        assert!((moved - 1.3).abs() < 0.02);
        followed(&mut fit, &plan, &off(0.), &log, 4.2);
        fit.renew();
        followed(&mut fit, &plan, &off(0.), &log, 4.4);
        assert_eq!(north(&fit, 1), [moved]);
        followed(&mut fit, &plan, &off(2.5), &log, 4.6);
        assert!((north(&fit, 1)[0] - 1.8).abs() < 0.02);
    }

    #[test]
    fn a_pose_gap_hides_the_poses_before_it() {
        let plan = plan(&[([20., -2.], [30., 0.5], 0.)]);
        let mut log = Log::default();
        drive(&mut log, 5);
        log.poses[40].gap = true;
        let mut fit = TileFit::default();
        followed(&mut fit, &plan, &off(0.), &log, 5.);
        assert_eq!(north(&fit, 1), [0.]);
    }

    #[test]
    fn only_traffic_that_keeps_passing_moves_a_wall() {
        use crate::analysis::velocity::test_track;
        let plan = plan(&[([12., 4.], [24., 12.], 0.), ([12., -20.], [24., -4.6], 0.)]);
        let pose = PoseSample::default();
        let after = |seconds: f64, kmh: f32, y: f32| {
            let mut log = Log::default();
            for i in 0..=(seconds * 10.) as usize {
                log.speed.push(i as f64 * 0.1, kmh);
                log.motion.push(i as f64 * 0.1, Default::default());
            }
            let car = [Track { vx: 0., vy: 0., ..test_track(1, 1, 18., y, 0.) }];
            let mut fit = TileFit::default();
            for i in 1..=(seconds * 10.) as usize {
                let time = i as f64 * 0.1;
                fit.traffic(&plan, &off(0.), &traffic(&log, &pose, &car, time), time, 0.1);
            }
            north(&fit, 2)
        };
        // Its side reaches 0.9 m into the first wall.
        assert_eq!(after(0.5, 30., 4.), [0.; 2]);
        assert!((after(2., 30., 4.)[0] - 1.2).abs() < 0.15);
        assert_eq!(after(2., 30., 8.), [0.; 2]);
        assert!(after(6., 30., 8.)[0].is_nan());
        // A parked one is in the drive, a carport or a garage.
        assert_eq!([after(6., 0., 4.), after(6., 0., 8.)], [[0.; 2]; 2]);
    }

    #[test]
    fn lanes_guessed_in_a_turn_move_nothing() {
        use crate::log::LanePoint;
        let plan = plan(&[([12., 4.], [40., 30.], 0.)]);
        let mut log = Log::default();
        drive(&mut log, 1);
        for y in [5., 6.75, 3.25] {
            for x in [0., 14.] { log.lanes.points.push(LanePoint { x, y, dx: 14., dy: 0. }); }
        }
        log.lanes.packets.stage(crate::log::Lane { ego: true, start: 0, len: [2; 3], styles: [4, 6] }).unwrap();
        log.lanes.packets.commit(1., ());
        let mut fit = TileFit::default();
        followed(&mut fit, &plan, &off(0.), &log, 1.);
        assert!(fit.stands.is_empty());
    }

    #[test]
    fn an_engaged_plan_moves_a_wall_but_never_removes_it() {
        use crate::log::{Forecast, FORECAST_POINTS, FORECAST_STRIDE};
        let mut log = Log::default();
        drive(&mut log, 1);
        let mut data = [0; FORECAST_POINTS * FORECAST_STRIDE];
        for (i, row) in data.chunks_exact_mut(FORECAST_STRIDE).enumerate() { row[0] = i as i16 * 100; }
        log.forecasts.push(1., Forecast { duration: 4., data });
        let plan = plan(&[([16., 0.5], [20., 9.], 0.), ([13., -9.], [15., 9.], 0.), ([27., 0.], [35., 7.], 0.)]);
        let after = |time| {
            let mut fit = TileFit::default();
            fit.plan(&plan, &off(0.), &planned(&log, Poses::Local(&log.poses), time));
            north(&fit, 3)
        };
        let at = after(1.);
        assert!((at[0] - 0.8).abs() < 0.05 && at[1] == 0. && at[2] == 0., "{at:?}");
        assert_eq!(after(1.2), [0.; 3]);
    }

    #[test]
    fn a_canopy_over_the_road_goes_and_a_house_beside_it_stays() {
        use crate::analysis::open_road::{tests::scans, OpenRoad};
        // Road from 4 m left to 10 m right of the car, driving east.
        let log = scans(6., |right, ahead| (-4.0..10.).contains(&right) && ahead > -20.);
        let plan = plan(&[
            ([50., -14.], [62., -4.], 0.),  // a canopy, road under half of it
            ([50., 2.], [62., 16.], 0.),    // a house 2 m into it by a poor registration
            ([70., -20.], [82., -4.], 6.),  // a skyway
        ]);
        let mut fit = TileFit::default();
        let mut open = OpenRoad::default();
        let mut went = None;
        for i in 0..=60 {
            let time = f64::from(i) * 0.1;
            let car = pose_at(&log.poses, time).unwrap();
            open.each(&log, time, |scan| fit.under(&plan, &off(0.), [car.east, car.north], false, |p| scan.at(p)));
            if north(&fit, 3)[0].is_nan() { went.get_or_insert(time); }
            assert!(north(&fit, 3)[1..] == [0.; 2], "{time}");
        }
        // Within reach from 1.5 s on, and then eight scans.
        assert!((2.8..3.4).contains(&went.unwrap()), "{went:?}");
        let mut settled = TileFit::default();
        settled.under(&plan, &off(0.), [30., 0.], true, |p| Some(p[1] > -10.));
        assert!(north(&settled, 3)[0].is_nan());
        // The map calls this one a roof: the car drives under it.
        let mut plan = plan;
        plan.parts[0].design.usage = crate::scenery::mvt::overture::Use::Canopy;
        let mut fit = TileFit::default();
        fit.under(&plan, &off(0.), [30., 0.], true, |p| Some(p[1] > -10.));
        assert!(north(&fit, 3)[0] == 0. && fit.outline(&plan, 0).is_none());
    }

    #[test]
    fn affine_round_trips() {
        let a = Affine2::from_points([3.0, 4.0], [3.0, 5.0], [2.0, 4.0]);
        assert_eq!(a.apply([1.0, 0.0]), [3.0, 5.0]);
        let inv = a.inverse().unwrap();
        let p = inv.apply(a.apply([7.0, -2.0]));
        assert!((p[0] - 7.0).abs() < 1e-9 && (p[1] + 2.0).abs() < 1e-9);
        assert!(Affine2::from_points([0.0; 2], [0.0; 2], [1.0, 1.0]).inverse().is_none());
    }

    #[test]
    fn angled_wall_uses_disc_tangency_and_both_endpoints() {
        let (a, b) = (Vec2::new(1., -2.), Vec2::new(5., 2.));
        assert!((contact(a, b, 0., 1.) - (3. - 2_f32.sqrt())).abs() < 1e-5);
        assert_eq!(contact(b, a, -2., 1.), 0.);
        assert_eq!(contact(a, b, 3., 1.), 5.);
        assert!(contact(a, b, 4., 1.).is_infinite());
        assert_eq!(contact(a, Vec2::new(3., -2.), -2., 0.5), 0.5);
    }

    #[test]
    fn cover_follows_settled_tiles() {
        let bounds = super::super::buildings_mesh::tile_bounds(TILE);
        assert!(bounds.0[0] < -500.0 && bounds.1[1] > 500.0);
        let mut cover = Cover::default();
        // Tile centre at pose (1000, 0).
        let at = |e: f64| Affine2::from_points([-e, 0.0], [1.0 - e, 0.0], [-e, 1.0]);
        cover.set(vec![(TILE, at(1000.0), bounds)]);
        assert!(cover.covers(1000.0, 0.0) && !cover.covers(-1000.0, 0.0));
        let v = cover.version;
        cover.set(vec![(TILE, at(1000.5), bounds)]);
        assert_eq!(cover.version, v);
        cover.set(vec![(TILE, at(1010.0), bounds)]);
        cover.set(vec![]);
        assert_eq!(cover.version, v + 2);
        assert!(!cover.covers(1000.0, 0.0));
    }
}
