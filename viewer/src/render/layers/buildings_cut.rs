//! Road cut for the real buildings (buildings.rs): GPS error can put an
//! OSM footprint on the street the car is driving. Every road observation
//! (the driven corridor, also ahead in a recording, lanes, vehicles) is stamped
//! into 1 m cells of the pose plane ([`Evidence`]); a building part whose
//! footprint comes within a cell's radius plus [`MARGIN`] is hidden
//! ([`TileCut`]). Cuts follow new evidence every frame and are redone when
//! the registration moves a tile by more than [`DRIFT`] or evidence was
//! dropped (backward seek, eviction). Parked vehicles and the lanes guessed
//! while manoeuvring hide nothing. A recording's 3D map only counts its driven
//! route ([`Evidence::observe`]), known long before the car gets there, so
//! no building disappears beside it. Pure; tested natively.
use super::buildings_mesh::Plan;
use crate::analysis::forecast::{current_forecast, samples};
use crate::analysis::pose::{drive_poses, pose_at, through, with_poses, PoseSample, Poses};
use crate::analysis::route::{Pose, Timed};
use crate::analysis::manoeuvre::manoeuvring;
use crate::analysis::velocity::velocity;
use crate::analysis::world::DRIVEN_HALF_WIDTH;
use crate::log::{LanePoint, Log, Track};
use crate::scenery::TileId;
use glam::Vec2;
use std::collections::HashMap;

/// Evidence cell side, metres.
const CELL: f64 = 1.0;
/// Cells kept; past it the farthest and then the oldest go.
pub const MAX_CELLS: usize = 1 << 17;
/// Clearance beyond the observed road (kerb, footway, cell rounding).
pub const MARGIN: f32 = 1.0;
/// Parts starting this high bridge the road (passages, skyways): kept.
const OVERHEAD: f32 = 4.5;
/// Registration shift near the car that redoes a tile's cut, metres.
pub const DRIFT: f64 = 0.5;
/// Lane observations this far ahead or behind, metres.
const LANE_REACH: f32 = 100.0;
/// Path poses stamped after a seek (about 7 minutes at 10 Hz).
const BACKFILL: usize = 4096;
/// A recording knows where the car drives next: metres kept clear ahead.
const ROUTE_AHEAD: f64 = 250.0;
/// Registration still moves before the car gets there. Clear only what
/// the route really crosses, [`MARGIN`] included.
const AHEAD_HALF: f32 = 1.0;
/// A parked car can come very close to a wall. The persistent trail
/// includes MARGIN and half a cell of rounding. Test the body separately
/// in the current frame to avoid permanently cutting an adjacent wall.
const PARKING_HALF: f32 = 0.25;
/// Half a lane: lane centres mark the whole lane.
const LANE_HALF: f32 = 1.5;
const EDGE_HALF: f32 = 0.3;
/// Slower vehicles may be parked anywhere, km/h.
const MOVING: f64 = 8.0;
/// Evidence farther than this from the car goes first when full.
const KEEP: f64 = 1500.0;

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

#[derive(Clone, Copy, Debug, PartialEq)]
struct Mark {
    /// Everything seen, which a shifted wall must clear.
    radius: f32,
    /// Road only. A car parked against a house, or in its carport, must
    /// not hide the house. Negative without any.
    road: f32,
    /// First observation, replay seconds (backward seeks drop later ones).
    time: f64,
}

/// Road observations in the pose plane, bounded by [`MAX_CELLS`].
#[derive(Default)]
pub struct Evidence {
    cells: HashMap<(i32, i32), Mark>,
    fresh: Vec<(i32, i32)>,
    /// Bumps whenever cells disappear: cuts built on them are stale.
    pub epoch: u64,
    last: Option<f64>,
    /// Pose time up to which the route ahead is stamped.
    foreseen: Option<f64>,
    lanes: Option<usize>,
    tracks: Option<usize>,
    plane: Option<bool>,
    route_only: bool,
}

fn key(e: f64, n: f64) -> Option<(i32, i32)> {
    let (x, y) = ((e / CELL).floor(), (n / CELL).floor());
    (x.abs() < 1e9 && y.abs() < 1e9).then_some((x as i32, y as i32))
}

fn centre(k: (i32, i32)) -> [f64; 2] {
    [(f64::from(k.0) + 0.5) * CELL, (f64::from(k.1) + 0.5) * CELL]
}

impl Evidence {
    pub fn len(&self) -> usize {
        self.cells.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    pub fn clear(&mut self) {
        *self = Evidence { epoch: self.epoch + 1, ..Evidence::default() };
    }

    /// Road within `radius` of (east, north), seen at `time`.
    pub fn disc(&mut self, e: f64, n: f64, radius: f32, time: f64) {
        self.stamp([e, n], radius, true, time);
    }

    fn stamp(&mut self, [e, n]: [f64; 2], radius: f32, road: bool, time: f64) {
        let Some(k) = key(e, n) else { return };
        let mark = self.cells.entry(k).or_insert(Mark { radius: -1.0, road: -1.0, time });
        mark.time = mark.time.min(time);
        mark.radius = mark.radius.max(radius);
        if road && radius > mark.road {
            mark.road = radius;
            self.fresh.push(k);
        }
    }

    /// Road along a segment, sampled every cell.
    pub fn line(&mut self, a: [f64; 2], b: [f64; 2], radius: f32, time: f64) {
        self.trace(a, b, radius, true, time);
    }

    fn trace(&mut self, a: [f64; 2], b: [f64; 2], radius: f32, road: bool, time: f64) {
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        if !len.is_finite() || len > 500.0 {
            return;
        }
        let steps = (len / CELL).ceil().max(1.0) as usize;
        for i in 0..=steps {
            let k = i as f64 / steps as f64;
            self.stamp([a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k], radius, road, time);
        }
    }

    /// Road cells added or widened since the last call.
    pub fn take_fresh(&mut self) -> Vec<([f64; 2], f32)> {
        let fresh = std::mem::take(&mut self.fresh);
        fresh.into_iter().filter_map(|k| self.cells.get(&k).map(|m| (centre(k), m.road))).collect()
    }

    /// The road seen.
    pub fn each(&self, mut visit: impl FnMut([f64; 2], f32)) {
        for (&k, m) in self.cells.iter().filter(|(_, m)| m.road >= 0.) {
            visit(centre(k), m.road);
        }
    }

    /// Forgets observations after `time`.
    fn rewind(&mut self, time: f64) {
        let before = self.cells.len();
        self.cells.retain(|_, m| m.time <= time);
        if self.cells.len() != before {
            self.epoch += 1;
        }
        self.fresh.clear();
        (self.lanes, self.tracks, self.foreseen) = (None, None, None);
    }

    /// Keeps the store under [`MAX_CELLS`]: far cells first, then the oldest.
    fn bound(&mut self, car: [f64; 2]) {
        if self.cells.len() <= MAX_CELLS {
            return;
        }
        self.cells.retain(|&k, _| {
            let c = centre(k);
            (c[0] - car[0]).hypot(c[1] - car[1]) < KEEP
        });
        if self.cells.len() > MAX_CELLS * 3 / 4 {
            let mut times: Vec<f64> = self.cells.values().map(|m| m.time).collect();
            let cut = times.len() - MAX_CELLS / 2;
            let (_, &mut newest_dropped, _) = times.select_nth_unstable_by(cut, f64::total_cmp);
            self.cells.retain(|_, m| m.time > newest_dropped);
        }
        self.fresh.clear();
        self.epoch += 1;
    }

    /// Stamps what the car saw up to `time`: its path since the last
    /// call (or [`BACKFILL`] poses after a seek), the current lane
    /// packet and the vehicles in `tracks` (scene frame of `pose`).
    /// `route_only` counts the driven route alone, equally wide ahead of
    /// the car and behind it.
    pub fn observe(&mut self, log: &Log, poses: Poses<'_>, pose: Option<&PoseSample>, tracks: &[Track], time: f64, route_only: bool) {
        let local = matches!(poses, Poses::Local(_));
        if self.plane.is_some_and(|p| p != local) || self.route_only != route_only {
            self.clear();
        }
        self.route_only = route_only;
        self.plane = Some(local);
        if self.last.is_some_and(|t| time < t - 0.5) {
            self.rewind(time);
            self.last = Some(time);
        }
        let since = self.last.filter(|&t| t <= time);
        let driving = !route_only && manoeuvring(log, time) == 0.;
        let half = if route_only { AHEAD_HALF } else if driving { DRIVEN_HALF_WIDTH as f32 } else { PARKING_HALF };
        with_poses!(poses, route => {
            let route = through(route, time);
            let from = since.map_or(route.len().saturating_sub(BACKFILL), |t| route.partition_point(|p| p.time() < t).saturating_sub(1));
            let from = from.max(route.len().saturating_sub(BACKFILL));
            for w in route[from..].windows(2) {
                if !w[1].gap() && w[0].heading().is_finite() {
                    self.line([w[0].east(), w[0].north()], [w[1].east(), w[1].north()], half, w[1].time());
                }
            }
            if let Some(i) = log.lanes.packets.sample(time).filter(|&i| self.lanes != Some(i) && driving) {
                self.lanes = Some(i);
                if let Some(at) = pose_at(route, log.lanes.packets.time(i)).filter(|p| p.heading.is_finite()) {
                    for lane in log.lanes.packets.items(i).iter().take(10) {
                        let [mid, left, right] = log.lanes.lines(lane);
                        for (line, half) in [(mid, LANE_HALF), (left, EDGE_HALF), (right, EDGE_HALF)] {
                            self.spline(&at, line, half, time);
                        }
                    }
                }
            }
        });
        with_poses!(drive_poses(&log.poses, &log.route), route => self.foresee(route, time));
        let packet = log.tracks.sample(time);
        if let Some(p) = pose.filter(|p| !route_only && p.heading.is_finite() && (packet.is_none() || packet != self.tracks)) {
            self.tracks = packet;
            let speed = log.speed.sample(time).copied().map(f64::from);
            let turn = log.motion.sample(time).map(|m| f64::from(m.yaw_rate));
            for t in tracks.iter().filter(|t| super::lane_road::vehicle(t)) {
                // Turning on the spot makes far parked cars seem to move.
                let moving = driving && velocity(t, speed, turn).speed.is_some_and(|kmh| kmh > MOVING);
                // World heading increases counterclockwise, track yaw clockwise.
                let (x, y, yaw) = (f64::from(t.x), f64::from(t.y), p.heading - f64::from(t.yaw));
                let half = 0.5 * f64::from(t.length);
                let c = to_plane(p, x, y);
                let d = [half * yaw.cos(), half * yaw.sin()];
                self.trace([c[0] - d[0], c[1] - d[1]], [c[0] + d[0], c[1] + d[1]], 0.5 * t.width, moving, time);
            }
        }
        self.last = Some(time);
        if let Some(p) = pose {
            self.bound([p.east, p.north]);
        }
    }

    /// Stamps the route a recording drives next. Live has none.
    fn foresee<P: Pose>(&mut self, route: &[P], time: f64) {
        let now = route.partition_point(|p| p.time() <= time);
        let Some(here) = now.checked_sub(1).map(|i| route[i].meters()) else { return };
        let from = self.foreseen.map_or(0, |t| route.partition_point(|p| p.time() <= t)).max(now);
        for w in route[from - 1..].windows(2).take(BACKFILL) {
            if w[1].gap() || w[1].meters() - here > ROUTE_AHEAD {
                break;
            }
            self.line([w[0].east(), w[0].north()], [w[1].east(), w[1].north()], AHEAD_HALF, time);
            self.foreseen = Some(w[1].time());
        }
    }

    /// Live can drive out of a space before its lane estimates settle.
    /// Keep the immediate, engaged plan clear of mapped walls too. Limit it
    /// to the car's width and the first few metres of forward travel.
    pub fn planned(&mut self, log: &Log, poses: Poses<'_>, time: f64) {
        let Some((stamp, plan)) = current_forecast(log, time) else { return };
        let Some(at) = with_poses!(poses, r => pose_at(r, stamp)) else { return };
        if !at.heading.is_finite() || (at.time - stamp).abs() > 0.15 {
            return;
        }
        let mut last = [at.east, at.north];
        for p in samples(plan) {
            if p.z > 0. || p.x * p.x + p.z * p.z > 12. * 12. {
                break;
            }
            let next = to_plane(&at, -p.z, -p.x);
            self.line(last, next, AHEAD_HALF, time);
            last = next;
        }
    }

    /// A logged lane polyline (cubic Hermite knots, car frame at `at`).
    fn spline(&mut self, at: &PoseSample, knots: &[LanePoint], radius: f32, time: f64) {
        for pair in knots.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if a.x.abs().min(b.x.abs()) > LANE_REACH || !(a.x + a.y + b.x + b.y + a.dx + a.dy + b.dx + b.dy).is_finite() {
                continue;
            }
            let chord = (b.x - a.x).hypot(b.y - a.y);
            let steps = (chord / CELL as f32).ceil().clamp(1.0, 200.0) as usize;
            let point = |u: f32| {
                let v = 1.0 - u;
                let h = |p: f32, q: f32, dp: f32, dq: f32| p * (1.0 + 2.0 * u) * v * v + q * (1.0 + 2.0 * v) * u * u + u * v * (v * dp - u * dq);
                to_plane(at, f64::from(h(a.x, b.x, a.dx, b.dx)), f64::from(h(a.y, b.y, a.dy, b.dy)))
            };
            let mut prev = point(0.0);
            for i in 1..=steps {
                let next = point(i as f32 / steps as f32);
                self.line(prev, next, radius, time);
                prev = next;
            }
        }
    }
}

/// Car frame (x forward, y left) at `p` → pose plane.
fn to_plane(p: &PoseSample, x: f64, y: f64) -> [f64; 2] {
    let (s, c) = p.heading.sin_cos();
    [p.east + x * c - y * s, p.north + x * s + y * c]
}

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

/// Hold the last measured street frame briefly through a junction.
/// Recheck the same walls against *current* evidence in this frame, so
/// dropping the street match doesn't take a whole city block with it.
pub struct StreetFit {
    pub pose: PoseSample,
    pub time: f64,
    pub epoch: u64,
    pub half: [f64; 2],
    pub path: Vec<[f32; 2]>,
}

impl StreetFit {
    pub fn motion(&self, pose: &PoseSample, time: f64, ev: &Evidence) -> Option<glam::Mat4> {
        if pose.gap || self.epoch != ev.epoch || !(0. ..5.).contains(&(time - self.time)) { return None; }
        let r = crate::analysis::pose::relative(Some(&self.pose), Some(pose));
        if r.dx.hypot(r.dz) > 28. { return None; }
        let offset = glam::Vec3::new(r.dx as f32, 0., r.dz as f32);
        Some(glam::Mat4::from_translation(offset) * glam::Mat4::from_rotation_y(r.s.atan2(r.c) as f32))
    }

    pub fn recheck(&self, plan: &Plan, model: glam::Mat4, cut: &TileCut, ev: &Evidence, motion: glam::Mat4) -> Vec<Placement> {
        if cut.offsets.is_empty() { return vec![]; }
        let mut fits = setbacks(plan, motion.inverse() * model, cut, ev, &self.pose, self.half, &self.path);
        fits.retain(|fit| cut.offsets.iter().any(|p| fit.id == p.id));
        fits
    }
}

/// Decimetres packed into the two visibility texels (buildings.wgsl).
/// Offsets are in the matched street frame. A second component denotes compacted
/// footprints. The 3D map moves no building.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Placement {
    pub id: usize,
    pub dx: i8,
    pub dz: Option<i8>,
}

/// A GPS offset or a wider road in the recording can put one wall on
/// the kerb. Keep a compact roadside building if a small translation
/// clears *all* recorded evidence. Parts straddling the road stay hidden.
/// A parked vehicle can clip the short end of a long block. Try bringing
/// that end in before abandoning the entire building.
pub fn setbacks(
    plan: &Plan, model: glam::Mat4, cut: &TileCut, ev: &Evidence,
    pose: &PoseSample, half: [f64; 2], path: &[[f32; 2]],
) -> Vec<Placement> {
    let mut out = vec![];
    let at = model.inverse().transform_point3(glam::Vec3::ZERO);
    let mut candidates = Vec::new();
    plan.near([at.x, at.y], 52., |id| {
        if cut.hidden[id as usize] && candidates.len() < 16 && !candidates.contains(&id) {
            candidates.push(id);
        }
    });
    for id in candidates {
        let part = &plan.parts[id as usize];
        let ring = &plan.points[plan.rings[part.rings.start].clone()];
        if ring.len() > 48 || part.rings.len() != 1 || part.height > 24. {
            continue;
        }
        let mut outline = [Vec2::ZERO; 48];
        let outline = &mut outline[..ring.len()];
        for (q, p) in outline.iter_mut().zip(ring) {
            let point = model.transform_point3(glam::Vec3::new(p[0], p[1], 0.));
            *q = Vec2::new(point.x, point.z);
        }
        if let Some(fit) = ev.fit(id as usize, pose, half, path, outline) {
            out.push(fit);
        }
    }
    out
}

const MAX_SETBACK: f32 = 5.;

/// Right normal and centreline offset of the path beside the building.
/// The GPU can move a wall only across the camera's x axis. Skip tight
/// turns where that would move it mostly along the street.
fn street_axis(path: &[[f32; 2]], centre: Vec2) -> Option<(Vec2, f32)> {
    let mut axis = None;
    let mut best = f32::INFINITY;
    for w in path.windows(2) {
        let start = Vec2::from(w[0]);
        let edge = Vec2::from(w[1]) - start;
        let Some(tangent) = edge.try_normalize() else { continue };
        let along = (centre - start).dot(tangent).clamp(0., edge.length());
        let d = centre.distance_squared(start + along * tangent);
        if d < best {
            best = d;
            let right = tangent.perp();
            axis = Some((right, start.dot(right)));
        }
    }
    axis.filter(|(right, _)| right.x >= 0.7)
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

impl Evidence {
    fn fit(&self, id: usize, pose: &PoseSample, half: [f64; 2], path: &[[f32; 2]], ring: &[Vec2]) -> Option<Placement> {
        let mut work = [Vec2::ZERO; 48];
        let outline = work.get_mut(..ring.len())?;
        outline.copy_from_slice(ring);
        if let Some(dx) = self.setback(pose, half, path, outline) {
            return Some(Placement { id, dx, dz: None });
        }

        // Try both ends. A uniform scale keeps wall angles and the
        // mapped roof shape. Check the *quantised* vertices sent to the
        // GPU, keeping the same 5 m displacement bound at every corner.
        let lo = ring.iter().copied().reduce(Vec2::min)?;
        let hi = ring.iter().copied().reduce(Vec2::max)?;
        if !(16. ..=36.).contains(&(hi.y - lo.y)) || hi.x - lo.x > 28.
            || lo.y < -62. || hi.y > 44. || lo.x * hi.x <= 0. {
            return None;
        }
        const SCALE: f32 = 0.875; // buildings.wgsl
        let x = ((lo.x + hi.x) * 0.5 * (1. - SCALE) * 10.).round();
        for end in [lo.y, hi.y] {
            let z = (end * (1. - SCALE) * 10.).round();
            let offset = Vec2::new(x, z) * 0.1;
            for (q, p) in outline.iter_mut().zip(ring) {
                *q = *p * SCALE + offset;
            }
            let Some(lateral) = self.setback(pose, half, path, outline) else { continue };
            let shift = offset + Vec2::X * (f32::from(lateral) * 0.1);
            if ring.iter().all(|&p| (shift - p * (1. - SCALE)).length_squared() <= MAX_SETBACK * MAX_SETBACK) {
                return Some(Placement { id, dx: (x as i8).checked_add(lateral)?, dz: Some(z as i8) });
            }
        }
        None
    }

    fn setback(&self, pose: &PoseSample, half: [f64; 2], path: &[[f32; 2]], outline: &mut [Vec2]) -> Option<i8> {
        let centre = outline.iter().sum::<Vec2>() / outline.len() as f32;
        let (right, offset) = street_axis(path, centre)?;
        let side = if centre.dot(right) > offset { 1. } else { -1. };
        let kerb = half[usize::from(side > 0.)] as f32;
        let mut face = f32::INFINITY;
        let mut lo = Vec2::splat(f32::INFINITY);
        let mut hi = -lo;
        for p in &mut *outline {
            face = face.min(side * (p.dot(right) - offset));
            p.x *= side;
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        if lo.y < -62. || hi.y > 44. || hi.y - lo.y > 36. || hi.x - lo.x > 28. || face < kerb - 3.3 || face > kerb + 7. {
            return None;
        }
        let kerb_shift = ((kerb + 1.8 - face) / right.x).max(0.);
        if kerb_shift > MAX_SETBACK {
            return None;
        }
        let metres = self.clearance(pose, side, outline, lo, hi, kerb_shift)?;
        Some((side * (metres * 10.).ceil()) as i8)
    }

    /// The box limits the cell search. Test the actual walls so empty
    /// corners of the box on a bend don't hide a whole building.
    fn clearance(&self, pose: &PoseSample, side: f32, outline: &[Vec2], lo: Vec2, hi: Vec2, mut shift: f32) -> Option<f32> {
        let (front, back, a, b) = (lo.x, hi.x, lo.y, hi.y);
        let (s, c) = pose.heading.sin_cos();
        let mut low = [i32::MAX; 2];
        let mut high = [i32::MIN; 2];
        for x in [front - 4., back + MAX_SETBACK + 4.] {
            for z in [a - 4., b + 4.] {
                let (e, n) = super::env_mesh::to_world(pose, f64::from(x * side), f64::from(z));
                let (i, j) = key(e, n)?;
                low = [low[0].min(i), low[1].min(j)];
                high = [high[0].max(i), high[1].max(j)];
            }
        }
        for i in low[0]..=high[0] {
            for j in low[1]..=high[1] {
                let Some(mark) = self.cells.get(&(i, j)) else { continue };
                let [e, n] = centre((i, j));
                let (e, n) = (e - pose.east, n - pose.north);
                let z = (-e * c - n * s) as f32;
                let pad = mark.radius + MARGIN + 0.15;
                if z + pad < a || z - pad > b {
                    continue;
                }
                let x = side * (e * s - n * c) as f32;
                if x + pad <= front + shift || x - pad > back + MAX_SETBACK {
                    continue;
                }
                let mut prev = *outline.last()?;
                for &next in outline {
                    shift = shift.max(x - contact(prev, next, z, pad));
                    if shift > MAX_SETBACK {
                        return None;
                    }
                    prev = next;
                }
            }
        }
        Some(shift)
    }
}

/// A short corridor from the roof to the camera plus the footprints of
/// nearby reported vehicles. These clear only the current frame. A parked
/// car on private land must not permanently erase a building from the map.
#[derive(Default)]
pub struct Foreground(Vec<(glam::Vec3, f32)>);

impl Foreground {
    pub fn new(eye: glam::Vec3, centre: f32, tracks: &[Track]) -> Self {
        use glam::Vec3;
        let mut samples = Vec::new();
        let roof = Vec3::new(0., 1., centre);
        let steps = eye.distance(roof).ceil().clamp(1., 96.) as usize;
        for i in 0..=steps {
            let k = i as f32 / steps as f32;
            let p = roof.lerp(eye, k);
            if p.y > 60. { break; }
            samples.push((p, 1.85 - k));
        }
        for t in tracks.iter().filter(|t| super::lane_road::vehicle(t) && t.x.abs() < 38. && t.y.abs() < 12.) {
            let (s, c) = t.yaw.sin_cos();
            let p = Vec3::new(-t.y, 0.8, -t.x);
            let axis = Vec3::new(s, 0., -c) * (0.5 * t.length);
            let steps = t.length.ceil().clamp(1., 32.) as usize;
            for i in 0..=steps {
                samples.push((p + axis * (2. * i as f32 / steps as f32 - 1.), t.width * 0.5 + 0.15));
            }
        }
        Self(samples)
    }

    /// Unlike the rear-axle trail, use the precise position of both
    /// bumpers as the car swings into a space, even without measured lanes.
    pub fn body(&mut self, fp: crate::analysis::clearance::Footprint) {
        let steps = ((fp.rear - fp.front).abs() * 2.).ceil().clamp(1., 32.) as usize;
        for i in 0..=steps {
            let z = fp.front + (fp.rear - fp.front) * i as f64 / steps as f64;
            self.0.push((glam::Vec3::new(0., 0.8, z as f32), fp.half_width as f32 + 0.15));
        }
    }

    pub fn blockers(&self, plan: &Plan, model: glam::Mat4, hidden: &[bool], offsets: &[Placement], motion: glam::Mat4) -> Vec<usize> {
        let inverse = model.inverse();
        let mut blocked = vec![];
        for &(sample, radius) in &self.0 {
            let local = inverse.transform_point3(sample);
            let p = [local.x, local.y];
            let hit = |i: usize, point, radius| {
                let part = &plan.parts[i];
                // Allow for roof pitch and the eaves past the footprint.
                sample.y >= part.min_height - 0.6 && sample.y < part.height + 3.
                    && plan.distance(i as u32, point) < radius
            };
            plan.near(p, radius, |id| {
                let i = id as usize;
                if !hidden[i] && !blocked.contains(&i) && hit(i, p, radius) {
                    blocked.push(i);
                }
            });
            // Invert buildings.wgsl's optional street setback too.
            for fit in offsets {
                if blocked.contains(&fit.id) { continue; }
                let scale = if fit.dz.is_some() { 0.875 } else { 1. };
                let shift = glam::Vec3::new(fit.dx as f32, 0., fit.dz.unwrap_or(0) as f32) * 0.1;
                let shift = motion.transform_vector3(shift) + motion.w_axis.truncate() * (1. - scale);
                let q = inverse.transform_point3((sample - shift) / scale);
                if hit(fit.id, [q.x, q.y], radius / scale) { blocked.push(fit.id); }
            }
        }
        blocked.sort_unstable();
        blocked
    }
}

/// One tile's hidden parts.
#[derive(Clone, Debug, Default)]
pub struct TileCut {
    pub hidden: Vec<bool>,
    pub offsets: Vec<Placement>,
    /// Foreground occlusion is camera-dependent, never route evidence.
    pub blocked: Vec<usize>,
    /// Pose plane → tile metres the cut was built with.
    basis: Option<Affine2>,
    epoch: u64,
    /// Set when `hidden` changed; the owner clears it after uploading.
    pub changed: bool,
}

impl TileCut {
    pub fn new(parts: usize) -> Self {
        TileCut { hidden: vec![false; parts], ..TileCut::default() }
    }

    /// Built at least once.
    pub fn built(&self) -> bool {
        self.basis.is_some()
    }

    /// Whether the cut must be rebuilt for `to_local` (pose plane →
    /// tile metres) around the car at `car` (pose plane).
    pub fn stale(&self, ev: &Evidence, to_local: &Affine2, car: [f64; 2]) -> bool {
        let Some(basis) = self.basis else { return true };
        if self.epoch != ev.epoch {
            return true;
        }
        [[0.0, 0.0], [300.0, 0.0], [-300.0, 0.0], [0.0, 300.0], [0.0, -300.0]].iter().any(|d| {
            let p = [car[0] + d[0], car[1] + d[1]];
            let (a, b) = (basis.apply(p), to_local.apply(p));
            (a[0] - b[0]).hypot(a[1] - b[1]) > DRIFT
        })
    }

    /// Keep conflicts hidden through small registration changes on a
    /// continuous drive. A seek, a new tile or discarded evidence resets it.
    pub fn follow(&mut self, plan: &Plan, ev: &Evidence, to_local: Affine2) {
        if self.basis.is_none() || self.epoch != ev.epoch {
            self.rebuild(plan, ev, to_local);
            return;
        }
        ev.each(|p, r| self.test(plan, to_local.apply(p), r));
        self.basis = Some(to_local);
    }

    pub fn invalidate(&mut self) {
        self.basis = None;
    }

    /// Rebuilds from every cell. Returns cells tested.
    pub fn rebuild(&mut self, plan: &Plan, ev: &Evidence, to_local: Affine2) -> usize {
        let before = std::mem::replace(&mut self.hidden, vec![false; plan.parts.len()]);
        let mut n = 0;
        ev.each(|p, r| {
            n += 1;
            self.test(plan, to_local.apply(p), r);
        });
        self.basis = Some(to_local);
        self.epoch = ev.epoch;
        self.changed |= before != self.hidden;
        n
    }

    /// Adds new cells with the current transform.
    pub fn extend(&mut self, plan: &Plan, fresh: &[([f64; 2], f32)], to_local: &Affine2) {
        for &(p, r) in fresh {
            self.test(plan, to_local.apply(p), r);
        }
    }

    fn test(&mut self, plan: &Plan, p: [f64; 2], radius: f32) {
        let p = [p[0] as f32, p[1] as f32];
        let reach = radius + MARGIN;
        let hidden = &mut self.hidden;
        let mut changed = false;
        plan.near(p, reach, |id| {
            let i = id as usize;
            if i < hidden.len() && !hidden[i] && plan.parts[i].min_height < OVERHEAD && plan.distance(id, p) <= reach {
                hidden[i] = true;
                changed = true;
            }
        });
        self.changed |= changed;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::route::add_pose;
    use crate::render::layers::buildings_mesh::Plan;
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

    fn observe(ev: &mut Evidence, log: &Log, time: f64) {
        let poses = Poses::Local(&log.poses);
        let pose = with_poses!(poses, r => pose_at(through(r, time), time));
        ev.observe(log, poses, pose.as_ref(), &[], time, false);
    }

    #[test]
    fn only_the_obstructing_wall_is_removed_when_orbiting() {
        use glam::{Mat4, Vec3};
        let buildings = plan(&[([5., -2.], [11., 2.], 0.), ([5., 6.], [11., 10.], 0.)]);
        let model = Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2);
        let blocked = |eye, cars: &[Track]| Foreground::new(eye, 0., cars)
            .blockers(&buildings, model, &[false; 2], &[], glam::Mat4::IDENTITY);
        assert_eq!(blocked(Vec3::new(12., 9., 0.), &[]), [0]);
        assert!(blocked(Vec3::new(-12., 9., 0.), &[]).is_empty());
        assert!(blocked(Vec3::new(10., 50., 0.), &[]).is_empty());
        let car = crate::analysis::velocity::test_track(1, 1, 0., -4.5, 0.);
        assert_eq!(blocked(Vec3::Y * 8., &[car]), [0]);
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
    fn hides_buildings_on_the_driven_road_and_keeps_the_rest() {
        // Pose plane = tile metres (identity registration).
        let to_local = Affine2::from_points([0.0, 0.0], [1.0, 0.0], [0.0, 1.0]);
        let plan = plan(&[
            ([20.0, -3.0], [30.0, 6.0], 0.0),   // on the lane (GPS error)
            ([40.0, 3.5], [50.0, 15.0], 0.0),   // 3.5 m off the path: inside the margin
            ([20.0, 8.0], [30.0, 18.0], 0.0),   // across the footway: kept
            ([60.0, -4.0], [70.0, 4.0], 6.0),   // a skyway over the road: kept
            ([200.0, -4.0], [210.0, 4.0], 0.0), // ahead, not yet driven
        ]);
        let mut log = Log::default();
        drive(&mut log, 10);
        let mut ev = Evidence::default();
        observe(&mut ev, &log, 10.0);
        let mut cut = TileCut::new(plan.parts.len());
        assert!(cut.stale(&ev, &to_local, [100.0, 0.0]));
        cut.rebuild(&plan, &ev, to_local);
        assert_eq!(cut.hidden, [true, true, false, false, false]);
        assert!(cut.changed && !cut.stale(&ev, &to_local, [100.0, 0.0]));
        // Driving on reaches the last one: new evidence extends the cut.
        let mut more = Log::default();
        drive(&mut more, 25);
        observe(&mut ev, &more, 25.0);
        cut.extend(&plan, &ev.take_fresh(), &to_local);
        assert!(cut.hidden[4]);
    }

    #[test]
    fn a_recording_clears_the_route_it_drives_next() {
        let to_local = Affine2::from_points([0.0, 0.0], [1.0, 0.0], [0.0, 1.0]);
        let boxes = [([200.0, -4.0], [240.0, 4.0], 0.0), ([200.0, 3.2], [240.0, 9.0], 0.0), ([420.0, -4.0], [430.0, 4.0], 0.0)];
        let plan = plan(&boxes);
        let mut log = Log::default();
        drive(&mut log, 60);
        let hidden = |ev: &Evidence| {
            let mut cut = TileCut::new(plan.parts.len());
            cut.rebuild(&plan, ev, to_local);
            cut.hidden
        };
        // The renderer passes the poses up to the frame.
        let observe = |ev: &mut Evidence, time: f64| ev.observe(&log, Poses::Local(through(&log.poses, time)), None, &[], time, false);
        let mut ev = Evidence::default();
        observe(&mut ev, 10.0);
        // Across the route. Beside it, the wall may still move. Out of reach.
        assert_eq!(hidden(&ev), [true, false, false]);
        observe(&mut ev, 18.0);
        assert_eq!(hidden(&ev), [true, false, true]);
        observe(&mut ev, 5.0);
        assert_eq!(hidden(&ev), [true, false, false]);
    }

    #[test]
    fn the_map_settles_every_building_before_the_car_is_there() {
        use crate::analysis::velocity::test_track;
        let to_local = Affine2::from_points([0.0, 0.0], [1.0, 0.0], [0.0, 1.0]);
        // Across the route, near its side, and where another car drives.
        let plan = plan(&[([200., -4.], [240., 4.], 0.), ([150., 2.6], [160., 9.], 0.), ([150., -12.], [160., -5.], 0.)]);
        let mut log = Log::default();
        drive(&mut log, 40);
        let mut ev = Evidence::default();
        let mut cut = TileCut::new(3);
        for i in 0..350 {
            let time = f64::from(i) * 0.1;
            log.speed.push(time, 36.);
            log.motion.push(time, Default::default());
            let pose = pose_at(&log.poses, time).unwrap();
            let car = test_track(1, 1, 5., -6., 0.);
            ev.observe(&log, Poses::Local(through(&log.poses, time)), Some(&pose), &[car], time, true);
            let fresh = ev.take_fresh();
            if cut.stale(&ev, &to_local, [pose.east, 0.]) {
                cut.follow(&plan, &ev, to_local);
            } else {
                cut.extend(&plan, &fresh, &to_local);
            }
            assert_eq!(cut.hidden, [true, false, false], "{time}");
        }
    }

    #[test]
    fn a_live_plan_protects_only_the_immediate_forward_path() {
        use crate::log::{Forecast, FORECAST_POINTS, FORECAST_STRIDE};
        let mut log = Log::default();
        drive(&mut log, 1);
        let mut data = [0; FORECAST_POINTS * FORECAST_STRIDE];
        for (i, row) in data.chunks_exact_mut(FORECAST_STRIDE).enumerate() {
            row[0] = i as i16 * 100;
            row[1] = i as i16 * 25;
        }
        log.forecasts.push(1., Forecast { duration: 4., data });
        let plan = plan(&[
            ([16., 2.], [18., 6.], 0.), ([16., -6.], [18., -3.], 0.),
            ([27., 2.], [35., 7.], 0.), ([16., 2.], [18., 6.], 5.),
        ]);
        let hidden = |time| {
            let mut ev = Evidence::default();
            ev.planned(&log, Poses::Local(&log.poses), time);
            let mut cut = TileCut::new(plan.parts.len());
            cut.rebuild(&plan, &ev, Affine2::from_points([0., 0.], [1., 0.], [0., 1.]));
            cut.hidden
        };
        assert_eq!(hidden(1.), [true, false, false, false]);
        assert_eq!(hidden(1.2), [false; 4]);
    }

    #[test]
    fn parking_leaves_room_for_both_bumpers_but_keeps_an_adjacent_wall() {
        let mut log = Log { duration: 1., ..Log::default() };
        drive(&mut log, 1);
        log.speed.push(1., -2.);
        let pose = pose_at(&log.poses, 1.).unwrap();
        let car = crate::analysis::clearance::Footprint { front: -3.7, rear: 1., half_width: 1., wheelbase: 2.9, mirrors: [-1.9, 1.12] };
        let mut ev = Evidence::default();
        observe(&mut ev, &log, 1.);
        let plan = plan(&[
            ([2., 2.1], [16., 9.], 0.),
            ([13.5, -2.], [20., 2.], 0.),
            ([8., -2.], [9.5, 2.], 0.),
        ]);
        let mut cut = TileCut::new(plan.parts.len());
        cut.rebuild(&plan, &ev, Affine2::from_points([0., 0.], [1., 0.], [0., 1.]));
        assert!(!cut.hidden[0]);
        let mut foreground = Foreground::default();
        foreground.body(car);
        let model = glam::Mat4::from_cols(
            (-glam::Vec3::Z).extend(0.), (-glam::Vec3::X).extend(0.), glam::Vec3::Y.extend(0.),
            glam::Vec3::new(0., 0., pose.east as f32).extend(1.),
        );
        assert_eq!(foreground.blockers(&plan, model, &[false; 3], &[], glam::Mat4::IDENTITY), [1, 2]);
    }

    #[test]
    fn a_parked_car_and_lanes_guessed_in_reverse_keep_the_house() {
        use crate::analysis::velocity::test_track;
        let to_local = Affine2::from_points([0.0, 0.0], [1.0, 0.0], [0.0, 1.0]);
        let plan = plan(&[([12.0, 4.0], [24.0, 12.0], 0.0)]);
        // A car stands in the carport or drives there, or our lane leads there.
        let hidden = |kmh: f32, lane: bool| {
            let mut log = Log { duration: 2., ..Log::default() };
            drive(&mut log, 1);
            for t in [0.8, 1.] {
                log.speed.push(t, kmh);
                log.motion.push(t, Default::default());
            }
            let mut car = test_track(1, 1, 5., 5., 0.);
            car.vx = 0.;
            if lane {
                car.x = -80.;
                for y in [5., 6.75, 3.25] {
                    for x in [0., 14.] {
                        log.lanes.points.push(LanePoint { x, y, dx: 14., dy: 0. });
                    }
                }
                log.lanes.packets.stage(crate::log::Lane { ego: true, start: 0, len: [2; 3], styles: [4, 6] }).unwrap();
                log.lanes.packets.commit(1.0, ());
            }
            let mut ev = Evidence::default();
            let pose = pose_at(&log.poses, 1.0);
            ev.observe(&log, Poses::Local(&log.poses), pose.as_ref(), &[car], 1.0, false);
            let mut cut = TileCut::new(1);
            cut.rebuild(&plan, &ev, to_local);
            cut.hidden[0]
        };
        assert_eq!([hidden(0., false), hidden(-3., false), hidden(-3., true)], [false; 3]);
        assert_eq!([hidden(30., false), hidden(30., true)], [true; 2]);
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
    fn bend_uses_the_street_beside_the_building_and_preserves_the_limit() {
        // A house on the right of a left bend straddles the straight
        // extension of the car's heading. Its near wall parallels the bend.
        let mut ev = Evidence::default();
        let pose = PoseSample::default();
        let path = [[0., 0.], [0., -10.], [-10., -30.]];
        let outline = [(-4., -20.), (-9., -30.), (3., -36.), (8., -26.)];
        let shift = |ev: &Evidence| {
            let mut ring = outline.map(|(x, z)| Vec2::new(x, z));
            ev.setback(&pose, [5., 3.], &path, &mut ring)
        };
        ev.line([10., 0.], [30., 10.], 1.5, 0.);
        let dx = shift(&ev).unwrap();
        assert!((43..=50).contains(&dx));
        // A parked vehicle on the inside of the footprint still wins.
        ev.disc(25., 1., 1., 0.);
        assert!(shift(&ev).is_none());
        assert!(street_axis(&[[0., 0.], [-10., -1.]], Vec2::ZERO).is_none());
    }

    #[test]
    fn urban_setback_keeps_walls_behind_the_footway_and_clear_of_traffic() {
        // East along the street. Local south is scene right.
        let mut log = Log::default();
        drive(&mut log, 6);
        let pose = pose_at(&log.poses, 3.).unwrap();
        let mut ev = Evidence::default();
        observe(&mut ev, &log, 3.);
        let plan = plan(&[
            ([24., -14.], [40., -0.5], 0.), // near wall projects into the road
            ([22., 2.], [36., 12.], 0.),
            ([14., -6.], [21., 7.], 0.), // spans the road
        ]);
        let model = glam::Mat4::from_cols(
            (-glam::Vec3::Z).extend(0.), (-glam::Vec3::X).extend(0.),
            glam::Vec3::Y.extend(0.), glam::Vec3::new(0., 0., 30.).extend(1.),
        );
        let mut cut = TileCut::new(3);
        cut.rebuild(&plan, &ev, Affine2::from_points([0., 0.], [1., 0.], [0., 1.]));
        assert_eq!(cut.hidden, [true; 3]);
        let offsets = setbacks(&plan, model, &cut, &ev, &pose, [4., 2.25], &[[0., 20.], [0., -20.]]);
        assert_eq!(offsets.len(), 2);
        assert!(offsets.iter().any(|p| p.id == 0 && p.dx >= 35));
        assert!(offsets.iter().any(|p| p.id == 1 && p.dx <= -37));
        // Lose the match on a right turn. The fit and the camera must
        // keep testing the same wall, even when its shift is now along z.
        let frame = StreetFit { pose, time: 3., epoch: ev.epoch, half: [4., 2.25], path: vec![[0., 20.], [0., -20.]] };
        let next = PoseSample { time: 4., east: 34., heading: -std::f64::consts::FRAC_PI_2, ..pose };
        let m = frame.motion(&next, 4., &ev).unwrap();
        cut.offsets = offsets;
        assert_eq!(frame.recheck(&plan, m * model, &cut, &ev, m), cut.offsets);
        let sample = m.transform_point3(glam::Vec3::new(16., 0.8, 0.));
        let foreground = Foreground(vec![(sample, 0.3)]);
        assert_eq!(foreground.blockers(&plan, m * model, &cut.hidden, &cut.offsets, m), [0]);
        assert!(frame.motion(&next, 2.9, &ev).is_none());
        assert!(frame.motion(&next, 9., &ev).is_none());
        assert!(frame.motion(&PoseSample { gap: true, ..next }, 4., &ev).is_none());
        assert!(frame.motion(&PoseSample { east: 90., ..next }, 4., &ev).is_none());
        // A vehicle in the way leaves no valid small translation.
        ev.disc(26., -5., 1., 3.);
        let offsets = setbacks(&plan, model, &cut, &ev, &pose, [4., 2.25], &[[0., 20.], [0., -20.]]);
        assert_eq!(offsets.len(), 1);
        assert_eq!(offsets[0].id, 1);
        assert_eq!(frame.recheck(&plan, m * model, &cut, &ev, m), offsets);
        ev.clear();
        assert!(frame.motion(&next, 4., &ev).is_none());
    }

    #[test]
    fn a_van_at_the_end_of_a_block_keeps_clearance_without_losing_the_whole_block() {
        let pose = PoseSample::default();
        let path = [[0., 0.], [0., -45.]];
        let block = [(-7., -9.), (-26., -9.), (-26., -37.), (-7., -37.)].map(|(x, z)| Vec2::new(x, z));
        let mut ev = Evidence::default();
        ev.disc(9., 14., 1., 0.);
        let test = |ev: &Evidence| ev.fit(0, &pose, [5., 3.], &path, &block);
        let fit = test(&ev).unwrap();
        assert!(fit.dz.is_some());
        let offset = Vec2::new(f32::from(fit.dx), f32::from(fit.dz.unwrap())) * 0.1;
        let moved = block.map(|p| p * 0.875 + offset);
        assert!(moved.iter().all(|p| p.x <= -6.8 && p.y < -11.5));
        ev.disc(21., 14., 1., 0.);
        assert!(test(&ev).is_none());
    }

    #[test]
    fn registration_shifts_and_backward_seeks_redo_the_cut() {
        let plan = plan(&[([20.0, 5.0], [30.0, 15.0], 0.0)]);
        let mut log = Log::default();
        drive(&mut log, 10);
        let mut ev = Evidence::default();
        observe(&mut ev, &log, 10.0);
        // The registration first puts the road 3 m further north: overlap.
        let shifted = Affine2::from_points([0.0, 3.0], [1.0, 3.0], [0.0, 4.0]);
        let mut cut = TileCut::new(1);
        cut.rebuild(&plan, &ev, shifted);
        assert!(cut.hidden[0]);
        // A better fit moves it back: the cut is stale and the building returns.
        let exact = Affine2::from_points([0.0, 0.0], [1.0, 0.0], [0.0, 1.0]);
        assert!(cut.stale(&ev, &exact, [50.0, 0.0]));
        cut.follow(&plan, &ev, exact);
        assert!(cut.hidden[0]);
        cut.invalidate();
        cut.follow(&plan, &ev, exact);
        assert!(!cut.hidden[0]);
        // A small wobble does not.
        let wobble = Affine2::from_points([0.0, 0.2], [1.0, 0.2], [0.0, 1.2]);
        assert!(!cut.stale(&ev, &wobble, [50.0, 0.0]));
        // Seeking back drops what was seen later, except the route ahead.
        let cells = ev.len();
        observe(&mut ev, &log, 2.0);
        assert!(ev.len() <= cells && cut.stale(&ev, &exact, [50.0, 0.0]));
    }

    #[test]
    fn angled_vehicle_clears_the_same_side_as_the_rendered_nose() {
        let mut ev = Evidence::default();
        let log = Log::default();
        let pose = PoseSample::default();
        let mut car = crate::analysis::velocity::test_track(1, 1, 10., 0., std::f32::consts::FRAC_PI_4);
        car.length = 8.;
        ev.observe(&log, Poses::Local(&[]), Some(&pose), &[car], 1., false);
        // Facing east, a clockwise turn points south.
        assert!(ev.cells.contains_key(&key(12.8, -2.8).unwrap()));
        assert!(!ev.cells.contains_key(&key(12.8, 2.8).unwrap()));
    }

    #[test]
    fn lane_packets_and_vehicles_mark_the_road() {
        let mut log = Log::default();
        drive(&mut log, 1);
        // One lane packet at t = 1: centre 0, edges ±1.75, 80 m ahead.
        let start = log.lanes.points.len() as u32;
        for y in [0.0, 1.75, -1.75] {
            for x in [0.0, 80.0] {
                log.lanes.points.push(LanePoint { x, y, dx: 80.0, dy: 0.0 });
            }
        }
        log.lanes.packets.stage(crate::log::Lane { ego: true, start, len: [2; 3], styles: [4, 6] }).unwrap();
        log.lanes.packets.commit(1.0, ());
        let mut ev = Evidence::default();
        let poses = Poses::Local(&log.poses);
        let pose = pose_at(&log.poses, 1.0).unwrap();
        // The car is at east 10; another drives 20 m ahead in the lane to its left.
        let mut car = crate::analysis::velocity::test_track(1, 1, 20.0, 3.5, 0.0);
        car.vx = 0.;
        log.speed.push(1., 36.);
        log.motion.push(1., Default::default());
        ev.observe(&log, poses, Some(&pose), &[car], 1.0, false);
        let to_local = Affine2::from_points([0.0, 0.0], [1.0, 0.0], [0.0, 1.0]);
        // The lane ahead is road; the neighbouring lane only where the car was.
        let p = plan(&[([60.0, 1.0], [70.0, 9.0], 0.0), ([28.0, 4.0], [33.0, 9.0], 0.0), ([60.0, 6.0], [70.0, 12.0], 0.0)]);
        let mut cut = TileCut::new(p.parts.len());
        cut.rebuild(&p, &ev, to_local);
        assert_eq!(cut.hidden, [true, true, false]);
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

    #[test]
    fn evidence_stays_bounded() {
        let mut ev = Evidence::default();
        let car = PoseSample { east: 0.0, north: 0.0, heading: 0.0, ..PoseSample::default() };
        for i in 0..(MAX_CELLS as i32 + 5000) {
            ev.disc(f64::from(i % 4000) - 2000.0, f64::from(i / 4000) * 3.0, 2.0, f64::from(i));
        }
        let epoch = ev.epoch;
        ev.bound([car.east, car.north]);
        assert!(ev.len() <= MAX_CELLS && ev.epoch > epoch);
        // Far cells went first, then the oldest.
        let mut far = 0;
        ev.each(|p, _| far += usize::from(p[0].hypot(p[1]) >= KEEP));
        assert_eq!(far, 0);
    }
}
