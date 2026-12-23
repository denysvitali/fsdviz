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
//! A recording tests the route it drives next too, so every wall stands
//! before the car gets there. Live tests the path so far and the first
//! metres of an engaged plan. Pure and tested natively.
use super::buildings_mesh::{Part, Plan};
use crate::analysis::forecast::{current_forecast, samples};
use crate::analysis::open_road::{agreed, TRUSTED};
use crate::analysis::pose::{drive_poses, pose_at, with_poses, PoseSample, Poses};
use crate::analysis::route::Pose;
use crate::analysis::velocity::velocity;
use crate::log::{Log, Track};
use crate::scenery::TileId;
use glam::Vec2;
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

/// The route tested behind and ahead of the car, metres.
const ROUTE: f64 = 250.;
/// Behind the car live, where the registration still moves.
const TRAIL: f64 = 40.;
/// Registration shift that tests the route again, metres.
const DRIFT: f64 = 0.15;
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

/// Moving vehicles near enough to trust, in the pose plane of `pose`. Parked
/// ones stand in driveways and carports, and their noise would push a house
/// a little further with every car.
pub fn traffic(log: &Log, pose: &PoseSample, tracks: &[Track], time: f64) -> Vec<Disc> {
    let speed = log.speed.sample(time).copied().map(f64::from);
    let turn = log.motion.sample(time).map(|m| f64::from(m.yaw_rate));
    let moving = |t: &&Track| velocity(t, speed, turn).speed.is_some_and(|kmh| kmh > MOVING);
    tracks.iter().filter(|t| super::lane_road::vehicle(t) && t.x.hypot(t.y) < TRAFFIC).filter(moving).flat_map(|t| {
        // World heading increases counterclockwise, track yaw clockwise.
        let (s, c) = (pose.heading - f64::from(t.yaw)).sin_cos();
        let centre = to_plane(pose, f64::from(t.x), f64::from(t.y));
        let reach = f64::from((t.length - t.width).max(0.)) * 0.5;
        [-1., 0., 1.].map(|k| Disc { at: [centre[0] + k * reach * c, centre[1] + k * reach * s], along: [c, s], radius: 0.5 * t.width })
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

/// The car's body between `from` and `to` metres driven, within the
/// stretch without a gap around `time`. Returns how far it got.
fn driven<P: Pose>(route: &[P], time: f64, from: f64, to: f64, mut visit: impl FnMut(Disc)) -> f64 {
    let here = route.partition_point(|p| p.time() <= time).saturating_sub(1);
    let mut i = route.partition_point(|p| p.meters() < from).min(route.len());
    if let Some(gap) = (i..=here).rev().find(|&k| route[k].gap()) { i = gap; }
    let mut last = f64::NEG_INFINITY;
    let mut end = from;
    for (k, p) in route.iter().enumerate().skip(i) {
        if p.meters() > to || k > here && p.gap() { break; }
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
    /// Drawn now, on the way there. `faded` is 1 when gone.
    shown: Vec2,
    faded: f32,
    /// Seconds of traffic through the wall, and when it was last there.
    against: f64,
    seen: f64,
    /// Scans that found it open, less those that did not.
    votes: u8,
}

/// The parts of a tile that give way. All others stand as mapped.
#[derive(Clone, Debug, Default)]
pub struct TileFit {
    stands: BTreeMap<u32, Stand>,
    /// Pose plane → tile metres of the last test, and the metres driven
    /// it reached.
    tested: Option<(Affine2, f64)>,
    /// What is drawn changed. The owner clears it after uploading.
    pub changed: bool,
    pub fading: bool,
    /// Shown before. The first time nothing is on its way.
    eased: bool,
}

impl TileFit {
    /// Tested against the route at least once.
    pub fn settled(&self) -> bool {
        self.tested.is_some()
    }

    /// Where the outline of `part` stands at ground level, in tile metres.
    pub fn outline(&self, plan: &Plan, part: u32) -> Option<impl Iterator<Item = [f32; 2]> + '_> {
        let (stand, base) = (self.stands.get(&part), &plan.parts[part as usize]);
        if overhead(base) || stand.is_some_and(|s| s.gone) { return None; }
        let shift = stand.map_or(Vec2::ZERO, |s| s.shift);
        let ring: Vec<_> = plan.points[plan.rings[base.rings.start].clone()].to_vec();
        Some(ring.into_iter().map(move |[e, n]| [e + shift.x, n + shift.y]))
    }

    /// After a seek: every wall as mapped, until tested again.
    pub fn restart(&mut self) {
        *self = Self { changed: true, ..Self::default() };
    }

    /// Metres driven start over in a new live window. The walls stay.
    pub fn renew(&mut self) {
        if let Some((_, reached)) = &mut self.tested { *reached = f64::NAN; }
    }

    /// Moves walls off the driven route: `poses` live, all of the
    /// recording otherwise. A gap in the poses starts a new stretch.
    pub fn follow(&mut self, plan: &Plan, to_local: &Affine2, log: &Log, poses: Poses<'_>, pose: &PoseSample, live: bool) {
        let car = [pose.east, pose.north];
        let moved = |basis: &Affine2| [[0., 0.], [60., 0.], [0., 60.]].iter().any(|d| {
            let p = [car[0] + d[0], car[1] + d[1]];
            let (a, b) = (basis.apply(p), to_local.apply(p));
            (a[0] - b[0]).hypot(a[1] - b[1]) > DRIFT
        });
        let (behind, ahead) = if live { (TRAIL, 0.) } else { (ROUTE, ROUTE) };
        let old = self.tested.filter(|(basis, _)| !moved(basis));
        let from = old.map(|t| t.1).filter(|m| m.is_finite()).unwrap_or(pose.meters - behind);
        let route = if live { poses } else { drive_poses(&log.poses, &log.route) };
        let end = with_poses!(route, r => driven(r, pose.time, from, pose.meters + ahead, |disc| self.drive(plan, to_local, disc)));
        self.tested = Some((old.map_or(*to_local, |t| t.0), end));
    }

    fn drive(&mut self, plan: &Plan, to_local: &Affine2, disc: Disc) {
        self.press(plan, to_local, disc, |stand, push| {
            let to = stand.shift + push;
            // Further off, the map is wrong here and not just inexact.
            if to.length() > MOST { stand.gone = true; } else { stand.shift = to; }
        });
    }

    /// Traffic of a new packet, `dt` seconds after the one before. It may
    /// be off for a moment.
    pub fn traffic(&mut self, plan: &Plan, to_local: &Affine2, traffic: &[Disc], time: f64, dt: f64) {
        for &disc in traffic {
            self.press(plan, to_local, disc, |stand, push| {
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

    /// Plans change: they move a wall, but never take it away.
    pub fn plan(&mut self, plan: &Plan, to_local: &Affine2, ahead: &[Disc]) {
        for &disc in ahead {
            self.press(plan, to_local, disc, |stand, push| {
                let to = stand.shift + push;
                if to.length() <= MOST { stand.shift = to; }
            });
        }
    }

    /// The last scans will be shown again: a tile arrived after them.
    pub fn recount(&mut self) {
        self.stands.values_mut().for_each(|s| s.votes = 0);
    }

    /// One look at where the road is open near the car, in the pose plane.
    /// `certain`: a recording's own pavement, which needs no second look.
    pub fn under(&mut self, plan: &Plan, to_local: &Affine2, car: [f64; 2], certain: bool, open: impl Fn([f64; 2]) -> Option<bool>) {
        let Some(to_plane) = to_local.inverse() else { return };
        let car = to_local.apply(car).map(|v| v as f32);
        let mut near = vec![];
        plan.near(car, TRUSTED, |id| if !near.contains(&id) { near.push(id); });
        for id in near {
            let part = &plan.parts[id as usize];
            let mut votes = self.stands.get(&id).map_or(0, |s| if s.gone { u8::MAX } else { s.votes });
            if votes == u8::MAX || overhead(part) || plan.distance(id, car) > TRUSTED { continue; }
            let size = Vec2::from(part.max) - Vec2::from(part.min);
            let step = (size.x * size.y / POINTS).sqrt().max(0.75);
            let (mut all, mut clear) = (0, 0);
            for i in 0..(size.x / step).ceil() as usize {
                for j in 0..(size.y / step).ceil() as usize {
                    let p = Vec2::from(part.min) + Vec2::new(i as f32 + 0.5, j as f32 + 0.5) * step;
                    if plan.distance(id, p.to_array()) > 0. { continue; }
                    all += 1;
                    clear += i32::from(open(to_plane.apply([p.x.into(), p.y.into()])) == Some(true));
                }
            }
            let found = all > 0 && clear as f32 > OPEN * all as f32;
            if !found && votes == 0 { continue; }
            let gone = agreed(&mut votes, found) || certain && found;
            let stand = self.stands.entry(id).or_default();
            (stand.votes, stand.gone) = (votes, gone);
        }
    }

    fn press(&mut self, plan: &Plan, to_local: &Affine2, disc: Disc, mut push: impl FnMut(&mut Stand, Vec2)) {
        let p = to_local.apply(disc.at).map(|v| v as f32);
        let q = to_local.apply([disc.at[0] + disc.along[0], disc.at[1] + disc.along[1]]).map(|v| v as f32);
        let (p, across) = (Vec2::from(p), (Vec2::from(q) - Vec2::from(p)).normalize_or_zero().perp());
        let radius = disc.radius + GAP;
        let mut near = vec![];
        plan.near(p.to_array(), radius + MOST, |id| if !near.contains(&id) { near.push(id); });
        for id in near.into_iter().filter(|&id| !overhead(&plan.parts[id as usize])) {
            let old = self.stands.get(&id).copied().unwrap_or_default();
            if old.gone { continue; }
            // Rounding: a wall that just moved clears the disc.
            let Some(amount) = aside(plan, id, p - old.shift, across, radius).filter(|a| a.abs() > 0.01) else { continue };
            push(self.stands.entry(id).or_default(), across * amount);
        }
    }

    /// Eases towards where the walls stand by replay time. None jumps
    /// there, after a seek.
    pub fn ease(&mut self, dt: Option<f64>) {
        let dt = dt.filter(|_| self.eased);
        (self.fading, self.eased) = (false, true);
        for s in self.stands.values_mut() {
            let (k, most, step) = dt.map(|dt| dt as f32).map_or((1., MOST, 1.), |dt| (1. - (-dt / EASE).exp(), dt * PACE, dt / FADE));
            let before = (s.shown, s.faded);
            let left = s.shift - s.shown;
            s.shown = if left.length() < 0.02 { s.shift } else { s.shown + (left * k).clamp_length_max(most) };
            s.faded = (s.faded + if s.gone { step } else { 0. }).min(1.);
            self.changed |= before != (s.shown, s.faded);
            self.fading |= s.faded > 0. && s.faded < 1.;
        }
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
        self.stands.values().filter(|s| s.gone || s.shift != Vec2::ZERO).map(|s| if s.gone { f64::INFINITY } else { s.shift.length().into() })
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

    fn followed(fit: &mut TileFit, plan: &Plan, at: &Affine2, log: &Log, time: f64, live: bool) {
        let pose = pose_at(&log.poses, time).unwrap();
        fit.follow(plan, at, log, Poses::Local(crate::analysis::pose::through(&log.poses, time)), &pose, live);
    }

    /// Where each part stands: metres north, NaN when gone.
    fn north(fit: &TileFit, parts: usize) -> Vec<f32> {
        (0..parts as u32).map(|i| fit.stands.get(&i).map_or(0., |s| if s.gone { f32::NAN } else { s.shift.y })).collect()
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
            followed(&mut fit, &plan, &off(0.), &log, f64::from(i) * 0.1, true);
            if i == 0 { fit.ease(None); }
        }
        let at = north(&fit, 5);
        assert!((at[0] - 0.8).abs() < 0.02 && fit.stands[&0].shift.x.abs() < 0.01, "{at:?}");
        assert!(at[1] == 0. && at[2].is_nan() && at[3] == 0. && at[4] == 0.);
        // It then fades, it doesn't pop, and stays away.
        fit.ease(Some(0.1));
        assert!(fit.fading && fit.changed && (0.1..0.3).contains(&fit.stands[&2].faded));
        for _ in 0..30 { fit.ease(Some(0.1)); }
        fit.changed = false;
        fit.ease(Some(0.1));
        let mut texels = [0; 20];
        fit.texels(&mut texels);
        assert!(!fit.changed && !fit.fading);
        assert_eq!(texels[..4], [128, 160, 255, 0]);
        assert_eq!((texels[10], &texels[12..16]), (0, &STANDING[..]));
    }

    #[test]
    fn a_recording_settles_its_walls_before_the_car_is_there_and_a_seek_agrees() {
        let plan = plan(&[([200., 0.], [240., 9.], 0.), ([150., 2.6], [160., 9.], 0.), ([420., -1.], [430., 9.], 0.)]);
        let mut log = Log::default();
        drive(&mut log, 60);
        let mut playing = TileFit::default();
        for i in 0..=350 {
            let time = f64::from(i) * 0.1;
            followed(&mut playing, &plan, &off(0.), &log, time, false);
            let at = north(&playing, 3);
            assert!((at[0] - 1.3).abs() < 0.02 && at[1] == 0., "{time}: {at:?}");
            let mut sought = TileFit::default();
            followed(&mut sought, &plan, &off(0.), &log, time, false);
            assert_eq!(north(&sought, 3), at);
        }
        // Live doesn't know.
        let mut live = TileFit::default();
        followed(&mut live, &plan, &off(0.), &log, 10., true);
        assert_eq!(north(&live, 3), [0.; 3]);
    }

    #[test]
    fn walls_never_return_when_the_registration_or_the_live_window_moves() {
        let plan = plan(&[([20., 2.], [30., 15.], 0.)]);
        let mut log = Log::default();
        drive(&mut log, 5);
        let mut fit = TileFit::default();
        // The first registration has the road 2 m further north.
        followed(&mut fit, &plan, &off(2.), &log, 4., true);
        let moved = north(&fit, 1)[0];
        assert!((moved - 1.3).abs() < 0.02);
        followed(&mut fit, &plan, &off(0.), &log, 4.2, true);
        fit.renew();
        followed(&mut fit, &plan, &off(0.), &log, 4.4, true);
        assert_eq!(north(&fit, 1), [moved]);
        followed(&mut fit, &plan, &off(2.5), &log, 4.6, true);
        assert!((north(&fit, 1)[0] - 1.8).abs() < 0.02);
    }

    #[test]
    fn a_pose_gap_hides_the_poses_before_it() {
        let plan = plan(&[([20., -2.], [30., 0.5], 0.)]);
        let mut log = Log::default();
        drive(&mut log, 5);
        log.poses[40].gap = true;
        let mut fit = TileFit::default();
        followed(&mut fit, &plan, &off(0.), &log, 5., true);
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
        followed(&mut fit, &plan, &off(0.), &log, 1., true);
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
