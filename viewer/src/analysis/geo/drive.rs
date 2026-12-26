//! Registration of a whole recording (docs/scenery.md § Registration).
//! Local poses barely drift, so one smooth solution along the driven path
//! explains the GPS fixes and the mapped roads together. The map then
//! moves only as far as the odometry drifted, by distance driven and
//! never with time, and every seek finds the same answer.
//!
//! A [`Knot`] every [`SPACING`] metres holds where the car was on the
//! ground and how the pose plane is turned there. Odometry ties
//! neighbours, fixes pull them weakly (a GPS error lasts for hundreds of
//! metres) and mapped centrelines across the driving direction only.
//! Reweighted Gauss-Newton on a block tridiagonal system: linear in the
//! drive's length.
use super::super::pose::{angle, PoseSample, Poses};
use super::super::route::{geographic, local_position, Fix, LocalPose, RADIUS};
use super::super::terrain::smoothstep;
use super::{antenna, fit, plane_at, presence, Fit, Fix2, GeoFrame, Pair, MAX_BIAS, MAX_FIXES, MOVING, WINDOW};
use crate::log::MapRoad;
use crate::scenery::street::{Line, Matched};
use crate::scenery::TileId;
use glam::{DMat3, DVec2, DVec3};

/// Metres driven between knots.
const SPACING: f64 = 10.;
/// How far odometry strays from one knot to the next: metres, radians.
const DRIFT: f64 = 0.06;
const TURN: f64 = 0.0012;
/// Corners add to both, per radian turned. The rear tyres slip outwards
/// with the square of the speed, about a metre at 10 m/s, and a gyro's
/// scale is good to about half a percent.
const SLIP: f64 = 0.01;
const GYRO: f64 = 0.005;
/// Weight of the fixes at one knot, metres. Their error lasts for some
/// 15 knots, so each says little.
const GPS: f64 = 10.;
/// Further off, a fix or a road loses its vote (Cauchy), metres.
const GPS_SCALE: f64 = 4.;
const ROAD_SCALE: f64 = 2.;
/// Mapped centrelines are this accurate, drawn piece by piece, metres.
const ROAD: f64 = 1.;
/// The starting direction only settles a car that never moved, radians.
const START: f64 = 0.3;
/// Learn the odometer's scale over chords this long, knots.
const CHORD: usize = 20;
/// Roads further from the GPS position are not ours, metres.
const REACH: f64 = 25.;
const MAX_ROADS: usize = 24;
/// Cosine between a road and the car: a turn cuts the corner.
const ALONG: f64 = 0.85;
/// Another road must fit this much worse, metres: first by GPS alone,
/// then with the solution's help.
const CLEAR: [f64; 2] = [3.5, 2.];
/// Pieces this close are one road, metres.
const SAME: f64 = 1.2;
/// Gauss-Newton rounds, the first few with loose roads.
const ROUNDS: usize = 12;
const LOOSE: usize = 4;

/// Where the mapped centreline of a two-way road and of a one-way
/// carriageway may lie, metres right of the car.
pub type Lanes = [[f32; 2]; 2];

#[derive(Clone, Copy, Debug)]
struct Road {
    ends: [DVec2; 2],
    oneway: bool,
    raised: bool,
    /// The one the car's own map had it on.
    ours: bool,
}

impl Road {
    fn nearest(&self, at: DVec2) -> DVec2 {
        let [a, b] = self.ends;
        let d = b - a;
        a + d * ((at - a).dot(d) / d.length_squared().max(1e-6)).clamp(0., 1.)
    }
}

#[derive(Clone, Debug)]
struct Knot {
    time: f64,
    /// In the pose plane: east, north, heading.
    pose: DVec3,
    /// The solution: the car in the ground plane, and the rotation from
    /// the pose plane to it.
    at: DVec3,
    /// The same by GPS alone. Solving starts here, so the order in which
    /// tiles arrive makes no difference.
    start: DVec3,
    /// Fixes nearest this knot, summed as (fix, pose offset from here).
    fixes: (f64, DVec2, DVec2),
    roads: Vec<Road>,
    lanes: Option<Lanes>,
    /// A road held it in the last round.
    held: bool,
}

/// One continuous stretch of poses.
#[derive(Clone, Debug)]
struct Segment {
    time: [f64; 2],
    meters: f64,
    /// Of the ground plane.
    origin: (f64, f64),
    scale: f64,
    knots: Vec<Knot>,
    quality: f64,
    error: f64,
    presence: f64,
}

/// What a solution was computed from.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Source {
    pub poses: usize,
    fixes: usize,
    first: u64,
}

impl Source {
    pub fn of(route: &[Fix], poses: &[LocalPose]) -> Self {
        let first = route.first().map_or(0, |f| f.time.to_bits() ^ f.lat.to_bits() ^ f.lon.to_bits().rotate_left(9));
        Source { poses: poses.len(), fixes: route.len(), first }
    }

    /// The same recording, loaded further.
    pub fn extends(&self, other: &Source) -> bool {
        self.first == other.first && self.poses >= other.poses && self.fixes >= other.fixes
    }
}

#[derive(Clone, Debug, Default)]
pub struct Drive {
    pub source: Source,
    segments: Vec<Segment>,
    surveyed: Vec<TileId>,
    stale: bool,
}

fn turned(v: DVec2, a: f64) -> DVec2 {
    DVec2::from_angle(a).rotate(v)
}

impl Drive {
    pub fn new(route: &[Fix], poses: &[LocalPose]) -> Self {
        let starts = (0..poses.len()).filter(|&i| i == 0 || poses[i].gap);
        let ends = (1..=poses.len()).filter(|&i| i == poses.len() || poses[i].gap);
        let segments = starts.zip(ends).filter_map(|(a, b)| Segment::new(route, &poses[a..b])).collect();
        let mut drive = Drive { source: Source::of(route, poses), segments, surveyed: vec![], stale: true };
        drive.solve();
        drive
    }

    /// Until this time the recording is solved.
    pub fn end(&self) -> f64 {
        self.segments.last().map_or(0., |s| s.time[1])
    }

    /// Adds a tile's roads (metres around its centre), once. `lanes` reads
    /// the lanes beside the car at a time, `road` the road the car's own map
    /// had it on. Call [`Self::solve`] after.
    pub fn survey<'a>(&mut self, tile: TileId, lines: &[Line], lanes: impl Fn(f64) -> Option<Lanes>, road: impl Fn(f64) -> Option<MapRoad<'a>>) {
        if self.surveyed.contains(&tile) {
            return;
        }
        self.surveyed.push(tile);
        for s in &mut self.segments {
            let centre = tile.center();
            let ground = |p: glam::Vec2| {
                let (lat, lon) = geographic(centre, p.x.into(), p.y.into());
                DVec2::from(local_position(s.origin, (lat, lon)))
            };
            let roads: Vec<_> = lines.iter().map(|l| Road { ends: l.ends.map(ground), oneway: l.oneway, raised: l.raised, ours: false }).collect();
            let bounds = roads.iter().flat_map(|r| r.ends).fold(None, |b: Option<(DVec2, DVec2)>, p| {
                Some(b.map_or((p, p), |(lo, hi)| (lo.min(p), hi.max(p))))
            });
            let Some((lo, hi)) = bounds else { continue };
            for k in &mut s.knots {
                let at = k.start.truncate();
                if at.cmplt(lo - REACH).any() || at.cmpgt(hi + REACH).any() {
                    continue;
                }
                let matched = road(k.time).map(|r| Matched::new(&r, |p| DVec2::from(local_position(s.origin, (p.lat, p.lon)))));
                let near = roads.iter().filter_map(|r| {
                    let p = r.nearest(at);
                    (p.distance_squared(at) < REACH * REACH)
                        .then(|| Road { ours: matched.as_ref().is_some_and(|m| m.is(p, r.ends[1] - r.ends[0], r.raised)), ..*r })
                });
                let before = k.roads.len();
                k.roads.extend(near);
                if k.roads.len() > before {
                    let order = |r: &Road| [r.nearest(at).distance_squared(at), r.ends[0].x, r.ends[0].y, r.ends[1].x, r.ends[1].y];
                    k.roads.sort_by(|a, b| order(a).partial_cmp(&order(b)).unwrap_or(std::cmp::Ordering::Equal));
                    k.roads.truncate(MAX_ROADS);
                    k.lanes = k.lanes.or_else(|| lanes(k.time));
                    self.stale = true;
                }
            }
        }
    }

    /// Applies what [`Self::survey`] added. True when the map may have moved.
    pub fn solve(&mut self) -> bool {
        if !std::mem::take(&mut self.stale) {
            return false;
        }
        self.segments.iter_mut().for_each(Segment::solve);
        true
    }

    fn segment(&self, time: f64) -> Option<&Segment> {
        let s = &self.segments[self.segments.partition_point(|s| s.time[0] <= time).checked_sub(1)?];
        (time <= s.time[1] + 0.5).then_some(s)
    }

    /// Whether mapped roads hold the solution near the car.
    pub fn held(&self, pose: &PoseSample, time: f64) -> bool {
        self.segment(time).is_some_and(|s| {
            let k = ((pose.meters - s.meters) / SPACING).max(0.) as usize;
            s.knots.iter().skip(k.saturating_sub(4)).take(9).any(|k| k.held)
        })
    }

    pub fn at(&self, route: &[Fix], pose: &PoseSample, time: f64) -> Option<GeoFrame> {
        let s = self.segment(time)?;
        let (at, rotation) = s.car(pose);
        let anchor = geographic(s.origin, at.x, at.y);
        // Odometry holds the fit through an outage; it drifts slowly.
        let next = route.partition_point(|f| f.time <= time);
        let age = [next.checked_sub(1), Some(next)].into_iter().flatten().filter_map(|i| route.get(i))
            .map(|f| (f.time - time).abs()).fold(f64::INFINITY, f64::min);
        let (sin, cos) = (-rotation).sin_cos();
        Some(GeoFrame {
            anchor,
            cos,
            sin,
            tx: pose.east,
            ty: pose.north,
            car: (pose.east, pose.north),
            heading: pose.heading.sin_cos(),
            quality: (s.quality * (1. - smoothstep(age, 10., WINDOW))) as f32,
            error: s.error as f32,
            presence: (s.presence * (1. - smoothstep(age, 0.75 * WINDOW, WINDOW))) as f32,
            fix: Fix2 { sin: 0., cos: 1., right: 0., forward: 0. },
        })
    }
}

impl Segment {
    fn new(route: &[Fix], poses: &[LocalPose]) -> Option<Self> {
        let (first, last) = (poses.first()?, poses.last()?);
        let fixes = &route[route.partition_point(|f| f.time < first.time)..route.partition_point(|f| f.time <= last.time)];
        let origin = fixes.first().map(|f| (f.lat, f.lon))?;
        // Knots at equal distances, wherever the samples fall.
        let mut knots: Vec<Knot> = vec![];
        for w in poses.windows(2) {
            while w[1].meters - first.meters >= knots.len() as f64 * SPACING {
                let ahead = first.meters + knots.len() as f64 * SPACING - w[0].meters;
                let p = PoseSample::between(&w[0], &w[1], (ahead / (w[1].meters - w[0].meters).max(1e-9)).clamp(0., 1.));
                knots.push(Knot {
                    time: p.time,
                    pose: DVec3::new(p.east, p.north, p.heading),
                    at: DVec3::ZERO,
                    start: DVec3::ZERO,
                    fixes: (0., DVec2::ZERO, DVec2::ZERO),
                    roads: vec![],
                    lanes: None,
                    held: false,
                });
            }
        }
        let mut pairs: Vec<(usize, Pair)> = vec![];
        for (i, f) in fixes.iter().enumerate() {
            // A 10 Hz GPS fix can repeat in several pose packets. Pair it
            // with its first timestamp, before the car moves past it.
            if i > 0 && (f.lat, f.lon) == (fixes[i - 1].lat, fixes[i - 1].lon) {
                continue;
            }
            let Some((p, speed)) = plane_at(Poses::Local(poses), f.time) else { continue };
            let k = (((p.meters - first.meters) / SPACING).round() as usize).min(knots.len().checked_sub(1)?);
            let (a, b) = (local_position(origin, (f.lat, f.lon)), DVec2::from(antenna(&p, speed)));
            let sum = &mut knots[k].fixes;
            *sum = (sum.0 + 1., sum.1 + DVec2::from(a), sum.2 + b);
            let heading = (f.heading.is_finite() && p.heading.is_finite()).then_some((f64::from(f.heading), p.heading));
            pairs.push((k, Pair { a, b: (b.x, b.y), heading, moving: speed >= MOVING, weight: 1. }));
        }
        for k in &mut knots {
            if k.fixes.0 > 0. {
                k.fixes = (k.fixes.0, k.fixes.1 / k.fixes.0, k.fixes.2 / k.fixes.0 - k.pose.truncate());
            }
        }
        // Whole-drive distances against GPS, sure only over a few chords.
        let (mut ground, mut driven) = (1_f64, 1_f64);
        for (a, b) in knots.iter().zip(knots.iter().skip(CHORD)).filter(|(a, b)| a.fixes.0 > 0. && b.fixes.0 > 0.) {
            let unit = SPACING * CHORD as f64;
            let d = ((b.pose - a.pose).truncate() + b.fixes.2 - a.fixes.2).length() / unit;
            ground += (b.fixes.1 - a.fixes.1).length() / unit * d;
            driven += d * d;
        }
        let scale = (ground / driven).clamp(1. - MAX_BIAS, 1. + MAX_BIAS);

        let near = |k: usize| {
            let around = &pairs[pairs.partition_point(|p| p.0 + 2 * CHORD < k)..pairs.partition_point(|p| p.0 <= k + 2 * CHORD)];
            around.iter().step_by(around.len().div_ceil(MAX_FIXES).max(1))
                .map(|&(i, p)| Pair { weight: (-(i.abs_diff(k) as f64) / CHORD as f64).exp(), ..p }).collect::<Vec<_>>()
        };
        let mut found: Option<Fit> = None;
        for start in (0..knots.len()).step_by(CHORD / 2) {
            if let Some(f) = fit(&near(start), Some(scale)) {
                // The best stretch speaks for the drive.
                if found.is_none_or(|b| f.supported && f.error < b.error) {
                    found = Some(f);
                }
                for k in &mut knots[start..] {
                    let at = turned(k.pose.truncate() - DVec2::from(f.t), -f.theta) * scale;
                    k.start = at.extend(-f.theta);
                    k.at = k.start;
                }
            }
        }
        let found = found?;
        // Nothing before the first stretch that fits.
        if knots[0].start == DVec3::ZERO {
            return None;
        }
        Some(Segment {
            time: [first.time, last.time],
            meters: first.meters,
            origin,
            scale,
            knots,
            quality: found.quality,
            error: found.error,
            presence: presence(&found),
        })
    }

    /// Ground displacement for one in the pose plane.
    fn step(&self, k: &Knot, d: DVec2) -> DVec2 {
        // The ground plane stretches east-west away from its origin.
        let lat = self.origin.0 + k.at.y / RADIUS;
        turned(d, k.at.z) * self.scale * DVec2::new(self.origin.0.cos() / lat.cos(), 1.)
    }

    /// The car on the ground and the rotation there: a quadratic B-spline
    /// over what the nearest knots expect, so the map starts and stops
    /// moving without a jolt.
    fn car(&self, pose: &PoseSample) -> (DVec2, f64) {
        let v = ((pose.meters - self.meters) / SPACING).max(0.) + 0.5;
        let (j, t) = (v as usize, v.fract());
        let (mut at, mut rotation, mut base) = (DVec2::ZERO, 0., None);
        for (i, w) in [(j.saturating_sub(1), 0.5 * (1. - t) * (1. - t)), (j, 0.5 + t * (1. - t)), (j + 1, 0.5 * t * t)] {
            let k = &self.knots[i.min(self.knots.len() - 1)];
            at += w * (k.at.truncate() + self.step(k, DVec2::new(pose.east, pose.north) - k.pose.truncate()));
            rotation += w * angle(k.at.z - *base.get_or_insert(k.at.z));
        }
        (at, rotation + base.unwrap_or_default())
    }

    fn solve(&mut self) {
        self.knots.iter_mut().for_each(|k| k.at = k.start);
        let n = self.knots.len();
        for round in 0..ROUNDS {
            let mut diagonal = vec![DMat3::ZERO; n];
            let mut coupling = vec![DMat3::ZERO; n];
            let mut right = vec![DVec3::ZERO; n];
            for i in 0..n {
                let k = &self.knots[i];
                let at = k.at.truncate();
                let start = START.powi(-2);
                diagonal[i].z_axis.z += start;
                right[i].z -= start * angle(k.at.z - k.start.z);
                if k.fixes.0 > 0. {
                    let e = at + self.step(k, k.fixes.2) - k.fixes.1;
                    let w = GPS.powi(-2) / (1. + e.length_squared() / GPS_SCALE.powi(2));
                    diagonal[i] += DMat3::from_diagonal(DVec3::new(w, w, 0.));
                    right[i] -= (e * w).extend(0.);
                }
                let road = k.road(round < LOOSE);
                if let Some((normal, e)) = road {
                    let scale = if round < LOOSE { 3. } else { 1. } * ROAD_SCALE;
                    let w = ROAD.powi(-2) / (1. + (e / scale).powi(2));
                    let j = -normal.extend(0.);
                    if e != 0. {
                        diagonal[i] += DMat3::from_cols(j * j.x, j * j.y, j * j.z) * w;
                        right[i] -= j * (e * w);
                    }
                }
                if let Some(next) = self.knots.get(i + 1) {
                    let d = self.step(k, (next.pose - k.pose).truncate());
                    let e = next.at.truncate() - at - d;
                    let turn = angle(next.at.z - k.at.z);
                    let bend = angle(next.pose.z - k.pose.z).powi(2);
                    let speed = SPACING / (next.time - k.time).max(0.1);
                    let p = (DRIFT.powi(2) + (SLIP * speed * speed).powi(2) * bend).recip();
                    let q = (TURN.powi(2) + GYRO.powi(2) * bend).recip();
                    // d(e)/d(this knot's rotation).
                    let g = -d.perp();
                    let own = DMat3::from_cols(DVec3::new(p, 0., -p * g.x), DVec3::new(0., p, -p * g.y), DVec3::new(-p * g.x, -p * g.y, p * g.length_squared() + q));
                    diagonal[i] += own;
                    diagonal[i + 1] += DMat3::from_diagonal(DVec3::new(p, p, q));
                    // Rows: this knot, columns: the next.
                    coupling[i] = DMat3::from_cols(DVec3::new(-p, 0., p * g.x), DVec3::new(0., -p, p * g.y), DVec3::new(0., 0., -q));
                    right[i] += (e * p).extend(q * turn - p * g.dot(e));
                    right[i + 1] -= (e * p).extend(q * turn);
                }
                self.knots[i].held = road.is_some_and(|(_, e)| e.abs() < ROAD_SCALE);
            }
            // Block elimination, then back substitution.
            for i in 1..n {
                let l = coupling[i - 1].transpose() * diagonal[i - 1].inverse();
                diagonal[i] -= l * coupling[i - 1];
                right[i] = right[i] - l * right[i - 1];
            }
            let mut moved: f64 = 0.;
            let mut next = DVec3::ZERO;
            for i in (0..n).rev() {
                next = diagonal[i].inverse() * (right[i] - coupling[i] * next);
                if !next.is_finite() {
                    return;
                }
                self.knots[i].at += next;
                moved = moved.max(next.abs().max_element());
            }
            if round > LOOSE && moved < 1e-3 {
                break;
            }
        }
    }
}

impl Knot {
    /// The road we are on: its normal (right of the car) and how far it
    /// lies outside where the lanes allow it. None when two fit alike.
    fn road(&self, loose: bool) -> Option<(DVec2, f64)> {
        let lanes = self.lanes?;
        let ahead = DVec2::from_angle(self.pose.z + self.at.z);
        let fits = |ours: bool, raised: bool| {
            let mut fits: Vec<_> = self.roads.iter().filter(|r| r.ours == ours && r.raised == raised).filter_map(|r| {
                let [a, b] = r.ends;
                let length = a.distance(b);
                let mut u = (b - a) / length.max(1e-6);
                let mut along = u.dot(ahead);
                if along < 0. && !r.oneway {
                    (u, along) = (-u, -along);
                }
                let t = (self.at.truncate() - a).dot((b - a) / length.max(1e-6));
                if along < ALONG || !(-1.5..=length + 1.5).contains(&t) {
                    return None;
                }
                let normal = -u.perp();
                let x = (a - self.at.truncate()).dot(normal);
                let [lo, hi] = lanes[usize::from(r.oneway)].map(f64::from);
                Some((normal, x - x.clamp(lo, hi), x))
            }).collect();
            fits.sort_by(|a, b| a.1.abs().total_cmp(&b.1.abs()));
            fits
        };
        // What the car's own map says, else a bridge only if nothing else fits.
        let fits = [(true, false), (true, true), (false, false), (false, true)].into_iter().map(|(ours, raised)| fits(ours, raised)).find(|f| !f.is_empty())?;
        let (normal, e, x) = fits[0];
        let clear = CLEAR[usize::from(!loose)];
        let rival = fits[1..].iter().any(|f| (f.2 - x).abs() > SAME && f.1.abs() - e.abs() < clear);
        (!rival).then_some((normal, e))
    }
}

#[cfg(test)]
mod tests;
