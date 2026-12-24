//! Stationary vehicles missing from the current packet, for display only.
//! Cluster observations in the current car frame, independently of recycled
//! IDs. Beside the car a cluster must still have a matching edge on its
//! recent parking contour ([`reconstruct`]). Farther out a parked vehicle
//! stays for a few seconds unless something suggests it left ([`parked`]).
use super::clearance::{Contour, FADE_KMH};
use super::pose::{crosses_pose_gap, interpolate, relative, PoseSample};
use super::route::route_index;
use super::track_motion::Projection;
use super::traffic_body::{add_reconstruction, model_box, shape, Body, Source};
use super::velocity::velocity;
use crate::log::{Log, Track};
use glam::Vec2;

/// How far back to look, how densely and how far from the car. Seconds
/// and metres.
struct Search {
    hold: f64,
    step: f64,
    reach: f64,
    /// Speed noise of a parked vehicle while we turn, km/h per metre away.
    noise: f64,
}

const BESIDE: Search = Search { hold: 20., step: 0.08, reach: 7., noise: 0. };
const STREET: Search = Search { hold: ABSENT + 4., step: 0.24, reach: 36., noise: 0.12 };
/// Longest a parked vehicle stays without a report. Dropouts of a row in
/// view last up to about three seconds.
const ABSENT: f64 = 5.;
const MAX_PACKETS: usize = 800;
const MAX_GROUPS: usize = 32;

fn center(t: &Track) -> Vec2 {
    Vec2::new(t.x, t.y)
}

fn near(a: &Track, b: &Track) -> bool {
    let radius = 0.5 * a.width.min(b.width).clamp(0.5, 2.);
    center(a).distance_squared(center(b)) < radius * radius
}

// Do not insert a second silhouette into an occupied footprint. Allow
// slight intersection of the margins on two adjacent objects.
fn overlaps(a: &Track, b: &Track) -> bool {
    let (u, v) = (Vec2::from_angle(-a.yaw), Vec2::from_angle(-b.yaw));
    let radius = |t: &Track, axis: Vec2, n: Vec2| {
        0.45 * (t.length * n.dot(axis).abs() + t.width * n.dot(axis.perp()).abs())
    };
    let delta = center(a) - center(b);
    [u, u.perp(), v, v.perp()].into_iter().all(|n| delta.dot(n).abs() < radius(a, u, n) + radius(b, v, n))
}

fn activity(log: &Log, time: f64, noise: f64) -> impl Fn(&Track) -> bool {
    let speed = log.speed.sample(time).copied().map(f64::from);
    let yaw = log.motion.sample(time).map(|m| f64::from(m.yaw_rate));
    move |t| t.indicator.is_some() || t.alert.lead || t.alert.state != 0 || t.alert.headway != 0
        || velocity(t, speed, yaw).speed.is_some_and(|v| v > 3. + noise * f64::from(t.x.hypot(t.y)))
}

struct Group {
    anchor: Track,
    latest: f64,
    oldest: f64,
    count: usize,
    sum: Vec2,
    axis: Vec2,
    /// Its ID was elsewhere later.
    left: bool,
}

impl Group {
    fn add(&mut self, t: Track, at: f64) {
        if self.oldest == at { return; }
        self.oldest = at;
        self.count += 1;
        self.sum += center(&t);
        // Axes agree even if successive packets swap front and rear.
        self.axis += Vec2::from_angle(2. * t.yaw);
    }

    fn estimate(&self) -> Option<Track> {
        if self.count < 3 || self.latest - self.oldest < 0.18 { return None; }
        let p = self.sum / self.count as f32;
        let mut yaw = self.axis.to_angle() * 0.5;
        if (yaw - self.anchor.yaw).cos() < 0. { yaw += std::f32::consts::PI; }
        Some(Track { x: p.x, y: p.y, yaw, alert: Default::default(), ..self.anchor })
    }
}

/// Sample at most one packet per step, newest first. Don't follow an object
/// through a pose reset, or chain a row of nearby reports into one.
fn history(log: &Log, time: f64, now: &PoseSample, last: usize, end: usize, search: &Search) -> Vec<Group> {
    let mut floor = end;
    while floor > end.saturating_sub(MAX_PACKETS) && !log.poses[floor].gap && log.poses[floor].time > time - search.hold {
        floor -= 1;
    }
    let since = log.poses[floor].time.max(time - search.hold);
    let mut groups: Vec<Group> = vec![];
    // Where each ID was last.
    let mut later: Vec<Track> = vec![];
    let mut slot = f64::INFINITY;
    for i in (0..=last).rev().take(MAX_PACKETS) {
        let at = log.tracks.time(i);
        if at < since { break; }
        let bucket = (at / search.step).floor();
        if slot == bucket { continue; }
        slot = bucket;
        let Some(from) = interpolate(&log.poses, at) else { break };
        let transform = Projection::from(relative(Some(&from), Some(now)));
        let mut active = None;
        let newer = later.len();
        for t in log.tracks.items(i) {
            let (x, y, yaw) = transform.project(t);
            let radius = search.reach + f64::from(t.length.min(20.)) * 0.5;
            if (x - 1.45).abs() >= radius || y.abs() >= radius { continue; }
            if !((x - 1.45).hypot(y) < radius
                && yaw.is_finite() && t.width > 0. && t.length > 0.) { continue; }
            let track = Track { x: x as f32, y: y as f32, yaw: yaw as f32, ..*t };
            if !later[..newer].iter().any(|l| l.id == t.id) { later.push(track); }
            if active.get_or_insert_with(|| activity(log, at, search.noise))(t) { continue; }
            let found = groups.iter_mut().find(|g| g.anchor.kind == track.kind && near(&g.anchor, &track)
                && (g.anchor.yaw - track.yaw).cos().abs() > 0.85);
            if let Some(group) = found {
                group.add(track, at);
            } else if groups.len() < MAX_GROUPS {
                let left = later[..newer].iter().any(|l| l.id == t.id && center(l).distance(center(&track)) > 1.5);
                groups.push(Group { anchor: track, latest: at, oldest: at, count: 1,
                    sum: center(&track), axis: Vec2::from_angle(2. * track.yaw), left });
            }
        }
    }
    groups
}

/// Parked vehicles that dropped out of the packets, nobody having seen them
/// leave. `tracks` are the ones shown now. Uses nothing after `time`.
pub fn parked(log: &Log, time: f64, now: &PoseSample, tracks: &[Track]) -> Vec<Track> {
    let (Some(last), Some(end)) = (log.tracks.sample(time), route_index(&log.poses, time)) else { return vec![] };
    if now.gap { return vec![]; }
    let speed = log.speed.sample(time).map_or(0., |v| v / 3.6);
    let yaw_rate = log.motion.sample(time).map_or(0., |m| m.yaw_rate);
    
    let mut kept: Vec<Track> = vec![];
    for g in history(log, time, now, last, end, &STREET) {
        if g.left || g.count < 5 || g.latest - g.oldest < 1.2 || time - g.latest > ABSENT { continue; }
        let Some(t) = g.estimate().filter(|t| shape(t).vehicle().is_some()) else { continue };
        // The car ahead in a queue drives on sooner or later. Nor can we
        // stand in anyone.
        if t.x > 0. && t.y.abs() < 2. && t.yaw.cos().abs() > 0.9 { continue; }
        if overlaps(&Track { x: 1.45, y: 0., yaw: 0., length: 5.4, width: 2.4, ..t }, &t) { continue; }
        if tracks.iter().chain(&kept).any(|o| near(o, &t) || overlaps(o, &t)) { continue; }
        // At rest on the ground, seen from the moving car.
        kept.push(Track { vx: yaw_rate * t.y - speed, vy: -yaw_rate * t.x, indicator: None, ..t });
    }
    kept
}

/// Add [`parked`] vehicles where nothing else stands.
pub fn keep(parked: &[Track], bodies: &mut Vec<Body>) {
    for &t in parked {
        if bodies.iter().any(|b| near(&b.track, &t) || overlaps(&b.track, &t)) { continue; }
        add_reconstruction(bodies, Body { track: t, source: Source::Stationary, look: t.id });
    }
}

struct Fit {
    track: Track,
    edge: Vec2,
    normal: Vec2,
    span: f32,
    confirmed: bool,
}

impl Fit {
    // Flags flicker along one edge. Require the same face to remain
    // visible now, and a confirmation within the normal 0.5 s lifetime.
    fn supported(&self, log: &Log, time: f64, now: &PoseSample) -> bool {
        if self.confirmed { return true; }
        let end = route_index(&log.poses, time);
        let Some(last) = log.proximity_index_at(time) else { return false };
        for i in (0..last).rev().take(16) {
            let t = log.proximity_time(i);
            if time - t >= 0.5 || crosses_pose_gap(&log.poses, route_index(&log.poses, t), end) { break; }
            let Some(from) = interpolate(&log.poses, t) else { break };
            let r = relative(Some(&from), Some(now));
            if log.with_proximity(i, |ring, cm| {
                let ring = Contour { ring, cm: cm.map(|c| c.as_slice()) };
                ring.segments().any(|(k, [[x, z], _], _)| {
                    if !ring.confirmed(k) { return false; }
                    let p = Vec2::new((x * r.s - z * r.c - r.dz) as f32, (-x * r.c - z * r.s - r.dx) as f32);
                    let delta = self.edge - p;
                    delta.dot(self.normal).abs() < 0.2 && delta.dot(self.normal.perp()).abs() < self.span * 0.5
                })
            }) == Some(true) {
                return true;
            }
        }
        false
    }
}

/// Fit the visible face in local coordinates. The nearer end or side can
/// face any bumper. Only correct an unreliable box when the edge resolves
/// which dimension of the model it spans.
fn fit(t: &Track, contour: Contour) -> Option<Fit> {
    let mut model = model_box(t);
    let resized = model.length != t.length;
    let origin = center(t);
    let ray = origin - Vec2::new(1.45, 0.);
    let axis = Vec2::from_angle(-t.yaw);
    let side = ray.dot(axis.perp()).abs() > ray.dot(axis).abs();
    let (mut n, depth, breadth) = if side { (axis.perp(), t.width, t.length) } else { (axis, t.length, t.width) };
    if ray.dot(n) < 0. { n = -n; }
    let tangent = n.perp();
    let half = depth / 2.;
    let reach = (breadth / 2. + 0.15).min(2.5);
    let points = || contour.segments().filter_map(|(k, [[right, back], _], _)| {
        let delta = origin + Vec2::new(back as f32, right as f32);
        let (x, y) = (delta.dot(n), delta.dot(tangent));
        (x > 0. && x < half + 0.35 && y.abs() < reach).then_some((x, y, contour.confirmed(k)))
    });
    // Start in the middle to exclude neighbouring surfaces.
    let (sum, samples) = points().filter(|p| p.1.abs() < reach.min(0.4))
        .fold((0., 0), |(sum, count), p| (sum + p.0, count + 1));
    if samples < 3 { return None; }
    let front = sum / samples as f32;
    let (mut lo, mut hi) = (reach, -reach);
    let (mut count, mut dx, mut dy, mut xy, mut yy) = (0., 0., 0., 0., 0.);
    let mut confirmed = false;
    for (x, y, flag) in points().filter(|p| (front - p.0).abs() < 0.22) {
        confirmed |= flag;
        lo = lo.min(y);
        hi = hi.max(y);
        count += 1.;
        dx += x;
        dy += y;
        xy += x * y;
        yy += y * y;
    }
    let span = hi - lo;
    if span < (breadth * 0.5).min(1.1) || count < 4. { return None; }
    let slope = (count * xy - dx * dy) / (count * yy - dy * dy);
    // Check the full face. A box can meet a wall at its centre yet
    // project a corner through it.
    if !resized && (front - half).abs() + slope.abs() * span * 0.5 > 0.22 { return None; }
    let mid = (lo + hi) / 2.;
    let edge = origin - n * (dx / count + slope * (mid - dy / count)) - tangent * mid;
    let normal = (n - slope * tangent).normalize();
    if resized {
        let broad = span > model.width * 1.25;
        let (normal_size, along) = if broad { (model.width, model.length) } else { (model.length, model.width) };
        if !(0.5 * along..=1.4 * along).contains(&span) { return None; }
        let p = edge + normal * (normal_size * 0.5);
        model.x = p.x;
        model.y = p.y;
        let heading = if broad { -normal.perp() } else { normal };
        model.yaw = -heading.to_angle();
    }
    Some(Fit { track: model, edge, normal, span, confirmed })
}

/// Resolve several independent objects. Never displace a moving track,
/// a warning, a joined truck or a competing class supported by the edge.
pub fn reconstruct(log: &Log, time: f64, now: &PoseSample, bodies: &mut Vec<Body>) {
    let Some(speed) = log.speed.sample(time) else { return };
    if !speed.is_finite() || speed.abs() > FADE_KMH[0] || now.gap { return; }
    if !Contour::with_at(log, time, |c| c.is_some_and(|c| c.cm.is_some())) { return; }
    let (Some(last), Some(end)) = (log.tracks.sample(time), route_index(&log.poses, time)) else { return };
    let mut groups = history(log, time, now, last, end, &BESIDE);
    groups.sort_by_key(|g| std::cmp::Reverse(g.count));
    let estimates: Vec<_> = groups.iter().filter_map(Group::estimate).collect();
    let mut used = vec![];
    let active = activity(log, time, 0.);
    for &t in &estimates {
        if used.iter().any(|u| near(u, &t)) { continue; }
        let Some(f) = Contour::with_at(log, time, |c| c.and_then(|c| fit(&t, c))) else { continue };
        if !f.supported(log, time, now) { continue; }
        if bodies.iter().any(|b| {
            if !near(&t, &b.track) {
                return overlaps(&f.track, &model_box(&b.track));
            }
            if b.source != Source::Reported || active(&b.track) { return true; }
            // Compare both classes in the same frame and time window.
            // One jittering box can momentarily touch an unrelated edge.
            let other = estimates.iter().find(|e| e.kind == b.track.kind && near(e, &b.track)).unwrap_or(&b.track);
            other.kind != t.kind && Contour::with_at(log, time, |c| c.and_then(|c| fit(other, c)).is_some())
        }) { continue; }
        bodies.retain(|b| !near(&t, &b.track));
        add_reconstruction(bodies, Body { track: f.track, source: Source::Stationary, look: f.track.id });
        used.push(t);
    }
}

#[cfg(test)]
mod tests;
