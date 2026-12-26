//! Stationary vehicles missing from the current packet, for display only.
//! Cluster observations in the current car frame, independently of recycled
//! IDs. Beside the car a cluster must still have a matching edge on its
//! recent parking contour ([`reconstruct`]). Farther out a parked vehicle
//! stays for a few seconds unless something suggests it left ([`parked`]).
use super::clearance::{Contour, FADE_KMH};
use super::pose::{crosses_pose_gap, interpolate, relative, PoseSample};
use super::route::route_index;
use super::track_motion::{Projection, Unique};
use super::terrain::smoothstep;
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

fn signalling(t: &Track) -> bool {
    t.indicator.is_some() || t.alert.state != 0 || t.alert.headway != 0
}

fn activity(log: &Log, time: f64, noise: f64) -> impl Fn(&Track) -> bool {
    let speed = log.speed.sample(time).copied().map(f64::from);
    let yaw = log.motion.sample(time).map(|m| f64::from(m.yaw_rate));
    move |t| t.alert.lead || signalling(t)
        || velocity(t, speed, yaw).speed.is_some_and(|v| v > 3. + noise * f64::from(t.x.hypot(t.y)))
}

struct Group {
    anchor: Track,
    /// ID of the oldest report still at this place, for the paint.
    look: u16,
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
        self.look = t.id;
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
        let Some(from) = interpolate(&log.poses[..=end], at) else { break };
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
            let similar = |a: &Track| a.kind == track.kind || a.id == track.id
                && shape(a).vehicle().is_some() && shape(&track).vehicle().is_some()
                && (a.width - track.width).abs() < 0.3 && (a.length - track.length).abs() < 0.6;
            let found = groups.iter_mut().find(|g| similar(&g.anchor) && near(&g.anchor, &track)
                && (g.anchor.yaw - track.yaw).cos().abs() > 0.85);
            if let Some(group) = found {
                group.add(track, at);
            } else if groups.len() < MAX_GROUPS {
                let left = later[..newer].iter().any(|l| l.id == t.id && center(l).distance(center(&track)) > 1.5);
                groups.push(Group { anchor: track, look: t.id, latest: at, oldest: at, count: 1,
                    sum: center(&track), axis: Vec2::from_angle(2. * track.yaw), left });
            }
        }
    }
    groups
}

/// The observed boxes still own selection and alerts. These changes are
/// for the rendered vehicles in a recording only.
#[derive(Default)]
pub struct Parking {
    pub missing: Vec<Track>,
    looks: Vec<Body>,
}

/// Soften stationary box jitter in the pose plane. The long-lived cluster
/// for missing cars can be seconds old and
/// changes in whole bins. Use only the last half second of this ID here,
/// tapering both ends of the window and the approach to the corridor.
fn resting(log: &Log, time: f64, now: &PoseSample, last: usize, t: Track, strength: f32) -> Track {
    let Some(end) = route_index(&log.poses, time) else { return t };
    let poses = &log.poses[..=end];
    let mut correction = Vec2::ZERO;
    let (mut turn, mut weight) = (0., 1.);
    for i in (0..=last).rev().take(48) {
        let at = log.tracks.time(i);
        let age = now.time - at;
        if age > 0.5 { break; }
        let mut matches = log.tracks.items(i).iter().filter(|p| p.id == t.id);
        let (Some(p), None) = (matches.next(), matches.next()) else { break };
        if shape(p).vehicle().is_none() || signalling(p) { break; }
        if age <= 0. { continue; }
        if crosses_pose_gap(poses, route_index(poses, at), Some(end)) { break; }
        let Some(from) = interpolate(poses, at) else { break };
        let (x, y, yaw) = Projection::from(relative(Some(&from), Some(now))).project(p);
        let delta = Vec2::new(x as f32, y as f32) - center(&t);
        let angle = (yaw as f32 - t.yaw).sin();
        if delta.length_squared() > 0.36 || angle.abs() > 0.3 { break; }
        let w = (smoothstep(age, 0., 0.1) * smoothstep(0.5 - age, 0., 0.35)) as f32;
        correction += w * delta;
        turn += w * angle;
        weight += w;
    }
    let p = center(&t) + strength * (correction / weight).clamp_length_max(0.18);
    Track { x: p.x, y: p.y, yaw: t.yaw + strength * (turn / weight).clamp(-0.06, 0.06), ..t }
}

impl Parking {
    /// A solid footprint under a parked vehicle can be an unmarked carport.
    /// Require three observations at the same place in the pose plane. This
    /// includes a parked vehicle the car is watching (lead), but never
    /// reconstructs one or changes what the car reported.
    pub fn standing<'a>(&'a self, log: &'a Log, time: f64, now: &PoseSample, tracks: &'a [Track]) -> impl Iterator<Item = &'a Track> {
        let end = route_index(&log.poses, time);
        let past = [0.24, 0.48].map(|back| {
            let packet = log.tracks.sample(time - back)?;
            let at = log.tracks.time(packet);
            let before = route_index(&log.poses, at);
            if time - back - at > 0.15 || crosses_pose_gap(&log.poses, before, end) { return None; }
            let from = interpolate(&log.poses[..=end?], at)?;
            Some((Unique::new(log.tracks.items(packet)), Projection::from(relative(Some(&from), Some(now)))))
        });
        let seen = Unique::new(tracks);
        let agrees = move |t: &&Track| !seen.duplicate(t.id) && shape(t).vehicle().is_some() && past.iter().all(|sample| {
            let Some((frame, place)) = sample else { return false };
            let Some(then) = frame.get(t.id) else { return false };
            let (x, y, yaw) = place.project(then);
            shape(then).vehicle().is_some() && (t.yaw as f64 - yaw).cos().abs() > 0.94
                && (x - t.x as f64).hypot(y - t.y as f64) < 0.65
        });
        tracks.iter().filter(agrees).chain(&self.missing)
    }

    /// A stationary box outside the driving corridor. Moving traffic,
    /// close encounters and all warnings are visible immediately.
    fn observe(&mut self, log: &Log, time: f64, now: &PoseSample, last: usize, group: Option<&Group>, t: Track) {
        const ARRIVE: f64 = 0.6;
        let (sin, cos) = t.yaw.sin_cos();
        let side = t.y.abs() - 0.5 * (t.width * cos.abs() + t.length * sin.abs());
        let front = (t.x - 1.45).abs() - 0.5 * (t.length * cos.abs() + t.width * sin.abs());
        let range = side.hypot(front.max(0.));
        if side < 2. || range < 4. || shape(&t).vehicle().is_none() { return; }
        let speed = log.speed.sample(time).copied().map(f64::from);
        let turn = log.motion.sample(time).map(|m| m.yaw_rate.into());
        let Some(v) = velocity(&t, speed, turn).speed.filter(|v| *v <= 3.) else { return };
        if signalling(&t) { return; }

        // The oldest sample in a time bin moves until the bin closes.
        // Count from the actual first report. A car newly *stopped*
        // was already visible, as was one under a previous ID here.
        let mut since = group.map_or(f64::NEG_INFINITY, |g| g.oldest);
        if time - since < ARRIVE {
            let mut next = log.tracks.time(last);
            for i in (0..last).rev().take(64) {
                let at = log.tracks.time(i);
                if next - at > 0.35 { break; }
                let Some(then) = log.tracks.items(i).iter().find(|o| o.id == t.id) else { continue };
                if shape(then).vehicle().is_none() || center(then).distance(center(&t)) > 2. + 60. * (time - at) as f32 { break; }
                next = at;
                since = since.min(at);
                if time - since >= ARRIVE { break; }
            }
        }
        let mut body = Body::new(t, Source::Reported, group.map_or(t.id, |g| g.look));
        if !t.alert.lead && since > log.tracks.time(0) + 0.1 {
            body.presence = smoothstep(time - since, 0., ARRIVE) as f32;
        }
        let blend = smoothstep(range.into(), 4., 5.5) * smoothstep(side.into(), 2., 3.) * smoothstep(3. - v, 0., 1.5);
        body.track = resting(log, time, now, last, t, blend as f32);
        self.looks.push(body);
    }

    /// Keep the source ID and all live signals, even if the paint follows
    /// a different ID from before a dropout.
    pub fn present(&self, body: &mut Body) {
        if let Some(seen) = self.looks.iter().find(|s| s.track.id == body.track.id && s.source == body.source && near(&s.track, &body.track)) {
            (body.track.x, body.track.y, body.track.yaw) = (seen.track.x, seen.track.y, seen.track.yaw);
            body.look = seen.look;
            body.presence = seen.presence;
        }
    }

    /// Add parked vehicles where nothing else stands.
    pub fn keep(&self, bodies: &mut Vec<Body>) {
        for &t in &self.missing {
            if bodies.iter().any(|b| near(&b.track, &t) || overlaps(&b.track, &t)) { continue; }
            add_reconstruction(bodies, Body::new(t, Source::Stationary, t.id));
        }
    }
}

/// Cluster once for both returning vehicles and parked vehicles missing from
/// the current packet. Uses nothing after `time`.
pub fn parked(log: &Log, time: f64, now: &PoseSample, tracks: &[Track], replay: bool) -> Parking {
    let mut parking = Parking::default();
    let (Some(last), Some(end)) = (log.tracks.sample(time), route_index(&log.poses, time)) else { return parking };
    if now.gap { return parking; }
    let speed = log.speed.sample(time).map_or(0., |v| v / 3.6);
    let yaw_rate = log.motion.sample(time).map_or(0., |m| m.yaw_rate);
    let groups = history(log, time, now, last, end, &STREET);
    if replay {
        let ids = Unique::new(tracks);
        for &t in tracks {
            if ids.duplicate(t.id) { continue; }
            let at = groups.iter().find(|g| !g.left && g.latest == log.tracks.time(last) && g.anchor.id == t.id && near(&g.anchor, &t));
            // The closest-in-path index can come and go on a parked car
            // across a driveway. Never fade it or carry it through a gap.
            if t.alert.lead || at.is_some() { parking.observe(log, time, now, last, at, t); }
        }
    }
    for g in groups {
        if g.left || g.latest == log.tracks.time(last) { continue; }
        let age = time - g.latest;
        if g.count < 5 || g.latest - g.oldest < 1.2 || age > ABSENT { continue; }
        let Some(t) = g.estimate().filter(|t| shape(t).vehicle().is_some()) else { continue };
        if t.x > 0. && t.y.abs() < 2. && t.yaw.cos().abs() > 0.9 { continue; }
        if overlaps(&Track { x: 1.45, y: 0., yaw: 0., length: 5.4, width: 2.4, ..t }, &t) { continue; }
        if tracks.iter().chain(&parking.missing).any(|o| near(o, &t) || overlaps(o, &t)) { continue; }
        let t = Track { vx: yaw_rate * t.y - speed, vy: -yaw_rate * t.x, indicator: None, ..t };
        parking.missing.push(t);
        if replay {
            let mut body = Body::new(t, Source::Stationary, g.look);
            body.presence = smoothstep(ABSENT - age, 0., 0.7) as f32;
            parking.looks.push(body);
        }
    }
    parking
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
        add_reconstruction(bodies, Body::new(f.track, Source::Stationary, f.track.id));
        used.push(t);
    }
}

#[cfg(test)]
mod tests;
