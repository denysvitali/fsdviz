//! Road users across dropouts and jumps, for replay.
//!
//! The APE drops a road user for some packets and often returns it under a
//! new ID, and a correction can move a box by a metre at once. A recording
//! knows what came next: this index bridges a dropout between its two
//! reports, keeps the paint through a new ID, and eases a jump. A road user
//! that never returns isn't extended: it fades out into its last report, and
//! in from its first. Live and Signals only show the reports.
use std::collections::HashMap;

use super::pose::{angle, crosses_pose_gap, pose_at, PoseSample};
use super::route::route_index;
use super::settle::settle;
use super::terrain::smoothstep;
use super::track_motion::Unique;
use super::traffic_body::{add_reconstruction, covered, shape, Body, Shape, Source};
use super::velocity::{facing, ground_velocity};
use crate::log::model::{Log, Track};

/// Longest dropout to bridge, seconds.
const DROPOUT: f64 = 1.;
/// Jumps to ease, metres. Longer ones are somebody else.
const JUMP: std::ops::Range<f64> = 0.25..2.5;
/// Seconds until a jump is down to a third.
const EASE: f64 = 0.2;
/// Poses are smoothed over the samples around them.
const SETTLED: f64 = 0.05;
/// Seconds to fade in from a first report and out into a last one.
const APPEAR: f64 = 0.7;
const VANISH: f64 = 0.45;

/// A position on the ground, metres and radians.
#[derive(Clone, Copy, Debug)]
struct Place {
    east: f64,
    north: f64,
    heading: f64,
}

impl Place {
    fn of(t: &Track, car: &PoseSample) -> Self {
        let ((s, c), x, y) = (car.heading.sin_cos(), f64::from(t.x), f64::from(t.y));
        // Track yaw is clockwise.
        Self { east: car.east + x * c - y * s, north: car.north + x * s + y * c, heading: car.heading - f64::from(t.yaw) }
    }

    /// `t` standing here, seen from the car.
    fn seen(self, t: &Track, car: &PoseSample) -> Track {
        let ((s, c), e, n) = (car.heading.sin_cos(), self.east - car.east, self.north - car.north);
        Track { x: (e * c + n * s) as f32, y: (n * c - e * s) as f32, yaw: angle(car.heading - self.heading) as f32, ..*t }
    }

    fn after(self, (east, north): (f64, f64), dt: f64) -> Self {
        Self { east: self.east + east * dt, north: self.north + north * dt, ..self }
    }

    fn towards(self, b: Self, k: f64) -> Self {
        Self {
            east: self.east + (b.east - self.east) * k,
            north: self.north + (b.north - self.north) * k,
            heading: self.heading + angle(b.heading - self.heading) * k,
        }
    }

    fn distance(self, b: Self) -> f64 {
        (self.east - b.east).hypot(self.north - b.north)
    }
}

struct Open {
    track: Track,
    place: Place,
    since: f64,
    /// Start of continuous forward motion contradicting the old front.
    opposed: Option<f64>,
    /// A bus-sized unknown that just received its first bus class.
    candidate: Option<f64>,
    /// Over the ground, m/s east and north, when reported.
    velocity: Option<(f64, f64)>,
}

struct Dropout {
    /// Last seen, first missing and seen again. Infinite until then.
    seen: f64,
    start: f64,
    end: f64,
    packet: usize,
    track: Track,
    velocity: (f64, f64),
    from: Place,
    to: Place,
    look: u16,
    /// Whether it returned under its own ID.
    same: bool,
    /// Another report stands in its place and carries on.
    replaced: bool,
}

struct Jump {
    from: f64,
    to: f64,
    /// Back to where it was expected, metres east and north.
    offset: (f64, f64),
}

#[derive(Default)]
struct User {
    /// Whose paint this ID wears from a time on.
    looks: Vec<(f64, u16)>,
    /// When it turned up out of nowhere.
    births: Vec<f64>,
    jumps: Vec<Jump>,
    /// Sparse world bearings. The box still supplies its exact axis.
    fronts: Vec<(f64, f64)>,
    buses: Vec<(f64, f64, u8)>,
}

/// Grows with the recording. Holds appearances and jumps, not packets.
#[derive(Default)]
pub struct Continuity {
    packets: usize,
    last: Option<(f64, Option<usize>)>,
    /// Whether the last packet had a pose to place it with.
    placed: bool,
    open: HashMap<u16, Open>,
    /// Dropouts that may still end.
    lost: Vec<usize>,
    dropouts: Vec<Dropout>,
    users: HashMap<u16, User>,
}

/// Whether two reports can be one road user.
fn kin(a: &Track, b: &Track) -> bool {
    let group = |t| match shape(t) {
        Shape::Bicycle | Shape::Motorcycle => 1,
        Shape::Pedestrian => 2,
        Shape::Animal => 3,
        Shape::Block => 4,
        _ => 0,
    };
    group(a) == group(b)
}

// Reclassify only the uninterrupted, dimensionally consistent approach
// of a subsequently confirmed bus. Never guess from the box size alone.
fn bus_box(t: &Track) -> bool {
    t.length >= 7. && t.height >= 2.5 && t.width >= 1.8
}

fn old_box_matches(old: &Track, t: &Track) -> bool {
    (old.length - t.length).abs() < 0.25 * t.length && (old.width - t.width).abs() < 0.6
        && (old.height - t.height).abs() < 0.6 && (old.yaw - t.yaw).cos().abs() > 0.9
}

impl Continuity {
    pub fn extend(&mut self, log: &Log) {
        let Some(end) = log.poses.last().map(|p| p.time - SETTLED) else { return };
        // Swap and drain a pair of tables across the whole batch.
        let mut known = HashMap::new();
        while self.packets < log.tracks.len() && log.tracks.time(self.packets) <= end {
            self.add(log, self.packets, &mut known);
            self.packets += 1;
        }
    }

    fn add(&mut self, log: &Log, i: usize, known: &mut HashMap<u16, Open>) {
        let (time, items) = (log.tracks.time(i), log.tracks.items(i));
        let index = route_index(&log.poses, time);
        let broken = self.last.is_some_and(|(t, j)| time - t > 0.3 || crosses_pose_gap(&log.poses, j, index));
        let before = self.last.replace((time, index)).map_or(time, |l| l.0);
        let car = pose_at(&log.poses, time).filter(|p| p.heading.is_finite());
        // Whoever is there when the picture starts was there before.
        let follows = std::mem::replace(&mut self.placed, car.is_some()) && !broken;
        if broken || car.is_none() {
            self.open.clear();
            self.lost.clear();
        }
        let Some(car) = car else { return };
        let dt = time - before;
        let speed = log.speed.sample(time).map(|&v| f64::from(v));
        let yaw_rate = log.motion.sample(time).map(|m| f64::from(m.yaw_rate));
        let (s, c) = car.heading.sin_cos();

        let ids = Unique::new(items);
        std::mem::swap(&mut self.open, known);
        let mut born = vec![];
        for t in items.iter().filter(|t| ids.get(t.id).is_some()) {
            let mut place = Place::of(t, &car);
            let velocity = ground_velocity(t, speed, yaw_rate).map(|(f, l)| (f * c - l * s, f * s + l * c));
            let (mut since, mut opposed, mut candidate) = (time, None, None);
            match known.get(&t.id) {
                Some(old) if kin(&old.track, t) && old.place.distance(place) <= 2. + 70. * dt => {
                    // A long-lived unknown ID can change size or jump to
                    // another object before it gets a positive class.
                    if shape(t) != Shape::Block || (bus_box(&old.track) && old_box_matches(&old.track, t)
                        && old.place.distance(place) < 0.8 + 35. * dt) {
                        since = old.since;
                    }
                    if shape(t).vehicle().is_some() {
                        let user = self.users.entry(t.id).or_default();
                        if let Some(start) = old.candidate.filter(|_| shape(t) == Shape::Bus && bus_box(t) && old_box_matches(&old.track, t)) {
                            user.buses.push((start, before, t.kind));
                        }
                        // Follow gradual turns. A momentary velocity spike
                        // cannot swap front and rear while standing.
                        if (place.heading - old.place.heading).cos() < -0.5 {
                            if velocity.is_some_and(|(e, n)| e * place.heading.cos() + n * place.heading.sin() > 3.) {
                                opposed = Some(old.opposed.unwrap_or(time));
                            }
                            if opposed.is_none_or(|start| time - start < 0.25) {
                                place.heading = angle(place.heading + std::f64::consts::PI);
                            } else if time - since < 1. {
                                // The first clear motion disambiguates the
                                // initial orientation of a new track.
                                for (_, h) in user.fronts.iter_mut().rev().take_while(|(at, _)| *at >= since) {
                                    *h = angle(*h + std::f64::consts::PI);
                                }
                            }
                        }
                        if user.fronts.last().is_none_or(|&(_, h)| (place.heading - h).cos() < 0.86) {
                            user.fronts.push((time, place.heading));
                        }
                    }
                    if let Some(v) = velocity {
                        let expected = old.place.after(v, dt);
                        if JUMP.contains(&expected.distance(place)) {
                            let offset = (expected.east - place.east, expected.north - place.north);
                            self.users.entry(t.id).or_default().jumps.push(Jump { from: before, to: time, offset });
                        }
                    }
                    known.remove(&t.id);
                }
                previous => {
                    if let Some(old) = previous.filter(|p| shape(t) == Shape::Bus && shape(&p.track) == Shape::Block
                        && bus_box(t) && bus_box(&p.track) && old_box_matches(&p.track, t)
                        && p.place.distance(place) < 0.8 + 35. * dt) {
                        candidate = Some(old.since.max(time - 3.));
                        // A class transition did not drop the old box.
                        known.remove(&t.id);
                    }
                    born.push((*t, place));
                }
            }
            self.open.insert(t.id, Open { track: *t, place, velocity, since, opposed, candidate });
        }
        let first = self.dropouts.len();
        for (id, old) in known.drain() {
            self.lost.push(self.dropouts.len());
            let there = old.place.seen(&old.track, &car);
            self.dropouts.push(Dropout {
                seen: before, start: time, end: f64::INFINITY, packet: i.saturating_sub(1), track: old.track,
                velocity: old.velocity.unwrap_or_default(), from: old.place, to: old.place,
                look: self.look(id, before), same: false,
                replaced: self.open.values().any(|o| covered(&there, &o.track) > 0.3),
            });
        }
        // Overlapping bridges suppress one another. Give simultaneous
        // dropouts the same order on every replay, independent of hashing.
        self.dropouts[first..].sort_unstable_by_key(|d| d.track.id);
        self.lost.retain(|&k| time - self.dropouts[k].seen < DROPOUT);
        for (t, place) in &born {
            let known = self.returned(log, t, *place, time).or_else(|| self.twin(t, &born, before));
            let user = self.users.entry(t.id).or_default();
            user.looks.push((time, known.unwrap_or(t.id)));
            if known.is_none() && follows { user.births.push(time); }
            if shape(t).vehicle().is_some() {
                let heading = self.open[&t.id].place.heading;
                user.fronts.push((time, heading));
            }
        }
    }

    /// Ends the dropout `t` most likely returns from.
    fn returned(&mut self, log: &Log, t: &Track, place: Place, time: f64) -> Option<u16> {
        let person = shape(t) == Shape::Pedestrian;
        let (n, k, _) = self.lost.iter().enumerate().filter_map(|(n, &k)| {
            let d = &self.dropouts[k];
            if !kin(&d.track, t) { return None; }
            let gap = time - d.seen;
            let away = d.from.after(d.velocity, gap).distance(place).min(d.from.distance(place));
            let reach = if person { 0.8 + 2. * gap } else { 1.5 + 5. * gap };
            // Its own ID is as good as half the way.
            let away = if d.track.id == t.id { away / 2. } else { away };
            (away < reach).then_some((n, k, away))
        }).min_by(|a, b| a.2.total_cmp(&b.2))?;
        self.lost.swap_remove(n);
        let packet = self.dropouts[k].packet;
        let settled = settle(&log.tracks, &log.poses, packet, log.tracks.items(packet).into());
        let d = &mut self.dropouts[k];
        if let Some(t) = settled.iter().find(|s| s.id == d.track.id) { d.track = *t; }
        d.track.alert = Default::default();
        d.track.indicator = None;
        (d.end, d.to, d.same) = (time, place, d.track.id == t.id);
        if shape(t).vehicle().is_some() && (d.from.heading - d.to.heading).cos() < -0.5 {
            d.to.heading = angle(d.to.heading + std::f64::consts::PI);
            self.open.get_mut(&t.id).unwrap().place.heading = d.to.heading;
        }
        if person {
            // East and north, as if the car faced east.
            d.from.heading = -facing(-d.from.heading, d.velocity);
            d.to.heading = d.from.heading;
        }
        Some(d.look)
    }

    /// The older report `t` doubles, about to be handed over.
    fn twin(&self, t: &Track, born: &[(Track, Place)], before: f64) -> Option<u16> {
        let old = self.open.values().map(|o| &o.track)
            .filter(|o| o.id != t.id && kin(o, t) && covered(t, o) > 0.5 && born.iter().all(|b| b.0.id != o.id))
            .min_by_key(|o| o.id)?;
        Some(self.look(old.id, before))
    }

    fn look(&self, id: u16, time: f64) -> u16 {
        let looks = self.users.get(&id).map_or(&[][..], |u| &u.looks);
        looks.partition_point(|l| l.0 <= time).checked_sub(1).map_or(id, |i| looks[i].1)
    }

    fn missing(&self, time: f64) -> impl Iterator<Item = &Dropout> {
        let n = self.dropouts.partition_point(|d| d.start <= time);
        self.dropouts[..n].iter().rev().take_while(move |d| time - d.start < DROPOUT)
            .filter(move |d| time < d.end && d.end.is_finite())
    }

    /// How far `id` has faded in at `time`, or not yet out.
    fn presence(&self, id: u16, time: f64) -> f32 {
        let births = self.users.get(&id).map_or(&[][..], |u| &u.births);
        let since = births.partition_point(|&b| b <= time).checked_sub(1).map_or(f64::INFINITY, |i| time - births[i]);
        let next = self.dropouts.partition_point(|d| d.start <= time);
        // Gone for good only once nobody can return any more.
        let known = self.last.map_or(f64::NEG_INFINITY, |l| l.0);
        let left = self.dropouts[next..].iter().take_while(|d| d.seen < time + VANISH).find(|d| d.track.id == id)
            .filter(|d| d.end.is_infinite() && !d.replaced && known - d.seen >= DROPOUT)
            .map_or(f64::INFINITY, |d| d.seen - time);
        let k = (since / APPEAR).min(left / VANISH);
        smoothstep(k, 0., 1.) as f32
    }

    /// The road user `id` between two reports of that ID.
    pub fn bridged(&self, id: u16, time: f64, car: &PoseSample) -> Option<Track> {
        self.missing(time).find(|d| d.same && d.track.id == id).map(|d| d.at(car))
    }

    /// Completes the bodies of the packet shown at `time`, seen from `car`.
    pub fn complete(&self, time: f64, car: &PoseSample, bodies: &mut Vec<Body>) {
        let (s, c) = car.heading.sin_cos();
        for body in bodies.iter_mut().filter(|b| b.source != Source::Stationary) {
            body.look = self.look(body.track.id, time);
            body.presence = self.presence(body.track.id, time);
            let Some(user) = self.users.get(&body.track.id) else { continue };
            if shape(&body.track) == Shape::Block && bus_box(&body.track) {
                let k = user.buses.partition_point(|b| b.1 <= time);
                if let Some(&(_, _, kind)) = user.buses.get(k).filter(|b| b.0 <= time) {
                    body.track.kind = kind;
                }
            }
            let since = user.looks.partition_point(|l| l.0 <= time).checked_sub(1).map_or(0., |i| user.looks[i].0);
            if shape(&body.track).vehicle().is_some() {
                let n = user.fronts.partition_point(|v| v.0 <= time);
                if let Some(&(at, heading)) = user.fronts[..n].last() {
                    let yaw = f64::from(body.track.yaw);
                    if at >= since && (car.heading - yaw - heading).cos() < 0. {
                        body.track.yaw = angle(yaw + std::f64::consts::PI) as f32;
                    }
                }
            }
            let n = user.jumps.partition_point(|j| j.from <= car.time);
            for j in user.jumps[..n].iter().rev().take_while(|j| j.from >= since && car.time - j.to < 5. * EASE) {
                // Positions are interpolated through the jump as well.
                let k = if car.time < j.to { (car.time - j.from) / (j.to - j.from) } else { ((j.to - car.time) / EASE).exp() };
                body.track.x += ((j.offset.0 * c + j.offset.1 * s) * k) as f32;
                body.track.y += ((j.offset.1 * c - j.offset.0 * s) * k) as f32;
            }
        }
        for d in self.missing(time) {
            let track = d.at(car);
            if bodies.iter().all(|b| covered(&track, &b.track) < 0.3) {
                add_reconstruction(bodies, Body::new(track, Source::Bridged, d.look));
            }
        }
    }
}

impl Dropout {
    fn at(&self, car: &PoseSample) -> Track {
        let k = ((car.time - self.seen) / (self.end - self.seen)).clamp(0., 1.);
        self.from.towards(self.to, k).seen(&self.track, car)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::route::add_pose;
    use crate::analysis::velocity::test_track;

    /// A parked car and what it reports every 20 ms for 1.6 s.
    fn drive(report: impl Fn(f64) -> Vec<Track>) -> Log {
        let mut log = Log::default();
        for i in 0..80 {
            let time = f64::from(i) * 0.02;
            add_pose(&mut log.poses, time, 1, 0., 0., 0.);
            log.speed.push(time, 0.);
            log.motion.push(time, crate::log::Motion::default());
            for t in report(time) { log.tracks.stage(t).unwrap(); }
            log.tracks.commit(time, ());
        }
        log
    }

    fn still(id: u16, kind: u8, x: f32, y: f32) -> Track {
        Track { length: 1., width: 0.8, height: 1.7, vx: 0., vy: 0., ..test_track(id, kind, x, y, 0.) }
    }

    fn drawn(log: &Log, time: f64) -> Vec<Body> {
        let mut index = Continuity::default();
        index.extend(log);
        let car = pose_at(&log.poses, time).unwrap();
        let mut bodies: Vec<_> = log.tracks.items(log.tracks.sample(time).unwrap()).iter()
            .map(|t| Body::new(*t, Source::Reported, t.id)).collect();
        index.complete(time, &car, &mut bodies);
        bodies
    }

    const PERSON: u8 = 7;

    #[test]
    fn simultaneous_dropouts_have_a_stable_order() {
        let log = drive(|t| {
            if (0.4..0.8).contains(&t) { return vec![]; }
            [5, 2, 8, 3].map(|id| still(id, PERSON, 10., f32::from(id))).to_vec()
        });
        let mut index = Continuity::default();
        index.extend(&log);
        assert_eq!(index.missing(0.6).map(|d| d.track.id).collect::<Vec<_>>(), [8, 5, 3, 2]);
    }

    #[test]
    fn a_bus_needs_continuous_matching_boxes_and_two_reports() {
        let bus = Track { length: 11., width: 2.5, height: 3.2, ..still(3, 9, 14., 0.) };
        let unknown = Track { kind: 0, ..bus };
        let brief = drive(|t| vec![if (0.8..0.81).contains(&t) { bus } else { unknown }]);
        assert_eq!(shape(&drawn(&brief, 0.5)[0].track), Shape::Block);
        let changed = drive(|t| vec![if t < 0.4 { Track { length: 7., ..unknown } }
            else if t < 0.8 { unknown } else { bus }]);
        assert_eq!(shape(&drawn(&changed, 0.2)[0].track), Shape::Block);
        assert_eq!(shape(&drawn(&changed, 0.6)[0].track), Shape::Bus);
    }

    #[test]
    fn a_dropout_is_bridged_and_the_new_id_wears_the_old_paint() {
        let log = drive(|t| match t {
            t if t < 0.39 => vec![still(3, PERSON, 10., 2.)],
            t if t < 0.79 => vec![],
            _ => vec![still(9, PERSON, 10., 2.4)],
        });
        let mid = drawn(&log, 0.59);
        assert_eq!(mid.len(), 1);
        assert!(mid[0].source == Source::Bridged && mid[0].look == 3);
        assert!((mid[0].track.y - 2.2).abs() < 0.03, "{}", mid[0].track.y);
        let back = drawn(&log, 1.);
        assert_eq!((back.len(), back[0].track.id, back[0].look), (1, 9, 3));
        assert!(back[0].source == Source::Reported);
    }

    #[test]
    fn nobody_is_drawn_who_does_not_return() {
        let gone = |back: Vec<Track>| drive(move |t| match t {
            t if t < 0.39 => vec![still(3, PERSON, 10., 2.)],
            t if t < 0.79 => vec![],
            _ => back.clone(),
        });
        // Nobody, someone too far away, and something else in its place.
        for back in [vec![], vec![still(3, PERSON, 10., 9.)], vec![still(3, 1, 10., 2.)]] {
            assert!(drawn(&gone(back), 0.59).is_empty());
        }
        let mut log = gone(vec![still(3, PERSON, 10., 2.)]);
        assert_eq!(drawn(&log, 0.59).len(), 1);
        log.poses[30].gap = true;
        assert!(drawn(&log, 0.55).is_empty(), "across a pose gap");
    }

    #[test]
    fn newcomers_fade_in_and_leavers_out() {
        let here = |t: f64| (0.39..1.19).contains(&t);
        let log = drive(|t| [Some(still(3, PERSON, 10., 2.)), here(t).then(|| still(5, 1, 10., -6.))].into_iter().flatten().collect());
        let presence = |log: &Log, t: f64, id: u16| drawn(log, t).iter().find(|b| b.track.id == id).map(|b| b.presence);
        // One was there from the start. The other arrives late.
        assert_eq!(presence(&log, 0.02, 3), Some(1.));
        assert!(presence(&log, 0.42, 5).unwrap() < 0.05);
        assert!((0.3..0.7).contains(&presence(&log, 0.75, 5).unwrap()));
        // It leaves for good, which only shows a second later.
        assert!(presence(&log, 1.1, 5).unwrap() > 0.9);
        let mut index = Continuity::default();
        index.extend(&log);
        index.last = Some((2.5, None));
        assert!(index.presence(5, 1.17) < 0.05 && index.presence(5, 1.0) < 0.6);
        assert_eq!(index.presence(3, 1.17), 1.);
        // A new ID in the same place neither fades out nor in.
        let log = drive(|t| vec![if t < 0.79 { still(3, 1, 10., 2.) } else { still(9, 1, 10., 2.) }]);
        assert_eq!((presence(&log, 0.78, 3), presence(&log, 0.82, 9)), (Some(1.), Some(1.)));
    }

    #[test]
    fn only_the_same_id_keeps_a_chase_going() {
        for (id, follows) in [(3, true), (9, false)] {
            let log = drive(|t| match t {
                t if t < 0.39 => vec![still(3, PERSON, 10., 2.)],
                t if t < 0.79 => vec![],
                _ => vec![still(id, PERSON, 10., 2.)],
            });
            let mut index = Continuity::default();
            index.extend(&log);
            let car = pose_at(&log.poses, 0.59).unwrap();
            assert_eq!(index.bridged(3, 0.59, &car).is_some(), follows);
            assert!(index.bridged(3, 0.3, &car).is_none() && index.bridged(3, 0.9, &car).is_none());
        }
    }

    #[test]
    fn jitter_cannot_swap_the_front_but_ground_motion_can() {
        let pi = std::f32::consts::PI;
        let log = drive(|t| vec![Track {
            vx: if t > 1.1 { -5. } else { 0. }, vy: 0.,
            ..test_track(7, 1, 10. + (t * 12.).sin() as f32, 0., if t < 0.4 { 0. } else { pi })
        }]);
        assert!(drawn(&log, 0.9)[0].track.yaw.cos() > 0.99);
        assert!(drawn(&log, 1.4)[0].track.yaw.cos() < -0.99);
    }

    #[test]
    fn a_jump_is_eased_and_motion_is_not() {
        let x = |log: &Log, t| drawn(log, t)[0].track.x;
        let log = drive(|t| vec![still(1, 1, if t < 0.59 { 10. } else { 11. }, 3.)]);
        assert_eq!(x(&log, 0.5), 10.);
        assert!((x(&log, 0.61) - 10.).abs() < 0.06);
        assert!((10.5..10.8).contains(&x(&log, 0.8)));
        assert!((x(&log, 1.5) - 11.).abs() < 0.02);
        // 20 m/s covers 40 cm a packet, as reported.
        let log = drive(|t| vec![Track { vx: 20., ..still(1, 1, 20. * t as f32, 3.) }]);
        assert!((x(&log, 0.6) - 12.).abs() < 1e-3);
    }

    #[test]
    fn growing_with_the_recording_changes_nothing() {
        let whole = drive(|t| if (0.39..0.79).contains(&t) { vec![] } else { vec![still(3, PERSON, 10., 2.)] });
        let (mut at_once, mut grown) = (Continuity::default(), Continuity::default());
        at_once.extend(&whole);
        let mut part = Log::default();
        for i in 0..whole.tracks.len() {
            let time = whole.tracks.time(i);
            add_pose(&mut part.poses, time, 1, 0., 0., 0.);
            part.speed.push(time, 0.);
            for t in whole.tracks.items(i) { part.tracks.stage(*t).unwrap(); }
            part.tracks.commit(time, ());
            grown.extend(&part);
        }
        assert_eq!((grown.packets, grown.dropouts.len()), (at_once.packets, at_once.dropouts.len()));
        assert_eq!(grown.dropouts[0].end, at_once.dropouts[0].end);
    }
}
