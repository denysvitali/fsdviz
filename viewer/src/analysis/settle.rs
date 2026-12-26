//! What each road user looked like over the last two seconds.
//!
//! Reports flicker: a van reads as a car for a few packets, a box near a
//! size limit changes model with every centimetre, and a parked car turns
//! end for end. Class and size follow the last two seconds of the same
//! road user. A stationary vehicle retains its first credible front and
//! a specific body style while the car keeps reporting the same box.
//! Membership, order, positions, lamps and warnings stay
//! the current packet's. Pedestrians turn in velocity.rs.
use std::borrow::Cow;

use super::pose::{angle, crosses_pose_gap, interpolate, relative};
use super::route::{route_index, Pose};
use super::track_motion::{Projection, Unique};
use super::traffic_body::{shape, Shape};
use crate::log::model::{Lists, Track};

const WINDOW: f64 = 2.;
const PARKED: f64 = 8.;
/// Every fourth packet votes, always the same ones as time goes on.
const STEP: usize = 4;
/// A track, or the whole stream, missing for longer starts afresh.
const GAP: f64 = 0.3;

fn passenger_body(kind: u8) -> bool {
    matches!(kind, 8 | 15..=18)
}

struct Class {
    kind: u8,
    count: f64,
    unknown: bool,
    /// Width, height and length, summed.
    size: [f64; 3],
}

struct Look {
    /// The oldest report so far, and its time.
    first: Track,
    since: f64,
    open: bool,
    classes: Vec<Class>,
    /// Whether `first` faces the other way than the current report.
    flipped: bool,
    /// Reports facing the current way, less those facing the other.
    ahead: i32,
    family: Option<Shape>,
    parked: bool,
    axis: (f32, f32),
    reverse: bool,
    recent_class: bool,
    /// A more specific passenger vehicle than class 1, and how many
    /// independent samples at this position agreed on it.
    body: Option<(u8, usize)>,
}

impl Look {
    fn new(t: &Track, time: f64, open: bool) -> Self {
        let body = shape(t);
        let mut look = Self {
            first: *t, since: time, open, classes: Vec::with_capacity(2), flipped: false, ahead: 0,
            family: (body != Shape::Block).then_some(body),
            parked: body.vehicle().is_some() || body == Shape::Block,
            axis: t.yaw.sin_cos(),
            reverse: false, recent_class: body != Shape::Block, body: None,
        };
        look.add(t, time, body);
        look
    }

    /// Compare in the current car frame. Unknown is compatible with one
    /// family, never a way to carry a vehicle vote across to a pedestrian.
    fn follow(&mut self, t: &Track, time: f64, anchor: &Track, transform: Option<Projection>, vote: bool) {
        let mut t = *t;
        if let Some(r) = transform {
            let (x, y, yaw) = r.project(&t);
            (t.x, t.y, t.yaw) = (x as f32, y as f32, yaw as f32);
        }
        let kind = shape(&t);
        if kind != Shape::Block {
            if self.family.is_some_and(|s| s != kind && (s.vehicle().is_none() || kind.vehicle().is_none())) {
                self.open = false;
                return;
            }
            self.family = Some(kind);
        }
        let dt = self.since - time;
        let jump = f64::from((t.x - self.first.x).hypot(t.y - self.first.y));
        // Within the same pose plane a recycled ID must also be reachable.
        if dt > GAP || jump > 2. + 70. * dt {
            self.open = false;
            return;
        }
        // A noisy parked box wanders as it comes into view. Keep the
        // oldest unambiguous front on its axis until the centre has
        // progressed at least half a vehicle length along that axis.
        if self.parked {
            let (s, c) = self.axis;
            let (dx, dy) = (t.x - anchor.x, t.y - anchor.y);
            let along = (dx * c - dy * s).abs();
            let across = (dy * c + dx * s).abs();
            self.parked = transform.is_some() && along < (anchor.length * 0.5).clamp(2., 4.) && across < 2.;
            if self.parked && kind.vehicle().is_some() {
                let front = (t.yaw - anchor.yaw).cos();
                if front.abs() > 0.7 { self.reverse = front < 0.; }
                // A minivan can spend the entire voting window labelled
                // simply "passenger car". Only keep a specific silhouette
                // for the same size, orientation and place. Never borrow a
                // service vehicle's livery or any of a past report's flags.
                // Still consult that history when the specific label
                // returns. The short vote will still say "car" for a while.
                if passenger_body(t.kind) && (anchor.kind == 1 || anchor.kind == t.kind) && front.abs() > 0.9
                    && (anchor.width - t.width).abs() < 0.15 && (anchor.height - t.height).abs() < 0.15
                    && (anchor.length - t.length).abs() < 0.25
                {
                    let (class, count) = self.body.get_or_insert((t.kind, 0));
                    if t.kind == *class { *count += 1; }
                }
            }
        }
        if vote {
            self.add(&t, time, kind);
        } else {
            self.open = self.parked;
            (self.first, self.since) = (t, time);
        }
    }

    fn add(&mut self, t: &Track, time: f64, kind: Shape) {
        self.flipped ^= (t.yaw - self.first.yaw).cos() < 0.;
        self.ahead += if self.flipped { -1 } else { 1 };
        (self.first, self.since) = (*t, time);
        let size = [t.width, t.height, t.length].map(f64::from);
        let unknown = kind == Shape::Block;
        match self.classes.iter_mut().find(|c| c.kind == t.kind && c.unknown == unknown) {
            Some(c) => {
                c.count += 1.;
                c.size.iter_mut().zip(size).for_each(|(a, b)| *a += b);
            }
            None => self.classes.push(Class { kind: t.kind, count: 1., unknown, size }),
        }
    }

    /// `shown` with the usual class of the window and its mean size. The
    /// current class wins a tie.
    fn dress(&self, shown: &Track) -> Track {
        // Unknown is an abstention. Expire positive evidence promptly
        // when only unknown boxes have arrived for a while.
        let c = self.classes.iter().rev().filter(|c| c.unknown != self.recent_class)
            .max_by(|a, b| a.count.total_cmp(&b.count)).expect("holds the current report");
        let [width, height, length] = c.size.map(|v| (v / c.count) as f32);
        let mut t = Track { kind: c.kind, width, height, length, ..*shown };
        if t.kind == 1 {
            if let Some((kind, 4..)) = self.body { t.kind = kind; }
        }
        let turn = if self.parked { self.reverse } else { self.ahead < 0 };
        if turn && shape(&t) != Shape::Pedestrian {
            t.yaw = angle(f64::from(t.yaw) + std::f64::consts::PI) as f32;
        }
        t
    }
}

/// Settles `shown`, the tracks of packet `i` in their order.
pub(super) fn settle<'a, P: Pose>(stream: &Lists<Track>, route: &[P], i: usize, shown: Cow<'a, [Track]>) -> Cow<'a, [Track]> {
    if shown.is_empty() || i == 0 { return shown; }
    let (now, current) = (stream.time(i), stream.items(i));
    let ids = Unique::new(current);
    let mut looks: Vec<Look> = current.iter().map(|t| Look::new(t, now, ids.get(t.id).is_some())).collect();
    let origin = interpolate(route, now);
    let mut newer = now;
    for j in (0..i).rev().filter(|j| j.is_multiple_of(STEP)) {
        let time = stream.time(j);
        let vote = now - time <= WINDOW;
        // Cover a short stop even without a replay index. Continuity
        // carries the axis through longer stops and gaps.
        if !vote && (time * 6.).floor() == (newer * 6.).floor() { continue; }
        if now - time > PARKED || newer - time > GAP
            || crosses_pose_gap(route, route_index(route, time), route_index(route, newer)) { break; }
        let transform = origin.zip(interpolate(route, time)).map(|(to, from)| Projection::from(relative(Some(&from), Some(&to))));
        let frame = Unique::new(stream.items(j));
        let mut open = false;
        for (look, anchor) in looks.iter_mut().zip(current).filter(|(l, _)| l.open) {
            if !vote && (!look.parked || (now - time > 2. * WINDOW && anchor.kind != 1 && !passenger_body(anchor.kind))) {
                look.open = false;
                continue;
            }
            if let Some(t) = frame.get(anchor.id) {
                look.follow(t, time, anchor, transform, vote);
                if look.open && now - time < 0.35 && shape(t) != Shape::Block { look.recent_class = true; }
            } else if look.since - time >= GAP || frame.duplicate(anchor.id) {
                look.open = false;
            }
            open |= look.open;
        }
        if !open { break; }
        newer = time;
    }
    Cow::Owned(shown.iter().zip(&looks).map(|(shown, look)| look.dress(shown)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::velocity::test_track;
    use std::f32::consts::PI;

    const PACKET: f64 = 0.02;

    fn last(frames: Vec<Vec<Track>>) -> Vec<Track> {
        let mut s = Lists::default();
        let n = frames.len();
        for (i, frame) in frames.into_iter().enumerate() {
            for t in frame { s.stage(t).unwrap(); }
            s.commit(i as f64 * PACKET, ());
        }
        let shown = Cow::Owned(s.items(n - 1).to_vec());
        settle::<crate::analysis::route::Fix>(&s, &[], n - 1, shown).into_owned()
    }

    fn turned(a: f32, b: f32) -> f32 {
        (a - b).cos().clamp(-1., 1.).acos()
    }

    #[test]
    fn a_brief_change_of_class_size_or_direction_does_not_show() {
        let car = test_track(3, 1, 12., 3., 0.1);
        let odd = Track { kind: 8, height: 2.4, width: 2.4, yaw: car.yaw + PI, x: 12.1, ..car };
        let frames = |odds: usize| (0..80).map(|i| vec![if i + odds >= 80 { odd } else { car }]).collect();
        let t = last(frames(10))[0];
        assert_eq!((t.kind, t.width, t.height, t.x), (car.kind, car.width, car.height, odd.x));
        assert!(turned(t.yaw, car.yaw) < 1e-3);
        // It shows once most of the window agrees.
        let t = last(frames(50))[0];
        assert_eq!(t.kind, 8);
        assert!(turned(t.yaw, odd.yaw) < 1e-3);
    }

    #[test]
    fn a_stationary_van_keeps_its_shape_through_a_generic_passenger_car_label() {
        use crate::analysis::pose::test_pose;
        let van = test_track(4, 8, 17., -5., 1.57);
        let last = |shift: f32, length, gap, resume| {
            let mut stream = Lists::default();
            let mut route = vec![];
            for i in 0..=300 {
                let t = i as f64 * PACKET;
                let mut car = Track { x: van.x - 2. * t as f32, ..van };
                if i > 60 {
                    if i < resume { car.kind = 1; }
                    car.x += shift;
                    car.length = length;
                    car.alert.lead = true;
                }
                stream.stage(car).unwrap();
                stream.commit(t, ());
                route.push(test_pose(t, 2. * t, 0., 0., gap && i == 150));
            }
            settle(&stream, &route, 300, Cow::Borrowed(stream.items(300)))[0]
        };
        let shown = last(0., 4.8, false, 301);
        assert_eq!((shown.kind, shown.id, shown.x, shown.alert.lead), (8, 4, 5., true));
        for resume in [260, 295, 300, 301] {
            assert_eq!(last(0., 4.8, false, resume).kind, 8);
        }
        for resume in [300, 301] {
            assert_eq!(last(3., 4.8, false, resume).kind, 1);
            assert_eq!(last(0., 4.1, false, resume).kind, 1);
            assert_eq!(last(0., 4.8, true, resume).kind, 1);
        }
    }

    #[test]
    fn an_unknown_box_cannot_bridge_a_change_of_road_user() {
        let car = test_track(3, 1, 12., 3., 0.);
        let unknown = Track { kind: 0, ..car };
        let walker = Track { kind: 7, width: 0.6, length: 0.5, ..car };
        let mut frames = vec![vec![car]; 51];
        frames.extend(vec![vec![unknown]; 6]);
        assert_eq!(shape(&last(frames.clone())[0]), Shape::Sedan);
        frames.push(vec![walker]);
        assert_eq!(shape(&last(frames)[0]), Shape::Pedestrian);
    }

    #[test]
    fn a_box_at_a_size_limit_keeps_one_model() {
        let truck = |i: usize| Track { width: 2.5, length: 7., height: if i.is_multiple_of(2) { 2.68 } else { 2.75 }, ..test_track(3, 1, 20., 3., 0.) };
        let shapes: Vec<_> = [39, 40].map(|n| shape(&last((0..n).map(|i| vec![truck(i)]).collect())[0])).into();
        assert_eq!(shapes[0], shapes[1]);
        assert_ne!(shape(&truck(0)), shape(&truck(1)));
    }

    #[test]
    fn a_reused_id_or_a_duplicate_does_not_inherit_a_look() {
        let truck = Track { width: 2.6, height: 3.4, length: 9., vx: 0., ..test_track(3, 4, 40., 3., 0.) };
        let car = Track { vx: 0., ..test_track(3, 1, 12., -3., 1.) };
        let mut frames: Vec<_> = (0..40).map(|_| vec![truck]).collect();
        frames.push(vec![car]);
        assert_eq!(last(frames.clone()), vec![car]);
        frames.push(vec![car, truck]);
        assert_eq!(last(frames), vec![car, truck]);
    }
}
