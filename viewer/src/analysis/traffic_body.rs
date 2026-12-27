//! What each track is drawn as.
use crate::log::model::{Indicator, Lists, Track};

/// Mesh pools. Firmware classes (`ape::OBJECTS`) without a mesh borrow the
/// nearest proxy; small boxes never become cars (a scaled-down sedan reads
/// as a car).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Shape {
    Sedan = 0,
    Suv = 1,
    Pickup = 2,
    SmallTruck = 3,
    LargeTruck = 4,
    Pedestrian = 5,
    Bicycle = 6,
    Motorcycle = 7,
    /// A plain box.
    Block = 8,
    Minivan = 9,
    Bus = 10,
    Animal = 11,
}

impl Shape {
    /// Everything drawn from a vehicle model, in the order of the pools.
    pub const VEHICLES: [Shape; 7] =
        [Shape::Sedan, Shape::Suv, Shape::Pickup, Shape::SmallTruck, Shape::LargeTruck, Shape::Minivan, Shape::Bus];

    /// Index into [`Shape::VEHICLES`].
    pub fn vehicle(self) -> Option<usize> {
        Shape::VEHICLES.iter().position(|&s| s == self)
    }
}

/// Small templates sometimes arrive with a much larger vehicle's box.
/// Keep measured dimensions unless the discrepancy is unambiguous.
pub fn model_box(t: &Track) -> Track {
    let (width, height, length) = match shape(t) {
        Shape::Motorcycle => (0.85, 1.6, 2.1),
        Shape::Bicycle => (0.8, 1.72, 1.9),
        Shape::Pedestrian => (0.65, 1.75, 0.65),
        Shape::Animal => (0.32, 0.88, 1.14),
        _ => return *t,
    };
    if t.length > 1.65 * length && t.width > 1.65 * width {
        Track { width, height, length, ..*t }
    } else {
        *t
    }
}

const LARGE: [u8; 7] = [4, 13, 22, 23, 24, 25, 26];
const WALKERS: [u8; 4] = [7, 29, 30, 31];

/// Some tracks change size before the firmware changes their class: keep
/// truck-sized boxes out of both sedan pools, even during that transition.
pub fn shape(t: &Track) -> Shape {
    let (k, w, h, l) = (t.kind, t.width, t.height, t.length);
    if k == 0 || k == 20 || k >= 32 {
        Shape::Block
    } else if k == 19 {
        Shape::Animal
    } else if matches!(k, 9 | 12) {
        Shape::Bus
    } else if k == 8 {
        Shape::Minivan
    } else if k == 6 {
        Shape::Bicycle
    } else if k == 5 || (k == 28 && l >= 1.4) {
        Shape::Motorcycle
    } else if WALKERS.contains(&k) || k == 28 {
        Shape::Pedestrian
    } else if LARGE.contains(&k) || (w >= 2.4 && h >= 2.7 && l >= 6.5) {
        Shape::LargeTruck
    } else if l < 2.6 && w < 1.4 {
        Shape::Block
    } else if k == 2 || k == 10 || (w >= 2.2 && h >= 2.2) {
        Shape::SmallTruck
    } else if k == 3 {
        Shape::Pickup
    } else if k == 17 || k == 18 || h >= 1.85 {
        Shape::Suv
    } else {
        Shape::Sedan
    }
}

/// Estimated longitudinal gap, in metres. A packet's closest-in-path
/// index can point to a car parked across a driveway or in the next lane.
/// Only the part of a forward-facing rear bumper directly ahead of our
/// nose can describe headway. Leave the reported index and alerts intact.
pub fn following_gap(t: &Track) -> Option<f64> {
    if matches!(shape(t), Shape::Block | Shape::Pedestrian | Shape::Animal) { return None; }
    let [half, _, nose] = super::barriers::evidence::BODY;
    let (s, c) = t.yaw.sin_cos();
    if c < std::f32::consts::FRAC_1_SQRT_2 || t.length <= 0. || t.width <= 0. { return None; }
    // Yaw is clockwise. Clip the other car's rear edge against our sides
    // before taking its nearest corner.
    let rear = t.y + 0.5 * t.length * s;
    let a = (-0.5 * t.width).max((-half - rear) / c);
    let b = (0.5 * t.width).min((half - rear) / c);
    let gap = t.x - 0.5 * t.length * c + (a * s).min(b * s) - nose;
    (a < b && gap > 0.).then_some(f64::from(gap))
}

/// A reconstructed body has no live wheel or lamp state of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Reported,
    Stationary,
    /// Between two reports (continuity.rs).
    Bridged,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    pub track: Track,
    pub source: Source,
    /// The ID that picks the paint.
    pub look: u16,
    /// How far a replay has faded it in, 0..1 (continuity.rs).
    pub presence: f32,
}

impl Body {
    pub fn new(track: Track, source: Source, look: u16) -> Self {
        Self { track, source, look, presence: 1. }
    }
}

/// Reconstructed silhouettes are display-only. A recycled ID still belongs
/// to its live report. Retain the
/// original paint independently of the unused slot chosen for this frame.
pub(super) fn add_reconstruction(bodies: &mut Vec<Body>, mut body: Body) {
    let free = |id| bodies.iter().all(|b| b.track.id != id);
    if !free(body.track.id) {
        let Some(id) = (0..=u16::MAX).rev().find(|&id| free(id)) else { return };
        body.track.id = id;
    }
    bodies.push(body);
}

/// One body per reported track: none is merged or left out, however they overlap.
pub fn traffic_bodies(tracks: &[Track]) -> Vec<Body> {
    tracks.iter().map(|&track| Body::new(track, Source::Reported, track.id)).collect()
}

/// Share of `a`'s footprint inside `b`'s.
pub(super) fn covered(a: &Track, b: &Track) -> f32 {
    const N: usize = 6;
    let along = |i: usize| (i as f32 + 0.5) / N as f32 - 0.5;
    let ((s, c), (bs, bc)) = (a.yaw.sin_cos(), b.yaw.sin_cos());
    let hits = (0..N * N).filter(|i| {
        let (u, v) = (along(i / N) * a.length, along(i % N) * a.width);
        // Track yaw is clockwise.
        let (x, y) = (a.x + u * c + v * s - b.x, a.y - u * s + v * c - b.y);
        (x * bc - y * bs).abs() < b.length / 2. && (x * bs + y * bc).abs() < b.width / 2.
    });
    hits.count() as f32 / (N * N) as f32
}

/// Wheel rotation (radians about the axle) after rolling `meters`, for a
/// wheel of `radius` in a model scaled by `scale_y`.
pub fn wheel_spin(meters: f64, radius: f64, scale_y: f64) -> f64 {
    -meters / (radius * scale_y)
}

/// Whether the indicator lamp on `side` (left or right) is lit.
pub fn lamp_lit(direction: Option<Indicator>, side: Indicator) -> bool {
    direction == Some(Indicator::Both) || direction == Some(side)
}

/// Sparse index of reported turn-signal activations. The track packet
/// still decides whether a lamp is on. This only provides blink origins
/// and seek targets, including while the recording is growing.
#[derive(Default)]
pub struct TrafficTurns {
    packets: usize,
    starts: Vec<(f64, u16, Indicator)>,
}

impl TrafficTurns {
    pub fn extend(&mut self, tracks: &Lists<Track>) {
        for i in self.packets..tracks.len() {
            let time = tracks.time(i);
            let prior = if i > 0 && time - tracks.time(i - 1) < 0.5 { tracks.items(i - 1) } else { &[] };
            for t in tracks.items(i) {
                let Some(direction) = t.indicator else { continue };
                if !prior.iter().any(|p| p.id == t.id && p.indicator == t.indicator) {
                    self.starts.push((time, t.id, direction));
                }
            }
        }
        self.packets = tracks.len();
    }

    /// The same packet occurs in both live windows. Preserve only the
    /// matching activation times, without retaining the previous history.
    #[cfg(any(test, target_arch = "wasm32", feature = "native"))]
    pub(crate) fn inherit(&mut self, tracks: &Lists<Track>, old: &Self) {
        if tracks.is_empty() {
            return;
        }
        self.extend(tracks);
        let first = tracks.time(0);
        let n = self.starts.partition_point(|s| s.0 == first);
        for (time, id, direction) in &mut self.starts[..n] {
            *time -= old.elapsed(first, *id, *direction);
        }
        self.starts[..n].sort_by(|a, b| a.0.total_cmp(&b.0));
    }

    pub fn elapsed(&self, time: f64, id: u16, direction: Indicator) -> f64 {
        let end = self.starts.partition_point(|s| s.0 <= time);
        self.starts[..end].iter().rev().find(|s| s.1 == id && s.2 == direction).map_or(0., |s| time - s.0)
    }

    pub fn adjacent(&self, time: f64) -> [Option<f64>; 2] {
        let prev = self.starts.partition_point(|s| s.0 < time).checked_sub(1);
        let next = self.starts.partition_point(|s| s.0 <= time);
        [prev.map(|i| self.starts[i].0), self.starts.get(next).map(|s| s.0)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::velocity::test_track;

    /// `at` = x, y, yaw; `size` = width, height, length.
    fn boxed(id: u16, kind: u8, at: [f32; 3], size: [f32; 3]) -> Track {
        Track { width: size[0], height: size[1], length: size[2], ..test_track(id, kind, at[0], at[1], at[2]) }
    }

    #[test]
    fn headway_requires_a_rear_bumper_ahead_of_us() {
        let lead = boxed(1, 1, [16., 0., 0.], [2., 1.6, 4.4]);
        assert_eq!(following_gap(&lead), Some(10.));
        for other in [
            Track { y: 3., ..lead },
            Track { x: 2., ..lead },
            Track { yaw: std::f32::consts::PI, ..lead },
            Track { kind: 7, ..lead },
            Track { y: -2., yaw: std::f32::consts::FRAC_PI_2, ..lead },
        ] {
            assert_eq!(following_gap(&other), None);
        }
        // A slanted rear face. The closest corner lies outside the car's
        // width. Only the last 25 cm of the bumper lie in front of us.
        let angled = Track { yaw: 0.6_f32.asin(), y: -2.92, ..lead };
        assert!((following_gap(&angled).unwrap() - 10.8525).abs() < 0.001);
        assert_eq!(following_gap(&angled), following_gap(&Track { yaw: -angled.yaw, y: -angled.y, ..angled }));
    }

    #[test]
    fn keeps_truck_sized_detections_out_of_the_sedan_pool_during_a_delayed_ape_class_change() {
        let car = boxed(11, 1, [0.0, 0.0, 0.0], [1.9, 1.55, 4.7]);
        assert_eq!(shape(&car), Shape::Sedan);
        assert_eq!(shape(&Track { width: 2.37, height: 2.44, ..car }), Shape::SmallTruck);
        assert_eq!(shape(&Track { width: 2.68, height: 3.25, length: 8.55, ..car }), Shape::LargeTruck);
    }

    #[test]
    fn draws_two_wheelers_and_other_small_boxes_as_riders_or_blocks_never_as_a_shrunken_car() {
        let bike = boxed(5, 6, [0.0, 0.0, 0.0], [0.8, 1.7, 1.75]);
        assert_eq!(shape(&bike), Shape::Bicycle);
        assert_eq!(shape(&Track { kind: 19, ..bike }), Shape::Animal);
        assert_eq!(shape(&Track { kind: 8, length: 5., ..bike }), Shape::Minivan);
        assert_eq!(shape(&Track { kind: 5, width: 0.84, height: 1.68, length: 2.0, ..bike }), Shape::Motorcycle);
        assert_eq!(shape(&Track { kind: 28, length: 1.6, ..bike }), Shape::Motorcycle);
        for kind in [7, 28, 29, 30, 31] {
            assert_eq!(shape(&Track { kind, length: 0.6, ..bike }), Shape::Pedestrian);
        }
        for kind in [0, 1, 20, 21, 255] {
            assert_eq!(shape(&Track { kind, ..bike }), Shape::Block);
        }
        assert_eq!(shape(&Track { kind: 0, width: 2.7, height: 3.1, length: 11.0, ..bike }), Shape::Block);
        assert_eq!(shape(&Track { kind: 9, width: 2.3, height: 2.6, length: 6.0, ..bike }), Shape::Bus);
    }

    #[test]
    fn every_report_is_drawn_however_they_overlap() {
        let car = boxed(9, 1, [12., 3., 0.4], [1.9, 1.5, 4.8]);
        let tracks = [car, Track { id: 3, ..car }, boxed(4, 7, [12.5, 2.8, 0.], [0.6, 1.7, 0.5])];
        assert_eq!(traffic_bodies(&tracks).iter().map(|b| b.track.id).collect::<Vec<_>>(), [9, 3, 4]);
    }

    #[test]
    fn traffic_indicators_restart_independently_after_changes_and_gaps() {
        use Indicator::{Both, Left, Right};
        let car = |id, direction| Track {
            indicator: Some(direction), ..boxed(id, 1, [10., 0., 0.], [2., 1.5, 4.])
        };
        let mut tracks = Lists::default();
        let mut turns = TrafficTurns::default();
        for (t, packet) in [
            (0., vec![car(1, Left)]),
            (0.25, vec![car(1, Left), car(2, Right)]),
            (0.50, vec![car(1, Left), car(2, Both)]),
            (0.75, vec![]),
            (1., vec![car(1, Left), car(2, Both)]),
            (1.5, vec![car(1, Left)]),
        ] {
            for track in packet { tracks.stage(track).unwrap(); }
            tracks.commit(t, ());
            turns.extend(&tracks);
        }
        assert_eq!(turns.elapsed(0.50, 1, Left), 0.5);
        assert_eq!(turns.elapsed(0.50, 2, Both), 0.);
        assert_eq!(turns.elapsed(1.125, 1, Left), 0.125);
        assert_eq!(turns.elapsed(1.5, 1, Left), 0.);
        assert_eq!(turns.adjacent(0.), [None, Some(0.25)]);
        assert_eq!(turns.adjacent(1.), [Some(0.5), Some(1.5)]);
        assert_eq!(turns.adjacent(1.5), [Some(1.), None]);
    }

    #[test]
    fn spins_wheels_backwards_and_lights_the_indicated_side() {
        assert!(wheel_spin(1.0, 0.365, 1.0) < 0.0);
        assert!(lamp_lit(Some(Indicator::Both), Indicator::Left) && !lamp_lit(Some(Indicator::Right), Indicator::Left));
        assert_eq!(Shape::Bus.vehicle(), Some(6));
        assert!(Shape::Block.vehicle().is_none());
    }
}
