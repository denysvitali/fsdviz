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
    /// The GLB measurements, for the five vehicle meshes.
    pub fn profile(self) -> Option<&'static Profile> {
        PROFILES.get(self as usize)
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

/// A reconstructed body has no live wheel or lamp state of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Reported,
    Joined(u16),
    Stationary,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    pub track: Track,
    pub source: Source,
}

/// APE can split a long truck across two aligned, physically overlapping
/// boxes. Only the rendered silhouette is combined: both IDs stay
/// pickable, and inspection and motion estimation use the raw tracks.
/// `inspect` (a track is selected) leaves every track separate.
pub fn traffic_bodies(tracks: &[Track], inspect: bool) -> Vec<Body> {
    let plain = || tracks.iter().map(|&track| Body { track, source: Source::Reported }).collect();
    if inspect {
        return plain();
    }
    let trucks: Vec<usize> = (0..tracks.len())
        .filter(|&i| {
            let t = &tracks[i];
            shape(t) == Shape::LargeTruck && t.indicator.is_none() && !t.alert.lead && t.alert.headway == 0 && !matches!(t.alert.state, 4 | 7)
                && t.width >= 2.3 && t.height >= 2.5 && t.length >= 5.6
        })
        .collect();
    if trucks.len() < 2 {
        return plain();
    }
    // Per track: None untouched, Some(None) dropped (a rear), Some(Some(b)) joined.
    let mut joined: Vec<Option<Option<Body>>> = vec![None; tracks.len()];
    for &fi in &trucks {
        let front = &tracks[fi];
        if front.kind != 4 || joined[fi].is_some() {
            continue;
        }
        let (fyaw, (s, c)) = (front.yaw as f64, (front.yaw as f64).sin_cos());
        for &ri in &trucks {
            let rear = &tracks[ri];
            if ri == fi || joined[ri].is_some() || (fyaw - rear.yaw as f64).cos() < 0.99 {
                continue;
            }
            let (fl, rl) = (front.length as f64, rear.length as f64);
            let (dx, dy) = (front.x as f64 - rear.x as f64, front.y as f64 - rear.y as f64);
            let along = dx * c - dy * s;
            let cross = dx * s + dy * c;
            let overlap = (fl + rl) / 2.0 - along;
            if cross.abs() > 0.5 * front.width.min(rear.width) as f64 || along < (fl - rl).abs() / 2.0 || overlap < 0.9 {
                continue;
            }
            let offset = (fl - rl) / 4.0;
            let track = Track {
                x: ((front.x as f64 + rear.x as f64) / 2.0 + c * offset) as f32,
                y: ((front.y as f64 + rear.y as f64) / 2.0 - s * offset) as f32,
                width: front.width.max(rear.width),
                height: front.height.max(rear.height),
                length: (fl + rl - overlap) as f32,
                ..*front
            };
            joined[fi] = Some(Some(Body { track, source: Source::Joined(rear.id) }));
            joined[ri] = Some(None);
            break;
        }
    }
    tracks
        .iter()
        .zip(joined)
        .filter_map(|(&track, j)| match j {
            None => Some(Body { track, source: Source::Reported }),
            Some(b) => b,
        })
        .collect()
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

/// Measurements of a bundled vehicle GLB in metres; Z increases toward the
/// rear. Cabin limits keep paint on the hood, trunk, pickup bed and trailer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Profile {
    pub name: &'static str,
    pub axles: &'static [f32],
    pub radius: f32,
    pub sill: f32,
    pub roof: f32,
    pub front: f32,
    pub rear: f32,
    pub lamps: [f32; 2],
}

/// Indexed by [`Shape`] (sedan to large truck).
pub const PROFILES: [Profile; 5] = [
    Profile { name: "carmidsize", axles: &[-1.576, 1.412], radius: 0.365, sill: 0.99, roof: 1.435, front: -1.18, rear: 1.86, lamps: [0.66, 0.89] },
    Profile { name: "suv", axles: &[-1.536, 1.34], radius: 0.397, sill: 1.17, roof: 1.7, front: -1.47, rear: 2.4, lamps: [0.88, 1.04] },
    Profile { name: "pickuptruck", axles: &[-1.816, 1.683], radius: 0.397, sill: 1.3, roof: 1.8, front: -1.56, rear: 0.7, lamps: [1.02, 1.03] },
    Profile { name: "smalltruck", axles: &[-1.795, 1.632], radius: 0.354, sill: 1.23, roof: 2.02, front: -2.05, rear: 0.01, lamps: [0.82, 1.15] },
    Profile {
        name: "largetruck",
        axles: &[-5.906, -1.843, -0.692, 5.095, 6.246],
        radius: 0.482,
        sill: 1.87,
        roof: 2.66,
        front: -5.89,
        rear: -4.28,
        lamps: [0.91, 0.79],
    },
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::velocity::test_track;

    /// `at` = x, y, yaw; `size` = width, height, length.
    fn boxed(id: u16, kind: u8, at: [f32; 3], size: [f32; 3]) -> Track {
        Track { width: size[0], height: size[1], length: size[2], ..test_track(id, kind, at[0], at[1], at[2]) }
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
    fn joins_overlapping_truck_sections_only_for_display_and_preserves_separate_adjacent_tracks() {
        // A track at a junction still reports passenger car.
        let front = boxed(24, 4, [18.93, 8.11, -2.02], [2.77, 3.52, 9.27]);
        let rear = boxed(11, 1, [21.57, 4.21, -2.01], [2.68, 3.25, 8.55]);
        let raw = [rear, front];
        assert_eq!(traffic_bodies(&raw, true).len(), 2);
        let bodies = traffic_bodies(&raw, false);
        assert_eq!(bodies.len(), 1);
        assert_eq!((bodies[0].track.id, bodies[0].source, bodies[0].track.kind), (24, Source::Joined(11), 4));
        assert!((bodies[0].track.length - 13.57).abs() < 0.05);
        for change in [
            Track { x: 25.0, ..rear },
            Track { yaw: 1.0, ..rear },
            Track { y: -4.0, ..rear },
            Track { indicator: Some(Indicator::Right), ..rear },
        ] {
            assert_eq!(traffic_bodies(&[front, change], false).len(), 2);
        }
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
        assert_eq!(Shape::LargeTruck.profile().unwrap().axles.len(), 5);
        assert!(Shape::Block.profile().is_none());
    }
}
