//! Zebras of the map on the driven road. A scan taken at speed often misses
//! a crossing, and a blob in a single scan can be anything: the map settles
//! both. Where the car saw one, that is its exact place.
use super::kerb::{cell, Widths};
use super::streets::Mapped;
use super::{all_poses, to_plane, to_scene, Band, Place, Span, Track, BAND};
use crate::analysis::crossings::{Stripe, Zebra};
use crate::analysis::pose::{drive_poses, with_poses, PoseSample};
use crate::analysis::route::Pose;
use crate::log::model::Log;
use crate::render::layers::street_map::walks::Side;
use crate::scenery::snap::Nudge;

/// A seen crossing this close along the road is the mapped one, metres.
pub(super) const SAME: f64 = 9.0;
/// The same zebra from two tiles or two bands.
const TWICE: f64 = 4.0;
/// How long its bars usually are.
const LONG: f64 = 3.0;
/// The road is wider than mapped by this much at most.
const WIDER: f64 = 2.0;

/// Two reports this far apart along the road are one crossing seen twice: the
/// bars of two real ones would nearly touch. Nearer they cover each other.
const TWO: std::ops::Range<f64> = 2.5..7.0;

/// A crossing on our path as one scan has it.
#[derive(Clone, Copy)]
pub(super) struct Seen {
    /// Metres driven.
    pub at: f64,
    /// By the lines along its ends, not by the mask alone.
    pub framed: bool,
    /// Metres from where it was scanned.
    pub off: f64,
}

/// Whether `other` is a better report of the crossing `own` tells of.
pub(super) fn rivals(other: &Seen, own: &Seen) -> bool {
    TWO.contains(&(other.at - own.at).abs()) && if other.framed == own.framed { other.off < own.off } else { other.framed }
}

/// What the map knows about the road of a recording.
#[derive(Clone, Copy)]
pub struct Map<'a> {
    /// Changes with the map and its place.
    pub version: u64,
    /// The user's own correction of that place.
    pub by_hand: Nudge,
    /// The zebras around a pose of the recording, in its scene.
    pub zebras: &'a dyn Fn(&PoseSample) -> Vec<Zebra>,
    /// The streets there, None while they aren't known.
    pub streets: &'a dyn Fn(&PoseSample) -> Option<Mapped>,
    /// Changes when `sides` can tell more.
    pub known: u64,
    /// The sides of the street it drove along at a pose, None until known.
    pub sides: &'a dyn Fn(&PoseSample) -> Option<[Side; 2]>,
    /// Fast rendering does without the street details, which know better.
    pub guess: bool,
}

impl Map<'_> {
    pub const NONE: Map<'static> = Map {
        version: 0, by_hand: Nudge { right: 0., forward: 0., yaw: 0. }, zebras: &|_| vec![], streets: &|_| None,
        known: 0, sides: &|_| None, guess: false,
    };
}

/// The zebras on our road by the band they lie in, in the pose plane. Each
/// is where the map lay as the car came past, whatever the playhead.
#[derive(Default)]
pub(super) struct Zebras {
    version: u64,
    bands: Vec<(i64, Vec<Zebra>)>,
}

impl Zebras {
    /// Forgets what another map said. True if it did.
    pub fn renew(&mut self, map: &Map) -> bool {
        let new = self.version != map.version;
        if new { *self = Self { version: map.version, bands: vec![] }; }
        new
    }

    /// Finds those in `wanted` bands.
    pub fn find(&mut self, log: &Log, span: Span, wanted: std::ops::RangeInclusive<i64>, map: &Map) {
        self.bands.retain(|b| wanted.contains(&b.0));
        for k in wanted {
            if self.bands.iter().any(|b| b.0 == k) { continue; }
            let start = k as f64 * BAND;
            let (middle, track) = all_poses!(log, route => {
                let run = &route[span.first..=span.last];
                let i = run.partition_point(|p| p.meters() < start + 0.5 * BAND).min(run.len() - 1);
                (PoseSample::of(&run[i]), Track::around(run, start + 0.5 * BAND, BAND))
            });
            let mut found: Vec<Zebra> = vec![];
            for z in (map.zebras)(&middle) {
                let at = to_plane(&middle, z.at);
                let ahead = to_plane(&middle, [z.at[0] + z.along[0], z.at[1] + z.along[1]]);
                let own = track.locate(at);
                let along = own.unit();
                let ours = (along[0] * (ahead[0] - at[0]) + along[1] * (ahead[1] - at[1])).abs() > 0.8 && own.off < z.half + 1.;
                // Neighbours place one on their border centimetres apart.
                if !ours || !(-0.5..BAND + 0.5).contains(&(own.at - start)) { continue; }
                let twice = |o: &Zebra| (o.at[0] - at[0]).hypot(o.at[1] - at[1]) < TWICE;
                if !found.iter().chain(self.near(k)).any(twice) { found.push(Zebra { at, along, half: z.half }); }
            }
            self.bands.push((k, found));
        }
    }

    /// Those that can matter to band `index`.
    pub fn near(&self, index: i64) -> impl Iterator<Item = &Zebra> {
        self.bands.iter().filter(move |b| (b.0 - index).abs() <= 2).flat_map(|b| &b.1)
    }
}

/// Whether two maps agree but for a few centimetres.
pub(super) fn agree(a: &[Zebra], b: &[Zebra]) -> bool {
    a.len() == b.len() && a.iter().all(|a| b.iter().any(|b| (a.at[0] - b.at[0]).hypot(a.at[1] - b.at[1]) < 0.2 && (a.half - b.half).abs() < 0.2))
}

impl Band {
    /// Metres driven where a crossing lies across our path.
    pub(super) fn crossed(&self, bars: &[Stripe]) -> Option<f64> {
        let (bar, place) = bars.iter().map(|b| (b, self.track.locate(to_plane(&self.origin, [b.x, b.z])))).min_by(|a, b| a.1.off.total_cmp(&b.1.off))?;
        let (a, b) = (to_plane(&self.origin, [0.; 2]), to_plane(&self.origin, [bar.c, bar.s]));
        let along = place.unit();
        (place.off < 3. && ((b[0] - a[0]) * along[0] + (b[1] - a[1]) * along[1]).abs() < 0.7).then_some(place.at)
    }

    /// Bars for a zebra no scan saw, as wide as the road is here: as `seen`
    /// and as `mapped`, 0 off the map.
    pub(super) fn zebra(&self, zebra: &Zebra, seen: [&Widths; 2], mapped: &Widths) -> Vec<Stripe> {
        let Place { off, at, right, .. } = self.track.locate(zebra.at);
        let beside = if right { off } else { -off };
        let cell = cell(self.index, at);
        let reach = |side: usize, own: f64| {
            // The zebra can be from a later map than the kerb.
            let own = cell.map(|c| mapped[c][side]).filter(|w| *w > 0.).unwrap_or(own);
            let paved = cell.map_or(0., |c| seen[0][c][side].max(seen[1][c][side]));
            own.max(paved.min(own + WIDER))
        };
        let (left, right) = (reach(0, zebra.half - beside), reach(1, zebra.half + beside));
        let [x, z] = to_scene(&self.origin, zebra.at);
        let ahead = to_scene(&self.origin, [zebra.at[0] + zebra.along[0], zebra.at[1] + zebra.along[1]]);
        // To the right of the way we went.
        let (c, s) = (z - ahead[1], ahead[0] - x);
        let count = (left + right - 0.5).max(2.) as i32;
        let middle = (right - left) / 2. - beside;
        (0..count).map(|k| {
            let u = middle + f64::from(k) - f64::from(count - 1) / 2.;
            Stripe { x: x + c * u, z: z + s * u, c, s, span: LONG }
        }).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::super::{course::Course, tests::{at, channels, drive, kerb}, Laid};
    use crate::render::layers::street_map::raster::Segment;
    use crate::scenery::details::Class;
    use super::*;
    use crate::analysis::road_paint::PaintRules;

    /// The road laid at `time` with `zebras` on the map.
    fn laid(log: &Log, time: f64, zebras: &[Zebra]) -> (Laid, PoseSample) {
        let pose = at(log, time);
        let place = |pose: &PoseSample| zebras.iter().map(|z| {
            let [a, b] = [0., 1.].map(|k| to_scene(pose, [z.at[0] + k * z.along[0], z.at[1] + k * z.along[1]]));
            Zebra { at: a, along: [b[0] - a[0], b[1] - a[1]], half: z.half }
        }).collect();
        let mut laid = Laid::default();
        // Tiles arrive once the road is laid.
        for map in [Map::NONE, Map { version: 1, zebras: &place, ..Map::NONE }] {
            while laid.step(log, &pose, PaintRules::default(), true, &map) == Some(true) {}
        }
        (laid, pose)
    }

    /// The bars drawn at `time` of 200 m eastwards with `zebras` on the
    /// map, by metres driven and left of the path. Lines of the street that
    /// reach into them are counted.
    fn bars(log: &Log, time: f64, zebras: &[Zebra]) -> (Vec<[i32; 2]>, usize) {
        let (laid, pose) = laid(log, time, zebras);
        let (origin, strokes, [bars, _]) = laid.paint(&pose).unwrap();
        let mut out: Vec<_> = bars.iter().map(|b| to_plane(&origin, [b.x, b.z]).map(|v| v.round() as i32)).collect();
        out.sort_unstable();
        let on = |p: [f64; 2]| zebras.iter().any(|z| (to_plane(&origin, p)[0] - z.at[0]).abs() < 1.4);
        (out, strokes.iter().filter(|s| s.alpha[0] > 0.5 && on(s.a) && on(s.b)).count())
    }

    /// Keeps the crosswalk mask of scans taken where `seen` says.
    fn only(log: &mut Log, seen: impl Fn(f64) -> bool) {
        let poses: Vec<_> = log.poses.iter().map(|p| p.meters()).collect();
        for (i, (time, scan)) in std::mem::take(&mut log.raster).iter().enumerate() {
            log.raster.push(time, crate::log::model::Scan { feature: scan.feature.filter(|_| seen(poses[i])), ..*scan });
        }
    }

    const ROAD: Zebra = Zebra { at: [84.4, 1.5], along: [-1., 0.], half: 3.6 };

    #[test]
    fn the_better_of_two_reports_of_a_crossing_counts() {
        let seen = |at, framed, off| Seen { at, framed, off };
        let (framed, mask) = (seen(100., true, 9.), seen(105., false, 2.));
        assert!(rivals(&framed, &mask) && !rivals(&mask, &framed));
        // Of two alike the one from nearby, and neither without another.
        assert!(rivals(&seen(105., true, 2.), &framed) && !rivals(&framed, &framed));
        // Another crossing further on.
        assert!(!rivals(&framed, &seen(110., false, 2.)));
    }

    #[test]
    fn a_zebra_no_scan_saw_is_drawn_once_across_the_road() {
        let log = drive();
        assert_eq!(bars(&log, 5., &[]).0, [[0; 2]; 0]);
        let wanted: Vec<_> = (-2..=4).map(|y| [84, y]).collect();
        for time in [3., 5., 7.5] {
            // Two tiles know it, a metre apart.
            let (drawn, lines) = bars(&log, time, &[ROAD, Zebra { at: [85.2, 1.5], ..ROAD }]);
            assert_eq!((drawn, lines), (wanted.clone(), 0), "{time}");
        }
        // On a street that parts from ours, and on a road beside it.
        let elsewhere = [Zebra { along: [0.7, 0.7], ..ROAD }, Zebra { at: [84.4, 9.], ..ROAD }];
        assert_eq!(bars(&log, 5., &elsewhere).0, [[0; 2]; 0]);
    }

    #[test]
    fn bars_that_fit_leave_the_kerb_alone_and_others_get_room() {
        let log = drive();
        let road = |zebras: &[Zebra]| {
            let ((laid, pose), mut road) = (laid(&log, 5., zebras), Course::default());
            while road.follow(&laid, &pose).unwrap() {}
            road
        };
        let (plain, crossed) = (road(&[]), road(&[Zebra { at: [84.4, 0.], half: 2.6, ..ROAD }]));
        for m in (0..40).map(|i| 75. + 0.5 * f64::from(i)) {
            assert_eq!(kerb(&crossed, m), kerb(&plain, m), "{m}");
        }
        // Bars up to 4.3 m to the left widen it there, with no gap between.
        let [left, right] = kerb(&road(&[ROAD]), 84.4);
        assert!((left - 5.).abs() < 0.1 && right == kerb(&plain, 84.4)[1], "{left} {right}");
    }

    /// A later map says our own road is wider, and so its zebra is.
    #[test]
    fn bars_fit_the_road_that_was_laid_before_them() {
        let log = drive();
        let pose = at(&log, 5.);
        let mut laid = Laid::default();
        for (version, half) in [(1, 3.2_f32), (2, 4.4)] {
            let [a, b] = [60., -60.].map(|z| glam::Vec2::new(0., z));
            let own = Segment { a, b, half, ends: [false; 2], structure: false, class: Class::Residential };
            let streets = |_: &PoseSample| Some(Mapped { roads: vec![own], ..Default::default() });
            let zebras = |pose: &PoseSample| {
                let [at, on] = [84.4, 83.4].map(|m| to_scene(pose, [m, 0.]));
                vec![Zebra { at, along: [on[0] - at[0], on[1] - at[1]], half: half.into() }]
            };
            let map = Map { version, zebras: &zebras, streets: &streets, ..Map::NONE };
            while laid.step(&log, &pose, PaintRules::default(), true, &map) == Some(true) {}
        }
        let mut road = Course::default();
        while road.follow(&laid, &pose).unwrap() {}
        for m in [pose.meters, 84.4, 100.] {
            assert!(kerb(&road, m).iter().all(|w| (w - 3.2).abs() < 0.1), "{m}: {:?}", kerb(&road, m));
        }
    }

    #[test]
    fn the_map_vouches_for_what_one_scan_saw_and_leaves_it_there() {
        // Bands are 12 m, their scans taken halfway: at 90 m, or at 102 m.
        for (from, to) in [(86., 94.), (98., 106.)] {
            let mut log = drive();
            channels(&mut log, |_| 2.5, 90.);
            only(&mut log, |m| (from..to).contains(&m));
            assert_eq!(bars(&log, 5., &[]).0, [[0; 2]; 0]);
            let (drawn, _) = bars(&log, 5., &[ROAD]);
            assert!((6..=8).contains(&drawn.len()) && drawn.iter().all(|b| b[0] == 90), "{from}: {drawn:?}");
        }
    }
}
