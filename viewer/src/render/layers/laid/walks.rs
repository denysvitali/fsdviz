//! The sidewalks along the road of a recording: what the map says of either
//! side of a place (street_map/town.rs), with the kerbs the car measured
//! there. An answer stays once all that has a say in it is known. Until then
//! it is the best guess. One given without street details stays until they
//! have come and tell better.
use super::zebras::Map;
use super::{all_poses, Span, BAND};
use crate::analysis::pose::{drive_poses, with_poses, PoseSample};
use crate::analysis::route::Pose;
use crate::log::model::Log;
use crate::render::layers::street_map::walks::{sidewalk, Side, Station, PITCH, REACH};
use std::collections::BTreeMap;
use std::ops::RangeInclusive;

/// Stations per band, each in the middle of its stretch.
pub(super) const EACH: usize = (BAND / PITCH as f64) as usize;
/// Bands to either side that have a say in the sidewalks of one.
pub(super) const SAY: i64 = (REACH as f64 / BAND) as i64 + 1;

#[derive(Default)]
struct Walk {
    /// By the map, once it knows.
    told: Option<[Side; 2]>,
    /// Told without street details ([`Map::guess`]).
    guess: bool,
    /// Left and right, 0 to 1.
    width: [f32; 2],
    sure: bool,
}

#[derive(Default)]
pub(super) struct Walks {
    /// What the map knew when last asked, and for which bands.
    asked: Option<(u64, RangeInclusive<i64>)>,
    /// By stations along the path.
    all: BTreeMap<i64, Walk>,
}

impl Walks {
    /// Asks the map about the places along `bands` that it has not told yet,
    /// or only guessed. True if it told more.
    pub fn ask(&mut self, log: &Log, span: Span, bands: RangeInclusive<i64>, map: &Map) -> bool {
        let asked = Some((map.known, bands.clone()));
        if self.asked == asked { return false; }
        let news = self.asked.replace((map.known, bands.clone())).is_none_or(|(known, _)| known != map.known);
        let each = EACH as i64;
        let stations = bands.start() * each..=bands.end() * each + each - 1;
        self.all.retain(|k, _| stations.contains(k));
        let (mut more, mut better) = (false, vec![]);
        for k in stations {
            let walk = self.all.entry(k).or_default();
            if walk.told.is_some() && !(walk.guess && !map.guess && news) { continue; }
            let at = (k as f64 + 0.5) * f64::from(PITCH);
            let pose = all_poses!(log, route => {
                let run = &route[span.first..=span.last];
                PoseSample::of(&run[run.partition_point(|p| p.meters() < at).min(run.len() - 1)])
            });
            let Some(told) = (map.sides)(&pose) else { continue };
            walk.guess = map.guess;
            match walk.told.replace(told) {
                Some(old) if old == told => continue,
                Some(_) => better.push(k),
                None => {}
            }
            more = true;
        }
        // It has a say in the widths about it.
        const FAR: i64 = (REACH / PITCH) as i64 + 1;
        for k in better {
            for (_, walk) in self.all.range_mut(k - FAR..=k + FAR) { walk.sure = false; }
        }
        more
    }

    /// Works out the widths. `ends` are the bands at the ends of the path,
    /// `kerbs` what was measured along one (`Lined::foot`), None where that is
    /// still to come. True if any changed.
    pub fn settle(&mut self, ends: [i64; 2], kerbs: impl Fn(i64) -> Option<[[f32; EACH]; 2]>) -> bool {
        let each = EACH as i64;
        let (Some((&first, _)), Some((&last, _))) = (self.all.first_key_value(), self.all.last_key_value()) else { return false };
        let at = |k: i64| (k - first) as f32 * PITCH;
        let foot: Vec<_> = self.all.keys().map(|k| Some(kerbs(k.div_euclid(each))?.map(|side| side[k.rem_euclid(each) as usize]))).collect();
        let widths = [0, 1].map(|s| sidewalk(&self.all.iter().zip(&foot).map(|((&k, walk), foot)| {
            Station { at: at(k), side: walk.told.map_or(Side::Never, |t| t[s]), lined: foot.map_or(0.5, |f| f[s]) }
        }).collect::<Vec<_>>()));
        // Where more is still to come, before and after each.
        let open: Vec<bool> = self.all.values().zip(&foot).map(|(w, f)| w.told.is_none() || f.is_none()).collect();
        let mut after = vec![if last < ends[1] * each + each - 1 { at(last) } else { f32::INFINITY }; open.len()];
        for i in (0..open.len()).rev() {
            if open[i] { after[i] = at(first + i as i64); } else if i + 1 < open.len() { after[i] = after[i + 1]; }
        }
        let mut before = if first > ends[0] * each { 0. } else { f32::NEG_INFINITY };
        let mut changed = false;
        for (i, (&k, walk)) in self.all.iter_mut().enumerate() {
            if open[i] { before = at(k); }
            if walk.sure { continue; }
            let width = [widths[0][i], widths[1][i]];
            changed |= width != walk.width;
            (walk.width, walk.sure) = (width, at(k) - before > REACH && after[i] - at(k) > REACH);
        }
        changed
    }

    /// The widths at a band and its neighbours.
    pub fn around(&self, band: i64) -> Vec<[f32; 2]> {
        let each = EACH as i64;
        self.all.range((band - 1) * each - 1..=(band + 2) * each).map(|(_, w)| w.width).collect()
    }

    /// The share of a sidewalk's width after `at` metres, left (0) or right.
    pub fn share(&self, at: f64, side: usize) -> f32 {
        let s = at / f64::from(PITCH) - 0.5;
        let [a, b] = [0, 1].map(|d| self.all.get(&(s.floor() as i64 + d)).map(|w| w.width[side]));
        a.or(b).zip(b.or(a)).map_or(0., |(a, b)| a + (b - a) * s.rem_euclid(1.) as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::super::{course::Course, court::tests::Scene, tests::at, Laid};
    use super::*;
    use crate::analysis::road_paint::PaintRules;

    /// Told in two halves around a wall on the right, in windows that move on.
    #[test]
    fn a_sidewalk_once_sure_never_changes_as_the_car_drives_on() {
        const ENDS: [i64; 2] = [0, 200];
        let side = |k: i64| [if (40..70).contains(&(k / 9)) { Side::Never } else { Side::Town }, [Side::Town, Side::Kerbed][(k / 50 % 2) as usize]];
        let foot = |band: i64| [[0.5; EACH], [if (90..97).contains(&band) { 0. } else if band > 120 { 1. } else { 0.5 }; EACH]];
        let mut whole = Walks::default();
        whole.all.extend((0..201 * EACH as i64).map(|k| (k, Walk { told: Some(side(k)), ..Walk::default() })));
        assert!(whole.settle(ENDS, |band| Some(foot(band))) && whole.all.values().all(|w| w.sure));
        assert!([0, 1].iter().all(|&s| [0., 1.].iter().all(|v| whole.all.values().filter(|w| w.width[s] == *v).count() > 50)));

        let mut walks = Walks::default();
        for now in 0..=200 {
            let window = (now - 20 - SAY).max(0) * EACH as i64..(now + 27 + SAY).min(200) * EACH as i64 + EACH as i64;
            walks.all.retain(|k, _| window.contains(k));
            // The map comes in tiles, the kerbs a band at a time.
            for k in window.filter(|k| *k < (now / 40 + 1) * 40 * EACH as i64 + 100) { walks.all.entry(k).or_default().told = Some(side(k)); }
            for laid in [now + 9, now + 27 + SAY] {
                walks.settle(ENDS, |band| (band <= laid).then(|| foot(band)));
                for (k, walk) in walks.all.iter().filter(|w| w.1.sure) { assert_eq!(walk.width, whole.all[k].width, "{now} {k}"); }
            }
        }
        // Nothing waits forever.
        assert!(walks.all.iter().filter(|(k, _)| **k > (200 - 20) * EACH as i64).all(|(_, w)| w.sure));
    }

    type Sides<'a> = &'a dyn Fn(&PoseSample) -> Option<[Side; 2]>;

    #[test]
    fn street_details_that_come_late_correct_what_was_guessed_without() {
        let log = Scene::default().log();
        let pose = at(&log, 5.);
        // On the left nobody walks between 40 and 70 m. Only the details know.
        let known = |p: &PoseSample| Some([if (40. ..70.).contains(&p.meters) { Side::Never } else { Side::Town }, Side::Town]);
        let widths = |steps: &[(bool, Sides)]| {
            let mut laid = Laid::default();
            let mut seen = vec![];
            for (i, &(guess, sides)) in steps.iter().enumerate() {
                let map = Map { known: i as u64, sides, guess, ..Map::NONE };
                while laid.step(&log, &pose, PaintRules::default(), true, &map) == Some(true) {}
                seen.push(laid.walks.all.values().map(|w| w.width).collect::<Vec<_>>());
            }
            seen
        };
        let guess = |_: &PoseSample| Some([Side::Town; 2]);
        let right = widths(&[(false, &known)]);
        let late = widths(&[(true, &guess), (false, &|_| None), (false, &known), (true, &guess)]);
        assert!(late[0] != right[0] && late[1] == late[0], "a guess stays until the details have come");
        assert!(late[2] == right[0] && late[3] == right[0], "and never comes back");
    }

    #[test]
    fn a_tile_that_comes_late_adds_a_sidewalk_and_takes_none() {
        let log = Scene::default().log();
        let (mut laid, mut road) = (Laid::default(), Course::default());
        let mut shown = BTreeMap::new();
        for i in 0..60 {
            let pose = at(&log, 1. + f64::from(i) / 10.);
            let late = i < 20;
            // All along on the left, and past 120 m only once that is there.
            let sides = |p: &PoseSample| (!late || p.meters < 120.).then_some([Side::Town, Side::Never]);
            let map = Map { known: u64::from(!late), sides: &sides, ..Map::NONE };
            while laid.step(&log, &pose, PaintRules::default(), true, &map) == Some(true) {}
            while road.follow(&laid, &pose).unwrap() {}
            for x in ((pose.meters as i32 - 20).max(0)..180).step_by(3) {
                // Green up to 160 is a kerb without one (`course::lining`).
                let [left, right] = [3.7, -3.7].map(|y| road.texel([x.into(), y])[1].max(160) - 160);
                assert_eq!(right, 0, "{i} {x}");
                let old = shown.insert(x, left).unwrap_or(0);
                assert!(left >= old, "{i} {x}: {old} to {left}");
                if !late || x < 100 { assert_eq!(left, 95, "{i} {x}"); } else if x > 126 { assert_eq!(left, 0, "{i} {x}"); }
            }
        }
    }
}
