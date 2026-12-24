//! What lines the road to either side: a wall, a raised kerb, or nothing. It
//! tells where a sidewalk can be. The remembered walls (`barriers::memory`)
//! grow while the car drives up, and a sidewalk that followed them would come
//! and go ahead of it. So each band is judged once, by all that was measured
//! there.
use super::kerb::rank;
use super::{all_poses, texel, to_scene, Band, Span, BAND, DRIVEN_HALF_WIDTH};
use crate::analysis::barriers::memory::beside;
use crate::analysis::barriers::outline::{Lip, STEP};
use crate::analysis::pose::{drive_poses, with_poses};
use crate::analysis::route::{Pose, Timed};
use crate::log::model::Log;

/// Points to either side of a band, as far apart as those of an outline.
pub(super) const POINTS: usize = (BAND / STEP as f64) as usize;
/// Metres past either end of the band that shape the lines within.
const MARGIN: f64 = 8.0;
const AROUND: usize = (MARGIN / STEP as f64) as usize;
/// Returns count from this far before the band.
const BEFORE: f64 = 20.0;
/// The first ground this hard to drive on, of 255, is the edge of the road.
const EDGE: u8 = 70;
/// It lies this far from the kerb of the laid road at most, towards the path
/// and away from it.
const NEAR: [f64; 2] = [1.5, 2.5];
/// Points over which a vehicle narrows the road or a driveway widens it.
const LONE: usize = 6;

/// The edges of the road along a band, left and right.
pub(super) type Lined = [Vec<Lip>; 2];

/// `width` is that of the road at a station, left and right. `area` is the
/// scan of where the car could drive.
pub(super) fn look(log: &Log, stretch: Span, band: &Band, width: impl Fn(f64) -> [f64; 2], area: Option<&[u8]>) -> Lined {
    let start = band.index as f64 * BAND - MARGIN;
    let times = all_poses!(log, route => {
        let run = &route[stretch.first..=stretch.last];
        let first = run.partition_point(|p| p.meters() < start + MARGIN - BEFORE).min(run.len() - 1);
        [run[first].time(), route[band.from.poses[1]].time()]
    });
    let stations = (0..POINTS + 2 * AROUND).map(|i| start + (i as f64 + 0.5) * f64::from(STEP));
    let places: Vec<_> = stations.map(|s| (band.track.place(s), width(s))).collect();
    let lines = [0, 1].map(|side| {
        let sign = if side == 1 { 1. } else { -1. };
        let at = |(p, u): ([f64; 2], [f64; 2]), off: f64| [p[0] + sign * u[1] * off, p[1] - sign * u[0] * off];
        let mut off: Vec<_> = places.iter().map(|&(place, width)| {
            let from = (width[side] - NEAR[0]).max(DRIVEN_HALF_WIDTH - 0.5);
            let steps = ((width[side] + NEAR[1] - from) / 0.25) as usize;
            let blocked = |off: &f64| area.zip(texel(to_scene(&band.origin, at(place, *off)))).is_some_and(|(a, i)| a[i] > EDGE);
            (0..=steps).map(|k| from + 0.25 * k as f64).find(blocked).unwrap_or(width[side])
        }).collect();
        for pick in [f64::max, f64::min, f64::min, f64::max] { off = rank(&off, LONE, pick); }
        let line = (0..off.len()).map(|i| {
            let near = &off[i.saturating_sub(3)..(i + 4).min(off.len())];
            at(places[i].0, near.iter().sum::<f64>() / near.len() as f64)
        });
        // An outline has its land to the right.
        if side == 1 { line.collect() } else { line.rev().collect::<Vec<_>>() }
    });
    let [mut left, right] = beside(log, &band.origin, times, lines);
    left.reverse();
    [left, right].map(|line| line.get(AROUND..AROUND + POINTS).map_or_else(|| vec![Lip::default(); POINTS], <[Lip]>::to_vec))
}

#[cfg(test)]
mod tests {
    use crate::analysis::terrain::{COL, ROW, SCALE, WIDTH};
    use crate::render::layers::laid::court::tests::Scene;

    #[test]
    fn a_wall_ahead_is_known_before_the_car_has_seen_it() {
        // On the right from 70 to 110 m. One vehicle long is no wall.
        let scene = Scene { walls: &[[[70., -3.7], [110., -3.7]], [[80., 3.7], [84., 3.7]]], ..Scene::default() };
        // The tile starts a few metres behind the car.
        let foot = |time: f64, side: f32| {
            let (pixels, [c, s, dx, dz], _) = scene.play(time, time);
            let car = 13. * time as f32;
            (50..130).filter(|&x| x as f32 > car - 8.).map(|x| {
                let (x, z) = (3.7 * side, car - x as f32);
                let [u, v] = [COL as f32 + SCALE as f32 * (x * c + z * s + dx), ROW as f32 + SCALE as f32 * (z * c - x * s + dz)].map(f32::round);
                i32::from(pixels[4 * (v as usize * WIDTH + u as usize) + 1])
            }).collect::<Vec<_>>()
        };
        // At 26 m it is out of sight. Its last metres are still to come.
        let known = foot(2., 1.);
        for (x, v) in (50..).zip(&known) {
            if (71..110).contains(&x) { assert!(*v < 10, "{x} {v}"); }
            if !(58..122).contains(&x) { assert!((v - 128).abs() < 2, "{x} {v}"); }
        }
        assert!(foot(2., -1.).iter().all(|v| (v - 128).abs() < 2));
        // The same beside it and past most of it.
        for time in [6.5, 8.5] {
            let now = foot(time, 1.);
            assert!(now.iter().zip(&known[known.len() - now.len()..]).all(|(a, b)| (a - b).abs() < 12), "{now:?} {known:?}");
        }
    }
}
