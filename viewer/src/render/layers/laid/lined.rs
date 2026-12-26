//! What lines the road to either side: a wall, a raised kerb, or nothing. It
//! tells where a sidewalk can be. The remembered walls (`barriers::memory`)
//! grow while the car drives up, and a sidewalk that followed them would come
//! and go ahead of it. So each band is judged once, by all that was measured
//! there.
use super::kerb::rank;
use super::{all_poses, texel, Band, Span, BAND, DRIVEN_HALF_WIDTH};
use super::trunks::{posts, Stood};
use super::walks::EACH;
use crate::analysis::barriers::evidence::{CELL, SIZE};
use crate::analysis::barriers::memory::gather;
use crate::analysis::barriers::outline::{lip_along, Hash, Lip, STEP};
use crate::analysis::pose::{drive_poses, with_poses};
use crate::analysis::route::{Pose, Timed};
use crate::log::model::Log;
use crate::render::layers::barriers::verge::footing;
use glam::Vec2;

/// Points to either side of a band, as far apart as those of an outline.
pub(super) const POINTS: usize = (BAND / STEP as f64) as usize;
/// Metres past either end of the band that shape the lines within.
const MARGIN: f64 = 8.0;
pub(super) const AROUND: usize = (MARGIN / STEP as f64) as usize;
/// Returns count from this far before the band.
const BEFORE: f64 = 20.0;
/// The first ground this hard to drive on, of 255, is the edge of the road.
const EDGE: u8 = 70;
/// It lies this far from the kerb of the laid road at most, towards the path
/// and away from it.
const NEAR: [f64; 2] = [1.5, 2.5];
/// Points over which a vehicle narrows the road or a driveway widens it.
const LONE: usize = 6;

/// Along a band, left and right.
#[derive(Default)]
pub(super) struct Lined {
    /// Its kerbs, `POINTS` each.
    pub kerbs: [Vec<Lip>; 2],
    /// How far they are from the path, and how sure that is.
    pub off: [Vec<[f32; 2]>; 2],
    /// What people on foot find there (barriers/verge.rs `footing`), by the
    /// stations of a sidewalk.
    pub foot: [[f32; EACH]; 2],
    /// Narrow and tall things behind them.
    pub posts: [Vec<Stood>; 2],
}

/// `width` is that of the road at a station, left and right, as the car saw it
/// and as mapped. `area` is the scan of where the car could drive.
pub(super) fn look(log: &Log, stretch: Span, band: &Band, width: impl Fn(f64) -> [[f64; 2]; 2], area: Option<&[u8]>) -> Lined {
    let start = band.index as f64 * BAND - MARGIN;
    let times = all_poses!(log, route => {
        let run = &route[stretch.first..=stretch.last];
        let first = run.partition_point(|p| p.meters() < start + MARGIN - BEFORE).min(run.len() - 1);
        [run[first].time(), route[band.from.poses[1]].time()]
    });
    let stations = (0..POINTS + 2 * AROUND).map(|i| start + (i as f64 + 0.5) * f64::from(STEP));
    let places: Vec<_> = stations.map(|s| (band.track.place(s), width(s))).collect();
    let mut found = [vec![], vec![]];
    let lines = [0, 1].map(|side| {
        let sign = if side == 1 { 1. } else { -1. };
        let at = |(p, u): ([f64; 2], [f64; 2]), off: f64| [p[0] + sign * u[1] * off, p[1] - sign * u[0] * off];
        let first: Vec<_> = places.iter().map(|&(place, [width, mapped])| {
            let from = (width[side] - NEAR[0]).max(DRIVEN_HALF_WIDTH - 0.5);
            let steps = ((width[side].max(mapped[side]) + NEAR[1] - from) / 0.25) as usize;
            let blocked = |off: &f64| area.zip(texel(band.origin.to_scene(at(place, *off)))).is_some_and(|(a, i)| a[i] > EDGE);
            (0..=steps).map(|k| from + 0.25 * k as f64).find(blocked)
        }).collect();
        let mut off: Vec<_> = first.iter().zip(&places).map(|(first, (_, [width, _]))| first.unwrap_or(width[side])).collect();
        found[side] = first.iter().map(Option::is_some).collect();
        for pick in [f64::max, f64::min, f64::min, f64::max] { off = rank(&off, LONE, pick); }
        let line = (0..off.len()).map(|i| {
            let near = &off[i.saturating_sub(3)..(i + 4).min(off.len())];
            at(places[i].0, near.iter().sum::<f64>() / near.len() as f64)
        });
        line.collect::<Vec<_>>()
    });
    let far = lines.iter().flatten().map(|p| (p[0] - band.origin.east).hypot(p[1] - band.origin.north)).fold(0., f64::max);
    let evidence = gather(log, &band.origin, far as f32 + 4., times);
    let returns = Hash::new(&evidence.returns);
    let mut lined = Lined::default();
    for (side, line) in lines.into_iter().enumerate() {
        // An outline has its land to the right.
        let mut edge: Vec<_> = line.into_iter().map(|p| evidence.local(p)).collect();
        if side == 0 { edge.reverse(); }
        let mut lips = lip_along(edge, &evidence.parked, &returns);
        let centre = Vec2::splat(0.5 * CELL * SIZE as f32);
        let edge: Vec<_> = lips.iter().map(|p| p.at + centre).collect();
        lined.posts[side] = posts(&edge, &returns).into_iter().map(|p| {
            let point = if side == 0 { POINTS - 1 - p.point } else { p.point };
            (start + MARGIN + (point as f64 + 0.5) * f64::from(STEP), p.behind, evidence.plane(p.at))
        }).collect();
        if side == 0 { lips.reverse(); }
        const RUN: usize = POINTS / EACH;
        let foot = footing(&lips);
        lined.foot[side] = std::array::from_fn(|k| foot[AROUND + k * RUN..][..RUN].iter().sum::<f32>() / RUN as f32);
        let own = AROUND..AROUND + POINTS;
        lined.off[side] = own.clone().map(|i| {
            let place = band.track.locate(evidence.plane(lips[i].at + centre));
            let sure = found[side][i] && place.right == (side == 1);
            // Where the car drove is road.
            [place.off.max(DRIVEN_HALF_WIDTH) as f32, if sure { lips[i].sure } else { 0. }]
        }).collect();
        lined.kerbs[side] = lips[own].to_vec();
    }
    lined
}

#[cfg(test)]
mod tests {
    use crate::render::layers::laid::court::tests::Scene;

    #[test]
    fn a_wall_ahead_is_known_before_the_car_has_seen_it() {
        // On the right from 70 to 110 m. One vehicle long is no wall.
        let scene = Scene { walls: &[[[70., -3.7], [110., -3.7]], [[80., 3.7], [84., 3.7]]], ..Scene::default() };
        let foot = |time: f64, side: f64| {
            let road = scene.play(time, time);
            (50..130).map(|x| i32::from(road.texel([x.into(), -3.7 * side])[1])).collect::<Vec<_>>()
        };
        // Green is 64 at a wall and 255 along a sidewalk, which passes none.
        // At 26 m it is out of sight.
        let known = foot(2., 1.);
        for (x, v) in (50..).zip(&known) {
            if (71..110).contains(&x) { assert!(*v < 72, "{x} {v}"); }
            if !(58..122).contains(&x) { assert!(*v > 253, "{x} {v}"); }
        }
        assert!(foot(2., -1.).iter().all(|v| *v > 253));
        // The same beside it and past most of it.
        for time in [6.5, 8.5] {
            let now = foot(time, 1.);
            assert!(now.iter().zip(&known).all(|(a, b)| (a - b).abs() < 12), "{now:?} {known:?}");
        }
    }
}
