//! What the car measured beside the road and takes for planting
//! (barriers.rs): a clipped hedge, or shrubs at the edge of a wood. It is
//! known only shortly before the car is there, so fade it in at full height.
use super::plant::random;
use crate::analysis::pose::PoseSample;
use crate::analysis::terrain::smoothstep;
use crate::render::layers::env_mesh::to_world;
use glam::{DVec2, Vec2};
use std::collections::HashMap;

/// A piece in the scene, its height in metres and its opacity.
pub type Piece = ([Vec2; 2], f32, f32);

/// A mapped boundary or a cut into rising ground can account for a
/// second row of returns. A guessed hedge mustn't replace it. Test the
/// whole segment so the answer is independent of its tessellation.
pub fn occupied(point: Vec2, borders: &[[Vec2; 2]]) -> bool {
    borders.iter().any(|&[a, b]| {
        let d = b - a;
        let t = ((point - a).dot(d) / d.length_squared().max(1e-6)).clamp(0., 1.);
        point.distance_squared(a + d * t) < 9.
    })
}

/// Seconds to fade in.
const EASE: f64 = 0.65;

/// An inferred cut yields to a measured barrier. Key by its endpoints
/// in the hillside grid, never screen
/// position. Keep only the last frame, reusing both tables.
#[derive(Default)]
pub struct Retaining {
    shown: [HashMap<[[u32; 2]; 2], f32>; 2],
    time: Option<f64>,
}

impl Retaining {
    pub fn frame(&mut self, time: f64, paused: bool) -> impl FnMut([Vec2; 2], bool) -> f32 + '_ {
        let dt = self.time.replace(time).map_or(EASE, |last| time - last);
        let step = if paused || dt < 0. { 1. } else { (dt / EASE) as f32 };
        self.shown.swap(0, 1);
        let [last, next] = &mut self.shown;
        next.clear();
        move |foot, held| {
            let key = foot.map(|v| v.to_array().map(f32::to_bits));
            let target = if held { 0. } else { 1. };
            let was = last.get(&key).copied().unwrap_or(target);
            let shown = target.clamp(was - step, was + step);
            next.insert(key, shown);
            smoothstep(shown.into(), 0., 1.) as f32
        }
    }
}

/// Cells of the pose plane that remember it, metres.
const CELL: f64 = 2.;
/// So many trees of a wood this near make a piece its edge.
const TREES: usize = 2;
const AMONG: f32 = 7.;
/// Metres between shrubs. Returns come from inside, leaves reach higher.
const APART: f64 = 1.5;
const LEAFY: f32 = 1.35;
const HIGHEST: f32 = 3.2;

/// A shrub in the scene, how high it gets and how far it has grown, 0..1.
#[derive(Clone, Copy, Debug)]
pub struct Shrub {
    pub at: Vec2,
    pub height: f32,
    pub radius: f32,
    pub seed: f32,
    pub grown: f32,
}

/// How far what stands there has grown, 0..1.
#[derive(Default)]
pub struct Growing {
    cells: HashMap<[i32; 2], f32>,
    /// Where shrubs stand in the pose plane, and their looks.
    shrubs: Vec<(DVec2, [f32; 4])>,
    time: f64,
}

impl Growing {
    /// Draws the pieces as hedges at their measured size, and returns
    /// the shrubs that stand for those among the trees of `woods`.
    pub fn follow(&mut self, pose: &PoseSample, time: f64, paused: bool, pieces: &[Piece], woods: &[Vec2], mut hedge: impl FnMut([Vec2; 2], f32, f32)) -> Vec<Shrub> {
        let dt = time - std::mem::replace(&mut self.time, time);
        let step = if paused || !(0. ..=2.).contains(&dt) { 1. } else { (dt / EASE) as f32 };
        let old = std::mem::take(&mut self.cells);
        // By cells of the pose plane, so that each keeps its place.
        let mut shrubs = HashMap::<[i32; 2], (f64, DVec2, [f32; 4], Shrub)>::new();
        for &([a, b], height, opacity) in pieces {
            let middle = (a + b) * 0.5;
            let world = |p: Vec2| DVec2::from(to_world(pose, p.x.into(), p.y.into()));
            let (e, n) = world(middle).into();
            let [x, y] = [e, n].map(|v| v / CELL);
            // A new scan moves it by centimetres, perhaps to the next cell.
            let near = [-0.5, 0.5].iter().flat_map(|i| [-0.5, 0.5].map(|j| [(x + i).floor() as i32, (y + j).floor() as i32]));
            let was = near.filter_map(|c| old.get(&c)).copied().fold(0., f32::max);
            let shown = (was + step).min(1.);
            self.cells.entry([x.floor() as i32, y.floor() as i32]).and_modify(|s| *s = s.max(shown)).or_insert(shown);
            let grown = opacity.min(smoothstep(shown.into(), 0., 1.) as f32);
            if woods.iter().filter(|w| w.distance_squared(middle) < AMONG * AMONG).nth(TREES - 1).is_none() {
                hedge([a, b], height, grown);
                continue;
            }
            let cell = [e, n].map(|v| (v / APART).floor() as i32);
            let centre = DVec2::from(cell.map(|v| (f64::from(v) + 0.5) * APART));
            let (from, along) = (world(a), world(b) - world(a));
            let t = ((centre - from).dot(along) / along.length_squared().max(1e-9)).clamp(0., 1.);
            let foot = from + along * t;
            let off = centre.distance(foot);
            // Two cells whose corners the line cuts would share a spot.
            if off > 0.6 * APART || shrubs.get(&cell).is_some_and(|s| s.0 <= off) { continue; }
            // One on the border of two cells stays the same.
            let r = self.shrubs.iter().find(|s| s.0.distance(foot) < 0.4 * APART).map_or_else(|| random(cell[0] as u32, cell[1] as u32), |s| s.1);
            let height = (height * LEAFY * (0.8 + 0.4 * r[0])).min(HIGHEST);
            shrubs.insert(cell, (off, foot, r, Shrub { at: a.lerp(b, t as f32), height, radius: 0.9 + 0.4 * r[1], seed: r[2], grown }));
        }
        self.shrubs = shrubs.values().map(|s| (s.1, s.2)).collect();
        shrubs.into_values().map(|s| s.3).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::test_pose;

    #[test]
    fn a_bank_already_explains_the_high_returns_behind_the_road() {
        let bank = [[Vec2::new(-10., 5.), Vec2::new(10., 5.)]];
        for x in -10..=10 {
            assert!(occupied(Vec2::new(x as f32, 6.5), &bank));
            assert!(!occupied(Vec2::new(x as f32, 1.), &bank));
        }
        assert!(!occupied(Vec2::new(14., 5.), &bank));
    }

    #[test]
    fn a_measured_barrier_replaces_an_inferred_cut_without_a_jump() {
        let mut walls = Retaining::default();
        let foot = [Vec2::ZERO, Vec2::X];
        let mut shown = walls.frame(1., false)(foot, false);
        assert_eq!(shown, 1.);
        for i in 1..=72 {
            let mut frame = walls.frame(1. + f64::from(i) / 60., false);
            assert_eq!(frame([Vec2::X, Vec2::Y], false), 1.);
            let now = frame(foot, true);
            assert!((0. ..0.04).contains(&(shown - now)));
            shown = now;
        }
        assert!(shown < 1e-5);
        assert_eq!(walls.frame(2.3, true)(foot, false), 1.);
        assert_eq!(walls.frame(0.4, false)(foot, true), 0.);
    }

    #[test]
    fn a_hedge_fades_at_full_height_and_a_wood_has_shrubs() {
        let mut growing = Growing::default();
        let mut heights = |time: f64, off: f32, paused, woods: &[Vec2]| {
            let pose = test_pose(time, 0., 0., 0., false);
            let pieces: Vec<Piece> = (0..20).map(|i| ([Vec2::new(5. + off, -0.5 * i as f32), Vec2::new(5. + off, -0.5 * i as f32 - 0.5)], 1.5, 1.)).collect();
            let mut out = vec![];
            let shrubs = growing.follow(&pose, time, paused, &pieces, woods, |_, h, shown| { assert_eq!(h, 1.5); out.push(shown); });
            (out, shrubs)
        };
        assert_eq!(heights(10., 0., true, &[]).0, [1.; 20]);
        // Elsewhere a second later, then centimetres off.
        assert!(heights(10.1, 40., false, &[]).0.iter().all(|h| (0.001..0.1).contains(h)));
        let mut last = 0.;
        for i in 2..=14 {
            let now = heights(10. + f64::from(i) * 0.1, 40. + 0.05 * (i % 2) as f32, false, &[]).0;
            assert!(now.iter().all(|h| (h - now[0]).abs() < 1e-4 && *h > last - 1e-4 && h - last < 0.25), "{now:?}");
            last = now[0];
        }
        assert!((last - 1.).abs() < 1e-4);
        let trees = [Vec2::new(48., -2.), Vec2::new(48., -5.)];
        let (hedge, mut shrubs) = heights(11.5, 40., false, &trees);
        assert!(hedge.len() < 5 && (4..=8).contains(&shrubs.len()), "{} {shrubs:?}", hedge.len());
        // They stay where they are as the line moves.
        let (_, mut again) = heights(11.6, 40.02, false, &trees);
        for s in [&mut shrubs, &mut again] { s.sort_by(|a, b| a.at.y.total_cmp(&b.at.y)); }
        assert!(shrubs.iter().zip(&again).all(|(a, b)| a.at.distance(b.at) < 0.1 && a.height == b.height && b.grown == 1.));
    }
}
