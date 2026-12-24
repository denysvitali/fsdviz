//! Street trees the map doesn't know. Returns stop at 1.5 m, so a trunk is a
//! narrow thing at least that high. So are lamp posts, signs and gates. But
//! only trees stand in long rows at the kerb, evenly and a few metres apart.
//! Each is drawn where its trunk was measured, and none between two, where
//! there may be a driveway.
use super::lined::{AROUND, POINTS};
use crate::analysis::barriers::outline::{Hash, CEILING, STEP};
use glam::Vec2;

/// Trunks stand this far behind the kerb, metres.
const BEHIND: [f32; 2] = [-0.25, 3.];
const TALL: f32 = CEILING - 0.05;
/// Lower returns are off kerbs and plants.
const LOW: f32 = 0.5;
/// Returns off one trunk lie this close together, and there are this many.
const THICK: f32 = 0.6;
const FEW: u32 = 4;
/// It stands alone: next to nothing else this far along the kerb.
const ALONE: f32 = 2.2;
/// Metres between two trees of a row, and with one in between missing.
const APART: [f64; 2] = [4.5, 12.];
const MISSING: f64 = 16.;
/// Trees in the shortest row.
const ROW: usize = 5;

/// Something narrow and tall beside the road.
#[derive(Clone, Copy, Debug)]
pub(super) struct Post {
    /// Half metres along the band's edge, and metres behind it.
    pub point: usize,
    pub behind: f32,
    /// Metres from the corner of the grid.
    pub at: Vec2,
}

/// The posts behind `edge`, which has its land to the right.
pub(super) fn posts(edge: &[Vec2], returns: &Hash) -> Vec<Post> {
    let mut found: Vec<(u32, Post)> = vec![];
    let near = |p: Vec2, reach: f32, high: f32, fits: &dyn Fn(Vec2) -> bool| {
        let (mut sum, mut count) = (Vec2::ZERO, 0);
        returns.near(p, reach, |r| if r.height > high && r.weight > 0.5 && fits(r.at - p) { sum += r.at; count += 1; });
        (sum / count.max(1) as f32, count)
    };
    for point in AROUND..(AROUND + POINTS).min(edge.len().saturating_sub(1)) {
        let ahead = (edge[point + 1] - edge[point - 1]).normalize_or_zero();
        let out = ahead.perp();
        for k in 0..((BEHIND[1] - BEHIND[0]) / STEP) as usize {
            let cell = edge[point] + out * (BEHIND[0] + (k as f32 + 0.5) * STEP);
            let within = |d: Vec2| d.dot(ahead).abs() <= 0.5 * STEP && d.dot(out).abs() <= 0.5 * STEP;
            let (top, tall) = near(cell, STEP, TALL, &within);
            if tall == 0 { continue; }
            let (at, count) = near(top, THICK, LOW, &|d| d.length() < THICK);
            let (_, around) = near(at, ALONE, LOW, &|d| (1. ..ALONE).contains(&d.dot(ahead).abs()) && d.dot(out).abs() < 0.7);
            if count < FEW || 4 * around > count { continue; }
            let post = Post { point: point - AROUND, behind: (at - edge[point]).dot(out), at };
            match found.iter_mut().find(|(_, p)| p.at.distance(at) < 1.2) {
                Some(known) => if known.0 < count { *known = (count, post) },
                None => found.push((count, post)),
            }
        }
    }
    found.into_iter().map(|(_, p)| p).collect()
}

/// A tree of a row: east and north, the way the row runs, and metres to the
/// next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Trunk {
    pub at: [f64; 2],
    pub along: [f64; 2],
    pub apart: f64,
}

/// A post by metres driven, metres behind the kerb, and east and north.
pub(super) type Stood = (f64, f32, [f64; 2]);

/// The rows among the posts of one side.
pub(super) fn rows(mut posts: Vec<Stood>) -> Vec<Trunk> {
    posts.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<Trunk> = vec![];
    let mut from = 0;
    while from < posts.len() {
        let mut row = vec![posts[from]];
        let (mut next, mut between) = (from + 1, 0);
        for (i, post) in posts.iter().enumerate().skip(from + 1) {
            let last = row[row.len() - 1];
            if post.0 - last.0 > MISSING { break; }
            if (post.1 - last.1).abs() > 0.8 { continue; }
            if post.0 - last.0 > APART[0] {
                row.push(*post);
                next = i + 1;
            } else {
                between += 1;
            }
        }
        let steps: Vec<f64> = row.windows(2).map(|w| w[1].0 - w[0].0).collect();
        let mut short: Vec<f64> = steps.iter().copied().filter(|s| *s < APART[1]).collect();
        short.sort_by(f64::total_cmp);
        let apart = short.get(short.len() / 2).copied().unwrap_or(f64::INFINITY);
        let even = steps.iter().filter(|s| (*s / (*s / apart).round().clamp(1., 2.) - apart).abs() < 0.2 * apart).count();
        // A fence has more of them in between.
        if row.len() >= ROW && 4 * even >= 3 * steps.len() && 4 * between <= row.len() {
            let ends = [row[0].2, row[row.len() - 1].2];
            let along = [0, 1].map(|k| ends[1][k] - ends[0][k]);
            out.extend(row.iter().map(|p| Trunk { at: p.2, along, apart }));
            from = next;
        } else {
            from += 1;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::layers::laid::court::tests::Scene;

    fn row(places: &[f64], behind: impl Fn(usize) -> f32) -> usize {
        rows(places.iter().enumerate().map(|(i, &x)| (x, behind(i), [x, 0.])).collect()).len()
    }

    #[test]
    fn a_row_is_found_where_it_was_measured() {
        // Seven on the left. On the right four, and as many in front of a wall.
        let left = (0..7).map(|i| [62. + 7.5 * i as f32, 4.6]);
        let right = (0..8).map(|i| [62. + 7.5 * i as f32, -4.6]);
        let posts: Vec<_> = left.chain(right).collect();
        let scene = Scene { posts: &posts, walls: &[[[60., -4.4], [90., -4.4]]], ..Scene::default() };
        let trunks = scene.play(3., 3.).trunks;
        assert_eq!(trunks.len(), 7, "{trunks:?}");
        // The drive heads east from 0, 0.
        for (t, p) in trunks.iter().zip(&posts) {
            assert!((t.at[0] - f64::from(p[0])).hypot(t.at[1] - f64::from(p[1])) < 0.3 && (t.apart - 7.5).abs() < 0.3, "{t:?} {p:?}");
        }
    }

    #[test]
    fn only_a_long_and_even_row_is_trees() {
        let trees = [0., 7.4, 15.2, 22.6, 37.8, 45.];
        assert_eq!(row(&trees, |i| 0.8 + 0.1 * (i % 3) as f32), 6);
        // Too few, lamps, a fence, a scatter of signs and gates.
        assert_eq!(row(&trees[..4], |_| 1.), 0);
        assert_eq!(row(&[0., 28., 56., 84., 112., 140.], |_| 1.), 0);
        assert_eq!(row(&(0..30).map(|i| f64::from(i) * 2.5).collect::<Vec<_>>(), |_| 1.), 0);
        assert_eq!(row(&[0., 5., 13.5, 20.2, 31.5, 37.], |_| 1.), 0);
        assert_eq!(row(&trees, |i| 1.5 * (i % 2) as f32), 0);
        // A sign among them takes nothing away.
        assert_eq!(row(&[0., 7.4, 9.8, 15.2, 22.6, 30.1, 37.8], |_| 1.), 6);
    }
}
