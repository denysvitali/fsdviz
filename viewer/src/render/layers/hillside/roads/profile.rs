//! How high a road lies along a stretch of it, from what the survey says here
//! and there. The survey shows bare earth: the mountain over a tunnel, the
//! slope below a viaduct, the bank a few metres beside us. A road can be none
//! of these, as it only climbs so steeply and bends so sharply.

/// What is known at a point of the stretch.
#[derive(Clone, Copy, Debug)]
pub struct Point {
    /// Metres from the point before.
    pub step: f32,
    /// Metres above the sea.
    pub height: f32,
    /// How far that counts, 0 to 1. The height doesn't matter at 0.
    pub trust: f32,
    /// Such a road climbs no more, metres up per metre.
    pub steepest: f32,
    /// Its hills and dips are longer than about six times this, metres.
    pub smooth: f32,
}

/// Noise of the survey between two points, metres.
const NOISE: f32 = 0.3;
/// Farther off than this from the road around it a height counts half, metres.
const OFF: f64 = 0.6;
/// How far back to look for a point that goes with this one.
const BACK: usize = 128;
/// The slope counts so little that it only levels out, over some four times
/// [`Point::smooth`], where nothing is known.
const LEVEL: f64 = 1. / 16.;
/// Trusted points on a metre of road.
const DENSE: f64 = 0.2;

/// The height at every point, None where nothing is known at all.
pub fn settle(points: &[Point]) -> Option<Vec<f32>> {
    let kept = consistent(points);
    let base = f64::from(points[*kept.first()?].height);
    let mut weights = vec![0.; points.len()];
    for &i in &kept { weights[i] = f64::from(points[i].trust); }
    let mut heights = smoothed(points, &weights, base);
    for _ in 0..2 {
        for &i in &kept {
            let off = (f64::from(points[i].height) - base - heights[i]) / OFF;
            weights[i] = f64::from(points[i].trust) / (1. + off * off);
        }
        heights = smoothed(points, &weights, base);
    }
    Some(heights.into_iter().map(|h| (h + base) as f32).collect())
}

/// The points that a road can connect, those that count most in total.
fn consistent(points: &[Point]) -> Vec<usize> {
    // The most the road can have climbed so far.
    let mut up = 0.;
    // Index, `up` there, total trust so far, the one before.
    let mut known: Vec<(usize, f32, f32, Option<usize>)> = vec![];
    for (i, p) in points.iter().enumerate() {
        up += p.step * p.steepest;
        if p.trust <= 0. { continue; }
        let before = known.iter().enumerate().rev().take(BACK)
            .filter(|(_, k)| (points[k.0].height - p.height).abs() <= up - k.1 + NOISE)
            .max_by(|a, b| a.1.2.total_cmp(&b.1.2));
        let (total, before) = before.map_or((0., None), |(j, k)| (k.2, Some(j)));
        known.push((i, up, total + p.trust, before));
    }
    let mut next = (0..known.len()).max_by(|&a, &b| known[a].2.total_cmp(&known[b].2));
    let mut out = vec![];
    while let Some(k) = next {
        out.push(known[k].0);
        next = known[k].3;
    }
    out.reverse();
    out
}

/// The line above `base` that bends and climbs the least for how near it comes
/// to the heights: a banded system, solved in place.
fn smoothed(points: &[Point], weights: &[f64], base: f64) -> Vec<f64> {
    let n = points.len();
    // The diagonal and the two below it.
    let mut m = vec![[0.; 3]; n];
    let mut x: Vec<f64> = (0..n).map(|i| if weights[i] > 0. { weights[i] * (f64::from(points[i].height) - base) } else { 0. }).collect();
    for i in 0..n { m[i][0] = weights[i] + 1e-9; }
    let step = |i: usize| f64::from(points[i].step).max(0.5);
    for i in 1..n {
        let smooth = f64::from(points[i].smooth);
        let bend = DENSE * smooth.powi(4);
        let level = bend * LEVEL / (smooth * smooth) / step(i);
        m[i][0] += level;
        m[i - 1][0] += level;
        m[i][1] -= level;
        if i < 2 { continue; }
        let (a, b) = (1. / step(i - 1), 1. / step(i));
        let (c, w) = ([a, -a - b, b], 2. * bend / (step(i - 1) + step(i)));
        for j in 0..3 { for k in 0..=j { m[i - 2 + j][j - k] += w * c[j] * c[k]; } }
    }
    for i in 0..n {
        for k in (1..=2.min(i)).rev() {
            if k == 1 && i > 1 { m[i][1] -= m[i][2] * m[i - 1][1] * m[i - 2][0]; }
            m[i][k] /= m[i - k][0];
        }
        for k in 1..=2.min(i) {
            m[i][0] -= m[i][k] * m[i][k] * m[i - k][0];
            x[i] -= m[i][k] * x[i - k];
        }
    }
    for i in (0..n).rev() {
        x[i] /= m[i][0];
        for k in 1..=2.min(n - 1 - i) { x[i] -= m[i + k][k] * x[i + k]; }
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stretch of so many metres, a point every 5 m, and its true height.
    fn road(metres: usize, seen: impl Fn(f32) -> (f32, f32)) -> Vec<Point> {
        (0..metres / 5).map(|i| {
            let (height, trust) = seen(5. * i as f32);
            Point { step: if i > 0 { 5. } else { 0. }, height, trust, steepest: 0.09, smooth: 40. }
        }).collect()
    }

    fn worst(points: &[Point], truth: impl Fn(f32) -> f32) -> f32 {
        settle(points).unwrap().iter().enumerate().map(|(i, h)| (h - truth(5. * i as f32)).abs()).fold(0., f32::max)
    }

    #[test]
    fn a_plain_slope_comes_out_as_it_is() {
        assert!(worst(&road(700, |s| (480. + 0.06 * s + 0.2 * (0.9 * s).sin(), 1.)), |s| 480. + 0.06 * s) < 0.3);
        assert!(settle(&road(100, |_| (f32::NAN, 0.))).is_none());
    }

    #[test]
    fn a_mountain_over_an_untagged_tunnel_is_no_road() {
        // Steep flanks, and as flat on top as any road.
        let hill = |s: f32| 80. * ((s - 200.) / 100.).clamp(0., 1.) * ((500. - s) / 100.).clamp(0., 1.);
        let off = worst(&road(700, |s| (400. + 0.02 * s + hill(s), 1.)), |s| 400. + 0.02 * s);
        assert!(off < 2., "{off}");
    }

    #[test]
    fn the_unknown_joins_its_ends_and_levels_out_past_them() {
        let gap = road(700, |s| (400. + 0.04 * s, f32::from(!(200. ..500.).contains(&s))));
        assert!(worst(&gap, |s| 400. + 0.04 * s) < 0.5);
        // Into a long tunnel, down a short ramp.
        let end = settle(&road(700, |s| (400. - 0.08 * s, f32::from(s < 100.)))).unwrap();
        assert!(end.iter().all(|h| *h > 372.), "{end:?}");
    }

    #[test]
    fn steep_ground_beside_the_road_gives_way_to_trusted_points() {
        // Half a viaduct on a hillside: the survey runs below it.
        let seen = |s: f32| if (200. ..400.).contains(&s) { (395., 0.05) } else { (400., 1.) };
        assert!(worst(&road(600, seen), |_| 400.) < 0.6);
    }
}
