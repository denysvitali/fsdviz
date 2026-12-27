//! Finds the lines across lanes where traffic stops.
use super::grid::{fit, median, smooth, Grid};
use super::{metres, zebra, Patch, STEP};

/// Metres a patch must reach along the road.
pub const ALONG: f64 = 17.;
/// The farthest a line may be from the crossing.
const REACH: f64 = 14.;
/// The narrowest lane with a line of its own.
const LANE: f64 = 2.1;

#[derive(Clone, Copy, Debug)]
pub struct Stop {
    /// From the right end to the left one.
    pub span: [f64; 2],
    /// Of the line's middle at an offset of 0, metres along the patch.
    pub along: f64,
    /// Shift along the road per metre to the left.
    pub skew: f64,
    pub thickness: f64,
    pub yellow: bool,
    pub confidence: f64,
}

/// Every bar across a lane or more between two offsets to the left. `before`
/// tells how many metres before the crossing a place is. An arrow, a divider,
/// the gaps of a zebra and the edge of a shadow aren't bars.
pub fn find(patch: &Patch, [right, left]: [f64; 2], before: &dyn Fn(f64, f64) -> f64) -> Vec<Stop> {
    let cols: Vec<usize> = (0..patch.cols).filter(|&c| (right + 0.1..left - 0.1).contains(&metres(c, patch.cols))).collect();
    if (cols.len() as f64) * STEP < LANE { return vec![]; }
    let mut found: Vec<Stop> = vec![];
    for yellow in [false, true] {
        let mut score = ridges(patch, &cols, before, yellow);
        for _ in 0..3 {
            let Some(stop) = strongest(patch, &cols, &score, yellow) else { break };
            for (k, &c) in cols.iter().enumerate() {
                let x = metres(c, patch.cols);
                if !(stop.span[0] - 0.3..stop.span[1] + 0.3).contains(&x) { continue; }
                for r in 0..patch.rows {
                    if (metres(r, patch.rows) - stop.along - stop.skew * x).abs() < 1. { score.v[r * cols.len() + k] = 0.; }
                }
            }
            if stop.confidence > 0. { found.push(stop); }
        }
    }
    found
}

/// The share of the metres before a crossing where asphalt is in plain view.
pub fn clear(patch: &Patch, [right, left]: [f64; 2], before: &dyn Fn(f64, f64) -> f64) -> f64 {
    let light = patch.map(|c| (c[0] + c[1] + c[2]) / 3.);
    let base = light.smooth_along(7).smooth_across(7);
    let mut all: Vec<f64> = vec![];
    let mut even = vec![];
    for r in 0..patch.rows {
        for c in 0..patch.cols {
            let (y, x) = (metres(r, patch.rows), metres(c, patch.cols));
            if !(right..left).contains(&x) || !(0.5..6.).contains(&before(y, x)) { continue; }
            let (v, b) = (light.at(r, c), base.at(r, c));
            all.push(f64::from(v));
            if (v - b).abs() < 3. + 0.09 * b { even.push(f64::from(v)); }
        }
    }
    if all.is_empty() { return 0. }
    let usual = median(&mut even);
    // A tent or a van is as even as asphalt, but much brighter or darker.
    even.iter().filter(|v| **v > 45. && (**v / usual).ln().abs() < 0.2).count() as f64 / all.len() as f64
}

fn ridges(patch: &Patch, cols: &[usize], before: &dyn Fn(f64, f64) -> f64, yellow: bool) -> Grid {
    let (rows, n) = (patch.rows, cols.len());
    let ink = yellow.then(|| zebra::evidence(patch, true));
    let mut score = Grid { rows, cols: n, v: vec![0.; rows * n] };
    for (k, &c) in cols.iter().enumerate() {
        let x = metres(c, patch.cols);
        let rgb = |r: usize| patch.rgb[r * patch.cols + c];
        let grey: Vec<f32> = (0..rows).map(|r| rgb(r).into_iter().fold(f32::MAX, f32::min)).collect();
        let base = smooth(&grey, 21);
        for r in 7..rows - 7 {
            if !(0.18..=REACH).contains(&before(metres(r, rows), x)) { continue; }
            let ([red, green, blue], g) = (rgb(r), grey[r]);
            // Both sides return to asphalt: the edge of a shadow is a step.
            let (low, high) = (grey[r - 7].min(grey[r + 7]), grey[r - 7].max(grey[r + 7]));
            if low <= 9. { continue; }
            score.v[r * n + k] = if let Some(ink) = &ink {
                ((ink.at(r, c) - ink.at(r - 7, c).max(ink.at(r + 7, c))) * 1.5).clamp(0., 1.)
            } else {
                ((g - base[r] * 1.067 - 1.5) / (6. + base[r] * 0.15)).clamp(0., 1.)
                    * ((blue + 10. - red.min(green) * 0.78) / 12.).clamp(0., 1.)
                    * ((g - high * 1.035 - 1.) / (3. + 0.09 * high)).clamp(0., 1.)
            };
        }
    }
    score
}

/// The best bar in what is left of the scores. Without confidence if it is
/// none on a closer look.
fn strongest(patch: &Patch, cols: &[usize], score: &Grid, yellow: bool) -> Option<Stop> {
    let (rows, n) = (score.rows, cols.len());
    let u: Vec<f64> = cols.iter().map(|&c| metres(c, patch.cols)).collect();
    let middle = (u[0] + u[n - 1]) / 2.;
    let soft = score.smooth_along(3);
    let mut best = (0f32, 0., 0., 0, 0);
    for skew in (-12..=12).map(|i| 0.025 * f64::from(i)) {
        for r in 7..rows - 7 {
            // The stretch of columns with the most paint for its length.
            let (mut sum, mut from) = (0f32, 0);
            for (k, u) in u.iter().enumerate() {
                let row = r as f64 + (skew * (u - middle) / STEP).round();
                let v = if row >= 0. && row < rows as f64 { soft.at(row as usize, k) } else { 0. };
                if sum <= 0. { (sum, from) = (0., k); }
                sum += (v - 0.5).max(-0.35);
                if sum > best.0 { best = (sum, metres(r, rows), skew, from, k); }
            }
        }
    }
    let (sum, along, skew, from, to) = best;
    let wide = (to - from + 1) as f64 * STEP;
    if wide < LANE || f64::from(sum) * STEP < 0.12 * wide { return None; }
    let nothing = Stop { span: [u[from], u[to]], along: along - skew * middle, skew, thickness: 0., yellow, confidence: 0. };
    let mut edges: Vec<(f64, f64, f64)> = vec![];
    for (k, u) in u.iter().enumerate().take(to + 1).skip(from) {
        let line = along + skew * (u - middle);
        let on: Vec<f64> = (0..rows).filter(|&r| score.at(r, k) > 0.4).map(|r| metres(r, rows)).filter(|y| (y - line).abs() <= 0.55).collect();
        let Some((&lo, &hi)) = on.first().zip(on.last()) else { continue };
        let (thick, mid) = (hi - lo + STEP, (lo + hi) / 2.);
        if (0.18..=0.93).contains(&thick) && on.len() as f64 * STEP > 0.78 * thick && (mid - line).abs() < 0.34 { edges.push((*u, mid, thick)); }
    }
    let share = edges.len() as f64 * STEP / wide;
    if share < 0.7 { return Some(nothing); }
    let (skew, along) = fit(&edges.iter().map(|e| (e.0, e.1)).collect::<Vec<_>>());
    let thickness = median(&mut edges.iter().map(|e| e.2).collect::<Vec<_>>());
    let error = median(&mut edges.iter().map(|e| (e.1 - along - skew * e.0).abs()).collect::<Vec<_>>());
    let uneven = median(&mut edges.iter().map(|e| (e.2 - thickness).abs()).collect::<Vec<_>>());
    if error > 0.095 || uneven > 0.15 || skew.abs() > 0.33 { return Some(nothing); }
    Some(Stop { along, skew, thickness, confidence: ((f64::from(sum) * STEP / wide + 0.5) * share).min(1.), ..nothing })
}
