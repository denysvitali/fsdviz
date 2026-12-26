//! Filters along a line of points [`STEP`] apart, open or closed.
use super::{closed, STEP};
use glam::Vec2;

/// What a wall's bends cost against the distance to its returns.
const STIFF: f64 = 10.;

/// Neighbours of point `i`, around the seam of a loop.
pub(super) fn beside(n: usize, looped: bool, i: usize, step: isize) -> usize {
    let j = i as isize + step;
    if looped { j.rem_euclid(n as isize - 1) as usize } else { j.clamp(0, n as isize - 1) as usize }
}

pub(super) fn blend(line: &mut [Vec2], passes: usize) {
    let (n, looped) = (line.len(), closed(line));
    for _ in 0..passes {
        let old = line.to_vec();
        for (i, p) in line.iter_mut().enumerate() {
            if !looped && (i == 0 || i + 1 == n) { continue; }
            *p = 0.25 * (old[beside(n, looped, i, -1)] + 2. * old[i] + old[beside(n, looped, i, 1)]);
        }
    }
}

/// Weighted values between two limits, binned: no sorting, and a value on a
/// bin's edge can't make the result jump.
pub(super) struct Spread {
    lo: f32,
    size: f32,
    bins: [f32; Self::N + 1],
    pub(super) weight: f32,
}

impl Spread {
    const N: usize = 48;

    pub(super) fn over(lo: f32, hi: f32) -> Self {
        Self { lo, size: (hi - lo) / Self::N as f32, bins: [0.; Self::N + 1], weight: 0. }
    }

    pub(super) fn add(&mut self, value: f32, weight: f32) {
        let at = ((value - self.lo) / self.size).clamp(0., Self::N as f32 - 0.001);
        let (k, t) = (at as usize, at.fract());
        self.bins[k] += weight * (1. - t);
        self.bins[k + 1] += weight * t;
        self.weight += weight;
    }

    /// The value below which `part` of the weight lies, 0 without any.
    pub(super) fn quantile(&self, part: f32) -> f32 {
        if self.weight <= 0. { return 0.; }
        let mut left = part * self.weight;
        for (k, &w) in self.bins.iter().enumerate() {
            // Each bin spreads half a bin to either side.
            if left <= w { return (self.lo + (k as f32 - 0.5 + left / w.max(1e-9)) * self.size).clamp(self.lo, self.lo + Self::N as f32 * self.size); }
            left -= w;
        }
        self.lo + Self::N as f32 * self.size
    }
}

/// For a closed line copy through the seam once, including the repeated
/// endpoint. On an open line clip the kernel at each end. Either way the
/// inner filters read a contiguous slice, even on a very short island.
pub(super) fn neighbourhoods<T: Copy>(values: &[T], looped: bool, reach: usize, mut visit: impl FnMut(usize, usize, &[T])) {
    let n = values.len();
    if looped {
        let padded: Vec<_> = (0..n + 2 * reach)
            .map(|i| values[beside(n, true, i, -(reach as isize))]).collect();
        for (i, window) in padded.windows(2 * reach + 1).enumerate() {
            visit(i, 0, window);
        }
    } else {
        for i in 0..n {
            visit(i, reach.saturating_sub(i), &values[i.saturating_sub(reach)..(i + reach + 1).min(n)]);
        }
    }
}

/// Average along the line of `values` with their weights, `reach` points to
/// either side. `rest` is the weight of 0 at every point.
pub(super) fn along<const N: usize>(values: &[([f32; N], f32)], looped: bool, reach: usize, rest: f32) -> Vec<([f32; N], f32)> {
    let weights: Vec<_> = (0..=2 * reach).map(|i| 1. - (i.abs_diff(reach) as f32 / (reach + 1) as f32).powi(2)).collect();
    let mut out = Vec::with_capacity(values.len());
    neighbourhoods(values, looped, reach, |_, start, window| {
        let (mut sum, mut weight, mut kernel) = ([0.; N], 0., 0.);
        for (&(v, w), &k) in window.iter().zip(&weights[start..]) {
            for (s, v) in sum.iter_mut().zip(v) { *s += k * w * v; }
            weight += k * w;
            kernel += k;
        }
        out.push((sum.map(|s| s / (weight + rest * kernel).max(1e-6)), weight / kernel));
    });
    out
}

/// Towards the land at each point.
pub(super) fn normals(line: &[Vec2], looped: bool) -> Vec<Vec2> {
    let n = line.len();
    (0..n).map(|i| (line[beside(n, looped, i, 1)] - line[beside(n, looped, i, -1)]).normalize_or_zero().perp()).collect()
}

fn extrema(input: &[f32], output: &mut [f32], looped: bool, length: f32, pick: impl Fn(f32, f32) -> f32) {
    let reach = (length / STEP * 0.5) as usize;
    neighbourhoods(input, looped, reach, |i, _, window| {
        output[i] = window.iter().copied().fold(input[i], &pick);
    });
}

/// Min then max removes short peaks. Max then min fills short dips.
/// Keep both operators inline in the inner loop, including in Wasm.
pub(super) fn sustained(values: &mut [f32], looped: bool, length: f32, first: impl Fn(f32, f32) -> f32, second: impl Fn(f32, f32) -> f32) {
    let mut scratch = vec![0.; values.len()];
    extrema(values, &mut scratch, looped, length, first);
    extrema(&scratch, values, looped, length, second);
}

/// Draws a kerb or a wall as built, in straight pieces and plain bends: least
/// total turning, by reweighted least squares. A bend costs what it turns
/// however wide it is, a wave costs every swing. `held` is how much each
/// point counts.
pub(super) fn straighten(line: &mut [Vec2], looped: bool, held: &[f32]) {
    // A loop goes on past its ends.
    let over = if looped { 24 } else { 0 };
    let n = line.len() + 2 * over;
    if n < 3 { return; }
    let at = |i: usize| if looped { (i + (line.len() - 1) * over - over) % (line.len() - 1) } else { i };
    let mut wall: Vec<_> = (0..n).map(|i| line[at(i)].as_dvec2()).collect();
    let held: Vec<_> = (0..n).map(|i| f64::from(held[at(i)].clamp(0.02, 1.))).collect();
    let seen: Vec<_> = wall.iter().zip(&held).map(|(p, w)| p * *w).collect();
    for _ in 0..6 {
        // The normal equations have two diagonals to either side.
        let mut rows: Vec<_> = held.iter().map(|w| [*w, 0., 0.]).collect();
        for (i, w) in wall.windows(3).enumerate() {
            let bend = STIFF / ((w[0] - 2. * w[1] + w[2]).length() + 0.004);
            for (row, by) in rows[i..].iter_mut().zip([[1., -2., 1.], [4., -2., 0.], [1., 0., 0.]]) {
                for (to, by) in row.iter_mut().zip(by) { *to += bend * by; }
            }
        }
        let mut sum = seen.clone();
        for i in 0..n {
            let [d, a, b] = rows[i];
            if i + 1 < n {
                rows[i + 1][0] -= a * a / d;
                rows[i + 1][1] -= a * b / d;
                sum[i + 1] = sum[i + 1] - sum[i] * (a / d);
            }
            if i + 2 < n {
                rows[i + 2][0] -= b * b / d;
                sum[i + 2] = sum[i + 2] - sum[i] * (b / d);
            }
        }
        for i in (0..n).rev() {
            let [d, a, b] = rows[i];
            let after = |k: usize| wall.get(i + k).copied().unwrap_or_default();
            wall[i] = (sum[i] - after(1) * a - after(2) * b) / d;
        }
    }
    for (p, w) in line.iter_mut().zip(&wall[over..]) { *p = w.as_vec2(); }
    if looped { line[line.len() - 1] = line[0]; }
}

#[test]
fn filters_keep_the_same_weights_and_extrema_across_a_short_seam() {
    let raw = [4., 9., 6., 2., 4.];
    let samples = raw.map(|x| ([x], 0.5));
    for looped in [false, true] {
        let smooth = along(&samples, looped, 8, 1.);
        let mut low = [0.; 5];
        extrema(&raw, &mut low, looped, 8., f32::min);
        for i in 0..raw.len() {
            let (mut sum, mut weight, mut least) = (0., 0., raw[i]);
            for step in -8..=8 {
                if !looped && !(0..raw.len() as isize).contains(&(i as isize + step)) { continue; }
                let v = raw[beside(raw.len(), looped, i, step)];
                let k = 1. - (step as f32 / 9.).powi(2);
                sum += k * 0.5 * v;
                weight += k;
                least = least.min(v);
            }
            assert_eq!(smooth[i], ([sum / (weight * 0.5 + weight)], 0.5));
            assert_eq!(low[i], least);
        }
    }
}
