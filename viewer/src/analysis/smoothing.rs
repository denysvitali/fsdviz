//! Penalised smoothing of an evenly sampled polyline: the third difference
//! is damped, so straight lines and constant bends pass unchanged.

/// Halves a 13 m ripple, at 1 m spacing. A 5 m radius keeps its shape to
/// 4 cm.
const STIFFNESS: f64 = 81.0;
const ROUNDS: usize = 5;

/// Follows `raw`, sampled every `step` metres, with per-sample `weights`,
/// leaving each sample's local mean by no more than `limits`.
pub fn smooth(raw: &[[f64; 2]], weights: &[f64], limits: &[f64], step: f64) -> Vec<[f64; 2]> {
    let stiffness = STIFFNESS / step.powi(6);
    let reach = (1.5 / step).round() as usize;
    let n = raw.len();
    if n < 5 {
        return raw.to_vec();
    }
    // Single samples carry raster steps; limits apply to the line they form.
    let mean: Vec<[f64; 2]> = (0..n).map(|i| {
        let r = reach.min(i).min(n - 1 - i);
        [0, 1].map(|k| raw[i - r..=i + r].iter().map(|p| p[k]).sum::<f64>() / (2 * r + 1) as f64)
    }).collect();
    let mut w = weights.to_vec();
    let mut out = solve(raw, &w, stiffness);
    for _ in 0..ROUNDS {
        let mut over = false;
        for i in 0..n {
            let ratio = (out[i][0] - mean[i][0]).hypot(out[i][1] - mean[i][1]) / limits[i];
            if ratio > 0.9 {
                over = true;
                // Pull the neighbourhood, or one node would form a kink.
                for (j, v) in w.iter_mut().enumerate().take(i + 5).skip(i.saturating_sub(4)) {
                    *v *= 1.0 + 0.35 * ratio.min(4.0) / (1 + i.abs_diff(j)) as f64;
                }
            }
        }
        if !over {
            return out;
        }
        out = solve(raw, &w, stiffness);
    }
    for i in 0..n {
        let d = [0, 1].map(|k| out[i][k] - mean[i][k]);
        let scale = (limits[i] / d[0].hypot(d[1]).max(1e-9)).min(1.0);
        if scale < 1.0 {
            out[i] = [0, 1].map(|k| mean[i][k] + d[k] * scale);
        }
    }
    out
}

/// (W + λ D'D) x = W raw, D the third difference: banded Cholesky (LDL').
fn solve(raw: &[[f64; 2]], w: &[f64], stiffness: f64) -> Vec<[f64; 2]> {
    const D: [f64; 4] = [-1.0, 3.0, -3.0, 1.0];
    let n = raw.len();
    // a[i][k]: row i, column i - k.
    let mut a = vec![[0.0; 4]; n];
    for i in 0..n {
        a[i][0] = w[i];
    }
    for row in 0..n - 3 {
        for i in 0..4 {
            for j in 0..=i {
                a[row + i][i - j] += stiffness * D[i] * D[j];
            }
        }
    }
    let mut x: Vec<[f64; 2]> = raw.iter().zip(w).map(|(p, w)| p.map(|v| v * w)).collect();
    for i in 0..n {
        for k in (1..=3.min(i)).rev() {
            let mut v = a[i][k];
            for m in k + 1..=3.min(i) {
                v -= a[i][m] * a[i - k][m - k] * a[i - m][0];
            }
            a[i][k] = v / a[i - k][0];
        }
        for k in 1..=3.min(i) {
            a[i][0] -= a[i][k] * a[i][k] * a[i - k][0];
            let above = x[i - k];
            x[i] = [x[i][0] - a[i][k] * above[0], x[i][1] - a[i][k] * above[1]];
        }
    }
    for i in 0..n {
        x[i] = x[i].map(|v| v / a[i][0]);
    }
    for i in (0..n).rev() {
        for k in 1..=3.min(i) {
            let below = x[i];
            x[i - k] = [x[i - k][0] - a[i][k] * below[0], x[i - k][1] - a[i][k] * below[1]];
        }
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_bends_and_removes_ripple() {
        let n = 120;
        let circle: Vec<[f64; 2]> = (0..n).map(|i| (i as f64 * 0.5 / 8.0).sin_cos()).map(|(s, c)| [8.0 * c, 8.0 * s]).collect();
        let free = vec![f64::INFINITY; n];
        let out = smooth(&circle, &vec![1.0; n], &free, 0.5);
        let off = |p: &[f64; 2]| (p[0].hypot(p[1]) - 8.0).abs();
        assert!(out[12..n - 12].iter().all(|p| off(p) < 0.03));
        // The free ends flatten a little.
        let worst = out.iter().map(off).fold(0.0, f64::max);
        assert!(worst < 0.12, "{worst}");
        let ripple: Vec<[f64; 2]> = (0..n).map(|i| [0.1 * (i as f64 * 1.3).sin(), i as f64 * 0.5]).collect();
        let out = smooth(&ripple, &vec![1.0; n], &free, 0.5);
        assert!(out[8..n - 8].iter().all(|p| p[0].abs() < 0.004));
        // A bridged hole carries almost no weight.
        let mut w = vec![1.0; n];
        w[50..58].fill(1e-4);
        assert!(solve(&circle, &w, 5200.0)[40..70].iter().all(|p| off(p) < 0.05));
    }

    #[test]
    fn a_real_step_is_followed_within_its_limit() {
        let step: Vec<[f64; 2]> = (0..80).map(|i| [if i < 40 { 0.0 } else { 0.8 }, i as f64 * 0.5]).collect();
        let out = smooth(&step, &[1.0; 80], &[0.12; 80], 0.5);
        for (i, p) in out.iter().enumerate() {
            let mean = (i - 3.min(i)..=(i + 3).min(79)).map(|j| step[j][0]).sum::<f64>() / ((i + 3).min(79) - (i - 3.min(i)) + 1) as f64;
            assert!((p[0] - mean).abs() < 0.13, "{i} {} {mean}", p[0]);
        }
    }
}
