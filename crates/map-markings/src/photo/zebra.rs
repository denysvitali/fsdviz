//! Finds a train of bars about one metre apart that starts and ends within
//! the crossing. Cars, roofs, kerbs, arrows and most shadows fail one of the
//! tests.
use super::grid::{fit, median, smooth, Grid};
use super::{metres, Patch, STEP};
use std::f64::consts::TAU;

/// Metres a patch must reach along the road.
pub const ALONG: f64 = 7.5;
/// Metres a patch must reach beyond the road's edge.
pub const BESIDE: f64 = 3.6;
/// How far from its mapped place a crossing may be.
const SHIFT: f64 = 3.1;
/// Fits below that are more likely something else.
const SURE: f64 = 0.4;

/// Offsets are metres from the patch's middle, along the road and to the left.
#[derive(Clone, Copy, Debug)]
pub struct Zebra {
    pub along: f64,
    /// Of the rightmost bar.
    pub first: f64,
    pub count: usize,
    pub spacing: f64,
    /// A bar's drift to the left per metre along the road.
    pub slope: f64,
    /// The crossing's shift along the road per metre to the left.
    pub skew: f64,
    pub length: f64,
    /// Of a bar, where the photo is sharp enough.
    pub width: Option<f64>,
    pub yellow: bool,
    pub red: bool,
    pub confidence: f64,
}

impl Zebra {
    /// Offsets of the bars' middles.
    pub fn bars(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        (0..self.count).map(|i| {
            let left = self.first + i as f64 * self.spacing;
            [self.along + self.skew * (left - self.middle()), left]
        })
    }

    pub fn middle(&self) -> f64 {
        self.first + (self.count - 1) as f64 * self.spacing / 2.
    }
}

/// How much a sample looks like paint, 0 to 1.
pub fn evidence(patch: &Patch, yellow: bool) -> Grid {
    if yellow {
        // Relative to the local brightness: paint under a tree still counts
        // and green leaves don't.
        return patch.map(|[r, g, b]| {
            let chroma = r.min(g) - b;
            ((chroma - 4. - g * 0.043 + 7.5 * ((78. - r) / 40.).clamp(0., 1.)) / (6. + g * 0.105)).clamp(0., 1.)
                * ((r - 0.81 * g + 1.) / (2. + 0.08 * g)).clamp(0., 1.) * ((r - 21.) / 25.).clamp(0., 1.)
        });
    }
    let mut light = patch.map(|[r, g, b]| (r + g + b) / 3.);
    let base = light.smooth_across(17);
    // In deep shade a bar may read 45 on asphalt of 32.
    for (l, b) in light.v.iter_mut().zip(&base.v) {
        *l = ((*l - 21.) / 16.).clamp(0., 1.) * ((*l - b * 1.034 - 0.5) / (0.148 * b + 1.)).clamp(0., 1.);
    }
    light
}

/// `half` is half the road's width, within 0.5 m. A wider train of bars counts
/// if it's clear.
pub fn find(patch: &Patch, half: f64, yellow: bool) -> Option<Zebra> {
    let sure = |z: &Zebra| z.confidence >= SURE;
    search(patch, half, yellow).filter(sure)
        .or_else(|| search(&levelled(patch), half, yellow).map(|z| Zebra { confidence: z.confidence * 0.8, ..z }).filter(sure))
}

/// Every place as bright and as grey as the next, so that paint in deep shade
/// stands out like in the sun.
fn levelled(patch: &Patch) -> Patch {
    let base = [0, 1, 2].map(|i| patch.map(|c| c[i]).smooth_across(31).smooth_along(31));
    let rgb = patch.rgb.iter().enumerate().map(|(i, c)| std::array::from_fn(|k| (c[k] * 105. / (base[k].v[i] + 4.)).min(255.))).collect();
    Patch { rgb, ..*patch }
}

fn search(patch: &Patch, half: f64, yellow: bool) -> Option<Zebra> {
    let mask = evidence(patch, yellow);
    if mask.v.iter().sum::<f32>() < 80. { return None; }
    let (rows, cols) = (mask.rows, mask.cols);
    let y = |row: usize| metres(row, rows);
    let column = |left: f64| left / STEP + (cols - 1) as f64 / 2.;

    // The strongest rhythm across the road, sustained over three metres. Its
    // phase shifts evenly along oblique bars.
    let mut best = (0f64, 0., 0., 0., 0.);
    let tune = |best: &mut (f64, f64, f64, f64, f64), pitches: &[f64], slopes: &[f64]| for &pitch in pitches {
        let wave: Vec<[f32; 2]> = (0..cols).map(|c| {
            let x = metres(c, cols);
            // Beside the road there may be anything.
            let weight = ((half + 1.25 - x.abs()) / 0.5).clamp(0., 1.);
            let (sin, cos) = (-TAU * x / pitch).sin_cos();
            [(cos * weight) as f32, (sin * weight) as f32]
        }).collect();
        let harmonic: Vec<[f32; 2]> = (0..rows).map(|r| mask.row(r).iter().zip(&wave).fold([0.; 2], |s, (m, w)| [s[0] + m * w[0], s[1] + m * w[1]])).collect();
        for &slope in slopes {
            let turned: Vec<[f32; 2]> = harmonic.iter().enumerate().map(|(r, h)| {
                let (sin, cos) = (TAU * y(r) * slope / pitch).sin_cos();
                let (sin, cos) = (sin as f32, cos as f32);
                [h[0] * cos - h[1] * sin, h[0] * sin + h[1] * cos]
            }).collect();
            let [re, im] = [0, 1].map(|i| smooth(&turned.iter().map(|t| t[i]).collect::<Vec<_>>(), 31));
            for r in 0..rows {
                if y(r).abs() > SHIFT { continue; }
                let energy = f64::from(re[r].hypot(im[r]));
                let score = energy * (1. - y(r).abs() / 24.);
                if score > best.0 {
                    *best = (score, y(r), pitch, slope, -f64::from(im[r]).atan2(f64::from(re[r])) * pitch / TAU);
                }
            }
        }
    };
    // Every other step first, then what lies between them.
    tune(&mut best, &std::array::from_fn::<_, 10, _>(|i| 0.9 + 0.03 * i as f64), &std::array::from_fn::<_, 15, _>(|i| 0.06 * (i as f64 - 7.)));
    if best.0 < 2.5 { return None; }
    let (_, _, pitch, slope, _) = best;
    tune(&mut best, &[pitch - 0.015, pitch, pitch + 0.015], &[slope - 0.03, slope, slope + 0.03]);
    let (energy, at, pitch, slope, phase) = best;
    // At the limit it's a pattern of another kind that leans further.
    if energy < if yellow { 3.2 } else { 4. } || slope.abs() > 0.4 { return None; }

    // Paint on each bar against both gaps beside it: that tells bars from a
    // white van.
    let limit = half + BESIDE - 0.7;
    let lefts: Vec<f64> = (-21..=21).map(|i| phase + pitch * f64::from(i)).filter(|x| (x + at * slope).abs() < limit).collect();
    let soft = mask.smooth_across(3);
    let contrast: Vec<Vec<f32>> = lefts.iter().map(|x| (0..rows).map(|r| {
        let sample = |by: f64| soft.between(r as f64, column(x + y(r) * slope + by));
        sample(0.) - (sample(-pitch / 2.) + sample(pitch / 2.)) / 2.
    }).collect()).collect();
    let row = ((at / STEP).round() + (rows - 1) as f64 / 2.) as usize;
    let strength: Vec<f32> = contrast.iter().map(|c| smooth(c, 29)[row.saturating_sub(6)..=(row + 6).min(rows - 1)].iter().copied().fold(f32::MIN, f32::max)).collect();
    // A bar hidden by a car is likely, a lone peak beyond is another symbol.
    let (faint, mean) = if yellow { (0.17, 0.26) } else { (0.24, 0.33) };
    let within = |i: usize| (lefts[i] + at * slope).abs() < half + 0.43;
    let seen: Vec<usize> = (0..lefts.len()).filter(|&i| strength[i] > if within(i) { faint } else { mean * 1.3 }).collect();
    // Clear bars on both sides of a car or an island belong together.
    let clear = seen.iter().map(|&i| strength[i]).sum::<f32>() > 1.6 * mean * seen.len() as f32;
    let (skipped, least) = if clear { (4, 0.6) } else { (2, 0.72) };
    let run = seen.chunk_by(|a, b| b - a <= skipped).max_by(|a, b| {
        let sum = |run: &[usize]| run.iter().map(|&i| strength[i]).sum::<f32>();
        sum(a).total_cmp(&sum(b))
    })?;
    // A kerb or an edge line may continue the rhythm, but not end with the bars.
    let endless = |i: usize| {
        // Beside oblique bars, a kerb still runs along the road.
        let beside = |r: usize, by: f64| soft.between(r as f64, column(lefts[i] + at * slope + by));
        let straight = |r: usize| (beside(r, -0.2).max(beside(r, 0.).max(beside(r, 0.2)))) - (beside(r, -pitch / 2.) + beside(r, pitch / 2.)) / 2.;
        let mean = |from: f64, to: f64, value: &dyn Fn(usize) -> f32| {
            let rows: Vec<f32> = (0..rows).filter(|&r| (from..to).contains(&(y(r) - at).abs())).map(value).collect();
            rows.iter().sum::<f32>() / rows.len().max(1) as f32
        };
        mean(3.6, 5., &|r| contrast[i][r].max(straight(r))) > 0.5 * mean(0., 1.5, &|r| contrast[i][r])
    };
    let mut run = run;
    while let [first, .., last] = *run {
        if endless(first) { run = &run[1..]; } else if endless(last) { run = &run[..run.len() - 1]; } else { break; }
    }
    if run.len() < 3 { return None; }
    let (first, count) = (run[0], run[run.len() - 1] - run[0] + 1);
    let strong = run.iter().map(|&i| strength[i]).sum::<f32>() / run.len() as f32;
    if strong < mean || count < ((half * 1.2) as usize).max(3) || (run.len() as f64) < count as f64 * least { return None; }

    // Bars keep to their rhythm. Cars and windows only come near it.
    let mut centres = vec![];
    for &i in run {
        let (mut sum, mut weight) = (0f64, 0f64);
        for r in row.saturating_sub(12)..=(row + 12).min(rows - 1) {
            for by in (-8..=8).map(|k| 0.05 * f64::from(k)) {
                let v = f64::from(soft.between(r as f64, column(lefts[i] + y(r) * slope + by)));
                (sum, weight) = (sum + v * by, weight + v);
            }
        }
        if weight > 0. { centres.push((lefts[i], lefts[i] + sum / weight)); }
    }
    let (scale, zero) = fit(&centres);
    let mut stray: Vec<f64> = centres.iter().map(|c| (c.1 - zero - scale * c.0).abs()).collect();
    if !(0.93..1.07).contains(&scale) || !(0.88..1.2).contains(&(pitch * scale)) || median(&mut stray) > 0.12 { return None; }
    let lefts: Vec<f64> = lefts.iter().map(|x| zero + scale * x).collect();
    let pitch = pitch * scale;

    // Where each bar ends. Nominal values if too few show it.
    let mut ends: Vec<(f64, f64, f64)> = vec![];
    for &i in run {
        let line = smooth(&contrast[i], 5);
        let on: Vec<bool> = line.iter().enumerate().map(|(r, &v)| v > (strength[i] * 0.44).max(0.14) && (y(r) - at).abs() < 3.45).collect();
        let visible: Vec<usize> = close(&on, 6);
        let Some((&lo, &hi)) = visible.first().zip(visible.last()) else { continue };
        let long = y(hi) - y(lo);
        if visible.len() >= 18 && (2.55..6.).contains(&long) { ends.push((lefts[i], (y(lo) + y(hi)) / 2., long + STEP)); }
    }
    let (mut along, mut skew, mut length) = (at, 0., 4.);
    let mut off = 0.;
    if ends.len() >= 3 {
        let points: Vec<_> = ends.iter().map(|e| (e.0, e.1)).collect();
        let (s, zero) = fit(&points);
        off = median(&mut points.iter().map(|p| (p.1 - zero - s * p.0).abs()).collect::<Vec<_>>());
        let middle = lefts[first] + (count - 1) as f64 * pitch / 2.;
        if s.abs() <= 0.36 && off < 0.28 {
            (skew, along) = (s, zero + s * middle);
        } else {
            along = median(&mut points.iter().map(|p| p.1).collect::<Vec<_>>());
        }
        length = median(&mut ends.iter().map(|e| e.2).collect::<Vec<_>>()).clamp(2.8, 5.9);
    }
    let left = lefts[first] + slope * along;
    let found = Zebra { along, first: left, count, spacing: pitch, slope, skew, length, width: None, yellow, red: false, confidence: 0. };
    // In the middle of the road, or across all of it where that is wider than
    // it was thought to be.
    let ends_at = [found.first - pitch / 2., found.first + (count as f64 - 0.5) * pitch];
    let covered = ends_at[1].min(half) - ends_at[0].max(-half);
    if along.abs() > SHIFT || found.middle().abs() > (half * 0.22).max(0.9) && covered < 1.6 * half { return None; }

    // Tiles, paving and fences go on where a zebra has ended.
    let beyond = |sign: f64| {
        let (mut sum, mut n) = (0f32, 0f32);
        for &i in run {
            for d in (0..10).map(|k| length / 2. + 0.9 + 0.1 * f64::from(k)) {
                let r = (along + skew * (lefts[i] - found.middle()) + sign * d) / STEP + (rows - 1) as f64 / 2.;
                if r >= 0. && r < rows as f64 { (sum, n) = (sum + contrast[i][r as usize], n + 1.); }
            }
        }
        if n > 0. { sum / n / strong } else { 0. }
    };
    let (before, after) = (beyond(-1.), beyond(1.));
    if before.max(after) > 0.6 || before + after > 0.8 { return None; }

    let width = duty(patch, &found);
    // Shadows of railings are thin, gaps between slabs are.
    if width.is_some_and(|w| !(0.4..=0.76).contains(&w)) { return None; }
    let share = run.len() as f64 / count as f64;
    let clear = ((f64::from(strong) - f64::from(mean) * 0.7) / 0.35).clamp(0., 1.);
    let shown = if ends.len() >= 3 && off < 0.28 { 1. } else { 0.7 } * if width.is_some() { 1. } else { 0.6 };
    Some(Zebra { width, confidence: (0.45 + 0.55 * clear) * share * shown * (1. - 0.4 * f64::from(before.max(after).max(0.))), ..found })
}

/// The indices that are on after gaps shorter than `gap` are filled.
fn close(on: &[bool], gap: usize) -> Vec<usize> {
    let mut out: Vec<usize> = vec![];
    for i in (0..on.len()).filter(|&i| on[i]) {
        if let Some(&last) = out.last() {
            if i - last <= gap { out.extend(last + 1..i); }
        }
        out.push(i);
    }
    // The longest stretch, not a speck beside it.
    out.chunk_by(|a, b| b - a == 1).max_by_key(|c| c.len()).map(<[usize]>::to_vec).unwrap_or_default()
}

/// Metres of paint per bar, from the brightness averaged over all of them.
fn duty(patch: &Patch, z: &Zebra) -> Option<f64> {
    let light = patch.map(|[r, g, b]| if z.yellow { r.min(g) } else { (r + g + b) / 3. });
    let n = (z.spacing / 0.05).round() as i32;
    let profile: Vec<f32> = (0..n).map(|k| {
        let by = f64::from(k - n / 2) * 0.05;
        let mut line: Vec<f64> = z.bars().map(|[along, left]| {
            (-10..=10).map(|d| {
                let d = f64::from(d) * STEP;
                let r = (along + d) / STEP + (patch.rows - 1) as f64 / 2.;
                f64::from(light.between(r, (left + by + z.slope * (along + d - z.along)) / STEP + (patch.cols - 1) as f64 / 2.))
            }).sum::<f64>() / 21.
        }).collect();
        median(&mut line) as f32
    }).collect();
    let (lo, hi) = profile.iter().fold((f32::MAX, f32::MIN), |(a, b), &v| (a.min(v), b.max(v)));
    (hi - lo > 4. + 0.04 * hi).then(|| profile.iter().filter(|&&v| v > (lo + hi) / 2.).count() as f64 * 0.05)
}

/// Whether the gaps between bars are red, as in Italy: redder than the asphalt
/// before and after them. Shade can tint even red paint blue.
pub fn red(patch: &Patch, z: &Zebra) -> bool {
    if z.count < 4 { return false; }
    let channel = [0, 1, 2].map(|i| patch.map(|c| c[i]));
    let half = z.length / 2.;
    let mut good = 0;
    for i in 0..z.count - 1 {
        let left = z.first + (i as f64 + 0.5) * z.spacing;
        let [before, middle, after] = [[-half - 1.85, -half - 0.75], [0.4 - half, half - 0.4], [half + 0.75, half + 1.85]].map(|[from, to]| {
            channel.each_ref().map(|c| median(&mut (0..9).map(|k| {
                let d = from + (to - from) * f64::from(k) / 8.;
                let along = z.along + z.skew * (left - z.middle()) + d;
                f64::from(c.between(along / STEP + (patch.rows - 1) as f64 / 2., (left + z.slope * d) / STEP + (patch.cols - 1) as f64 / 2.))
            }).collect::<Vec<_>>()))
        });
        let redder = |c: usize| {
            let by = |p: [f64; 3]| (p[0] - p[c]) / p[c].max(55.);
            by(middle) > by(before).max(by(after)) + 0.04
        };
        if before[1].min(middle[1]).min(after[1]) > 20. && redder(1) && redder(2) { good += 1; }
    }
    f64::from(good) >= 0.7 * (z.count - 1) as f64
}

/// White bars, also faint ones in the shade if the red between them shows that
/// it is a crossing.
pub fn find_on_red(patch: &Patch, half: f64) -> Option<Zebra> {
    let plain = find(patch, half, false);
    let candidate = plain.or_else(|| {
        let mut light: Vec<f64> = patch.rgb.iter().map(|c| f64::from(c[0] + c[1] + c[2]) / 3.).collect();
        if !(25. ..105.).contains(&median(&mut light)) { return None; }
        let stretched = Patch { rgb: patch.rgb.iter().map(|c| c.map(|v| ((v - 60.) * 3. + 50.).clamp(0., 255.))).collect(), ..*patch };
        find(&stretched, half, false).map(|z| Zebra { confidence: z.confidence * 0.7, ..z })
    });
    candidate.filter(|z| red(patch, z)).map(|z| Zebra { red: true, ..z }).or(plain)
}
