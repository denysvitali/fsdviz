//! The aerial photo against our lane edges: how far its road lies beside
//! the one we see.
use super::{Estimate, MAX_LATERAL, MAX_YAW};
use crate::scenery::street::path_at;

/// Lateral search step, metres.
const STEP: f64 = 0.125;
/// Ridge flanks either side of a marking, metres: paint is narrow, so
/// the photo must be darker at both. A kerb, verge or concrete strip is
/// bright at the inner flank and never counts.
const SIDE: f64 = 1.0;
const INNER: f64 = 0.5;
/// Distance bins relative to the car, metres: each votes an offset.
const BINS: [f64; 12] = [-24., -16., -8., 0., 8., 16., 24., 32., 40., 48., 56., 64.];
/// Edge samples per metre of lane edge, and at most this many in total.
const SPACING: f64 = 1.0;
const MAX_POINTS: usize = 320;
/// A bin's peak must stand this many standard deviations above its
/// mean, this much brighter than its flanks (luma, 0–255), and beat
/// the best offset more than 1.5 m away (another lane line) by 20 %.
/// Lenient alone (dashes, cars): the bins must also agree on a line.
const MIN_PEAK: f64 = 2.0;
const MIN_CONTRAST: f64 = 6.0;
const DOMINANCE: f64 = 1.2;
/// Votes needed, the distance they span and the fit's residual limit.
const MIN_BINS: usize = 5;
const MIN_SPAN: f64 = 20.0;
const MAX_RESIDUAL: f64 = 0.5;

/// Photo luminance (0–255) at scene (x, z), None outside loaded tiles.
pub trait Field {
    fn luma(&self, x: f64, z: f64) -> Option<f64>;
}

/// One 8-bit luminance image (a decoded imagery tile).
#[derive(Clone, Debug, PartialEq)]
pub struct Luma {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
    /// A bit per pixel for the renderer's foliage shading. Never persisted.
    green: Vec<u8>,
}

impl Luma {
    /// From RGBA8 pixels (sRGB values: the photo as seen).
    pub fn from_rgba(width: u32, height: u32, rgba: &[u8]) -> Luma {
        let data = rgba.chunks_exact(4).map(|p| ((u32::from(p[0]) * 54 + u32::from(p[1]) * 183 + u32::from(p[2]) * 19) >> 8) as u8).collect();
        let green = rgba.chunks(32).map(|pixels| {
            pixels.chunks_exact(4).enumerate().fold(0, |bits, (i, p)| {
                let [r, g, b] = [i16::from(p[0]), i16::from(p[1]), i16::from(p[2])];
                bits | (u8::from(g - r >= 4 && g - b >= 10 && (32..180).contains(&g)) << i)
            })
        }).collect();
        Luma { width, height, data, green }
    }

    pub fn bytes(&self) -> usize {
        self.data.len() + self.green.len()
    }

    /// Require both green leaves and mottled light. A uniformly green
    /// playing field or lawn should remain flat.
    pub fn foliage(&self, u: f32, v: f32, radius: f32) -> bool {
        let (w, h) = (self.width as f32, self.height as f32);
        let (x, y, r) = (u * w, v * h, radius * w);
        if r < 1. || x < r || y < r || x + r >= w || y + r >= h {
            return false;
        }
        let mut hits = 0;
        let (mut low, mut high) = (255, 0);
        for dy in [-r, 0., r] {
            for dx in [-r, 0., r] {
                let k = (y + dy) as usize * self.width as usize + (x + dx) as usize;
                if self.green.get(k / 8).is_some_and(|v| v & (1 << (k % 8)) != 0) {
                    hits += 1;
                    low = low.min(self.data[k]);
                    high = high.max(self.data[k]);
                }
            }
        }
        hits >= 5 && high.saturating_sub(low) > 26 && low < 95
    }

    /// Bilinear sample at (u, v) in 0..1, None outside.
    pub fn sample(&self, u: f64, v: f64) -> Option<f64> {
        if !(0.0..=1.0).contains(&u) || !(0.0..=1.0).contains(&v) || self.width < 2 || self.height < 2 {
            return None;
        }
        let x = (u * f64::from(self.width) - 0.5).clamp(0.0, f64::from(self.width - 1) - 1e-6);
        let y = (v * f64::from(self.height) - 0.5).clamp(0.0, f64::from(self.height - 1) - 1e-6);
        let (x0, y0) = (x as usize, y as usize);
        let (fx, fy) = (x - x0 as f64, y - y0 as f64);
        let w = self.width as usize;
        let at = |x: usize, y: usize| f64::from(*self.data.get(y * w + x).unwrap_or(&0));
        let top = at(x0, y0) * (1.0 - fx) + at(x0 + 1, y0) * fx;
        let bottom = at(x0, y0 + 1) * (1.0 - fx) + at(x0 + 1, y0 + 1) * fx;
        Some(top * (1.0 - fy) + bottom * fy)
    }
}

/// A lane edge in the scene frame (x right, −z forward). `painted`: the
/// car reports a solid or broken line, not a kerb or unmarked edge.
#[derive(Clone, Debug, PartialEq)]
pub struct Edge {
    pub points: Vec<[f64; 2]>,
    pub painted: bool,
}

/// Lane edges against the photo `field`. None without a clear,
/// consistent answer.
pub fn estimate(field: &dyn Field, edges: &[Edge]) -> Option<Estimate> {
    let edges = voters(distinct_edges(edges));
    // One line matches every stripe it passes: nothing to align.
    if edges.len() < 2 {
        return None;
    }
    let points = resample(&edges);
    let flank = (SIDE / STEP).round() as usize;
    let inner = (INNER / STEP).round() as usize;
    let span = OFFSETS + 2 * flank;
    let mut stripes = vec![Stripe::default(); edges.len()];
    let mut votes = vec![];
    for bin in BINS.windows(2) {
        let mine: Vec<_> = points.iter().filter(|(_, p)| -p[1] >= bin[0] && -p[1] < bin[1]).collect();
        if mine.len() < 4 {
            continue;
        }
        // Each point's luminance profile across the search range, then
        // the ridge (marking minus its brightest flank) per offset, averaged.
        let mut sum = vec![0.0; OFFSETS];
        let mut count = vec![0u32; OFFSETS];
        let mut profile = vec![None; span];
        for &&(id, p) in &mine {
            let stripe = &mut stripes[id];
            for (k, slot) in profile.iter_mut().enumerate() {
                *slot = field.luma(p[0] - MAX_LATERAL - SIDE + k as f64 * STEP, p[1]);
            }
            for k in 0..OFFSETS {
                let c = k + flank;
                if let (Some(l), Some(il), Some(m), Some(ir), Some(r)) = (profile[k], profile[c - inner], profile[c], profile[c + inner], profile[c + flank]) {
                    let ridge = above_flanks([l, il, m, ir, r]);
                    // One bright rail among two edges must stay below
                    // MIN_CONTRAST even when it spans the entire bin.
                    sum[k] += ridge.min(11.5);
                    stripe.sum[k] += ridge.min(60.);
                    stripe.count[k] += 1;
                    count[k] += 1;
                }
            }
        }
        let need = (mine.len() as u32 * 3).div_ceil(5);
        let scores: Vec<Option<f64>> = sum.iter().zip(&count).map(|(s, &n)| (n >= need).then(|| s / f64::from(n))).collect();
        // Compare paint over a texel neighbourhood. A stripe exactly
        // between steps can otherwise lose to a perfectly sampled rival
        // one lane away, even when more edges support the true offset.
        let mut filtered = scores.clone();
        for (k, w) in scores.windows(3).enumerate() {
            if let [Some(l), Some(c), Some(r)] = w {
                filtered[k + 1] = Some((l + 2. * c + r) * 0.25);
            }
        }
        if let Some(vote) = peak(&filtered, MIN_CONTRAST) {
            let distance = mine.iter().map(|(_, p)| -p[1]).sum::<f64>() / mine.len() as f64;
            votes.push((distance, vote.0, vote.1));
        }
    }
    fit(&votes).filter(|&e| painted(field, &edges, e) >= 2).or_else(|| pooled(&stripes))
}

/// Kerbs and unmarked edges show no paint where they really are, but
/// may land on a line a lane over: only painted edges vote and must
/// match. All of them when the car reports no styles.
fn voters(edges: Vec<(&[[f64; 2]], bool)>) -> Vec<&[[f64; 2]]> {
    let any = edges.iter().any(|e| e.1);
    edges.into_iter().filter(|e| e.1 || !any).map(|e| e.0).collect()
}

// Adjacent lanes report the same divider with slightly different samples.
fn distinct_edges(edges: &[Edge]) -> Vec<(&[[f64; 2]], bool)> {
    let mut out = Vec::<(f64, &[[f64; 2]], bool)>::new();
    for edge in edges {
        let Some(near) = edge.points.iter().min_by(|a, b| a[1].abs().total_cmp(&b[1].abs())) else { continue };
        if let Some(seen) = out.iter_mut().find(|o| (o.0 - near[0]).abs() < 0.5) {
            seen.2 |= edge.painted;
        } else if out.len() < 8 {
            out.push((near[0], &edge.points, edge.painted));
        }
    }
    out.into_iter().map(|(_, points, painted)| (points, painted)).collect()
}

/// Ridge: a marking minus its brightest flank, from five samples across it.
fn above_flanks([l, il, m, ir, r]: [f64; 5]) -> f64 {
    (m - (0.5 * (l + r)).max(il).max(ir)).max(0.)
}

/// The ridge at scene (x, z).
fn ridge(field: &dyn Field, x: f64, z: f64) -> Option<f64> {
    let at = |dx: f64| field.luma(x + dx, z);
    Some(above_flanks([at(-SIDE)?, at(-INNER)?, at(0.)?, at(INNER)?, at(SIDE)?]))
}

/// One stripe can refine a mapped street locally, never select a street
/// by itself. Require narrow highlights across at least 15 m of the road.
pub fn divider(field: &dyn Field, path: &[[f32; 2]], offset: f32, road: Estimate) -> Option<Estimate> {
    let slope = road.yaw.tan();
    let mut scores = [0.; 15];
    let mut hits = [0; 15];
    let mut first = [16; 15];
    let mut last = [-16; 15];
    for d in -16..=16 {
        let Some(x) = path_at(path, d as f32) else { continue };
        let mid = f64::from(x + offset) - road.right + slope * f64::from(d);
        for (i, score) in scores.iter_mut().enumerate() {
            let dx = (i as f64 - 7.) * STEP;
            if let Some(r) = ridge(field, mid + dx, -f64::from(d)).filter(|&r| r > 22.) {
                *score += r.min(100.) * (1. - 0.2 * dx.abs());
                hits[i] += 1;
                first[i] = first[i].min(d);
                last[i] = d;
            }
        }
    }
    let i = (0..scores.len()).filter(|&i| hits[i] >= 10 && last[i] - first[i] >= 15)
        .max_by(|&a, &b| scores[a].total_cmp(&scores[b]))?;
    let right = road.right - (i as f64 - 7.) * STEP;
    (right.abs() <= MAX_LATERAL).then_some(Estimate { right, ..road })
}

/// One sample per metre, 24 m behind to 39 m ahead. Recover the runs of
/// white paint on a confirmed divider, independent of its jagged pixel edges.
pub fn paint_runs(field: &dyn Field, path: &[[f32; 2]], offset: f32, fit: Estimate) -> [[f32; 4]; 16] {
    let slope = fit.yaw.tan();
    let mut bright = [false; 66];
    for (i, hit) in bright.iter_mut().enumerate() {
        let d = i as f32 - 25.;
        let Some(x) = path_at(path, d) else { continue };
        let centre = f64::from(x + offset) - fit.right + slope * f64::from(d);
        *hit = (-2..=2).any(|j| ridge(field, centre + f64::from(j) * STEP, -f64::from(d)).is_some_and(|r| r > 19.));
    }
    // A majority closes a one-pixel hole and rejects isolated reflections.
    let mut runs = [[0.; 4]; 16];
    for (i, window) in bright.windows(3).enumerate() {
        runs[i / 4][i % 4] = f32::from(window.iter().filter(|&&b| b).count() >= 2);
    }
    runs
}

/// An edge shows paint when its mean ridge (capped per sample at 60)
/// reaches this luma. Off paint, Esri z19 stays below 3.
const EDGE_PAINT: f64 = 4.5;

/// Lane paint repeats every lane: shifted a lane over, one bright line
/// can carry the vote while another edge lies on grass or the wrong
/// carriageway. Edges showing paint where the correction puts them,
/// allowing 37.5 cm of lane-width error. A painted edge can still look
/// bare (worn, shadowed, blurred), so callers ask for two, not all.
fn painted(field: &dyn Field, edges: &[&[[f64; 2]]], e: Estimate) -> usize {
    let slope = e.yaw.tan();
    edges.iter().filter(|&&line| {
        // Average along the edge first: the best of seven noisy samples
        // would find paint anywhere.
        let (mut sum, mut n) = ([0.; 7], [0u32; 7]);
        for (_, p) in resample(&[line]) {
            let x = p[0] - e.right + slope * -p[1];
            for (k, (s, n)) in sum.iter_mut().zip(&mut n).enumerate() {
                if let Some(r) = ridge(field, x + (k as f64 - 3.) * STEP, p[1]) {
                    *s += r.min(60.);
                    *n += 1;
                }
            }
        }
        sum.iter().zip(n).any(|(s, n)| n >= 8 && s / f64::from(n) >= EDGE_PAINT)
    }).count()
}

/// Pooled scores have no yaw and often no clear winner between lanes.
/// GPS registration is usually within a couple of metres; lane aliases
/// sit a lane width (3–4 m) further. Scores far from it need clearly
/// more paint: 3.5 m out weighs 0.68, 5 m out 0.46.
const PRIOR: f64 = 4.0;

fn prior(k: usize) -> f64 {
    let offset = k as f64 * STEP - MAX_LATERAL;
    (-0.5 * (offset / PRIOR).powi(2)).exp()
}

const OFFSETS: usize = (2. * MAX_LATERAL / STEP) as usize + 1;

#[derive(Clone)]
struct Stripe {
    sum: [f64; OFFSETS],
    count: [usize; OFFSETS],
}

impl Default for Stripe {
    fn default() -> Self {
        Self { sum: [0.; OFFSETS], count: [0; OFFSETS] }
    }
}

/// Per-edge cap in the pooled score: one bright rail or kerb can't
/// outweigh two plain lines.
const EDGE_CAP: f64 = 12.0;

// Faint or dashed paint can leave too few clear bins. Pool along each
// edge and sum the edges at each offset; at least two must show paint.
fn pooled(stripes: &[Stripe]) -> Option<Estimate> {
    let mut scores = vec![None; OFFSETS];
    let mut support = vec![0; OFFSETS];
    // Allow 37.5 cm of lane-width error. Prefer the centre of the
    // neighbourhood when the same stripe supports several offsets.
    for k in 3..OFFSETS - 3 {
        let (mut sum, mut valid) = (0., false);
        for stripe in stripes {
            let best = (k - 3..=k + 3)
                .filter(|&j| stripe.count[j] >= 32)
                .map(|j| stripe.sum[j] / stripe.count[j] as f64 * (1. - 0.015 * k.abs_diff(j) as f64))
                .reduce(f64::max);
            if let Some(b) = best {
                valid = true;
                sum += b.min(EDGE_CAP);
                support[k] += usize::from(b >= EDGE_PAINT);
            }
        }
        scores[k] = valid.then(|| sum * prior(k));
    }
    let (offset, _) = peak(&scores, 2. * EDGE_PAINT)?;
    let k = ((offset + MAX_LATERAL) / STEP).round() as usize;
    (support[k.min(OFFSETS - 1)] >= 2).then_some(Estimate { right: -offset, yaw: 0., confidence: 0.5 })
}

/// Points every [`SPACING`] metres along the edges within the bins.
fn resample(edges: &[&[[f64; 2]]]) -> Vec<(usize, [f64; 2])> {
    let mut out = vec![];
    for (id, edge) in edges.iter().enumerate() {
        let mut carry = 0.0;
        for w in edge.windows(2) {
            let (a, b) = (w[0], w[1]);
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            if !len.is_finite() || len <= 0.0 || len > 100.0 {
                continue;
            }
            let mut s = carry;
            while s < len {
                let p = [a[0] + (b[0] - a[0]) * s / len, a[1] + (b[1] - a[1]) * s / len];
                if -p[1] >= BINS[0] && -p[1] < BINS[BINS.len() - 1] {
                    out.push((id, p));
                    if out.len() >= MAX_POINTS {
                        return out;
                    }
                }
                s += SPACING;
            }
            carry = s - len;
        }
    }
    out
}

/// The offset (metres, + right) of a clear peak and its strength (σ).
fn peak(scores: &[Option<f64>], contrast: f64) -> Option<(f64, f64)> {
    let valid: Vec<(usize, f64)> = scores.iter().enumerate().filter_map(|(k, s)| s.map(|s| (k, s))).collect();
    if valid.len() < scores.len() * 3 / 4 {
        return None;
    }
    let n = valid.len() as f64;
    let mean = valid.iter().map(|v| v.1).sum::<f64>() / n;
    let sd = (valid.iter().map(|v| (v.1 - mean).powi(2)).sum::<f64>() / n).sqrt();
    let &(best, top) = valid.iter().max_by(|a, b| a.1.total_cmp(&b.1))?;
    let away = (1.5 / STEP) as usize;
    let rival = valid.iter().filter(|v| v.0.abs_diff(best) > away).map(|v| v.1).fold(f64::NEG_INFINITY, f64::max);
    let z = (top - mean) / sd.max(1e-9);
    // Interpolate between samples so a slow drift doesn't jump by a whole step.
    let mut delta = 0.;
    if best > 0 && best + 1 < scores.len() {
        if let (Some(l), Some(r)) = (scores[best - 1], scores[best + 1]) {
            delta = 0.5 * (r - l) / (2. * top - l - r).max(1e-9);
        }
    }
    (z >= MIN_PEAK && top >= contrast && top >= rival * DOMINANCE).then_some(((best as f64 + delta) * STEP - MAX_LATERAL, z))
}

/// Find the largest consistent set before fitting. A junction or a
/// parked car can outshine the paint in several adjacent bins.
fn consensus(votes: &[(f64, f64, f64)]) -> Vec<(f64, f64, f64)> {
    let mut best = vec![];
    let mut error = f64::INFINITY;
    for (i, &(d, x, _)) in votes.iter().enumerate() {
        for &(end, y, _) in &votes[i + 1..] {
            if end - d < MIN_SPAN {
                continue;
            }
            let slope = (y - x) / (end - d);
            if slope.abs() > MAX_YAW.tan() + STEP / (end - d) {
                continue;
            }
            let residual = |p: &(f64, f64, f64)| (p.1 - x - slope * (p.0 - d)).abs();
            let group: Vec<_> = votes.iter().copied().filter(|p| residual(p) <= MAX_RESIDUAL).collect();
            let cost = group.iter().map(residual).sum::<f64>();
            if group.len() > best.len() || (group.len() == best.len() && cost < error) {
                best = group;
                error = cost;
            }
        }
    }
    best
}

fn fit(votes: &[(f64, f64, f64)]) -> Option<Estimate> {
    let line = |v: &[(f64, f64, f64)]| -> Option<(f64, f64, f64)> {
        let w: f64 = v.iter().map(|p| p.2).sum();
        let (md, mo) = (v.iter().map(|p| p.2 * p.0).sum::<f64>() / w, v.iter().map(|p| p.2 * p.1).sum::<f64>() / w);
        let sdd: f64 = v.iter().map(|p| p.2 * (p.0 - md).powi(2)).sum();
        if sdd <= 0.0 {
            return None;
        }
        let b = v.iter().map(|p| p.2 * (p.0 - md) * (p.1 - mo)).sum::<f64>() / sdd;
        let a = mo - b * md;
        let rms = (v.iter().map(|p| p.2 * (p.1 - a - b * p.0).powi(2)).sum::<f64>() / w).sqrt();
        Some((a, b, rms))
    };
    let votes = consensus(votes);
    if votes.len() < MIN_BINS {
        return None;
    }
    let (a, b, rms) = line(&votes)?;
    if rms > MAX_RESIDUAL {
        return None;
    }
    // The photo's markings sit at lane + a + b·d (metres right, d ahead):
    // move it left by a, and turn it counterclockwise by b.
    let yaw = b.atan();
    if a.abs() > MAX_LATERAL || yaw.abs() > MAX_YAW {
        return None;
    }
    let strength = votes.iter().map(|v| v.2).sum::<f64>() / votes.len() as f64;
    let confidence = (votes.len() as f64 / 4.0).min(1.0) * ((strength - MIN_PEAK + 1.0) / 3.0).clamp(0.0, 1.0);
    Some(Estimate { right: -a, yaw, confidence })
}

#[cfg(test)]
mod tests;
