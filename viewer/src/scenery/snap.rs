//! Road snap (docs/scenery.md § Road snap): GPS registration is a
//! few metres off, so the aerial photo's road sits beside the perceived
//! lanes. [`estimate`] finds the lateral offset and small yaw that put the
//! photo's lane markings on our lane edges; [`Snap`] smooths the result
//! and holds it. `Scenery::geo` applies it (with the manual [`Nudge`]),
//! so imagery and buildings move together.
//!
//! Along-track offsets stay unobservable from parallel stripes (the same
//! limit as `analysis::world`): the snap leaves them to the nudge.

/// Correction bounds, metres and radians (3°).
pub const MAX_LATERAL: f64 = 8.0;
pub const MAX_YAW: f64 = 0.052_36;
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

/// The correction that puts the photo's road on the lanes: apply as
/// `GeoFrame::corrected(right, 0, yaw)` on top of what was sampled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    pub right: f64,
    pub yaw: f64,
    /// 0..1: how many bins agreed and how clearly.
    pub confidence: f64,
}

impl Estimate {
    /// A first street match on leaving a space still has some of the
    /// uncertainty of the parking lanes. Restore full weight as they settle.
    pub fn leaving(mut self, parking: f32) -> Self {
        self.confidence *= 1. - f64::from(parking.min(0.5));
        self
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
                    let ridge = (m - (0.5 * (l + r)).max(il).max(ir)).max(0.0);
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

/// Ridge (marking minus its brightest flank) at scene (x, z).
fn ridge(field: &dyn Field, x: f64, z: f64) -> Option<f64> {
    let at = |dx: f64| field.luma(x + dx, z);
    let (l, il, m, ir, r) = (at(-SIDE)?, at(-INNER)?, at(0.)?, at(INNER)?, at(SIDE)?);
    Some((m - (0.5 * (l + r)).max(il).max(ir)).max(0.))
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
        let Some(x) = super::street::path_at(path, d as f32) else { continue };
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
        let Some(x) = super::street::path_at(path, d) else { continue };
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

/// A manual offset on top of the snap (Layers → Aerial imagery): metres
/// right and ahead, radians counterclockwise.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Nudge {
    pub right: f64,
    pub forward: f64,
    pub yaw: f64,
}

/// Manual bounds: GPS is rarely further off than this.
const NUDGE_SHIFT: f64 = 15.0;
const NUDGE_TURN: f64 = 0.087_27; // 5°

impl Nudge {
    pub fn bounded(self) -> Nudge {
        Nudge {
            right: self.right.clamp(-NUDGE_SHIFT, NUDGE_SHIFT),
            forward: self.forward.clamp(-NUDGE_SHIFT, NUDGE_SHIFT),
            yaw: self.yaw.clamp(-NUDGE_TURN, NUDGE_TURN),
        }
    }

    /// From its stored form, `right,forward,yaw`.
    pub fn parse(s: &str) -> Option<Nudge> {
        let v: Vec<f64> = s.split(',').map(|p| p.trim().parse::<f64>().ok().filter(|v| v.is_finite())).collect::<Option<_>>()?;
        let [right, forward, yaw] = v[..] else { return None };
        Some(Nudge { right, forward, yaw }.bounded())
    }
}

impl std::fmt::Display for Nudge {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{},{},{}", self.right, self.forward, self.yaw)
    }
}

/// Seconds for the snap to settle onto a new estimate (wall clock: a
/// paused frame settles too).
const SETTLE: f64 = 0.38;
/// Replay seconds to ease out what a new tile changed in a solved drive.
const REFINE: f64 = 4.;
/// Below this speed (m/s), spend the correction in proportion to
/// distance driven. A newly identified street must not slide past a
/// stopped car or travel sideways faster than a parking manoeuvre.
const FOLLOW_SPEED: f64 = 4.;
/// Without estimates the confidence fades over this many seconds and the
/// held correction over [`HOLD`].
const FADE: f64 = 5.0;
const HOLD: f64 = 30.0;
/// Metres and radians nobody sees. An exponential never quite arrives, and
/// a paused page would redraw for minutes.
const ARRIVED: f64 = 1e-6;
/// Nothing measures along the road: that part of the correction expires.
const DRIFT: f64 = 60.0;
/// A replay jump larger than this (seek, pose gap) starts over.
const JUMP: f64 = 2.0;
/// Cached tiles align within a few frames of a seek. Never leave the scene
/// empty for longer: the GPS fit is within a few metres.
const PREPARE_MS: f64 = 300.;
/// Bound cold waits even when an offline provider never replies.
const MAP_MS: f64 = 1800.;
/// A cold map can require a provider session and several tile requests.
const ACQUIRE_MS: f64 = 8000.;

/// The smoothed correction. Steps from data up to the frame: after a seek
/// it starts from none and settles within seconds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Snap {
    pub right: f64,
    /// What is left of a correction found before a turn.
    pub forward: f64,
    pub yaw: f64,
    pub confidence: f64,
    /// 0..1: the photo recently showed lane markings along our lanes (any
    /// estimate, agreeing or not), fading like `confidence` without.
    pub seen: f64,
    /// A whole-drive solution lies underneath, so nothing here has to
    /// outlast the street that measured it.
    pub solved: bool,
    /// Replay time and wall clock (ms) of the last step.
    at: Option<(f64, f64)>,
    /// The car's heading that `right` and `forward` refer to.
    heading: Option<f64>,
    /// Distance at the current pose and at the last alignment step.
    metres: Option<f64>,
    applied: Option<f64>,
    /// The last estimate's absolute target: the next must agree.
    tracking: Tracking,
    motion: Motion,
    pub(super) waiting_for_map: bool,
}

/// After a paused seek, give cached tiles a short chance to align before
/// presenting the destination. A later first fix glides the map into place.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Motion {
    #[default]
    Acquiring,
    Preparing(f64),
    /// Drawn by GPS, first fix pending or easing in, since this wall clock.
    Gliding(f64),
    Following,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Clock {
    Wall,
    Replay,
}

/// Consecutive estimates agree within this (metres, radians).
const AGREE: (f64, f64) = (0.75, 0.01);
/// Agreeing estimates in a row (~250 ms apart) to lock on, and to move an
/// existing lock elsewhere: neighbouring looks share most of the photo,
/// so one repeat proves little, and a lock is worth defending.
const LOCK: u32 = 4;
const SWITCH: u32 = 12;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Tracking {
    /// No estimate last look; remembers the lock it interrupted, which an
    /// agreeing estimate resumes at once.
    #[default]
    Gap,
    Held(Estimate),
    Candidate(Estimate, u32),
    /// The target and a challenger with its run of agreeing estimates.
    Locked(Estimate, Option<(Estimate, u32)>),
}

fn agrees(a: Estimate, b: Estimate) -> bool {
    (a.right - b.right).abs() < AGREE.0 && (a.yaw - b.yaw).abs() < AGREE.1
}

/// `run` extended by `e`, or restarted at `e`.
fn extend(run: Option<(Estimate, u32)>, e: Estimate) -> (Estimate, u32) {
    match run {
        Some((p, n)) if agrees(e, p) => (e, n + 1),
        _ => (e, 1),
    }
}

impl Tracking {
    /// The lateral share of a ground offset changes as the car turns.
    fn shift(&mut self, right: f64) {
        match self {
            Tracking::Gap => {}
            Tracking::Held(e) | Tracking::Candidate(e, _) | Tracking::Locked(e, None) => e.right += right,
            Tracking::Locked(e, Some((next, _))) => {
                e.right += right;
                next.right += right;
            }
        }
    }

    fn next(self, found: Option<Estimate>) -> Tracking {
        let Some(e) = found else {
            return match self {
                Tracking::Locked(t, _) | Tracking::Held(t) => Tracking::Held(t),
                _ => Tracking::Gap,
            };
        };
        match self {
            Tracking::Locked(t, _) | Tracking::Held(t) if agrees(e, t) => Tracking::Locked(e, None),
            Tracking::Locked(t, run) => {
                let run = extend(run, e);
                if run.1 >= SWITCH { Tracking::Locked(run.0, None) } else { Tracking::Locked(t, Some(run)) }
            }
            Tracking::Candidate(p, n) => {
                let run = extend(Some((p, n)), e);
                if run.1 >= LOCK { Tracking::Locked(run.0, None) } else { Tracking::Candidate(run.0, run.1) }
            }
            Tracking::Gap | Tracking::Held(_) => Tracking::Candidate(e, 1),
        }
    }
}

pub enum Observation {
    Between,
    Sample(Option<Estimate>),
    Street(Estimate),
}

impl Observation {
    /// A centreline supported on both sides of the car owns registration,
    /// even when the nearby photo has a slightly different offset.
    pub fn measured(paint: Option<Estimate>, street: Option<Estimate>) -> Self {
        street.map_or(Self::Sample(paint), Self::Street)
    }
}

impl Snap {
    /// Matching runs after the other layers have placed geometry. On a
    /// paused seek, draw the recorded road immediately and add geographic
    /// layers together, registered if the tiles are cached.
    pub fn begin_replay(&mut self, time: f64, now: f64, align: bool) {
        if self.at.is_none_or(|(t, _)| (time - t).abs() > JUMP) {
            *self = Self {
                at: Some((time, now)),
                heading: self.heading,
                solved: self.solved,
                motion: if align { Motion::Preparing(now) } else { Motion::Following },
                ..Self::default()
            };
        }
        if let Motion::Preparing(start) | Motion::Gliding(start) = self.motion {
            if !align || self.at.is_some_and(|(t, _)| time != t) || now - start >= ACQUIRE_MS {
                self.motion = Motion::Following;
            } else if now - start >= if self.waiting_for_map { MAP_MS } else { PREPARE_MS } {
                self.motion = Motion::Gliding(start);
            }
        }
    }

    pub fn preparing(&self) -> bool {
        matches!(self.motion, Motion::Preparing(_))
    }

    /// A paused view still wants its first fix. Keep checking for it.
    pub fn acquiring(&self) -> bool {
        matches!(self.motion, Motion::Preparing(_) | Motion::Gliding(_))
    }

    pub(super) fn advance(&mut self, heading: f64, metres: f64) {
        self.metres = Some(metres);
        self.turn(heading);
    }

    /// GPS is off by about the same metres on the ground through a turn.
    /// Keep the correction there instead of swinging the map with the car.
    pub fn turn(&mut self, heading: f64) {
        let Some(before) = self.heading.replace(heading) else { return };
        let (s, c) = (heading - before).sin_cos();
        let right = self.right * c + self.forward * s;
        self.forward = self.forward * c - self.right * s;
        self.tracking.shift(right - self.right);
        self.right = right;
    }

    /// The registration underneath moved: keep the map where it is drawn.
    pub fn rebase(&mut self, right: f64, forward: f64, yaw: f64) {
        let (s, c) = self.yaw.sin_cos();
        // Scene axes, −z ahead (`GeoFrame::corrected`).
        let (x, z) = (c * right - s * forward, -s * right - c * forward);
        self.right += x;
        self.forward -= z;
        self.yaw += yaw;
    }

    /// Sample the uncorrected photo at low frequency. Ease toward the
    /// absolute target on every render, including between samples.
    pub fn step(&mut self, time: f64, now: f64, quality: f32, sample: Observation, clock: Clock) {
        let fresh = self.at.is_none_or(|(t, _)| (time - t).abs() > JUMP) || quality < 0.3 || !time.is_finite();
        if fresh {
            *self = Snap { at: Some((time, now)), heading: self.heading, metres: self.metres, solved: self.solved, ..Snap::default() };
            if quality < 0.3 {
                return;
            }
        }
        let dt = self.at.map_or(0.0, |(_, w)| ((now - w) / 1000.0).clamp(0.0, 0.5));
        let elapsed = match clock {
            Clock::Wall => dt,
            Clock::Replay => self.at.map_or(0., |(t, _)| (time - t).abs().min(0.5)),
        };
        // A tile that comes late in a paused replay moves the solution too.
        // Replay time stands still, so the map would keep the old place.
        let paused = self.solved && elapsed == 0. && clock == Clock::Replay;
        // A late tile can supply the first fix mid-turn. Once the
        // playhead has advanced, even that fix must ease in.
        if elapsed > 0. {
            self.motion = Motion::Following;
        }
        let distance = self.metres.zip(self.applied).map(|(now, then)| (now - then).max(0.));
        self.applied = self.metres;
        let travel = match (clock, self.solved, distance) {
            (Clock::Replay, false, Some(d)) => elapsed.min(d / FOLLOW_SPEED),
            _ => elapsed,
        };
        self.at = Some((time, now));
        self.tracking = match sample {
            Observation::Between => self.tracking,
            Observation::Sample(found) => self.tracking.next(found),
            // The street already has independent support over 20–40 m.
            // Follow gradual changes through a bend. Defend a lock
            // against abrupt shifts to another lane as for photo fixes.
            Observation::Street(e) => match self.tracking {
                Tracking::Locked(t, _) | Tracking::Held(t) if (t.right - e.right).abs() > 1.5 => self.tracking.next(Some(e)),
                _ => Tracking::Locked(e, None),
            },
        };
        if matches!(self.tracking, Tracking::Gap | Tracking::Held(_)) {
            self.seen *= (-dt / FADE).exp();
        } else {
            self.seen = 1.0;
        }
        match self.tracking {
            Tracking::Locked(e, _) => {
                let k = 1.0 - (-dt / SETTLE).exp();
                self.confidence += (e.confidence - self.confidence) * k;
                let ease = if self.solved { REFINE } else { 1.2 };
                let approach = |delta: f64, speed: f64| match (clock, self.motion) {
                    _ if delta.abs() < ARRIVED => delta,
                    (Clock::Wall, _) => delta * k,
                    _ if paused => delta * if matches!(self.motion, Motion::Acquiring | Motion::Preparing(_)) { 1. } else { k },
                    (Clock::Replay, Motion::Acquiring | Motion::Preparing(_)) => delta,
                    (Clock::Replay, Motion::Gliding(_)) => delta * k,
                    (Clock::Replay, Motion::Following) => {
                        // A normal street fit carries weight 0.75.
                        let limit = speed * travel * (e.confidence / 0.75).min(1.);
                        (delta * (1. - (-elapsed / ease).exp())).clamp(-limit, limit)
                    }
                };
                self.right = (self.right + approach(e.right - self.right, 0.7)).clamp(-MAX_LATERAL, MAX_LATERAL);
                if self.solved {
                    self.forward += approach(-self.forward, 0.7);
                } else {
                    self.forward *= (-travel / DRIFT).exp();
                }
                self.yaw = (self.yaw + approach(e.yaw - self.yaw, 0.009)).clamp(-MAX_YAW, MAX_YAW);
                let arrived = (e.right - self.right).abs() < 0.03 && (e.yaw - self.yaw).abs() < 5e-4;
                if (arrived || !matches!(self.motion, Motion::Gliding(_))) && !(self.preparing() && self.waiting_for_map) {
                    self.motion = Motion::Following;
                }
            }
            Tracking::Gap | Tracking::Held(_) | Tracking::Candidate(..) => {
                self.confidence *= (-dt / FADE).exp();
                let hold = if paused { (-dt / SETTLE).exp() } else { (-travel / HOLD).exp() };
                for v in [&mut self.right, &mut self.forward, &mut self.yaw] {
                    *v = if v.abs() < ARRIVED { 0. } else { *v * hold };
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seek_discards_the_last_location_and_bounds_the_wait_for_tiles() {
        let mut s = Snap::default();
        let fix = Estimate { right: 4., yaw: 0.02, confidence: 1. };
        s.step(10., 0., 1., Observation::Street(fix), Clock::Replay);
        s.begin_replay(18., 200., true);
        assert_eq!((s.right, s.yaw), (0., 0.));
        s.step(18., 200., 1., Observation::Between, Clock::Replay);
        assert!(s.preparing());
        // Shown by GPS from here. A late fix glides in, then holds still.
        s.begin_replay(18., 200. + PREPARE_MS, true);
        assert!(!s.preparing() && s.acquiring());
        s.step(18., 600., 1., Observation::Street(fix), Clock::Replay);
        assert!(s.right > 0. && s.right < 3.);
        for i in 0..40 {
            s.begin_replay(18., 620. + 50. * f64::from(i), true);
            s.step(18., 620. + 50. * f64::from(i), 1., Observation::Between, Clock::Replay);
        }
        assert!((s.right - 4.).abs() < 0.03 && !s.acquiring());
        s.begin_replay(5., 3700., true);
        s.step(5., 3800., 1., Observation::Street(fix), Clock::Replay);
        assert!(!s.preparing());
        assert_eq!(s.right, 4.);
        s.begin_replay(12., 3900., true);
        s.begin_replay(12.01, 3910., false);
        assert!(!s.acquiring());
        s.begin_replay(30., 4000., true);
        s.begin_replay(30., 4000. + ACQUIRE_MS, true);
        assert!(!s.acquiring(), "without tiles the wait ends");
    }

    #[test]
    fn a_paused_seek_waits_for_nearby_streets_but_never_blocks_playback() {
        let mut s = Snap::default();
        let fix = Estimate { right: 1., yaw: 0., confidence: 1. };
        s.begin_replay(10., 0., true);
        s.waiting_for_map = true;
        s.step(10., 100., 1., Observation::Street(fix), Clock::Replay);
        s.begin_replay(10., PREPARE_MS + 10., true);
        assert!(s.preparing());
        s.waiting_for_map = false;
        s.begin_replay(10., 600., true);
        assert!(!s.preparing());
        s.begin_replay(30., 1000., true);
        s.waiting_for_map = true;
        s.begin_replay(30., 1000. + MAP_MS, true);
        assert!(!s.preparing());
        s.begin_replay(50., 4000., true);
        s.waiting_for_map = true;
        s.begin_replay(50.01, 4010., false);
        assert!(!s.preparing());
    }

    #[test]
    fn a_paused_map_comes_to_rest() {
        for street in [Some(Estimate { right: 0., yaw: 0., confidence: 0.75 }), None] {
            let mut s = Snap { solved: true, ..Snap::default() };
            let seen = || street.map_or(Observation::Between, Observation::Street);
            s.step(10., 0., 1., seen(), Clock::Replay);
            s.step(10.1, 100., 1., seen(), Clock::Replay);
            s.rebase(3., -1.5, 0.02);
            for i in 0..480 {
                s.step(10.1, 100. + f64::from(i) * 1000. / 60., 1., seen(), Clock::Replay);
            }
            assert_eq!((s.right, s.forward, s.yaw), (0., 0., 0.), "{street:?}");
        }
    }

    #[test]
    fn a_late_match_uses_the_same_ground_at_rest_and_at_any_refresh_rate() {
        let road = Estimate { right: 3., yaw: 0.04, confidence: 1. };
        let follow = |hz: i32| {
            let mut s = Snap::default();
            s.advance(0., 12.);
            s.step(0., 0., 1., Observation::Between, Clock::Replay);
            for i in 1..=4 * hz {
                let t = f64::from(i) / f64::from(hz);
                s.advance(0., 12. + (t - 2.).max(0.));
                s.step(t, t * 1000., 1., Observation::Street(road), Clock::Replay);
                if t <= 2. { assert_eq!((s.right, s.yaw), (0., 0.)); }
            }
            (s.right, s.yaw)
        };
        let (right, yaw) = follow(10);
        assert!(right > 0. && right <= 0.351 && yaw > 0. && yaw <= 0.00451);
        for hz in [30, 60, 120] {
            let (x, angle) = follow(hz);
            assert!((x - right).abs() < 1e-6 && (angle - yaw).abs() < 1e-6);
        }
    }

    #[test]
    fn a_turn_keeps_the_correction_on_the_ground() {
        let mut s = Snap::default();
        let fix = Estimate { right: 3., yaw: 0., confidence: 1. };
        s.turn(0.4);
        s.step(1., 0., 1., Observation::Street(fix), Clock::Replay);
        // Left by 90°: what was on our right is now behind.
        for i in 1..=90 {
            s.turn(0.4 + f64::from(i).to_radians());
        }
        assert!(s.right.abs() < 1e-9 && (s.forward + 3.).abs() < 1e-9);
        assert!(matches!(s.tracking, Tracking::Locked(e, _) if e.right.abs() < 1e-9));
        // The new street measures across, and keeps what lies along it.
        s.step(1.5, 100., 1., Observation::Street(Estimate { right: 1., ..fix }), Clock::Replay);
        assert!(s.right > 0.1 && s.forward < -2.9);
    }

    #[test]
    fn map_places_once_then_moves_only_with_replay_time() {
        let mut s = Snap::default();
        let road = Estimate { right: 2., yaw: 0.04, confidence: 1. };
        let turn = Estimate { right: 3.4, yaw: -0.04, ..road };
        s.step(1., 0., 1., Observation::Between, Clock::Replay);
        s.step(1., 500., 1., Observation::Street(road), Clock::Replay);
        s.step(1., 900., 1., Observation::Street(turn), Clock::Replay);
        s.step(1., 5000., 1., Observation::Between, Clock::Replay);
        assert_eq!((s.right, s.yaw), (road.right, road.yaw));
        s.step(1.1, 6000., 1., Observation::Between, Clock::Replay);
        assert!((2.0..2.071).contains(&s.right) && (0.039..0.04).contains(&s.yaw));
        s.step(20., 6500., 1., Observation::Street(turn), Clock::Replay);
        assert_eq!((s.right, s.yaw), (turn.right, turn.yaw));

        let mut moving = Snap::default();
        moving.step(1., 0., 1., Observation::Between, Clock::Replay);
        moving.step(1.1, 100., 1., Observation::Street(road), Clock::Replay);
        assert!((0.0..0.071).contains(&moving.right));
        assert!((0.0..0.001).contains(&moving.yaw));
    }

    /// A painted road: lane lines at `lines` metres right of the lane
    /// edges' frame, displaced by `right + yaw·d`, with noise and shadows.
    struct Road {
        lines: Vec<f64>,
        right: f64,
        slope: f64,
        noise: f64,
        paint: bool,
    }

    impl Field for Road {
        fn luma(&self, x: f64, z: f64) -> Option<f64> {
            let d = -z;
            let mut l = 70.0;
            if self.paint {
                for line in &self.lines {
                    let at = line + self.right + self.slope * d;
                    l += 120.0 * (1.0 - ((x - at).abs() / 0.35).min(1.0));
                }
            }
            // Deterministic grain and a shadow band across the road.
            let h = ((x * 12.9898 + z * 78.233).sin() * 43758.5453).fract();
            l += self.noise * (h - 0.5);
            if (20.0..24.0).contains(&d) {
                l *= 0.5;
            }
            Some(l)
        }
    }

    fn lanes(lines: &[f64]) -> Vec<Edge> {
        lines.iter().map(|&x| line(x, 0.0, -80.0)).collect()
    }

    fn line(x: f64, from: f64, to: f64) -> Edge {
        Edge { points: vec![[x, from], [x, to]], painted: true }
    }

    #[test]
    fn recover_paint_runs_without_filling_dash_gaps() {
        struct Stripes;
        impl Field for Stripes {
            fn luma(&self, x: f64, z: f64) -> Option<f64> {
                let white = matches!(-z as i32, 0..=3 | 5..=8 | 11 | 14..=18);
                Some(if white && x.abs() < 0.1 { 240. } else { 90. })
            }
        }
        let fit = Estimate { right: 0., yaw: 0., confidence: 0.75 };
        let runs = paint_runs(&Stripes, &[[0., 20.], [0., -20.]], 0., fit);
        let runs = runs.as_flattened();
        assert_eq!(&runs[24..33], &[1.; 9]);
        assert_eq!(&runs[33..38], &[0.; 5]);
        assert_eq!(&runs[38..43], &[1.; 5]);
        assert_eq!(runs[44], 0.);
    }

    #[test]
    fn reject_pavement_and_flat_lawns_for_foliage() {
        let mut pixels = [[55, 108, 40, 255]; 64];
        let sample = |rgba: &[[u8; 4]; 64]| Luma::from_rgba(8, 8, rgba.as_flattened()).foliage(0.5, 0.5, 0.25);
        assert!(!sample(&pixels));
        pixels[18] = [26, 52, 18, 255];
        assert!(sample(&pixels));
        for pixel in pixels.iter_mut().skip(19) {
            *pixel = [149, 150, 147, 255];
        }
        assert!(!sample(&pixels));
    }

    #[test]
    fn one_consistent_divider_can_only_refine_a_nearby_street() {
        let street = Estimate { right: 3., yaw: 0., confidence: 0.75 };
        let photo = Road { lines: vec![-1.8], right: -2.5, slope: 0., noise: 0., paint: true };
        let path = [[0., 20.], [0., -20.]];
        let fit = divider(&photo, &path, -1.8, street).unwrap();
        assert_eq!(fit.right, 2.5);
        assert_eq!(fit.yaw, street.yaw);
        assert!(divider(&photo, &path, 1.8, street).is_none());
        assert!(divider(&photo, &[[0., 6.], [0., -6.]], -1.8, street).is_none());
    }

    #[test]
    fn finds_a_known_offset_and_yaw_through_noise() {
        let lines = vec![-5.4, -1.8, 1.8];
        let road = Road { lines: lines.clone(), right: 2.5, slope: 0.02, noise: 40.0, paint: true };
        let e = estimate(&road, &lanes(&lines)).expect("a clear road");
        assert!((e.right + 2.5).abs() < 0.3, "{e:?}");
        assert!((e.yaw - 0.02).abs() < 0.006, "{e:?}");
        assert!(e.confidence > 0.5, "{e:?}");
        let aligned = Road { right: 0.0, slope: 0.0, ..road };
        let e = estimate(&aligned, &lanes(&lines)).unwrap();
        assert!(e.right.abs() < 0.3 && e.yaw.abs() < 0.005, "{e:?}");
    }

    #[test]
    fn matches_nearby_paint_when_the_forecast_ends_at_forty_metres() {
        let lines = vec![-5.4, -1.8, 1.8];
        let edges: Vec<_> = lines.iter().map(|&x| line(x, 0.0, -40.0)).collect();
        let road = Road { lines, right: -1.12, slope: 0., noise: 0., paint: true };
        let e = estimate(&road, &edges).expect("five nearby votes");
        assert!((e.right - 1.12).abs() < 0.04, "{e:?}");
    }

    #[test]
    fn shared_divider_and_bright_rail_beside_a_dashed_road() {
        struct Rail;
        impl Field for Rail {
            fn luma(&self, x: f64, z: f64) -> Option<f64> {
                let line = |at: f64| (1. - (x - at).abs() / 0.22).max(0.);
                let dash = if z.rem_euclid(9.) < 3. { 35. } else { 0. };
                Some(90. + 120. * line(8.5) + 22. * line(-7.3) + dash * (line(-3.7) + line(0.)))
            }
        }
        let edges: Vec<_> = [-2.1, 2.1, -5.5, -2.12].map(|x| line(x, 24., -40.)).into();
        let e = estimate(&Rail, &edges).unwrap();
        assert!((e.right - 1.85).abs() < 0.3, "{e:?}");
        // Two dashed edges agree without the third; the rail never pairs.
        let e = estimate(&Rail, &[edges[0].clone(), edges[1].clone(), edges[3].clone()]).unwrap();
        assert!((e.right - 1.85).abs() < 0.3, "{e:?}");
    }

    #[test]
    fn bright_outliers_do_not_steer_the_fit() {
        let mut votes: Vec<_> = (0..8).map(|i| {
            let d = 4. + 8. * f64::from(i);
            (d, 1. + 0.02 * d, 3.)
        }).collect();
        votes[0] = (4., -3., 7.);
        votes[5] = (44., 5., 7.);
        votes[6] = (52., 5., 7.);
        let e = fit(&votes).unwrap();
        assert!((e.right + 1.).abs() < 0.001 && (e.yaw - 0.02).abs() < 0.001);
    }

    #[test]
    fn no_road_or_no_lanes_means_no_correction() {
        let lines = vec![-1.8, 1.8];
        let bare = Road { lines: lines.clone(), right: 0.0, slope: 0.0, noise: 40.0, paint: false };
        assert_eq!(estimate(&bare, &lanes(&lines)), None);
        let road = Road { paint: true, ..bare };
        assert_eq!(estimate(&road, &[]), None);
        // Lanes only close to the car span too little road.
        let short: Vec<_> = lines.iter().map(|&x| line(x, 0.0, -20.0)).collect();
        assert_eq!(estimate(&road, &short), None);
        // Beyond the bounds: no answer rather than a wrong one.
        let far = Road { right: 12.0, ..road };
        assert!(estimate(&far, &lanes(&lines)).is_none_or(|e| e.right.abs() <= MAX_LATERAL));
    }

    /// Fields and trees: blobs at random scales, no lines along the road.
    struct Clutter(f64);

    impl Field for Clutter {
        fn luma(&self, x: f64, z: f64) -> Option<f64> {
            let k = self.0;
            let blobs = (x * 0.9 + k).sin() * (z * 0.7 - k).cos() + 0.5 * (x * 2.3 - z * 1.1 + 3.0 * k).sin();
            let h = ((x * 12.9898 + z * 78.233 + k).sin() * 43758.5453).fract();
            Some(100.0 + 40.0 * blobs + 30.0 * (h - 0.5))
        }
    }

    #[test]
    fn clutter_and_dashes() {
        let lines = vec![-5.4, -1.8, 1.8];
        // Off-road texture never snaps.
        for k in 0..12 {
            assert_eq!(estimate(&Clutter(k as f64 * 0.37), &lanes(&lines)), None, "seed {k}");
        }
        // A dashed middle line (6 m on, 12 m off) between solid edges.
        struct Dashed(Road);
        impl Field for Dashed {
            fn luma(&self, x: f64, z: f64) -> Option<f64> {
                let at = -1.8 + self.0.right;
                let dash = if (-z).rem_euclid(18.0) < 6.0 { 120.0 * (1.0 - ((x - at).abs() / 0.35).min(1.0)) } else { 0.0 };
                self.0.luma(x, z).map(|l| l + dash)
            }
        }
        let road = Road { lines: vec![-5.4, 1.8], right: -1.5, slope: 0.0, noise: 30.0, paint: true };
        let e = estimate(&Dashed(road), &lanes(&lines)).expect("dashes");
        assert!((e.right - 1.5).abs() < 0.3, "{e:?}");
    }

    /// Aligned two-lane road with a bright 1.6 m concrete strip beside it
    /// and a light verge: wide bright bands are not paint.
    struct Verge;

    impl Field for Verge {
        fn luma(&self, x: f64, z: f64) -> Option<f64> {
            let mut l = 70.0;
            for line in [-1.8, 1.8] {
                l += 60.0 * (1.0 - ((x - line).abs() / 0.3).min(1.0));
            }
            if (4.0..5.6).contains(&x) {
                l += 110.0;
            }
            if !(-2.5..=5.6).contains(&x) {
                l = 90.0;
            }
            let h = ((x * 12.9898 + z * 78.233).sin() * 43758.5453).fract();
            Some(l + 20.0 * (h - 0.5))
        }
    }

    #[test]
    fn kerbs_and_concrete_strips_are_not_paint() {
        let e = estimate(&Verge, &lanes(&[-1.8, 1.8])).expect("the painted edges");
        assert!(e.right.abs() < 0.2 && e.yaw.abs() < 0.003, "{e:?}");
    }

    #[test]
    fn a_kerb_never_pulls_the_road_a_lane_over() {
        // Two-lane road, aligned: centre line at −1.8, opposite edge at
        // −5.4, our kerb at 1.8 unpainted with grass beyond. Voting with
        // the kerb put the car on the opposite lane (right = 3.6).
        let road = Road { lines: vec![-5.4, -1.8], right: 0.0, slope: 0.0, noise: 30.0, paint: true };
        let edges = vec![line(-1.8, 0.0, -80.0), Edge { painted: false, ..line(1.8, 0.0, -80.0) }];
        assert!(estimate(&road, &edges).is_none_or(|e| e.right.abs() < 0.3), "{:?}", estimate(&road, &edges));
    }

    #[test]
    fn a_bright_road_edge_a_lane_over_loses_to_gps() {
        // A solid road edge at −7 m, a faint dashed
        // divider at −3.3 m and no visible paint on our right edge. A
        // lane over, both our edges find a line (0.65 m apart in width).
        struct Scene;
        impl Field for Scene {
            fn luma(&self, x: f64, z: f64) -> Option<f64> {
                let line = |at: f64, w: f64| (1. - (x - at).abs() / w).max(0.);
                let dash = if z.rem_euclid(9.) < 3. { 60. } else { 0. };
                let h = ((x * 12.9898 + z * 78.233).sin() * 43758.5453).fract();
                Some(90. + 60. * line(-7., 0.3) + dash * line(-3.3, 0.4) + 10. * (h - 0.5))
            }
        }
        let edges = vec![line(-2.2, 24., -40.), line(2.15, 24., -40.)];
        let e = estimate(&Scene, &edges);
        assert!(e.is_none_or(|e| (e.right - 1.1).abs() < 0.4), "{e:?}");
    }

    #[test]
    fn one_edge_never_aligns() {
        let road = Road { lines: vec![-1.8, 1.8], right: 0.0, slope: 0.0, noise: 10.0, paint: true };
        assert_eq!(estimate(&road, &[line(-1.8, 0.0, -80.0)]), None);
    }

    #[test]
    fn a_lane_over_leaves_an_edge_off_paint() {
        let road = Road { lines: vec![-1.8, 1.8], right: 0.0, slope: 0.0, noise: 30.0, paint: true };
        let (a, b) = (line(-1.8, 0.0, -80.0), line(1.8, 0.0, -80.0));
        let edges = [a.points.as_slice(), b.points.as_slice()];
        let at = |right| Estimate { right, yaw: 0.0, confidence: 1.0 };
        assert_eq!(painted(&road, &edges, at(0.0)), 2);
        // A lane over, one edge keeps a line and the other lies on asphalt or grass.
        assert_eq!(painted(&road, &edges, at(-3.6)), 1);
        assert_eq!(painted(&road, &edges, at(3.6)), 1);
    }

    #[test]
    fn street_tracks_a_bend_independently_of_near_or_far_photo_paint() {
        let mut snap = Snap::default();
        let road = Estimate { right: 3., yaw: -0.02, confidence: 0.75 };
        let alias = Estimate { right: -0.2, ..road };
        snap.step(0., 0., 1., Observation::measured(Some(alias), Some(road)), Clock::Wall);
        assert_eq!(snap.tracking, Tracking::Locked(road, None));
        let paint = Estimate { right: 3.2, yaw: 0.01, confidence: 0.8 };
        let turn = Estimate { yaw: 0., ..road };
        snap.step(0.25, 250., 1., Observation::measured(Some(paint), Some(turn)), Clock::Wall);
        assert_eq!(snap.tracking, Tracking::Locked(turn, None));
        snap.step(0.5, 500., 1., Observation::measured(None, Some(alias)), Clock::Wall);
        assert_eq!(snap.tracking, Tracking::Locked(turn, Some((alias, 1))));
    }

    #[test]
    fn snap_settles_holds_and_starts_over_after_a_seek() {
        let mut s = Snap::default();
        let e = Estimate { right: -2.0, yaw: 0.01, confidence: 1.0 };
        s.step(10.0, 0.0, 1.0, Observation::Sample(None), Clock::Wall);
        let mut now = 0.0;
        for k in 0..200 {
            now += 16.0;
            let sample = if k % 16 == 0 { Observation::Sample(Some(e)) } else { Observation::Between };
            s.step(10.0, now, 1.0, sample, Clock::Wall);
            if k == 47 {
                assert_eq!(s.right, 0.0, "three looks don't lock");
            }
            if k == 56 {
                assert!(s.right < -0.4 && s.right > -1.0, "moves smoothly between measurements");
            }
        }
        assert!((s.right + 2.0).abs() < 0.05 && (s.yaw - 0.01).abs() < 0.001 && s.confidence > 0.9, "{s:?}");
        // Without estimates: held, confidence fading.
        let before = s.right;
        s.step(10.5, now + 500.0, 1.0, Observation::Sample(None), Clock::Wall);
        assert!(s.right.abs() > before.abs() * 0.95 && s.confidence < 0.95);
        assert!(s.seen < 1.0 && s.seen > 0.8);
        // A seek or a lost registration starts over.
        s.step(60.0, now + 600.0, 1.0, Observation::Sample(None), Clock::Wall);
        assert_eq!((s.right, s.yaw, s.confidence), (0.0, 0.0, 0.0));
        // Nothing moves until LOCK estimates agree.
        for k in 1..LOCK {
            s.step(60.0 + 0.1 * f64::from(k), now + 600.0 + 100.0 * f64::from(k), 1.0, Observation::Sample(Some(e)), Clock::Wall);
            assert_eq!(s.right, 0.0);
        }
        s.step(60.4, now + 1000.0, 1.0, Observation::Sample(Some(e)), Clock::Wall);
        assert!(s.right < 0.0);
        let mut lone = Snap::default();
        lone.step(1.0, 0.0, 1.0, Observation::Sample(None), Clock::Wall);
        for (k, right) in [3.0, -3.0, 3.0, -3.0].into_iter().enumerate() {
            lone.step(1.0, 100.0 * (k + 1) as f64, 1.0, Observation::Sample(Some(Estimate { right, ..e })), Clock::Wall);
        }
        assert_eq!(lone.right, 0.0, "disagreeing estimates never move it");
        assert!(lone.seen == 1.0 && lone.confidence == 0.0, "markings seen, not locked: {lone:?}");
        s.step(60.5, now + 1100.0, 0.1, Observation::Sample(Some(e)), Clock::Wall);
        assert_eq!(s.right, 0.0);
    }

    #[test]
    fn a_lock_resists_a_lane_over_and_resumes_after_a_miss() {
        let e = Estimate { right: -2.0, yaw: 0.0, confidence: 1.0 };
        let other = Estimate { right: 1.5, ..e };
        let mut s = Snap::default();
        let mut now = 0.0;
        let mut look = |s: &mut Snap, found: Option<Estimate>| {
            now += 250.0;
            s.step(5.0, now, 1.0, Observation::Sample(found), Clock::Wall);
        };
        for _ in 0..20 {
            look(&mut s, Some(e));
        }
        assert!((s.right + 2.0).abs() < 0.05, "{s:?}");
        for _ in 1..SWITCH {
            look(&mut s, Some(other));
        }
        assert!((s.right + 2.0).abs() < 0.05, "a brief rival is ignored: {s:?}");
        look(&mut s, None);
        look(&mut s, Some(e));
        assert!(matches!(s.tracking, Tracking::Locked(..)), "one agreeing look resumes: {s:?}");
        for _ in 0..SWITCH + 8 {
            look(&mut s, Some(other));
        }
        assert!((s.right - 1.5).abs() < 0.05, "a lasting one wins: {s:?}");
    }

    #[test]
    fn stored_nudges_round_trip_bounded() {
        let n = Nudge { right: 1.5, forward: -0.25, yaw: 0.01 };
        assert_eq!(Nudge::parse(&n.to_string()), Some(n));
        assert_eq!(Nudge::parse("100,0,1"), Some(Nudge { right: NUDGE_SHIFT, forward: 0.0, yaw: NUDGE_TURN }));
        for bad in ["1,2", "x,y,z", "NaN,0,0", "1,2,3,4", ""] {
            assert_eq!(Nudge::parse(bad), None, "{bad}");
        }
    }

    #[test]
    fn luma_samples_bilinearly_inside_only() {
        let l = Luma::from_rgba(2, 2, &[0, 0, 0, 255, 255, 255, 255, 255, 0, 0, 0, 255, 255, 255, 255, 255]);
        assert_eq!(l.data, vec![0, 255, 0, 255]);
        assert!((l.sample(0.5, 0.5).unwrap() - 127.5).abs() < 1.0);
        assert_eq!(l.sample(0.0, 0.0), Some(0.0));
        assert_eq!(l.sample(1.2, 0.5), None);
    }
}
