//! White triangles leading up to the ends of payment islands. A trailer,
//! a stripe or a bright roof on its own is not a painted lane separator.
mod striped;
use crate::{Canvas, Evidence, Ink, Marking, Material, Track};
use map_core::{Photo, Polygon, Road};

#[derive(Debug, Clone, Copy)]
pub(super) struct Nose {
    pub start: f64,
    pub end: f64,
    pub half: f64,
    shift: f64,
    support: f64,
}

/// Width of the bright, continuous patch across the divider. Compare with
/// both adjacent lanes in the same row to account for shadow and exposure.
fn width(at: impl Fn(f64) -> Option<[f32; 3]>) -> f64 {
    let light = |x| at(x).map(|[r, g, b]| r.min(g).min(b));
    let (Some(a), Some(b)) = (light(-1.6), light(1.6)) else { return 0. };
    let threshold = (a.max(b) + 18.).max(178.);
    let white = |x| light(x).is_some_and(|l| l >= threshold);
    if !white(0.) { return 0.; }
    let run = |sign| (1..=6).take_while(|i| white(sign * f64::from(*i) * 0.2)).count();
    0.2 * (1 + run(-1.) + run(1.)) as f64
}

/// Match a taper with broad paint at its base and a progressively thinner
/// tip. The last two metres may continue as a narrow longitudinal stripe.
fn fit(rows: &[f64], start: f64, shift: f64) -> Option<Nose> {
    let mut best: Option<Nose> = None;
    for n in (12..=28).step_by(2) {
        for (i, window) in rows.windows(n + 4).enumerate() {
            if window[0] < 1. || window[n..].iter().any(|&x| x > 0.7) { continue; }
            let mean = |r: &[f64]| r.iter().sum::<f64>() / r.len() as f64;
            let base = mean(&window[..4]);
            let tip = mean(&window[n - 4..n]);
            if !(1.05..=2.3).contains(&base) || !(0.15..=0.88).contains(&tip) || base - tip < 0.52 { continue; }
            let good = window[..n].iter().enumerate().filter(|&(j, &w)| {
                let expected = base + (0.3 - base) * j as f64 / n as f64;
                w > 0. && (w - expected).abs() <= 0.45
            }).count();
            let support = good as f64 / n as f64;
            if support < 0.78 { continue; }
            let first = start + i as f64 * 0.5;
            let nose = Nose { start: first, end: first + n as f64 * 0.5, half: base * 0.5, shift, support };
            if best.is_none_or(|b| nose.score() > b.score()) { best = Some(nose); }
        }
    }
    best
}

impl Nose {
    fn score(self) -> f64 {
        self.support + 0.02 * (self.end - self.start) + self.half * 0.1 - 0.04 * self.shift.abs()
    }
}

pub(super) fn paint(photo: &Photo, canvas: &mut Canvas, track: &Track, road: &Road, gate: f64, sign: f64, [near, far]: [f64; 2]) -> Vec<Option<Nose>> {
    let pitch = road.width / f64::from(road.lanes);
    let (start, end) = (near.max(15.), far.min(48.));
    if road.lanes < 4 || pitch < 4. || end - start < 8. { return vec![]; }
    let point = |d, y| track.at(gate + sign * d, y);
    let centre = |k: usize| road.width / 2. - (k + 1) as f64 * pitch;
    let mut out = striped::paint(photo, canvas, track, road, [gate, sign], [start, end]);
    let candidates: Vec<_> = (0..road.lanes as usize - 1).map(|k| {
        if out[k].is_some() { return None; }
        let count = (pitch * 2.4).floor() as i32;
        (-count..=count).filter_map(|i| {
            let shift = f64::from(i) * 0.2;
            let rows: Vec<_> = (0..=((end - start) * 2.) as i32).map(|j| {
                let d = start + f64::from(j) * 0.5;
                width(|x| photo.at(point(d, centre(k) + shift + x)))
            }).collect();
            fit(&rows, start, shift)
        }).max_by(|a, b| a.score().total_cmp(&b.score()))
    }).collect();
    for (k, candidate) in candidates.iter().enumerate() {
        let Some(mut nose) = *candidate else { continue };
        // Require a row of at least three similarly aligned islands.
        let same = |other: &&Nose| (other.start - nose.start).abs() <= 4. && (other.end - nose.end).abs() <= 4.
            && (other.shift - nose.shift).abs() <= 1.;
        if candidates[k.saturating_sub(4)..(k + 5).min(candidates.len())].iter().flatten().filter(same).count() < 3 { continue; }
        // The image and road centrelines can be offset. Keep the base
        // aligned to the actual booth and preserve a 3 m travel corridor.
        nose.half = nose.half.min((pitch - 3.) * 0.5);
        let y = centre(k);
        let polygon = Polygon::new(vec![vec![point(nose.start, y - nose.half), point(nose.start, y + nose.half), point(nose.end, y)]]);
        let ink = Ink { material: Material::PaintWhite, kind: Marking::Hatch, evidence: Evidence::Detected, deck: None, confidence: nose.support };
        if canvas.put(ink, polygon, 0.95) { out[k] = Some(nose); }
    }
    out
}

/// Already checked against the other bank. Only the straight portion
/// belongs to these channels, even if paint leads on into a fork.
pub(super) fn divided(canvas: &mut Canvas, track: &Track, road: &Road, [gate, sign]: [f64; 2], far: f64, tapers: &[map_core::TollNose]) -> Vec<Option<Nose>> {
    let pitch = road.width / f64::from(road.lanes);
    let mut out = vec![None; road.lanes as usize - 1];
    for t in tapers.iter().filter(|t| t.start * sign > 0.) {
        let (start, end) = (t.start.abs().min(far), t.end.abs().min(far));
        let y = road.width / 2. - f64::from(t.divider) * pitch;
        let half = t.half_width;
        // Keep the two rims up to the base even at a short merge.
        out[t.divider as usize - 1] = Some(Nose { start, end, half, shift: 0., support: t.confidence });
        if end - start < 2. { continue; }
        let at = |d, side| track.at(gate + sign * d, y + side);
        let shape = Polygon::new(vec![vec![at(start, -half), at(start, half), at(end, 0.)]]);
        let ink = Ink { material: Material::PaintWhite, kind: Marking::Hatch, evidence: Evidence::Detected, deck: None, confidence: t.confidence };
        canvas.put(ink, shape, 0.95);
    }
    out
}
