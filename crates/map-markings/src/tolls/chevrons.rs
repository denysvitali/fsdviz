//! Coloured approach chevrons. Look for the two arms and the empty space
//! between repetitions. No colour is assigned from country or lane number.
use super::measured::Stroke;
use crate::{Canvas, Evidence, Ink, Marking, Material, Track};
use map_core::{Photo, Polygon, Road};

#[derive(Clone, Copy, PartialEq)]
enum Colour { Yellow, Blue }

impl Colour {
    fn pigment(self) -> (Material, u32) {
        match self {
            Self::Blue => (Material::PaintWhite, 0x248abc),
            Self::Yellow => (Material::PaintYellow, 0),
        }
    }

    /// A narrow line mixed with asphalt is much less saturated than a
    /// chevron. Compare it with its own flanks, including inside a shadow.
    fn narrow(self, centre: [f32; 3], sides: [[f32; 3]; 2]) -> bool {
        let strength = |[r, g, b]: [f32; 3]| match self {
            Self::Yellow => g.min(r) - b,
            Self::Blue => g.min(b) - r,
        };
        let [r, g, b] = centre;
        let signal = strength(centre);
        let matches = match self {
            Self::Yellow => signal >= 14. && r > g,
            Self::Blue => signal >= 6. && b + 6. >= g,
        };
        // Resampling can spread pigment across the whole gap between
        // chevron arms. A brighter ridge can still locate its narrow core.
        let light = |[r, g, b]: [f32; 3]| (r + g + b) / 3.;
        matches && (sides.into_iter().all(|side| signal - strength(side) >= 5.)
            || sides.into_iter().all(|side| light(centre) - light(side) >= 7.))
    }
}

fn colour([r, g, b]: [f32; 3]) -> Option<Colour> {
    if r > 135. && r - b > 30. && g - b > 14. && r > g {
        Some(Colour::Yellow)
    } else if b > 110. && b - r > 24. && g - r > 12. && b > g {
        Some(Colour::Blue)
    } else {
        None
    }
}

#[derive(Clone, Copy)]
struct Chevron {
    distance: f64,
    left: f64,
    colour: Colour,
    support: usize,
    rise: f64,
}

/// Only look for coloured guides between rows of matching chevrons.
/// Require a continuous, narrow ridge in the original pixels as well.
fn guide(at: &impl Fn(f64, f64) -> Option<[f32; 3]>, rows: &[Vec<Chevron>], left: f64, rise: f64, far: f64) -> Option<Stroke> {
    let colour = rows[0].first()?.colour;
    let mut start = f64::NEG_INFINITY;
    let mut end = far;
    for row in rows {
        if row.len() < 3 || row.iter().any(|c| c.colour != colour) { return None; }
        start = start.max(row.iter().map(|v| v.distance).reduce(f64::min)? - 0.5);
        end = end.min(row.iter().map(|v| v.distance).reduce(f64::max)? + rise + 0.5);
    }
    if end - start < 8. { return None; }
    let samples = ((end - start) / 0.25) as usize;
    let score = |left: f64, slope: f64| {
        let hits = (0..samples).filter(|&i| {
            let d = start + i as f64 * 0.25;
            let y = left + slope * (d - (start + end) * 0.5);
            let (Some(c), Some(l), Some(r)) = (at(d, y), at(d, y + 0.6), at(d, y - 0.6)) else { return false };
            colour.narrow(c, [l, r])
        }).count();
        hits as f64 / samples as f64
    };
    // Allow the same narrow offset as a longitudinal stripe. Keep the
    // rendered line aligned with the gate instead of moving the lane.
    let radius = (rise * 1.15 / 0.1).floor() as i32;
    let confidence = (-radius..=radius).flat_map(|k| {
        let y = left + f64::from(k) * 0.1;
        (-6..=6).map(move |m| score(y, f64::from(m) * 0.0125))
    }).fold(0., f64::max);
    let (material, rgb) = colour.pigment();
    let ink = Ink { kind: Marking::Lane, material, evidence: Evidence::Detected, confidence, deck: None };
    (confidence >= 0.6).then_some(Stroke { start, end, left, ink, rgb })
}

/// Weak pigment needs a peak relative to the pavement on both sides.
/// A single absolute colour threshold misses faded or shadowed lanes.
fn pigment(at: &impl Fn(f64) -> Option<[f32; 3]>) -> Option<Colour> {
    let [r, g, b] = at(0.)?;
    if let Some(c) = colour([r, g, b]) { return Some(c); }
    let candidate = if r > 125. && r - b > 18. && g - b > 10. && r > g {
        Colour::Yellow
    } else if b > 110. && b + 4. > r && g - r > 2. && b + 8. >= g {
        Colour::Blue
    } else { return None };
    let strength = |[r, g, b]: [f32; 3]| match candidate {
        Colour::Yellow => (r + g) * 0.5 - b,
        Colour::Blue => (b + g) * 0.5 - r,
    };
    let peak = strength([r, g, b]);
    let a = strength(at(-1.5)?);
    let b = strength(at(1.5)?);
    (peak > 2.8 + (a + b) * 0.5 && peak > a.max(b) + 0.6).then_some(candidate)
}

fn detect(project: impl Fn(f64, f64) -> f64, at: impl Fn(f64, f64) -> Option<Colour>, width: f64, pitch: f64, half: f64, [near, far]: [f64; 2]) -> Vec<Chevron> {
    let mut candidates = vec![];
    let radius = ((width / 2. + pitch) / 0.2).ceil() as i32;
    let mut d = near.max(12.) + 0.5;
    while d < far {
        for lateral in -radius..=radius {
            let left = f64::from(lateral) * 0.2;
            let Some(colour) = at(d, left) else { continue };
            // Reject solid patches, vehicles and longitudinal paint.
            if at(d - 1.8, left).is_some() { continue; }
            for height in [half * 1.12, half * 0.74] {
                if at(d + height + 0.45, left).is_some() { continue; }
                let mut support = 0;
                for side in [-1., 1.] {
                    let arm = (1..=6).filter(|&i| {
                        let t = f64::from(i) / 6.;
                        let y = left + half * side * t;
                        at(d + height * t, y) == Some(colour) && at(d + height * t - 1.8, y) != Some(colour)
                    }).count();
                    if arm < 4 { break; }
                    support += arm;
                }
                if support >= 9 { candidates.push(Chevron { distance: d, left, colour, support, rise: height }); }
            }
        }
        d += 0.2;
    }
    candidates.sort_by_key(|v| std::cmp::Reverse(v.support));
    let mut peaks: Vec<Chevron> = vec![];
    for v in candidates {
        if peaks.iter().all(|p| (p.distance - v.distance).abs() >= 3.5 || (p.left - v.left).abs() >= 0.58 * pitch) {
            peaks.push(v);
        }
    }
    // Test the shape at its actual size. Only compare repetitions
    // after expressing their positions as offsets across the full bank.
    for v in &mut peaks { v.left = project(v.distance, v.left); }
    let aligned = |v: &Chevron, p: &Chevron| {
        let delta = (v.distance - p.distance).abs();
        v.colour == p.colour && (3.5..=12.5).contains(&delta) && (p.left - v.left).abs() <= 0.5 + delta * 0.12
    };
    // Some mixed payment lanes alternate blue and yellow. Two of each
    // would fail the same-colour test. Require four strong chevrons at
    // a regular interval within the same narrow strip.
    let mut mixed = vec![];
    for first in peaks.iter().filter(|v| v.support >= 10) {
        let mut row = vec![first];
        while row.len() < 4 {
            let last = row[row.len() - 1];
            let Some(next) = peaks.iter().filter(|p| {
                let d = p.distance - last.distance;
                (3.5..=9.).contains(&d) && (last.left - p.left).abs() < 0.75
            }).min_by(|a, b| a.distance.total_cmp(&b.distance)) else { break };
            if next.support < 10 || next.colour == last.colour { break; }
            let step = next.distance - last.distance;
            if row.len() >= 2 && (step - (row[1].distance - first.distance)).abs() > 0.65 { break; }
            row.push(next);
        }
        if row.len() == 4 { mixed.extend(row.into_iter().copied()); }
    }
    // Allow a gap at a vehicle, but no single marks or pairs. Preserve
    // both ends of a row even when the middle arrow is its only neighbour.
    let centres: Vec<_> = peaks.iter().copied().filter(|v| peaks.iter().filter(|p| aligned(v, p)).count() >= 2).collect();
    peaks.retain(|v| centres.iter().any(|p| aligned(v, p) || v.distance == p.distance && v.left == p.left)
        || mixed.iter().any(|p| v.distance == p.distance && v.left == p.left));
    peaks
}

fn alignment(peaks: &[Chevron], pitch: f64, lanes: u32) -> impl Fn(f64) -> f64 {
    let width = pitch * f64::from(lanes);

    // Fit one shared displacement and drift, so parallel rows never
    // change lanes when the centreline bends or one arrow is obscured.
    let centre = |i: usize| width * 0.5 - (i as f64 + 0.5) * pitch;
    let index = |y: f64| ((width * 0.5 - y) / pitch).floor() as i32;
    let mut best = (0., 0., 0.);
    for k in -10..=10 {
        let shift = f64::from(k) * pitch * 0.05;
        for h in -12..=12 {
            let slope = f64::from(h) * 0.01;
            let score: f64 = peaks.iter().map(|v| {
                let y = v.left - shift - slope * (v.distance - 24.);
                let i = index(y);
                if !(0..lanes as i32).contains(&i) { return 0.; }
                let error = (y - centre(i as usize)) / (pitch * 0.32);
                (1. - error * error).max(0.)
            }).sum();
            let score = score * (1. - 0.08 * shift.abs() / pitch - 0.25 * slope.abs());
            if score > best.0 { best = (score, shift, slope); }
        }
    }
    move |d| best.1 + best.2 * (d - 24.)
}

pub fn paint(photo: &Photo, canvas: &mut Canvas, (track, road): (&Track, &Road), [gate, sign]: [f64; 2],
             [near, far]: [f64; 2], lines: &[Vec<Stroke>], taper: Option<&Polygon>) -> Vec<Option<Stroke>> {
    let pitch = road.width / f64::from(road.lanes);
    let search = if taper.is_some() { 54. } else { far };
    if road.lanes < 3 || search - near.max(12.) < 9. || sign > 0. && road.oneway { return vec![]; }
    let half = (pitch * 0.34).min(1.65);
    let rise = half * 1.12;
    // The paint often runs obliquely across several differently curved
    // approach ways. Detect it in one fixed frame normal to the bank.
    let dir = track.along(gate);
    let origin = track.at(gate, 0.);
    let point = |d: f64, y: f64| origin + dir * (sign * d) + dir.perp() * y;
    let at = |d: f64, y| pigment(&|delta| photo.at(point(d + delta, y)));
    let scale = |d| super::scale(track, gate + sign * d);
    let shift = |d| (track.at(gate + sign * d, 0.) - origin).dot(dir.perp());
    let project = |d, y| (y - shift(d)) / scale(d);
    let peaks = detect(project, at, road.width, pitch, half, [near, search]);
    if peaks.len() < 3 { return vec![]; }
    let offset = alignment(&peaks, pitch, road.lanes);
    let centre = |i: usize| road.width * 0.5 - (i as f64 + 0.5) * pitch;
    let index = |y: f64| ((road.width * 0.5 - y) / pitch).floor() as i32;
    let mut rows = vec![vec![]; road.lanes as usize];
    for v in &peaks {
        let y = v.left - offset(v.distance);
        let i = index(y);
        if !(0..road.lanes as i32).contains(&i) { continue; }
        // The photo can cover a second road beyond a nearby fork. Count
        // only chevrons whose apex and arms belong to this bank.
        if let Some(p) = taper {
            if ![-1_f64, 0., 1.].iter().all(|&side| {
                p.contains(point(v.distance + v.rise * side.abs(), v.left + half * side))
            }) { continue; }
        }
        let k = i as usize;
        let forward = k >= (road.lanes - road.forward) as usize;
        if forward != (sign < 0.) || (y - centre(k)).abs() > pitch * 0.42 { continue; }
        rows[k].push(*v);
    }
    for (k, row) in rows.iter_mut().enumerate() {
        if row.len() < 3 { row.clear(); continue; }
        row.retain(|v| {
            let (material, rgb) = v.colour.pigment();
            let ink = Ink { material, kind: Marking::Arrow, deck: None, evidence: Evidence::Detected, confidence: v.support as f64 / 12. };
            // A measured divider can sit well inside the nominal lane.
            // Include every stroke alongside either arm of this V as
            // well as the inferred lines immediately before and after.
            let alongside = |s: &&Stroke| s.start <= v.distance + v.rise + 0.5 && s.end >= v.distance - 0.5;
            let mut hi = centre(k) + pitch / 2.;
            let mut lo = centre(k) - pitch / 2.;
            if k > 0 {
                for stroke in lines[k - 1].iter().filter(alongside) { hi = hi.min(stroke.left); }
            } else { hi -= 0.22; }
            if let Some(right) = lines.get(k) {
                for stroke in right.iter().filter(alongside) { lo = lo.max(stroke.left); }
            } else { lo += 0.22; }
            let span = half.min((hi - lo) * 0.5 - 0.25);
            if span < 0.65 { return false; }
            // The paired bank is already registered to the photo. A row
            // beside a bending median can leave the nominal lane axis.
            let target = if taper.is_some() { v.left } else { v.left - offset(v.distance) };
            let left = target.clamp(lo + span + 0.2, hi - span - 0.2);
            let vertex = |y: f64, by| track.at(gate + sign * (v.distance + v.rise * y.abs() + by), left + span * y);
            let polygon = Polygon::new(vec![vec![
                vertex(-1., -0.32), vertex(0., -0.32), vertex(1., -0.32),
                vertex(1., 0.32), vertex(0., 0.32), vertex(-1., 0.32),
            ]]);
            if taper.is_some_and(|p| polygon.rings[0].iter().any(|&q| !p.contains(q))) { return false; }
            canvas.tinted(ink, polygon, 0.85, rgb)
        });
    }
    rows.windows(2).enumerate().map(|(i, pair)| {
        let left = road.width * 0.5 - (i + 1) as f64 * pitch;
        guide(&|d, y| photo.at(point(d, (y + offset(d)) * scale(d) + shift(d))), pair, left, rise, far)
    }).collect()
}
