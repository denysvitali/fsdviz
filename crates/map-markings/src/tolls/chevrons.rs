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
            Self::Blue => signal >= 6. && b + 2. >= g,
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
        (-2..=2).map(move |m| score(y, f64::from(m) * 0.0125))
    }).fold(0., f64::max);
    let (material, rgb) = colour.pigment();
    let ink = Ink { kind: Marking::Lane, material, evidence: Evidence::Detected, confidence, deck: None };
    (confidence >= 0.6).then_some(Stroke { start, end, left, ink, rgb })
}

pub fn paint(photo: &Photo, canvas: &mut Canvas, track: &Track, road: &Road, gate: f64, sign: f64, [near, far]: [f64; 2]) -> Vec<Option<Stroke>> {
    let pitch = road.width / f64::from(road.lanes);
    if road.lanes < 3 || far - near.max(12.) < 9. || sign > 0. && road.oneway { return vec![]; }
    let half = (pitch * 0.34).min(1.65);
    let rise = half * 1.12;
    let point = |d, y| track.at(gate + sign * d, y);
    let at = |d, y| colour(photo.at(point(d, y))?);
    let mut rows = vec![vec![]; road.lanes as usize];
    for k in 0..road.lanes {
        let forward = k >= road.lanes - road.forward;
        if forward != (sign < 0.) { continue; }
        let centre = road.width * 0.5 - (f64::from(k) + 0.5) * pitch;
        let mut candidates = vec![];
        let mut d = near.max(12.) + 0.5;
        // The arms of the last chevron can extend over a way split.
        while d < far {
            let span = (pitch * 0.45 / 0.2).floor() as i32;
            for lateral in -span..=span {
                let left = centre + f64::from(lateral) * 0.2;
                let Some(colour) = at(d, left) else { continue };
                // Bright vehicles, longitudinal paint and canopy stripes
                // also have colour. Require a hollow V on clear pavement.
                if at(d + rise + 0.45, left).is_some() || at(d - 1.8, left).is_some() { continue; }
                let mut support = 0;
                for side in [-1., 1.] {
                    let arm = (1..=6).filter(|&i| {
                        let t = f64::from(i) / 6.;
                        let y = left + half * side * t;
                        at(d + rise * t, y) == Some(colour) && at(d + rise * t - 1.8, y) != Some(colour)
                    }).count();
                    if arm < 4 { break; }
                    support += arm;
                }
                if support >= 9 { candidates.push(Chevron { distance: d, left, colour, support }); }
            }
            d += 0.2;
        }
        candidates.sort_by_key(|v| std::cmp::Reverse(v.support));
        let mut peaks: Vec<Chevron> = vec![];
        for v in candidates {
            if peaks.iter().all(|p| (p.distance - v.distance).abs() >= 3.5) { peaks.push(v); }
        }
        for v in &peaks {
            // Three neighbouring chevrons of the same colour and position.
            if peaks.iter().filter(|p| p.colour == v.colour && (p.left - v.left).abs() <= 0.5 + (p.distance - v.distance).abs() * 0.12
                && (p.distance - v.distance).abs() <= 15.).count() < 3 { continue; }
            let (material, rgb) = v.colour.pigment();
            let ink = Ink { material, kind: Marking::Arrow, deck: None, evidence: Evidence::Detected, confidence: v.support as f64 / 12. };
            // Leave room for a lane's edge even when the photo and mapped
            // centreline are offset slightly.
            let span = half.min(pitch * 0.5 - 0.25);
            let left = centre + (v.left - centre).clamp(-pitch * 0.5 + span + 0.2, pitch * 0.5 - span - 0.2);
            let vertex = |y: f64, by| point(v.distance + rise * y.abs() + by, left + span * y);
            let polygon = Polygon::new(vec![vec![
                vertex(-1., -0.32), vertex(0., -0.32), vertex(1., -0.32),
                vertex(1., 0.32), vertex(0., 0.32), vertex(-1., 0.32),
            ]]);
            if canvas.tinted(ink, polygon, 0.85, rgb) { rows[k as usize].push(*v); }
        }
    }
    rows.windows(2).enumerate().map(|(i, pair)| {
        let left = road.width * 0.5 - (i + 1) as f64 * pitch;
        guide(&|d, y| photo.at(point(d, y)), pair, left, rise, far)
    }).collect()
}
