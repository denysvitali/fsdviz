//! Coloured approach chevrons. Look for the two arms and the empty space
//! between repetitions. No colour is assigned from country or lane number.
use crate::{Canvas, Evidence, Ink, Marking, Material, Track};
use map_core::{Photo, Polygon, Road};

#[derive(Clone, Copy, PartialEq)]
enum Colour { Yellow, Blue }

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

pub fn paint(photo: &Photo, canvas: &mut Canvas, track: &Track, road: &Road, gate: f64, sign: f64, [near, far]: [f64; 2]) {
    let pitch = road.width / f64::from(road.lanes);
    if road.lanes < 3 || far - near.max(12.) < 9. || sign > 0. && road.oneway { return; }
    let half = (pitch * 0.34).min(1.65);
    let rise = half * 1.12;
    let point = |d, y| track.at(gate + sign * d, y);
    let at = |d, y| colour(photo.at(point(d, y))?);
    for k in 0..road.lanes {
        let forward = k >= road.lanes - road.forward;
        if forward != (sign < 0.) { continue; }
        let centre = road.width * 0.5 - (f64::from(k) + 0.5) * pitch;
        let mut candidates = vec![];
        let mut d = near.max(12.) + 0.5;
        // The arms of the last chevron can extend over a way split.
        while d < far {
            for lateral in -8..=8 {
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
            if peaks.iter().filter(|p| p.colour == v.colour && (p.left - v.left).abs() <= 0.75
                && (p.distance - v.distance).abs() <= 15.).count() < 3 { continue; }
            let (material, rgb) = match v.colour {
                Colour::Blue => (Material::PaintWhite, 0x248abc),
                Colour::Yellow => (Material::PaintYellow, 0),
            };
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
            canvas.tinted(ink, polygon, 0.85, rgb);
        }
    }
}
