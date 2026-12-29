//! Short lane boundaries beside bicycle symbols on flared approaches.
//! The way can turn into the junction several metres before the stripe.
use crate::{
    photo::{arrow, Patch},
    symbols, Canvas, Ink, Spot,
};
use map_core::{Marking, Material, Photo};

fn ridge(photo: &Photo, spot: Spot, s: f64, offset: f64, yellow: bool) -> f32 {
    let sample = |d| photo.at(spot.point(s, offset + d));
    let Some([r, g, b]) = sample(0.) else { return 0. };
    let light = r.min(g);
    if light < 125. || (if yellow { light - b < 8. } else { light - b > 10. || b < 160. }) {
        return 0.;
    }
    let mut contrast = 100.;
    for d in [-0.28, 0.28] {
        let Some([a, b, _]) = sample(d) else { return 0. };
        contrast = f32::min(contrast, light - a.min(b));
    }
    ((contrast - 5.) / 18.).clamp(0., 1.)
}

pub(super) fn paint(photo: &Photo, canvas: &mut Canvas, spot: Spot, ink: Ink) {
    if ink.kind == Marking::Bus {
        // OSM may only describe the cycle lane. A paired BUS marking
        // supplies the axis for the reserved lane through the split.
        let frame = Spot { at: spot.point(5., 0.), ..spot };
        let patch = Patch::of(photo, frame, [5.5, 3.5]);
        for a in arrow::find(&patch, 2.4, true) {
            if a.left.abs() > 0.5 || a.confidence < 0.7 {
                continue;
            }
            let at = frame.point(a.along, a.left);
            let along = (spot.along + spot.along.perp() * a.slope).normalize();
            let shape = map_core::Shape(symbols::swiss_arrow(a.turns, Spot { at, along }));
            canvas.legend(Ink { kind: Marking::Arrow, confidence: a.confidence, ..ink }, shape);
        }
        return;
    }
    if ink.deck.is_none() {
        crate::islands::beside_cycle(photo, canvas, spot);
    }
    for sign in [-1., 1.] {
        let mut best = 0.;
        let mut choice = None;
        for yellow in [true, false] {
            for j in 10..=22 {
                let offset = f64::from(j) * sign * 0.05;
                let hits: Vec<_> = (-100..=100).filter(|&k| ridge(photo, spot, f64::from(k) * 0.1, offset, yellow) > 0.2).collect();
                let mut runs = vec![];
                let mut start = 0;
                while start < hits.len() {
                    let mut end = start;
                    while end + 1 < hits.len() && hits[end + 1] - hits[end] <= 4 {
                        end += 1;
                    }
                    let (a, b) = (hits[start], hits[end]);
                    // White kerb stones can be brighter than paint. Require
                    // pavement beyond a white border throughout the run.
                    let interior =
                        || (a..=b).step_by(4).all(|k| canvas.paved(ink.deck, spot.point(f64::from(k) * 0.1, offset + sign * 0.65)));
                    if b - a >= 16 && (end + 1 - start) * 2 > (b - a) as usize && (yellow || interior()) {
                        runs.push((a, b));
                    }
                    start = end + 1;
                }
                if !runs.iter().any(|&(a, b)| a < 8 && b > -8) {
                    continue;
                }
                let score = runs.iter().map(|(a, b)| b - a).sum::<i32>() as f64;
                if score > best && score >= 32. {
                    best = score;
                    choice = Some((offset, yellow, runs));
                }
            }
        }
        if let Some((offset, yellow, runs)) = choice {
            let material = if yellow { Material::PaintYellow } else { Material::PaintWhite };
            for (a, b) in runs {
                let span = [f64::from(a) * 0.1 - 0.05, f64::from(b) * 0.1 + 0.05];
                let line = spot.rectangle(span, [offset - 0.065, offset + 0.065]);
                canvas.put(Ink { material, ..ink }, line, 0.8);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{Evidence, Polygon, Roads, P};

    fn detect(kind: Marking, colour: impl Fn(f64, f64) -> [u8; 3]) -> Vec<map_core::Paint> {
        let pixels: Vec<_> = (0..240 * 240).map(|i| {
            colour((f64::from(i % 240) - 119.5) * 0.1, (119.5 - f64::from(i / 240)) * 0.1)
        }).collect();
        let photo = Photo::new(240, &pixels, P::splat(120.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0);
        let bounds = [P::new(-12., -1.), P::new(12., 6.)];
        let roads = Roads { asphalt: Polygon::rectangle(bounds).into(), ..Default::default() };
        let mut canvas = Canvas::new(&roads, bounds);
        let ink = Ink { kind, material: Material::PaintYellow, evidence: Evidence::Detected, confidence: 0.9, deck: None };
        paint(&photo, &mut canvas, Spot { at: P::ZERO, along: P::X }, ink);
        canvas.paint
    }

    #[test]
    fn faded_dashes_beside_a_bike_leave_gaps_and_ignore_the_kerb() {
        let paint = detect(Marking::Cycle, |x,y| {
            if (y + 0.9).abs() < 0.08 { return [215; 3]; }
            if (y - 0.8).abs() < 0.08 && (x.abs() < 1.5 || (x - 6.).abs() < 1.5) { [174, 171, 155] } else { [150; 3] }
        });
        assert_eq!(paint.len(), 2);
        assert!(paint.iter().all(|p| p.material == Material::PaintYellow && !p.polygon.contains(P::new(3., 0.8))));
        for x in [0., 6.] { assert!(paint.iter().any(|p| p.polygon.contains(P::new(x, 0.8)))); }
    }

    #[test]
    fn a_bus_word_alone_does_not_imply_an_arrow() {
        for head in [false, true] {
            let paint = detect(Marking::Bus, |x, y| {
                let stem = (2. ..6.5).contains(&x) && y.abs() < 0.11;
                let wing = head && (6. ..8.).contains(&x) && (y.abs() - (8. - x) * 0.2).abs() < 0.12;
                if stem || wing { [225, 190, 80] } else { [120; 3] }
            });
            assert_eq!(paint.len(), usize::from(head));
            assert!(paint.iter().all(|p| p.kind == Marking::Arrow && p.material == Material::PaintYellow));
        }
    }
}
