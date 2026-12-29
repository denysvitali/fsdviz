//! Separately mapped cycle paths are absent from the motor road network.
//! Follow measured yellow dividers on their own alignment, even where they
//! share the approach to a junction with motor traffic.
use crate::{canvas::PIECE, photo::ridges::Strip, Canvas, Ink, Scene, Track};
use map_core::{geom, Country, Evidence, Geometry, Marking, Material, Photo};

pub(super) fn paint(scene: &Scene, canvas: &mut Canvas) {
    let Some(photo) = scene.inputs.photo.as_ref().filter(|p| p.resolution <= 0.15) else { return };
    for f in &scene.inputs.features {
        if !f.is("highway", "cycleway") || matches!(f.tag("oneway"), Some("yes" | "1" | "true" | "-1"))
            || ["bridge", "tunnel"].iter().any(|key| f.tag(key).is_some_and(|v| v != "no")) {
            continue;
        }
        let Geometry::Line(nodes) = &f.geometry else { continue };
        let Some(track) = Track::new(&nodes.iter().map(|n| n.1).collect::<Vec<_>>()) else { continue };
        if !geom::overlaps(track.bounds(), scene.within) { continue; }
        let near = |k: &usize| scene.near(track.at(*k as f64 * 5., 0.));
        let range = 0..=(track.length() / 5.).ceil() as usize;
        let (Some(first), Some(last)) = (range.clone().find(near), range.rev().find(near)) else { continue };
        let from = first.saturating_sub(1) as f64 * 5.;
        let to = ((last + 1) as f64 * 5.).min(track.length());
        if scene.inputs.country_at(track.at((from + to) / 2., 0.)) != Country::CH { continue; }
        divider(photo, &track, from, to, canvas);
    }
}

fn divider(photo: &Photo, track: &Track, from: f64, to: f64, canvas: &mut Canvas) {
    let strip = Strip::new(from, to, 0.8, None, |s, left| photo.at(track.at(s, left)));
    for line in strip.lines(&|_, _, yellow| yellow, &|_| false, &|_, _, _| false) {
        if !line.yellow || line.temporary { continue; }
        let ink = Ink { kind: Marking::Cycle, material: Material::PaintYellow, evidence: Evidence::Detected, confidence: line.confidence, deck: None };
        let left = |s| line.left(s);
        // Bicycle symbols can hide the unpainted flanks that a ridge needs.
        // Join adjacent observations only if the stripe itself stays yellow.
        let yellow = |s| photo.at(track.at(s, left(s))).is_some_and(|[r, g, b]| r.min(g) > b + 14. && r.min(g) > 105.);
        let mut runs: Vec<[f64; 2]> = vec![];
        for p in line.pieces.iter().filter(|p| p.seen) {
            if let Some([_, end]) = runs.last_mut() {
                let gap = p.from - *end;
                if gap <= 1.2 && (1..=5).all(|i| yellow(*end + f64::from(i) * gap / 6.)) {
                    *end = p.to;
                    continue;
                }
            }
            runs.push([p.from, p.to]);
        }
        for [start, end] in runs {
            let mut a = start.max(from);
            while a + 0.3 < end.min(to) {
                let b = (a + PIECE).min(end).min(to);
                canvas.put(ink, track.ribbon(a, b, 0.13, &left), 0.3);
                a = b;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Feature, Id, Inputs, Polygon, Roads, P};

    #[test]
    fn only_the_measured_yellow_stripe_on_a_two_way_path() {
        let roads = Roads { asphalt: Polygon::rectangle([P::new(-20., -2.), P::new(20., 2.)]).into(), ..Default::default() };
        let mut input = Inputs { country: Country::CH, features: vec![Feature {
            id: Id(1), source: 0, evidence: Evidence::Mapped, tags: [("highway".into(), "cycleway".into())].into(),
            geometry: Geometry::Line(vec![(1, P::new(-18., 0.)), (2, P::new(18., 0.))]),
        }], ..fixture::town() };
        let pixels: Vec<_> = (0..400 * 400).map(|i| match (i % 400, i / 400) {
            (40..=180 | 220..=360, 196..=197) => [220, 205, 135],
            (_, 204..=205) => [240; 3],
            _ => [125; 3],
        }).collect();
        input.photo = Some(Photo::new(400, &pixels, P::splat(200.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
        let detect = |input: &Inputs| {
            let scene = Scene::new(input, &roads);
            let mut canvas = Canvas::new(&roads, scene.within);
            paint(&scene, &mut canvas);
            canvas.paint
        };
        let stripes = detect(&input);
        assert_eq!(stripes.len(), 2);
        assert!(stripes.iter().all(|p| p.material == Material::PaintYellow && p.kind == Marking::Cycle && p.evidence == Evidence::Detected));
        for x in [-10., 10.] { assert!(stripes.iter().any(|p| p.polygon.contains(P::new(x, 0.3)))); }
        assert!(stripes.iter().all(|p| !p.polygon.contains(P::new(0., 0.3))));
        input.features[0].tags.insert("oneway".into(), "yes".into());
        assert!(detect(&input).is_empty());
    }
}
