//! Short yellow legends in Swiss bus and cycle lanes. At 10 cm resolution
//! strokes blur together. Measure the footprint and redraw the stencil.
use crate::{Canvas, Ink, Scene, Spot, Track};
use map_core::{geom, Country, Evidence, Geometry, Marking, Material, Photo, Shape, Structure, P};

fn yellow(photo: &Photo, p: P) -> f32 {
    let Some([r, g, b]) = photo.at(p) else { return 0. };
    let light = r.min(g);
    ((light - b - 10.) / 23.).clamp(0., 1.) * ((light - 110.) / 45.).clamp(0., 1.)
}

// Sample columns in the direction of travel. A word has three uprights,
// with less paint between them and clear pavement beyond all four edges.
fn score(photo: &Photo, spot: Spot, kind: Marking) -> f32 {
    let at = |x: i32, y: i32| yellow(photo, spot.point(f64::from(y) * 0.1, f64::from(-x) * 0.1));
    let column = |x| (-4..=4).step_by(2).map(|y| at(x, y)).sum::<f32>() / 5.;
    let row = |y| [-3, 0, 3].map(|x| at(x, y)).iter().sum::<f32>() / 3.;
    if kind == Marking::Bus {
        let [b, u, s] = [column(-5), column(0), column(5)];
        if b.min(u).min(s) < 0.27 {
            return 0.;
        }
        let space = (column(-3) + column(3)) / 2.;
        let letters = (b + u + s) / 3.;
        if letters - space < 0.1 {
            return 0.;
        }
        let outside = column(-10) + column(10) + row(-9) + row(9);
        letters - outside * 0.5
    } else {
        // Both wheels, the narrower frame ahead and the gap between
        // wheels distinguish a bicycle from a stripe or a yield tooth.
        let wheels = at(-3, -3).min(at(3, -3));
        let body = (row(-1) + row(1) + at(0, 3)) / 3.;
        if wheels < 0.32 || body < 0.55 || at(0, -4) > 0.38 {
            return 0.;
        }
        // At the end of a zebra bar, sparse samples can land in the gaps.
        // Check the entire strip beyond each end of the symbol.
        if [-7, 7].iter().any(|&y| (-5..=5).map(|x| at(x, y)).sum::<f32>() > 4.0) {
            return 0.;
        }
        let outside = row(-6) + row(7) + column(-6).min(column(6));
        (body + wheels) / 2. - outside * 0.45
    }
}

#[derive(Clone, Copy)]
struct Candidate {
    spot: Spot,
    kind: Marking,
    deck: Option<usize>,
    strength: f32,
}

enum Lane {
    Path,
    Road { deck: Option<usize>, bus: bool },
}

fn search(scene: &Scene, photo: &Photo, track: &Track, lane: Lane, [right, left]: [f64; 2], direction: f64, found: &mut Vec<Candidate>) {
    let width = left.max(right);
    let [low, high] = track.bounds();
    if !geom::overlaps([low - width, high + width], scene.within) {
        return;
    }
    let (deck, kinds): (_, &[Marking]) = match lane {
        Lane::Path => (None, &[Marking::Cycle]),
        Lane::Road { deck, .. } => (deck, &[Marking::Bus, Marking::Cycle]),
    };
    let mut local = vec![];
    let range = -(right / 0.15).ceil() as i32..=(left / 0.15).ceil() as i32;
    for i in 0..=(track.length() / 0.15).ceil() as usize {
        let s = i as f64 * 0.15;
        let along = track.along(s) * direction;
        let p = track.at(s, 0.);
        if !scene.near(p) {
            continue;
        }
        for j in range.clone() {
            let at = p + along.perp() * (f64::from(j) * 0.15);
            if yellow(photo, at) < 0.24 {
                continue;
            }
            for &kind in kinds {
                for angle in [0., -0.24, 0.24] {
                    let spot = Spot { at, along: along.rotate(P::from_angle(angle)) };
                    let strength = score(photo, spot, kind);
                    if strength >= if kind == Marking::Bus { 0.51 } else { 0.72 } {
                        local.push(Candidate { spot, kind, deck, strength: strength - angle.abs() as f32 * 0.15 });
                    }
                }
            }
        }
    }
    // Shared bus/bike lanes can be mapped as ordinary cycle lanes.
    // Without a bus tag, require a matching bike just behind the word.
    for c in &local {
        if c.kind == Marking::Bus && matches!(lane, Lane::Road { bus: false, .. }) {
            let behind = c.spot.point(-1.65, 0.);
            if !local.iter().any(|bike| bike.kind == Marking::Cycle && bike.spot.at.distance(behind) < 0.6) {
                continue;
            }
        }
        found.push(*c);
    }
}

pub(super) fn paint(scene: &Scene, canvas: &mut Canvas) {
    let Some(photo) = scene.inputs.photo.as_ref().filter(|p| p.resolution <= 0.15) else { return };
    let mut found = vec![];
    for (i, road) in scene.roads.roads.iter().enumerate() {
        if scene.countries[i] != Country::CH || road.structure == Structure::Tunnel {
            continue;
        }
        let Some(track) = &scene.tracks[i] else { continue };
        for (side, sign) in [(road.left, -1.), (road.right, 1.)] {
            if side.bus || side.inner_bus || side.cycle > 0. {
                let direction = if road.oneway { 1. } else { sign };
                // A cycle lane can flare out by a lane at the stop line.
                // Never borrow the opposing carriageway across a median.
                let half = road.width / 2.;
                let left = if road.oneway || side.inner_bus { half } else { 0. };
                let lane = Lane::Road { deck: scene.decks[i], bus: side.bus || side.inner_bus };
                search(scene, photo, track, lane, [half + 3., left], direction, &mut found);
            }
        }
    }
    // A separated two-way cycle path may share asphalt at a junction.
    for f in &scene.inputs.features {
        if !f.is("highway", "cycleway") {
            continue;
        }
        let Geometry::Line(nodes) = &f.geometry else { continue };
        let Some(track) = Track::new(&nodes.iter().map(|v| v.1).collect::<Vec<_>>()) else { continue };
        if scene.inputs.country_at(track.at(0., 0.)) != Country::CH {
            continue;
        }
        search(scene, photo, &track, Lane::Path, [1.8, 0.], 1., &mut found);
        if !f.is("oneway", "yes") {
            search(scene, photo, &track, Lane::Path, [1.8, 0.], -1., &mut found);
        }
    }
    found.sort_by(|a, b| b.strength.total_cmp(&a.strength));
    let mut painted: Vec<P> = vec![];
    for Candidate { spot, kind, deck, strength } in found {
        if painted.iter().any(|p| p.distance(spot.at) < 1.25) || !canvas.paved(deck, spot.at) {
            continue;
        }
        let ink = Ink { kind, deck, evidence: Evidence::Detected, confidence: f64::from(strength), material: Material::PaintYellow };
        if canvas.legend(ink, stencil(spot, kind)) {
            painted.push(spot.at);
        }
    }
}

fn stencil(spot: Spot, kind: Marking) -> Shape {
    let mut pieces = vec![];
    let mut stroke = |width, points: &[[f64; 2]]| {
        let line: Vec<_> = points.iter().map(|&[x, y]| spot.point(if kind == Marking::Cycle { y * 1.35 + 0.08 } else { y }, -x)).collect();
        pieces.extend(geom::stroke(&line, width, geom::Cap::Round).0);
    };
    if kind == Marking::Bus {
        stroke(0.11, &[[-0.69, -0.64], [-0.69, 0.64], [-0.47, 0.64], [-0.36, 0.53], [-0.36, 0.12], [-0.47, 0.], [-0.69, 0.]]);
        stroke(0.11, &[[-0.47, 0.], [-0.35, -0.12], [-0.35, -0.53], [-0.46, -0.64], [-0.69, -0.64]]);
        stroke(0.11, &[[-0.16, 0.64], [-0.16, -0.52], [-0.08, -0.64], [0.08, -0.64], [0.16, -0.52], [0.16, 0.64]]);
        stroke(
            0.11,
            &[
                [0.69, 0.48],
                [0.69, 0.55],
                [0.6, 0.64],
                [0.44, 0.64],
                [0.35, 0.54],
                [0.35, 0.17],
                [0.69, -0.17],
                [0.69, -0.54],
                [0.6, -0.64],
                [0.44, -0.64],
                [0.35, -0.54],
                [0.35, -0.47],
            ],
        );
    } else {
        for x in [-0.28, 0.28] {
            let rim: Vec<_> = (0..=20)
                .map(|i| {
                    let v = P::from_angle(f64::from(i) * std::f64::consts::TAU / 20.);
                    [x + v.x * 0.166, -0.19 + v.y * 0.205]
                })
                .collect();
            stroke(0.058, &rim);
        }
        stroke(0.06, &[[-0.28, -0.19], [-0.12, 0.085], [0.16, 0.085], [-0.04, -0.19], [-0.28, -0.19]]);
        stroke(0.06, &[[-0.04, -0.19], [-0.15, 0.18]]);
        stroke(0.06, &[[-0.22, 0.18], [-0.085, 0.18]]);
        stroke(0.06, &[[0.28, -0.19], [0.12, 0.24], [0.24, 0.24]]);
    }
    Shape::union(pieces)
}

#[test]
fn a_word_with_one_letter_off_the_road_is_rejected_whole() {
    use crate::tests::{road, town};
    let roads = town(vec![road(&[[0., 0.], [24., 0.]])], vec![]);
    let mut canvas = Canvas::new(&roads, roads.asphalt.bounds());
    let ink = Ink { kind: Marking::Bus, deck: None, material: Material::PaintYellow, evidence: Evidence::Detected, confidence: 1. };
    let spot = Spot { at: P::new(12., 2.8), along: P::X };
    assert!(!canvas.legend(ink, stencil(spot, ink.kind)));
    assert!(canvas.paint.is_empty());
}
