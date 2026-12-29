//! On the wide side of a crossing, a lane can peel off so far that its
//! dashes no longer follow the way. Read short white strokes in plan view.
use crate::{
    photo::{grid, metres, Patch},
    Canvas, Ink, Scene, Spot,
};
use map_core::{Country, Evidence, Marking, Material, Structure, P};

fn strokes(patch: &Patch) -> Vec<Spot> {
    let n = patch.cols;
    let mut mask: Vec<_> = patch.rgb.iter().map(|&[r, g, b]| r.min(g).min(b) > 181. && r.max(g) - b < 18.).collect();
    let mut out = vec![];
    for start in 0..mask.len() {
        if !mask[start] {
            continue;
        }
        let mut todo = vec![start];
        mask[start] = false;
        let mut points = vec![];
        while let Some(i) = todo.pop() {
            let (r, c) = (i / n, i % n);
            points.push((metres(r, patch.rows), metres(c, n)));
            for row in r.saturating_sub(1)..=(r + 1).min(patch.rows - 1) {
                for col in c.saturating_sub(1)..=(c + 1).min(n - 1) {
                    let j = row * n + col;
                    if std::mem::take(&mut mask[j]) {
                        todo.push(j);
                    }
                }
            }
        }
        if !(18..=70).contains(&points.len()) {
            continue;
        }
        let (slope, intercept) = grid::fit(&points);
        if slope.abs() > 1.25 {
            continue;
        }
        let along = P::new(1., slope).normalize();
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &(x, y) in &points {
            let p = P::new(x, y - intercept);
            if along.perp_dot(p).abs() > 0.21 {
                hi = f64::INFINITY;
                break;
            }
            lo = lo.min(p.dot(along));
            hi = hi.max(p.dot(along));
        }
        if (1.35..=2.25).contains(&(hi - lo)) {
            out.push(Spot { at: P::new(0., intercept) + along * ((lo + hi) / 2.), along });
        }
    }
    out
}

fn follows(a: Spot, b: Spot) -> bool {
    let d = b.at - a.at;
    (5.3..6.9).contains(&d.length()) && a.along.dot(b.along) > 0.90 && d.normalize().dot((a.along + b.along).normalize()) > 0.99
}

fn chain(patch: &Patch) -> Vec<Spot> {
    let dashes = strokes(patch);
    let mut keep = vec![false; dashes.len()];
    for (i, &b) in dashes.iter().enumerate() {
        for (j, &a) in dashes.iter().enumerate().filter(|(_, a)| follows(**a, b)) {
            for (k, &c) in dashes.iter().enumerate().filter(|(_, c)| follows(b, **c)) {
                if a.along.dot(c.along) < 0.97 && a.along.perp_dot(b.along) * b.along.perp_dot(c.along) > 0. {
                    keep[i] = true;
                    keep[j] = true;
                    keep[k] = true;
                }
            }
        }
    }
    dashes.into_iter().zip(keep).filter_map(|(d, k)| k.then_some(d)).collect()
}

pub(super) fn paint(scene: &Scene, canvas: &mut Canvas, road: usize, station: f64) {
    let r = &scene.roads.roads[road];
    if r.structure != Structure::Ground || !r.oneway || r.lanes < 2 || scene.countries[road] != Country::CH || r.roundabout {
        return;
    }
    let (Some(photo), Some(t)) = (&scene.inputs.photo, &scene.tracks[road]) else { return };
    if photo.resolution > 0.15 || !scene.near(t.at(station, 0.)) {
        return;
    }
    let frame = Spot { at: t.at(station, 0.), along: t.along(station) };
    let patch = Patch::of(photo, frame, [20., 10.]);
    let ink = Ink { kind: Marking::Lane, material: Material::PaintWhite, deck: None, evidence: Evidence::Detected, confidence: 0.9 };
    for d in chain(&patch) {
        let spot = Spot { at: frame.point(d.at.x, d.at.y), along: frame.along.rotate(d.along) };
        if [-0.6, 0.6].iter().all(|&off| canvas.paved(None, spot.point(0., off))) {
            canvas.put(ink, spot.rectangle([-1., 1.], [-0.075, 0.075]), 0.9);
        }
    }
}

#[test]
fn only_repeated_dashes_with_consistent_turns_form_a_curve() {
    let sample = |angles: &[f64]| {
        let patch = Patch::sample([12., 8.], |x, y| {
            let mark = angles.iter().any(|&angle| {
                let axis = P::from_angle(angle);
                let centre = P::new(28. * angle.sin(), 28. * (1. - angle.cos()));
                let d = P::new(x, y) - centre;
                d.dot(axis).abs() < 1. && d.perp_dot(axis).abs() < 0.11
            });
            Some(if mark { [220.; 3] } else { [135.; 3] })
        });
        chain(&patch)
    };
    let turn = sample(&[-0.22, 0., 0.22]);
    assert_eq!(turn.len(), 3);
    assert!(turn.iter().any(|s| s.at.length() < 0.1));
    assert!(sample(&[0., 0.22]).is_empty());
    assert!(sample(&[-0.22, 0., 0.42]).is_empty());
}
