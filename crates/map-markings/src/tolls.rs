//! A toll plaza often has a single centreline for the whole bank of gates.
//! Follow its tagged lanes over way splits on either side of the canopy.
use crate::{Canvas, Evidence, Geometry, Ink, Marking, Material, Scene, Structure, Track};
use map_core::{Divider, Road, Shape};

const REACH: f64 = 66.;

pub fn paint(scene: &Scene, canvas: &mut Canvas) {
    let roads = &scene.roads.roads;
    let approach = |r: &Road| r.oneway && r.structure == Structure::Ground && !r.unpaved
        && matches!(r.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link")
        && r.speed <= 80 && (r.divider != Divider::None || r.lanes == 1
            && !scene.feature(r.id).is_some_and(|w| w.is("lane_markings", "no")));
    for f in &scene.inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.is("barrier", "toll_booth") || f.is("access", "no") || f.is("location", "underground") || f.is("indoor", "yes") { continue; }
        let Some((start, at)) = scene.locate(p, 0.6).into_iter().next() else { continue };
        let road = &roads[start];
        if !approach(road) { continue; }
        for sign in [-1., 1.] {
            let (mut i, mut gate) = (start, at);
            let mut seen = vec![];
            while !seen.contains(&i) {
                seen.push(i);
                let Some(track) = &scene.tracks[i] else { break };
                let r = &roads[i];
                let end = if sign > 0. { track.length() } else { 0. };
                let distance = sign * (end - gate);
                let from = (distance - track.length()).max(0.);
                if distance > from {
                    guides(canvas, track, r, gate, sign, [from, distance.min(REACH)]);
                }
                if distance >= REACH { break; }
                let node = if sign > 0. { r.to } else { r.from };
                let mut next = roads.iter().enumerate().filter(|(_, o)| {
                    (if sign > 0. { o.from } else { o.to }) == node && o.layer == r.layer
                });
                let Some((j, other)) = next.next() else { break };
                if next.next().is_some() || !approach(other) || other.lanes != r.lanes || (other.width - r.width).abs() > 0.25 { break; }
                let Some(t) = &scene.tracks[j] else { break };
                let join = if sign > 0. { 0. } else { t.length() };
                if track.along(end).dot(t.along(join)) < 0.9 { break; }
                i = j;
                gate = join - sign * distance;
            }
        }
    }
}

fn guides(canvas: &mut Canvas, track: &Track, road: &Road, gate: f64, sign: f64, [near, far]: [f64; 2]) {
    let pitch = road.width / f64::from(road.lanes);
    if !(2.8..=5.5).contains(&pitch) { return; }
    let half = road.width / 2.;
    let station = |d| gate + sign * d;
    let ink = Ink { material: Material::PaintWhite, kind: Marking::Lane, evidence: Evidence::Inferred, confidence: 0., deck: None };
    let mut stripe = |a: f64, b: f64, kind, offset: &dyn Fn(f64) -> f64| {
        let (a, b) = (near.max(a), far.min(b));
        if b - a < 0.05 { return; }
        let (u, v) = (station(a), station(b));
        canvas.put(Ink { kind, ..ink }, track.ribbon(u.min(v), u.max(v), 0.16, offset), 0.);
    };
    for side in [-1., 1.] {
        for d in [0., 22., 44.] { stripe(d, d + 22., Marking::Edge, &|_| side * (half - 0.22)); }
    }
    for k in 1..road.lanes {
        let left = half - f64::from(k) * pitch;
        // Separate the two lane edges around each island, taper to one
        // solid line, then use short dashes in the lane selection area.
        let spread = ((pitch - 3.) / 2.).clamp(0., 0.6);
        if spread > 0.1 && road.lanes >= 3 && road.class == "motorway" {
            for side in [-1., 1.] {
                stripe(0., 14., Marking::Lane, &|s| left + side * spread * ((14. - (s - gate).abs()) / 10.).clamp(0., 1.));
            }
        } else {
            stripe(0., 14., Marking::Lane, &|_| left);
        }
        stripe(14., 24., Marking::Lane, &|_| left);
        for d in (26..66).step_by(5).map(f64::from) { stripe(d, d + 2.5, Marking::Lane, &|_| left); }
    }
    // Keep ordinary motorway dashes from crossing the island noses.
    let (a, b) = (station(near), station(far));
    canvas.block(None, Shape::from(track.ribbon(a.min(b), a.max(b), road.width, &|_| 0.)));
}
