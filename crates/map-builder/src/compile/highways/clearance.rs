//! Probe road surfaces after the approaches, junctions and terrain cuts
//! have all been fitted. A continuous centreline can still run into a roof.
use super::{highway, place};
use crate::solid::SLAB;
use map_core::{geom, Bore, Frame, Ground, Road, Roads, Structure, P};
use map_roads::index::{cross, Index};
use std::collections::BTreeSet;

fn level(road: &Road) -> (i8, i32) {
    match road.structure {
        Structure::Bridge => (1, road.layer),
        Structure::Ground => (0, 0),
        Structure::Tunnel => (-1, road.layer),
    }
}

fn floor(road: &Road, ground: &Ground, p: P) -> f64 {
    if road.structure == Structure::Ground { ground.floor(p) }
    else { geom::value(&road.line, &road.heights, p) }
}

/// The upper deck needs its slab. A lower tunnel needs its minimum
/// signed height and casing. In the open, use a conservative threshold
/// for detecting a low bridge, including above local roads.
fn required(upper: &Road, lower: &Road, bore: Bore) -> f64 {
    let slab = if upper.structure == Structure::Bridge { SLAB } else { 0. };
    slab + if lower.structure == Structure::Tunnel { bore.low + Bore::COVER }
    else if highway(&lower.class) { 3.8 } else { 3.2 }
}

/// Sample both edges of the crossing slab or bore along the street as
/// well as its centre. At a skew crossing the ends can be many metres
/// apart. Skip probes outside the actual overlap on a bend.
fn gaps(upper: &Road, lower: &Road, ground: &Ground, p: P) -> (f64, f64) {
    let height = |p| floor(upper, ground, p) - floor(lower, ground, p);
    let centre = height(p);
    let mut least = centre;
    let (street, deck) = if upper.structure == Structure::Bridge { (lower, upper) } else { (upper, lower) };
    let x = geom::project(&street.line, p).0;
    let y = geom::project(&deck.line, p).0;
    if let (Some((_, along)), Some((_, across))) = (geom::at(&street.line, x), geom::at(&deck.line, y)) {
        let reach = 0.4 * deck.width / along.perp_dot(across).abs().max(0.3);
        let length = geom::length(&street.line);
        for s in [x - reach, x, x + reach] {
            let Some((q, dir)) = geom::at(&street.line, s.clamp(0., length)) else { continue };
            for fraction in [-0.3, 0., 0.3] {
                let r = q + dir.perp() * (fraction * street.width);
                if geom::project(&deck.line, r).1 <= 0.5 * deck.width { least = least.min(height(r)); }
            }
        }
    }
    (centre, least)
}

pub(super) fn check(frame: Frame, roads: &Roads, ground: &Ground, errors: &mut Vec<String>) -> usize {
    let index = Index::roads(&roads.roads);
    let mut bores = vec![Bore::STREET; roads.roads.len()];
    for deck in &roads.decks {
        for &i in &deck.roads { bores[i] = deck.bore; }
    }
    let mut seen = BTreeSet::new();
    for (i, a) in roads.roads.iter().enumerate().filter(|(_, r)| highway(&r.class)) {
        for seg in a.line.windows(2) {
            for (j, k) in index.segments(geom::bounds(seg)) {
                let b = &roads.roads[j];
                if level(a) == level(b) || (j < i && highway(&b.class)) { continue; }
                let Some((s, _)) = cross([seg[0], seg[1]], [b.line[k], b.line[k + 1]]) else { continue };
                let p = seg[0].lerp(seg[1], s);
                if p.abs().max_element() > frame.side / 2. { continue; }
                // Abutments, portals and deck junctions are meant to meet.
                let end = |r: &Road| r.line[0].distance(p) < 0.5 || r.line[r.line.len() - 1].distance(p) < 0.5;
                if end(a) && end(b) { continue; }
                let (upper, lower, bore) = if level(a) > level(b) { (a, b, bores[j]) } else { (b, a, bores[i]) };
                if !seen.insert((upper.id, lower.id, (p.x * 100.).round() as i32, (p.y * 100.).round() as i32)) { continue; }
                let need = required(upper, lower, bore);
                let (centre, least) = gaps(upper, lower, ground, p);
                // Allow for crossfall and interpolation off the centreline.
                if centre < need || least < need - 0.25 {
                    errors.push(format!("way {} over {} at {} has {centre:.2} m between surfaces, minimum {least:.2} m across lanes, expected {need:.2} m",
                        upper.id.number(), lower.id.number(), place(frame, p)));
                }
            }
        }
    }
    seen.len()
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{Geometry, Id, Kind};

    #[test]
    fn check_both_lane_edges_of_a_bridge_once_even_with_a_node_in_the_middle() {
        let mut inputs = map_core::fixture::town();
        inputs.features.truncate(2);
        inputs.terrain.heights.fill(400.);
        for (i, feature) in inputs.features.iter_mut().enumerate() {
            feature.id = Id::new(Kind::OsmWay, 10 + i as u64);
            feature.tags = [("highway".into(), "motorway".into()), ("lanes".into(), "3".into())].into();
            let axis = if i == 0 {
                feature.tags.insert("bridge".into(), "yes".into());
                P::X
            } else { P::Y };
            feature.geometry = Geometry::Line([-120., 0., 120.].into_iter().enumerate()
                .map(|(n, d)| ((3 * i + n) as u64 + 1, axis * d)).collect());
        }
        let (mut roads, ground) = map_roads::build(&inputs);
        let mut errors = vec![];
        let i = roads.roads.iter().position(|r| r.structure == Structure::Bridge).unwrap();
        roads.roads[i].heights.fill(406.);
        assert_eq!(check(inputs.frame, &roads, &ground, &mut errors), 1);
        assert!(errors.is_empty());
        let bridge = &mut roads.roads[i];
        for (&p, h) in bridge.line.iter().zip(&mut bridge.heights) { *h = 405. + p.x * 0.4; }
        assert_eq!(check(inputs.frame, &roads, &ground, &mut errors), 1);
        assert_eq!(errors.len(), 1);
        assert!(errors[0].contains("way 10 over 11"));
    }

    #[test]
    fn a_low_signed_tunnel_still_needs_its_casing_under_a_bridge() {
        let mut inputs = map_core::fixture::town();
        inputs.features.truncate(2);
        for (i, feature) in inputs.features.iter_mut().enumerate() {
            let axis = if i == 0 {
                feature.tags = [("highway".into(), "motorway".into()), ("bridge".into(), "yes".into())].into();
                P::X
            } else {
                feature.tags = [("highway".into(), "residential".into()), ("tunnel".into(), "yes".into()),
                    ("maxheight".into(), "2.3".into()), ("layer".into(), "-1".into())].into();
                P::Y
            };
            feature.geometry = Geometry::Line(vec![((2 * i + 1) as u64, -axis * 90.), ((2 * i + 2) as u64, axis * 90.)]);
        }
        let (mut roads, ground) = map_roads::build(&inputs);
        let mut errors = vec![];
        let i = roads.roads.iter().position(|r| r.structure == Structure::Tunnel).unwrap();
        for r in &mut roads.roads { r.heights.fill(if r.structure == Structure::Bridge { 405. } else { 400. }); }
        assert_eq!(check(inputs.frame, &roads, &ground, &mut errors), 1);
        assert!(errors.is_empty());
        roads.roads[i].heights.fill(401.4);
        assert_eq!(check(inputs.frame, &roads, &ground, &mut errors), 1);
        assert_eq!(errors.len(), 1);
    }
}
