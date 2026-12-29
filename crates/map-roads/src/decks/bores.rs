//! A divided two-lane highway can use a single opening. Keep the narrow
//! centre strip and both mapped lane axes. Moving the axes out to make
//! room for two full linings also moves their approach lanes off the road.
use super::{geom, Inputs, Network, Road, Structure};
use map_core::Feature;

fn matches(a: &Road, b: &Road, f: &Feature, g: &Feature) -> bool {
    if a.id == b.id || a.class != b.class || a.layer != b.layer || f.tag("ref") != g.tag("ref")
        || ![f, g].iter().any(|w| w.is("placement", "left_of:1"))
        || f.tag("tunnel:name").zip(g.tag("tunnel:name")).is_some_and(|(x, y)| x != y) { return false; }
    let half = (a.width + b.width) * 0.5;
    let gap = |p: map_core::P, q| (3.45..=half + 0.9).contains(&p.distance(q));
    // Both pairs of mouths must line up. A short overlap at a gore or
    // two tunnels crossing at a shallow angle are insufficient.
    if !gap(a.line[0], *b.line.last().unwrap()) || !gap(b.line[0], *a.line.last().unwrap()) { return false; }
    let (x, y) = (geom::length(&a.line), geom::length(&b.line));
    if !(30. ..=480.).contains(&x) || (x - y).abs() > 1.5 { return false; }
    let n = (x.max(y) / 3.).ceil() as usize;
    (0..=n).all(|k| {
        let t = k as f64 / n as f64;
        let Some((p, u)) = geom::at(&a.line, x * t) else { return false };
        let Some((q, v)) = geom::at(&b.line, y * (1. - t)) else { return false };
        let distance = u.perp_dot(q - p);
        u.dot(v) < -0.99 && u.dot(q - p).abs() < 1.2 && distance >= 3.45
            && (-0.1..=0.9).contains(&(distance - half))
    })
}

pub(super) fn divided(inputs: &Inputs, net: &Network) -> Vec<[usize; 2]> {
    let mut candidates = vec![];
    let mut pairs = vec![];
    for (i, r) in net.roads.iter().enumerate() {
        if r.structure != Structure::Tunnel || !r.oneway || r.lanes != 1 || !(30..=90).contains(&r.speed)
            || !matches!(r.class.as_str(), "trunk" | "motorway") || r.left.sidewalk + r.left.cycle > 0. { continue; }
        let Some(f) = inputs.features.iter().find(|f| f.id == r.id) else { continue };
        if f.tag("ref").is_none_or(str::is_empty) || f.is("dual_carriageway", "yes") || f.is("divider", "barrier")
            || f.tag("placement").is_some_and(|s| s != "left_of:1")
            || f.tag("placement:start").is_some() || f.tag("placement:end").is_some() { continue; }
        for &(j, g) in &candidates {
            if matches(&net.roads[j], r, g, f) { pairs.push([j, i]); }
        }
        candidates.push((i, f));
    }
    pairs
}
