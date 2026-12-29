//! A mapped motorway axis may run down one lane or along a divider. Put
//! the carriageway around that reference before forming decks or cuts.
use super::{surveyed_kerbs, Network};
use map_core::{geom, Feature, Geometry, Inputs, Road, Structure, P};
use std::collections::HashMap;

/// Displacement to the left in the direction of travel. The lane number
/// in placement is counted from the left in the *mapped* direction.
fn offset(f: &Feature, road: &Road) -> Option<f64> {
    if !road.oneway || road.roundabout || !matches!(road.class.as_str(), "motorway" | "trunk")
        || !(2..=6).contains(&road.lanes) || f.tag("lanes")?.trim().parse::<u32>().ok()? != road.lanes
        || f.tag("placement:start").is_some() || f.tag("placement:end").is_some() { return None; }
    let (side, index) = f.tag("placement")?.split_once(':')?;
    let lane: u32 = index.parse().ok()?;
    if lane == 0 || lane > road.lanes { return None; }
    let mark = f64::from(lane) - match side {
        "left_of" => 1., "middle_of" => 0.5, "right_of" => 0., _ => return None,
    };
    let shift = mark / f64::from(road.lanes) - 0.5;
    let reverse = matches!(f.tag("oneway").map(str::trim), Some("-1" | "reverse"));
    Some(road.width * if reverse { -shift } else { shift })
}

pub(super) fn apply(inputs: &Inputs, net: &mut Network) {
    let tags: HashMap<_, _> = inputs.features.iter().filter(|f| f.tag("placement").is_some()).map(|f| (f.id, f)).collect();
    if tags.is_empty() { return; }
    let shifts: Vec<_> = net.roads.iter().map(|r| tags.get(&r.id).and_then(|f| offset(f, r)).unwrap_or(0.)).collect();
    if shifts.iter().all(|d| *d == 0.) { return; }
    let stops: Vec<_> = inputs.features.iter().filter_map(|f| match f.geometry {
        Geometry::Point(p) if f.toll_stop() => Some((f.id, p)),
        _ => None,
    }).collect();
    let kerbs = surveyed_kerbs(inputs, "road");
    let surveyed = |r: &Road, p| r.structure == Structure::Ground
        && kerbs.iter().any(|(b, a)| geom::overlaps(*b, [p, p]) && a.contains(p));

    // A change in lane count can put two different nominal centres at a
    // single node. Keep the wider section intact and ease its neighbours
    // into it, including any ramp tagged placement=transition.
    let mut joints = HashMap::new();
    for (&id, arms) in &net.arms {
        if arms.len() < 2 || !arms.iter().any(|a| shifts[a.road] != 0.) { continue; }
        if arms.iter().any(|a| !matches!(net.roads[a.road].class.as_str(), "motorway" | "trunk" | "motorway_link" | "trunk_link")) { continue; }
        let mut shift = P::ZERO;
        let mut lanes = 0;
        let mut n = 0.;
        for arm in arms {
            let r = &net.roads[arm.road];
            let d = shifts[arm.road];
            if d == 0. || r.lanes < lanes || surveyed(r, r.line[if arm.start { 0 } else { r.line.len() - 1 }]) { continue; }
            if r.lanes > lanes {
                shift = P::ZERO;
                n = 0.;
                lanes = r.lanes;
            }
            shift += arm.away.perp() * if arm.start { d } else { -d };
            n += 1.;
        }
        if n > 0. { joints.insert(id, shift / n); }
    }
    for (i, &d) in shifts.iter().enumerate() {
        let r = &net.roads[i];
        let [a, b] = [r.from, r.to].map(|node| joints.get(&node).copied().unwrap_or_default());
        if d == 0. && a == P::ZERO && b == P::ZERO { continue; }
        let mut stations = vec![0.];
        for w in r.line.windows(2) { stations.push(stations.last().unwrap() + w[0].distance(w[1])); }
        let length = *stations.last().unwrap();
        let ease = 24. * net.frame.metre(r.line[0]);
        let last = r.line.len() - 1;
        let adjusted: Vec<_> = r.line.iter().enumerate().map(|(j, &p)| {
            let s = stations[j];
            if j == 0 { return p + a; }
            if j == last { return p + b; }
            // On a short transition interpolate once. Bending back to
            // the original axis in the middle can make a hook in a ramp.
            if d == 0. && length < 2. * ease { return p + a.lerp(b, s / length); }
            let normal = (r.line[j + 1] - r.line[j - 1]).normalize_or_zero().perp();
            let target = if d != 0. && !surveyed(r, p) { normal * d } else { P::ZERO };
            let (start, t) = if s < length / 2. { (a, s) } else { (b, length - s) };
            p + start.lerp(target, (t / ease.min(length / 2.)).min(1.))
        }).collect();
        // The short way under a canopy may inherit both offsets from
        // its neighbours. Follow the same segment even for an inferred
        // gate between nodes. Only match stops on the original axis.
        if r.structure == Structure::Ground {
            for &(id, p) in &stops {
                let (s, distance) = geom::project(&r.line, p);
                if distance >= 0.6 { continue; }
                let j = stations.partition_point(|&x| x < s).clamp(1, last);
                let span = stations[j] - stations[j - 1];
                if span <= 1e-6 { continue; }
                let t = (s - stations[j - 1]) / span;
                net.shifted_tolls.insert(id, adjusted[j - 1].lerp(adjusted[j], t));
            }
        }
        net.realign(i, &stations, adjusted);
    }
}
