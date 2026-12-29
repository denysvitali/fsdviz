//! At a bank the carriageway can lose dozens of metres of width in two
//! steps. Carry the paved edge across the full length of each reduction,
//! including short splits that do not themselves change the lane count.
use crate::{graph::{Arm, Network}, tags};
use map_core::{geom, Evidence, Geometry, Inputs, Polygon, Road, Roads, Shape, Structure, TollTaper, P};

fn eligible(road: &Road) -> bool {
    matches!(tags::kind(&road.class), "motorway" | "trunk")
        && road.structure == Structure::Ground && !road.unpaved && !road.roundabout && road.oneway && road.left.sidewalk == 0. && road.right.sidewalk == 0.
        && road.left.cycle == 0. && road.right.cycle == 0.
}

pub(super) fn next(net: &Network, i: usize, forward: bool) -> Option<Arm> {
    let r = &net.roads[i];
    let node = if forward { r.to } else { r.from };
    let arms = net.arms.get(&node)?;
    if arms.len() != 2 || arms[0].away.dot(arms[1].away) > -0.98 { return None; }
    let arm = *arms.iter().find(|a| a.road != i && a.start == forward)?;
    let o = &net.roads[arm.road];
    (eligible(o) && o.class == r.class && o.layer == r.layer
        && (o.width_evidence == Evidence::Inferred || (o.width - r.width).abs() < 0.1 && o.lanes == r.lanes)
        && o.lanes <= r.lanes && o.width <= r.width + 0.1).then_some(arm)
}

pub(super) fn obstructed(inputs: &Inputs, apron: &Polygon, line: &[P], width: f64) -> bool {
    let bounds = apron.bounds();
    // Only consider what the taper would add to the mapped carriageway.
    let extra = Shape::from(apron.clone()).minus(&geom::stroke(line, width, geom::Cap::Butt));
    inputs.features.iter().any(|f| match &f.geometry {
        Geometry::Area(a) if geom::overlaps(a.bounds(), bounds)
            && (f.tag("building").is_some_and(|v| !matches!(v, "roof" | "no"))
                || f.is("area:highway", "traffic_island") || f.is("natural", "water") || f.tag("survey:surface").is_some()) =>
            !extra.and(&a.clone().into()).is_empty(),
        Geometry::Line(l) if f.tag("barrier").is_some() && !f.is("barrier", "no") =>
            l.windows(2).any(|w| {
                let edge = [w[0].1, w[1].1];
                geom::overlaps(geom::bounds(&edge), bounds) && !extra.clip(&edge, true).is_empty()
            }),
        _ => false,
    })
}

/// On a long unsplit approach keep the full bank width through the
/// measured paint. Fold back to the original carriageway before the
/// next junction. The obstruction check and the mesh use the same edge.
pub(super) fn bank(line: &[P], width: f64, taper: TollTaper) -> Polygon {
    let length = geom::length(line).max(0.01);
    strip(line, |_, at| width / 2. + taper.extra(at / length))
}

/// Both the cut and the asphalt must follow the varying width, even
/// when a single OSM way spans the approach and the stop.
pub(crate) fn strip(line: &[P], half: impl Fn(usize, f64) -> f64) -> Polygon {
    let mut at = 0.;
    let mut left = vec![];
    let mut right = vec![];
    let mut offsets = geom::offset(line, 1.).into_iter();
    let mut last = line[0];
    for (i, &p) in line.iter().enumerate() {
        let step = p.distance(last);
        if i > 0 && step <= 1e-6 { continue; }
        at += step;
        last = p;
        let Some(offset) = offsets.next() else { break };
        let side = (offset - p) * half(i, at);
        left.push(p + side);
        right.push(p - side);
    }
    Polygon::new(vec![left.into_iter().chain(right.into_iter().rev()).collect()])
}

pub(crate) fn build(inputs: &Inputs, net: &Network, out: &mut Roads) -> Vec<Polygon> {
    let mut aprons = super::paving::forecourts(inputs, net, out);
    for (&i, &taper) in &out.toll_tapers {
        let r = &net.roads[i];
        aprons.push(bank(&r.line, r.width, taper));
    }
    for f in &inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.toll_stop() { continue; }
        let p = out.toll_point(f.id, p);
        let m = net.frame.metre(p);
        for (i, road) in net.roads.iter().enumerate().filter(|(_, r)| r.lanes >= 6 && r.speed <= 80 && eligible(r)) {
            let (s, d) = geom::project(&road.line, p);
            if d > 0.6 * m { continue; }
            for forward in [false, true] {
                let mut distance = if forward { geom::length(&road.line) - s } else { s };
                let mut current = i;
                let mut seen = vec![i];
                // Leave room in the 250 m margin for the full half-width
                // and any control points that could block the expansion.
                while distance < 180. * m {
                    let Some(a) = next(net, current, forward) else { break };
                    if seen.contains(&a.road) { break; }
                    let previous = &net.roads[current];
                    let narrow = &net.roads[a.road];
                    if previous.lanes < 6 || narrow.lanes < 2 { break; }
                    let mut line = net.outward(a);
                    let mut run = vec![a.road];
                    seen.push(a.road);
                    current = a.road;
                    let delta = (previous.width - narrow.width) / 2.;
                    let limit = (delta * 10.).clamp(24. * m, 110. * m).min(180. * m - distance);
                    while geom::length(&line) < limit {
                        let Some(b) = next(net, current, forward) else { break };
                        let r = &net.roads[b.road];
                        if seen.contains(&b.road) || r.lanes != narrow.lanes || (r.width - narrow.width).abs() > 0.1 { break; }
                        line.extend(net.outward(b).into_iter().skip(1));
                        run.push(b.road);
                        seen.push(b.road);
                        current = b.road;
                    }
                    let length = geom::length(&line);
                    distance += length;
                    let reach = length.min(limit);
                    if out.toll_tapers.contains_key(&a.road) || delta < 2.5 * m || reach < 20. * m { continue; }
                    let line = geom::slice(&line, 0., reach);
                    if line.windows(2).any(|w| (w[1] - w[0]).normalize_or_zero().dot(a.away) < 0.96) { break; }
                    let apron = bank(&line, narrow.width, TollTaper::new([delta, 0.], None));
                    if obstructed(inputs, &apron, &line, narrow.width) { continue; }
                    let mut travelled = 0.;
                    for j in run {
                        let extra = |s| delta * (1. - s / reach);
                        let a = extra(travelled);
                        travelled += geom::length(&net.roads[j].line);
                        let b = extra(travelled);
                        let offsets = if forward { [a, b] } else { [b, a] };
                        out.toll_tapers.insert(j, TollTaper::new(offsets, None));
                    }
                    aprons.push(apron);
                }
            }
        }
    }
    aprons
}
