//! A canopy over multiple payment banks often spans a bus or service
//! lane as well. Their shared apron is paved, without more traffic lanes.
use crate::{graph::Network, tags};
use map_core::{geom, Geometry, Inputs, Polygon, Roads, Shape, Structure, P};

struct Bank {
    centre: P,
    along: P,
    half: f64,
    lanes: u32,
}

pub(super) fn forecourts(inputs: &Inputs, net: &Network, roads: &Roads) -> Vec<Polygon> {
    let mut banks = vec![];
    for f in &inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.is("barrier", "toll_booth") || f.is("access", "no") || f.is("location", "underground") || f.is("indoor", "yes") { continue; }
        let p = roads.toll_point(f.id, p);
        let m = net.frame.metre(p);
        let Some((r, s, _)) = net.roads.iter().filter_map(|r| {
            if r.structure != Structure::Ground || r.unpaved || r.roundabout || !r.oneway || r.speed > 80
                || !matches!(tags::kind(&r.class), "motorway" | "trunk" | "service") { return None; }
            let (s, d) = geom::project(&r.line, p);
            (d <= 0.6 * m).then_some((r, s, d))
        }).min_by(|a, b| a.2.total_cmp(&b.2)) else { continue };
        let Some((centre, along)) = geom::at(&r.line, s) else { continue };
        if let Some(fan) = roads.toll_fans.iter().find(|fan| fan.booth == f.id) {
            banks.push(Bank { centre: fan.centre, along: fan.along, half: fan.pitch * f64::from(fan.channels) / 2., lanes: fan.channels });
        } else {
            banks.push(Bank { centre, along, half: r.width / 2., lanes: if r.class == "service" { 1 } else { r.lanes } });
        }
    }
    if banks.len() < 2 { return vec![]; }
    let mut out = vec![];
    for f in &inputs.features {
        let Geometry::Area(roof) = &f.geometry else { continue };
        if !matches!(f.tag("building"), Some("roof" | "canopy")) || f.is("disused", "yes") || f.is("abandoned", "yes") { continue; }
        let here: Vec<_> = banks.iter().filter(|b| roof.contains(b.centre)).collect();
        let Some(main) = here.iter().max_by_key(|b| b.lanes) else { continue };
        if main.lanes < 3 || here.len() < 2 || here.iter().any(|b| b.along.dot(main.along).abs() < 0.96) { continue; }
        let m = net.frame.metre(main.centre);
        let u = main.along;
        let side = |p: P| u.perp_dot(p - main.centre);
        if !here.iter().any(|b| side(b.centre).abs() > main.half) { continue; }
        let [a, b] = geom::bounds(roof.rings[0].iter().map(|&p| P::new(u.dot(p - main.centre), side(p))).collect::<Vec<_>>().iter());
        let size = (b - a) / m;
        if !(4. ..=32.).contains(&size.x) || size.y < size.x || size.y > 180. { continue; }

        // Prefer an explicit surface on the shared forecourt. Limit
        // inferred wings to the roof and taper into the outer banks.
        let mapped = inputs.features.iter().find_map(|f| match &f.geometry {
            Geometry::Area(area) if matches!(f.tag("area:highway"), Some("motorway" | "trunk" | "motorway_link" | "trunk_link" | "yes"))
                && matches!(f.tag("surface"), Some("asphalt" | "concrete" | "paved")) && tags::structure(&f.tags) == Structure::Ground
                && here.iter().all(|b| area.contains(b.centre)) => Some(area),
            _ => None,
        });
        let apron = if let Some(area) = mapped {
            // Keep the decision local even if the road area continues.
            Shape::from(area.clone()).and(&Shape::from(roof.clone()).buffer(55. * m))
        } else {
            let lo = here.iter().map(|b| side(b.centre) - b.half).fold(f64::INFINITY, f64::min);
            let hi = here.iter().map(|b| side(b.centre) + b.half).fold(f64::NEG_INFINITY, f64::max);
            let point = |x, y| main.centre + u * x + u.perp() * y;
            let left = b.y.min(hi + 16. * m);
            let right = a.y.max(lo - 16. * m);
            let (start, end) = (a.x - 26. * m, b.x + 26. * m);
            let plan = Polygon::new(vec![vec![
                point(start, lo), point(a.x, right), point(b.x, right), point(end, lo),
                point(end, hi), point(b.x, left), point(a.x, left), point(start, hi),
            ]]);
            Shape::from(plan)
        };
        let bounds = apron.bounds();
        let mut keep = vec![];
        for other in &inputs.features {
            match &other.geometry {
                Geometry::Area(area) if geom::overlaps(area.bounds(), bounds) &&
                    (other.tag("building").is_some_and(|s| !matches!(s, "roof" | "canopy" | "no"))
                        || other.is("area:highway", "traffic_island") || other.is("natural", "water")
                        || other.tag("survey:surface").is_some()) => keep.push(area.clone()),
                Geometry::Line(nodes) if tags::set(&other.tags, "barrier") => {
                    let line: Vec<_> = nodes.iter().map(|n| n.1).collect();
                    if geom::overlaps(geom::bounds(&line), bounds) { keep.extend(geom::stroke(&line, 0.6 * m, geom::Cap::Butt).0); }
                }
                _ => {}
            }
        }
        out.extend(apron.minus(&Shape::union(keep)).0);
    }
    out
}
