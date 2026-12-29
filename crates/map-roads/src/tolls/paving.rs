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

/// The edge of a light forecourt. Require a persistent drop on most
/// strips across the bank. A shadow or a painted line can fool one strip.
fn boundary(photo: &map_core::Photo, bank: &Bank, sign: f64, m: f64) -> Option<f64> {
    let strips: [[Option<f32>; 91]; 9] = std::array::from_fn(|i| {
        let offset = (i as f64 - 4.) * bank.half / 5.;
        let start = bank.centre + bank.along.perp() * offset;
        std::array::from_fn(|d| {
            let [r, g, b] = photo.at(start + bank.along * (sign * d as f64 * m))?;
            (r.max(g).max(b) - r.min(g).min(b) < 36.).then_some((r + g + b) / 3.)
        })
    });
    let mut best = None;
    for d in 35..=80 {
        let mut sharpness = 0.;
        let mut votes = 0;
        for strip in &strips {
            let middle = |start: usize| {
                let mut values = [0.; 7];
                for (k, v) in values.iter_mut().enumerate() { *v = strip[start + k]?; }
                values.sort_by(f32::total_cmp);
                Some(values[3])
            };
            let (Some(light), Some(dark), Some(a), Some(b)) = (middle(d - 9), middle(d + 3), strip[d - 1], strip[d + 1]) else { continue };
            if light >= 170. && light - dark >= 25. && a - b > 0.45 * (light - dark) {
                votes += 1;
                sharpness += (a - b).min(60.);
            }
        }
        if votes >= 6 && best.is_none_or(|(_, score)| sharpness > score) { best = Some((d, sharpness)); }
    }
    best.map(|(d, _)| sign * d as f64 * m)
}

/// A light pavement through a plaza has the same two ends on both
/// carriageways. In particular, a patch of fresh paving beside the road
/// or a single approach in shadow is insufficient.
fn light_slab(inputs: &Inputs, here: &[&Bank], m: f64) -> Option<Polygon> {
    let [a, b] = here else { return None };
    if a.lanes < 3 || b.lanes < 3 || a.along.dot(b.along) > -0.995 { return None; }
    let photo = inputs.photo.as_ref()?;
    let along = (a.along - b.along).normalize();
    let gap = along.perp_dot(b.centre - a.centre) - a.half - b.half;
    if gap < -m || gap > 10. * m { return None; }
    let centre = (a.centre + b.centre) / 2.;
    let end = |sign| {
        let x = a.centre + a.along * boundary(photo, a, sign, m)?;
        let y = b.centre + b.along * boundary(photo, b, -sign, m)?;
        (along.dot(x - y).abs() < 5. * m).then_some(along.dot((x + y) * 0.5 - centre))
    };
    let (back, front) = (end(-1.)?, end(1.)?);
    let (right, left) = (along.perp_dot(a.centre - centre) - a.half, along.perp_dot(b.centre - centre) + b.half);
    let at = |x, y| centre + along * x + along.perp() * y;
    // The banks can straddle a grass median. Only continue their
    // common pavement while the gap itself also looks paved.
    let middle = (a.half - b.half) * 0.5;
    if gap > m {
        for limit in [front, back] {
            let paved = (4..=9).filter(|&k| {
                let p = at(limit * f64::from(k) / 10., middle);
                photo.at(p).is_some_and(|[r, g, b]| r.min(g).min(b) > 90. && r.max(g).max(b) - r.min(g).min(b) < 40.)
            }).count();
            if paved < 4 { return None; }
        }
    }
    Some(Polygon::quad([at(back, right), at(front, right), at(front, left), at(back, left)]))
}

pub(super) fn forecourts(inputs: &Inputs, net: &Network, roads: &mut Roads) -> Vec<Polygon> {
    let mut banks = vec![];
    for f in &inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.toll_stop() { continue; }
        let p = roads.toll_point(f.id, p);
        let m = net.frame.metre(p);
        let Some((i, s, _)) = net.roads.iter().enumerate().filter_map(|(i, r)| {
            if r.structure != Structure::Ground || r.unpaved || r.roundabout || !r.oneway || r.speed > 80
                || !matches!(tags::kind(&r.class), "motorway" | "trunk" | "service") { return None; }
            let (s, d) = geom::project(&r.line, p);
            (d <= 0.6 * m).then_some((i, s, d))
        }).min_by(|a, b| a.2.total_cmp(&b.2)) else { continue };
        let r = &net.roads[i];
        let Some((centre, along)) = geom::at(&r.line, s) else { continue };
        if let Some(fan) = roads.toll_fans.iter().find(|fan| fan.booth == f.id) {
            banks.push(Bank { centre: fan.centre, along: fan.along, half: fan.pitch * f64::from(fan.channels) / 2., lanes: fan.channels });
        } else {
            banks.push(Bank { centre, along, half: r.toll_width(s, roads.toll_tapers.get(&i)) / 2., lanes: if r.class == "service" { 1 } else { r.lanes } });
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
        let slab = light_slab(inputs, &here, m);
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
            Shape::union([plan].into_iter().chain(slab.iter().cloned()))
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
        let surface = apron.minus(&Shape::union(keep));
        if let Some(slab) = slab {
            if mapped.is_none() {
                for fan in roads.toll_fans.iter_mut().filter(|f| f.register.is_some() && roof.contains(f.centre)) {
                    if let Some(&through) = roads.toll_centres.get(&fan.booth) {
                        super::register::extend(inputs, net, fan, through, &slab);
                    }
                }
            }
            roads.toll_slabs = roads.toll_slabs.or(&surface.and(&slab.into()));
        }
        out.extend(surface.0);
    }
    out
}
