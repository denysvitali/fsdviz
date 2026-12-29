//! A canopy over multiple payment banks often spans a bus or service
//! lane as well. Their shared apron is paved, without more traffic lanes.
use crate::{graph::Network, tags};
use map_core::{geom, Geometry, Inputs, Photo, Polygon, Roads, Shape, Structure, TollFan, P};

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

/// Intersection of the edge facing the next bank with a cross section
/// of the two tapers. Their merge points need not be at the same station.
fn edge(apron: &Polygon, p: P, across: P) -> Option<f64> {
    let ring = &apron.rings[0];
    ring.iter().zip(ring.iter().cycle().skip(1)).filter_map(|(&a, &b)| {
        let x = across.perp_dot(a - p);
        let y = across.perp_dot(b - p);
        if (x < 0.) == (y < 0.) { return None; }
        Some(across.dot(a.lerp(b, x / (x - y)) - p))
    }).max_by(f64::total_cmp)
}

/// A common row of islands can feed several independently mapped roads.
/// Between them only fill the part of the taper that is visibly paved.
/// Require neutral pavement over most of the gap, with no continuous
/// two metres of grass. Allow isolated shadows and coloured lane paint.
fn paved(photo: &Photo, a: P, b: P, m: f64) -> bool {
    let n = (a.distance(b) / (0.5 * m)).ceil().max(3.) as u32;
    let (mut neutral, mut yellow, mut run) = (0, 0, 0);
    for i in 0..n {
        let Some([r, g, b]) = photo.at(a.lerp(b, (f64::from(i) + 0.5) / f64::from(n))) else { return false };
        let lo = r.min(g).min(b);
        if lo > 53. && r.max(g).max(b) - lo < 27. && g < (r + b) * 0.5 + 7. {
            neutral += 1;
            run = 0;
        } else if r > g && g > b && b > 102. && r - b < 46. && g < (r + b) * 0.5 + 8. {
            // A yellow band can cover most of a narrow gap. It still
            // needs a strip of pavement in the same cross section.
            yellow += 1;
            run = 0;
        } else {
            run += 1;
            if run >= 4 { return false; }
        }
    }
    neutral * 4 >= n && (neutral + yellow) * 3 >= 2 * n
}

/// In the middle of a yellow V there may be no bare asphalt left
/// across a narrow gap. Allow a short interruption in the pavement
/// test only over a bright painted surface with no vegetation or void.
fn yellow(photo: &Photo, a: P, b: P) -> bool {
    let n = (a.distance(b) / 0.4).ceil().max(3.) as u32;
    let mut paint = 0;
    for i in 0..n {
        let Some([r, g, b]) = photo.at(a.lerp(b, (f64::from(i) + 0.5) / f64::from(n))) else { return false; };
        if b < 102. || r < 132. || g > r + 4. || g < b - 8. || r - b > 94. { return false; }
        if r > g && r - b > 24. && g - b > 12. { paint += 1; }
    }
    paint * 4 >= n
}

/// A one-lane link can turn away before the actual payment lanes
/// separate. Extend only the inner edge, over visible pavement, up to
/// the measured median. Keep the original width at the mapped junction.
pub(super) fn median(photo: &Photo, centre: P, along: P, left: P, reach: f64, end: P) -> Option<P> {
    let [start, last] = map_core::toll_photo::median(photo, centre, along)?;
    let ahead = |p: P| (p - centre).dot(along);
    let axis = centre + along * reach;
    let stop = (ahead(end) - 6.).min(ahead(last));
    let first = reach.max(ahead(start));
    if stop - first < 3. { return None; }
    let mut tip = None;
    let mut gap = 0;
    let n = (stop - first).ceil() as u32;
    for i in 0..=n {
        let d = first + (stop - first) * f64::from(i) / f64::from(n);
        let p = axis.lerp(end, (d - reach) / (ahead(end) - reach));
        let q = start.lerp(last, (d - ahead(start)) / (ahead(last) - ahead(start)));
        let extra = (q - p).dot(left);
        if extra < 0.4 { continue; }
        if extra > 10. { break; }
        let (a, b) = (p - left * 0.5, q - left * 0.2);
        if !paved(photo, a, b, 1.) {
            // One V and its edging can span three one-metre samples.
            // Require neutral pavement again before moving the tip.
            if gap >= 3 || !yellow(photo, a, b) { break; }
            gap += 1;
            continue;
        }
        gap = 0;
        tip = Some(q);
    }
    tip.filter(|p| ahead(*p) >= reach + 3.)
}

fn joins(photo: &Photo, roof: &Polygon, fans: &[TollFan], m: f64) -> Vec<Polygon> {
    let mut rows: Vec<_> = fans.iter().filter(|f| roof.contains(f.centre)).collect();
    if rows.len() != 4 || rows.iter().any(|f| f.edges != map_core::TollEdges::Both) { return vec![]; }
    let along = rows[0].along;
    let across = along.perp();
    rows.sort_by(|a, b| across.dot(a.centre).total_cmp(&across.dot(b.centre)));
    let mut out = vec![];
    for pair in rows.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let end = |r: &TollFan, sign: f64| r.centre + across * (sign * 0.5 * r.pitch * f64::from(r.channels));
        let (x, y) = (end(a, 1.), end(b, -1.));
        if x.distance(y) > 0.3 * m || (a.pitch - b.pitch).abs() > 0.05 * m { continue; }
        for sign in [-1., 1.] {
            let mut sides = [vec![], vec![]];
            let mut missed = false;
            for d in 19..=super::apron::MERGE as u32 {
                let p = (x + y) / 2. + along * (sign * f64::from(d) * m);
                let Some(u) = edge(&a.apron, p, across) else { break };
                let Some(v) = edge(&b.apron, p, -across) else { break };
                if u + v >= 0.8 * m { continue; }
                let lo = p + across * (u - 0.5 * m);
                let hi = p - across * (v - 0.5 * m);
                if !paved(photo, lo, hi, m) {
                    if missed { break; }
                    missed = true;
                    continue;
                }
                missed = false;
                sides[0].push(lo);
                sides[1].push(hi);
            }
            if sides[0].len() < 3 { continue; }
            let mut outline = geom::simplify(&sides[0], 0.02 * m);
            outline.extend(geom::simplify(&sides[1], 0.02 * m).into_iter().rev());
            out.push(Polygon::new(vec![outline]));
        }
    }
    out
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
            let joins = inputs.photo.iter().flat_map(|photo| joins(photo, roof, &roads.toll_fans, m));
            Shape::union([plan].into_iter().chain(slab.iter().cloned()).chain(joins))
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
