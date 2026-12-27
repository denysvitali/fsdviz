//! Lamps, signs, benches and whatever else stands beside a road, and barriers.
use crate::index::{chance, hash, scale, stations, yaw, Points};
use crate::tags::{direction, hidden, length, one_of, yes};
use crate::{prop, Site, CLEAR};
use map_core::geom::{at, project, simplify, slice};
use map_core::{Barrier, Evidence, Feature, Geometry, Material, Model, Prop, Road, Structure, P};

pub fn props(site: &Site) -> Vec<Prop> {
    let mut out = vec![];
    signals(site, &mut out);
    crossing_signs(site, &mut out);
    furniture(site, &mut out);
    lamps(site, &mut out);
    out.retain(|p| site.owns(p.at));
    out
}

/// Clockwise from the direction of travel.
fn right(d: P) -> P {
    -d.perp()
}

/// A post for drivers who go `sign` (1 or -1) along the road, on their right
/// before a station. Moves back until there is room.
fn post(site: &Site, road: &Road, station: f64, sign: f64, height: f64) -> Option<(P, P)> {
    (0..6).find_map(|i| {
        let s = station - sign * f64::from(i);
        if s < 0. || s > map_core::geom::length(&road.line) { return None; }
        let (p, along) = at(&road.line, s)?;
        let d = along * sign;
        let q = site.beside(p + right(d) * (road.width / 2. + CLEAR + 0.1), CLEAR, 1.6)?;
        site.free(q, CLEAR - 0.01, 0.25, height).then_some((q, d))
    })
}

fn directions(road: &Road) -> &'static [f64] {
    if road.oneway { &[1.] } else { &[1., -1.] }
}

fn is_street(road: &Road) -> bool {
    road.structure == Structure::Ground && !matches!(road.class.as_str(), "footway" | "path" | "cycleway" | "steps" | "track" | "pedestrian" | "bridleway" | "corridor")
}

/// Where people cross, sorted so that what gives way to what is the same in
/// every unit.
fn crossings<'a>(site: &'a Site) -> Vec<(&'a map_core::Site, &'a Road)> {
    let mut all: Vec<_> = site.roads.sites.iter().filter_map(|s| Some((s, site.roads.roads.get(s.road)?))).filter(|s| is_street(s.1)).collect();
    all.sort_by_key(|s| s.0.id);
    all
}

fn signals(site: &Site, out: &mut Vec<Prop>) {
    let mut placed: Vec<P> = vec![];
    let mut seen = Points::default();
    let mut add = |found: Option<(P, P)>| {
        let Some((p, d)) = found else { return };
        if seen.within(p, 12.).any(|(_, i)| placed[i as usize].dot(d) > 0.6) { return; }
        seen.push(p, placed.len() as u32);
        placed.push(d);
        out.push(prop(Model::TrafficLight, p, yaw(-d), [3.4, 0.4], Evidence::Inferred));
    };
    for (s, road) in crossings(site).into_iter().filter(|s| s.0.signals) {
        for &sign in directions(road) { add(post(site, road, s.station - sign * 3., sign, 3.4)); }
    }
    for f in &site.inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.is("highway", "traffic_signals") { continue; }
        // Each road once, whichever of its segments is nearest.
        let mut near: Vec<u32> = site.lines.around([p - 1., p + 1.]);
        near.retain(|&i| is_street(site.road(i)) && project(&site.road(i).line, p).1 < 0.6);
        near.sort_by_key(|&i| (site.road(i).id, site.road(i).from, site.road(i).to));
        let junction = near.len() > 2;
        for i in near {
            let road = site.road(i);
            let (station, _) = project(&road.line, p);
            let total = map_core::geom::length(&road.line);
            for &sign in directions(road) {
                let before = if sign > 0. { station } else { total - station };
                // At a junction only those who drive towards it.
                if before < 1. { continue; }
                let meant = match f.tag("traffic_signals:direction").or_else(|| f.tag("direction")) {
                    _ if junction || road.oneway || f.is("crossing", "traffic_signals") => true,
                    Some("forward") => sign > 0.,
                    Some("backward") => sign < 0.,
                    // On the way to the nearer junction.
                    _ => total - before <= before,
                };
                if meant { add(post(site, road, station - sign * if junction { 5. } else { 1. }, sign, 3.4)); }
            }
        }
    }
}

fn crossing_signs(site: &Site, out: &mut Vec<Prop>) {
    for (s, road) in crossings(site).into_iter().filter(|s| s.0.zebra && !s.0.signals) {
        for &sign in directions(road) {
            if let Some((p, d)) = post(site, road, s.station - sign * 3., sign, 2.6) {
                out.push(prop(Model::SignCrossing, p, yaw(-d), [2.6, 0.6], Evidence::Inferred));
            }
        }
    }
}

/// A point feature, or the middle of an area.
fn place(f: &Feature) -> Option<P> {
    match &f.geometry {
        Geometry::Point(p) => Some(*p),
        Geometry::Area(a) => Some(a.centroid()),
        Geometry::Line(_) => None,
    }
}

/// Whether a wide thing that looks along `d` fits between its ends.
fn fits(site: &Site, p: P, d: P, width: f64, depth: f64, height: f64) -> bool {
    [-0.5, 0., 0.5].iter().all(|t| site.free(p + d.perp() * width * *t, CLEAR.max(depth / 2. + 0.2), depth / 2., height))
}

fn furniture(site: &Site, out: &mut Vec<Prop>) {
    let mut shelters = Points::default();
    let features = &site.inputs.features;
    // Mapped shelters first: a stop next to one means the same.
    let shelter = |f: &Feature| f.is("amenity", "shelter") && f.is("shelter_type", "public_transport") && f.tag("building").is_none();
    let stop = |f: &Feature| yes(f, "shelter") && (f.is("highway", "bus_stop") || f.is("public_transport", "platform"));
    for f in features.iter().filter(|f| shelter(f)).chain(features.iter().filter(|f| stop(f))) {
        let Some(p) = place(f).filter(|_| !hidden(f)) else { continue };
        if shelters.any(p, 14.) { continue; }
        let Some(q) = site.beside(p, 1.6, 3.5) else { continue };
        let d = f.tag("direction").and_then(direction).map(|a| P::new(a.sin(), a.cos())).or_else(|| site.to_road(q, 25.));
        let Some(d) = d.filter(|&d| fits(site, q, d, 3.2, 1.4, 2.5)) else { continue };
        shelters.push(p, 0);
        out.push(prop(Model::BusShelter, q, yaw(d), [2.5, 3.2], f.evidence));
    }
    for f in features {
        if hidden(f) { continue; }
        if f.is("amenity", "bicycle_parking") && !one_of(f, "bicycle_parking", &["building", "shed", "lockers", "multi-storey", "underground"]) {
            racks(site, f, out);
            continue;
        }
        if f.is("barrier", "bollard") {
            if let Geometry::Line(nodes) = &f.geometry {
                let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
                for s in stations(&site.inputs.frame, &line, 1.8) {
                    if let Some((p, d)) = at(&line, s).filter(|a| site.free(a.0, CLEAR, 0.1, 0.9)) {
                        out.push(prop(Model::Bollard, p, yaw(d.perp()), [0.9, 0.16], Evidence::Inferred));
                    }
                }
                continue;
            }
        }
        let Geometry::Point(p) = f.geometry else { continue };
        let known = f.tag("direction").and_then(direction).map(|a| P::new(a.sin(), a.cos()));
        if f.is("barrier", "bollard") {
            if let Some(q) = site.beside(p, CLEAR, 0.8).filter(|&q| site.free(q, CLEAR - 0.01, 0.1, 0.9)) {
                out.push(prop(Model::Bollard, q, 0., [length(f, "height").unwrap_or(0.9).min(1.5), 0.16], f.evidence));
            }
        } else if f.is("amenity", "bench") {
            // Towards the water if there is any to look at, else the path.
            let view = || site.wet.nearest(p, 25.).filter(|w| w.2 > 0.5).and_then(|w| (w.0 - p).try_normalize());
            let d = known.or_else(view).or_else(|| site.to_road(p, 60.)).unwrap_or(P::Y);
            let q = site.beside(p, 0.9, 1.5).filter(|&q| fits(site, q, d, 1.7, 0.6, 0.9));
            if let Some(q) = q { out.push(prop(Model::Bench, q, yaw(d), [0.85, 1.7], f.evidence)); }
        }
    }
}

/// Stands in rows along the longer side of a mapped area, or one at a point.
fn racks(site: &Site, f: &Feature, out: &mut Vec<Prop>) {
    let capacity = f.tag("capacity").and_then(|c| c.parse::<f64>().ok()).filter(|c| (1.0..500.).contains(c));
    let mut add = |p: P, d: P, width: f64, evidence| {
        if fits(site, p, d, width, 1., 1.) { out.push(prop(Model::BicycleRack, p, yaw(d), [0.85, width], evidence)); }
    };
    match &f.geometry {
        Geometry::Point(p) => {
            let width = (capacity.unwrap_or(8.) * 0.4).clamp(1., 6.);
            if let Some(q) = site.beside(*p, 1.2, 1.5) { add(q, site.to_road(q, 40.).unwrap_or(P::Y), width, f.evidence); }
        }
        Geometry::Area(a) if a.area() > 2. && a.area() < 600. => {
            let ring = &a.rings[0];
            let edge = |i: usize| ring[(i + 1) % ring.len()] - ring[i];
            let Some(along) = (0..ring.len()).map(edge).max_by(|a, b| a.length().total_cmp(&b.length())).and_then(P::try_normalize) else { return };
            let turned: Vec<P> = ring.iter().map(|p| P::new((p - ring[0]).dot(along), (p - ring[0]).dot(along.perp()))).collect();
            let [lo, hi] = map_core::geom::bounds(&turned);
            let size = hi - lo;
            if size.x < 1.2 { return; }
            let columns = (size.x / 3.).floor().clamp(1., 30.);
            let rows = (size.y / 3.4).floor().clamp(1., 6.);
            let width = (size.x / columns - 0.4).min(2.8);
            for r in 0..rows as u32 {
                for c in 0..columns as u32 {
                    let q = lo + size * P::new((f64::from(c) + 0.5) / columns, (f64::from(r) + 0.5) / rows);
                    let p = ring[0] + along * q.x + along.perp() * q.y;
                    if a.contains(p) { add(p, along.perp(), width, Evidence::Inferred); }
                }
            }
        }
        _ => {}
    }
}

fn lamps(site: &Site, out: &mut Vec<Prop>) {
    let mut mapped = Points::default();
    for f in &site.inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.is("highway", "street_lamp") || hidden(f) { continue; }
        mapped.push(p, 0);
        if one_of(f, "support", &["wall", "wall_mounted", "ceiling", "suspended", "catenary"]) || one_of(f, "lamp_mount", &["wall", "wall_mounted", "ceiling", "suspended"]) { continue; }
        let Some(q) = site.beside(p, CLEAR, 2.5) else { continue };
        let near = site.lines.nearest(q, 25.);
        let usual = near.map_or(4.5, |(_, i, _)| mast(&site.road(i).class));
        let height = length(f, "height").filter(|h| (2.0..30.).contains(h)).unwrap_or(usual);
        if !site.free(q, CLEAR - 0.01, 0.2, height) { continue; }
        let d = f.tag("light:direction").or_else(|| f.tag("direction")).and_then(direction)
            .or_else(|| near.and_then(|n| (n.0 - q).try_normalize()).map(yaw)).unwrap_or(0.);
        out.push(prop(Model::Lamp, q, d, [height, height * 0.2], f.evidence));
    }
    let mut placed = Points::default();
    for p in out.iter() { placed.push(p.at, 0); }
    // Along whole ways, not roads: where those are cut may depend on ways that
    // only one of two units knows.
    for f in &site.inputs.features {
        let (Geometry::Line(nodes), Some(class)) = (&f.geometry, f.tag("highway")) else { continue };
        let lit = f.tag("lit");
        let street = matches!(class, "primary" | "secondary" | "tertiary" | "unclassified" | "residential" | "living_street");
        if lit == Some("no") || !street && (lit.is_none() || matches!(class, "service" | "footway" | "path" | "cycleway" | "steps")) { continue; }
        let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
        let height = mast(class);
        let coin = chance(hash(f.id.0, 40), 0) < 0.5;
        for (i, s) in stations(&site.inputs.frame, &line, height * 4.2).into_iter().enumerate() {
            let found = [0., 2.5, -2.5, 5., -5.].into_iter().find_map(|shift| {
                let (p, along) = at(&line, s + shift)?;
                let (p, i_road, _) = site.lines.nearest_of(p, 6., |r| site.road(r).id == f.id)?;
                let road = site.road(i_road);
                if !is_street(road) || road.unpaved || lit.is_none() && road.speed > 60 { return None; }
                // Sides as the way runs, which a one-way road may not.
                let turned = at(&road.line, project(&road.line, p).0)?.1.dot(along) < 0.;
                let (left, right) = if turned { (road.right, road.left) } else { (road.left, road.right) };
                let left = match (left.sidewalk > 0., right.sidewalk > 0.) { (true, false) => true, (false, true) => false, _ => coin };
                // Wide roads have them on both sides in turn.
                let left = left != (road.width > 11. && i % 2 == 1);
                let q = site.beside(p + along.perp() * if left { 1. } else { -1. } * (road.width / 2. + CLEAR + 0.1), CLEAR, 1.2)?;
                site.free(q, CLEAR - 0.01, 0.3, height).then(|| (q, (p - q).normalize_or_zero()))
            });
            let Some((q, d)) = found else { continue };
            let urban = lit.is_some() || site.solids.nearest(q, 35.).is_some();
            if !urban || mapped.any(q, 60.) || placed.any(q, height * 2.2) { continue; }
            placed.push(q, 0);
            out.push(prop(Model::Lamp, q, yaw(d), [height, height * 0.2], Evidence::Procedural));
        }
    }
}

/// The usual height of a road's lamps.
fn mast(class: &str) -> f64 {
    match class {
        "motorway" | "trunk" => 11.,
        "primary" | "secondary" => 9.,
        "tertiary" | "unclassified" => 7.5,
        "footway" | "path" | "pedestrian" | "cycleway" | "steps" | "living_street" => 4.5,
        _ => 6.,
    }
}

/// Material, height and thickness.
fn barrier(f: &Feature) -> Option<(Material, f64, f64)> {
    let (material, height, thickness) = match f.tag("barrier")? {
        "hedge" => (Material::Woodland, 1.4, 0.8),
        "fence" if one_of(f, "fence_type", &["wood", "split_rail", "pole"]) => (Material::Wall, 1.2, 0.06),
        "fence" if one_of(f, "fence_type", &["railing", "handrail"]) => (Material::Metal, 1., 0.05),
        "fence" => (Material::Metal, 1.4, 0.04),
        "wall" if one_of(f, "wall", &["noise_barrier"]) => (Material::Concrete, 3., 0.2),
        "wall" => (Material::Wall, 1.5, 0.25),
        "retaining_wall" => (Material::Concrete, 1., 0.35),
        "city_wall" => (Material::Wall, 6., 1.4),
        "guard_rail" => (Material::Metal, 0.75, 0.12),
        "jersey_barrier" => (Material::Concrete, 0.85, 0.45),
        "handrail" | "railing" => (Material::Metal, 1., 0.05),
        _ => return None,
    };
    Some((material, length(f, "height").unwrap_or(height).clamp(0.3, 14.), length(f, "width").unwrap_or(thickness).clamp(0.04, 3.)))
}

pub fn barriers(site: &Site) -> Vec<Barrier> {
    let mut out = vec![];
    for f in &site.inputs.features {
        if hidden(f) || yes(f, "bridge") || yes(f, "tunnel") { continue; }
        let Some((material, height, thickness)) = barrier(f) else { continue };
        let lines: Vec<Vec<P>> = match &f.geometry {
            Geometry::Line(nodes) => vec![nodes.iter().map(|n| n.1).collect()],
            Geometry::Area(a) => a.rings.iter().map(|r| r.iter().chain(r.first()).copied().collect()).collect(),
            Geometry::Point(_) => continue,
        };
        for line in lines {
            // About a metre each, from the line's own start.
            let total = map_core::geom::length(&line);
            let n = (total * scale(&site.inputs.frame, line[0])).ceil().max(1.);
            let ok = |i: u32| {
                let Some((p, _)) = at(&line, (f64::from(i) + 0.5) / n * total) else { return false };
                p.abs().max_element() < site.half + 5. && !site.asphalt.within(p, thickness / 2. + 0.2) && !site.keep.within(p, 0.1)
                    && !site.wet.contains(p) && !site.built(p, 0., height)
            };
            let mut start = None;
            for i in 0..=n as u32 {
                let free = i < n as u32 && ok(i);
                match (free, start) {
                    (true, None) => start = Some(i),
                    (false, Some(from)) => {
                        let part = simplify(&slice(&line, f64::from(from) / n * total, f64::from(i) / n * total), 0.04);
                        if part.len() > 1 && map_core::geom::length(&part) > 0.6 { out.push(Barrier { id: f.id, material, line: part, height, thickness }); }
                        start = None;
                    }
                    _ => {}
                }
            }
        }
    }
    out
}
