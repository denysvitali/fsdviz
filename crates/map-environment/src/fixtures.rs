//! The small things of a street: mapped ones, and what every street has.
use crate::crowd::Crowd;
use crate::index::{between, chance, hash, panels, stations, yaw, Points, Segments};
use crate::street::{is_street, right};
use crate::tags::{direction, hidden, length, one_of, yes};
use crate::{prop, Site, CLEAR};
use map_core::geom::{at, project};
use map_core::{Evidence, Feature, Geometry, Id, Model, Prop, Road, P};

/// Its model with height and width, and how far its middle is from a kerb.
fn kind(site: &Site, f: &Feature, p: P) -> Option<(Model, [f64; 2], f64)> {
    Some(match (f.tag("amenity"), f.tag("man_made")) {
        (Some("waste_basket"), _) => (Model::WasteBasket, [1., 0.48], CLEAR),
        (Some("post_box"), _) => (Model::PostBox, [1.35, 0.54], CLEAR),
        (Some("fountain"), _) => (Model::Fountain, if yes(f, "drinking_water") { [1.6, 2.] } else { [1.9, 3.4] }, 2.2),
        (Some("drinking_water" | "watering_place"), _) | (_, Some("water_tap")) => (Model::DrinkingFountain, [1.25, 0.8], 0.8),
        (Some("vending_machine"), _) if f.tag("vending").is_some_and(|v| v.contains("tickets")) => (Model::ParkingMeter, [1.6, 0.34], CLEAR),
        (_, Some("street_cabinet")) => (Model::StreetCabinet, [length(f, "height").unwrap_or(1.25).clamp(0.6, 2.2), length(f, "width").unwrap_or(1.1).clamp(0.5, 3.)], 0.7),
        _ if f.is("advertising", "column") => (Model::AdvertisingColumn, [3.6, 1.35], 0.9),
        _ if f.is("highway", "bus_stop") && !yes(f, "shelter") => (Model::BusStop, [2.9, 0.6], CLEAR),
        // Most are the ground floor of a building.
        _ if (f.is("shop", "kiosk") || f.is("amenity", "kiosk")) && !site.built(p, 1.5, 2.6) => (Model::Kiosk, [2.6, 3.2], 2.),
        _ => return None,
    })
}

pub fn mapped(site: &Site, crowd: &mut Crowd) {
    for f in &site.inputs.features {
        if hidden(f) { continue; }
        let p = match &f.geometry {
            Geometry::Point(p) => *p,
            // Larger basins are water with a rim.
            Geometry::Area(a) if f.is("amenity", "fountain") && a.area() <= 6. => a.centroid(),
            Geometry::Line(nodes) if f.is("barrier", "chain") => {
                let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
                for [a, b] in panels(&site.inputs.frame, &line, false, 2.) {
                    let (m, u) = ((a + b) / 2., (b - a).normalize_or_zero());
                    if site.free(a, CLEAR, 0.05, 0.9) && site.free(b, CLEAR, 0.05, 0.9) { crowd.add(prop(Model::Chain, m, yaw(u.perp()), [0.84, a.distance(b)], f.evidence)); }
                }
                continue;
            }
            _ => continue,
        };
        if p.abs().max_element() > site.half + 20. { continue; }
        let Some((model, size, gap)) = kind(site, f, p) else { continue };
        let radius = if model == Model::Fountain || model == Model::Kiosk { size[1] / 2. } else { 0.25 };
        // Mapped onto the wall it hangs on, or a little inside.
        let p = site.solids.nearest(p, 0.6 + radius).filter(|_| site.built(p, radius, size[0])).map_or(p, |(q, i, _)| {
            let inside = site.solids.containing(p).contains(&i);
            q + (if inside { q - p } else { p - q }).normalize_or_zero() * (radius + 0.05)
        });
        let Some(q) = site.beside(p, gap, 3.5).filter(|&q| site.free(q, gap - 0.01, radius, size[0])) else { continue };
        let known = f.tag("direction").and_then(direction);
        let face = known.unwrap_or_else(|| match site.lines.nearest(q, 40.) {
            // A stop's sign looks at those who come.
            Some((e, i, _)) if model == Model::BusStop => {
                let line = &site.road(i).line;
                let along = at(line, project(line, e).0).map_or(P::Y, |a| a.1);
                yaw(if right(along).dot(q - e) > 0. { -along } else { along })
            }
            Some((e, ..)) => yaw((e - q).normalize_or(P::Y)),
            None => 0.,
        });
        crowd.try_add(prop(model, q, face, size, f.evidence));
    }
}

fn seed(site: &Site, purpose: &str, p: P) -> u64 {
    let (lat, lon) = site.inputs.frame.unproject(p);
    Id::derived(purpose, lat, lon).0
}

/// Bicycles at about half of the hoops.
pub fn bicycles(site: &Site, crowd: &mut Crowd) {
    let racks: Vec<Prop> = crowd.all.iter().filter(|p| p.model == Model::BicycleRack).cloned().collect();
    for r in racks {
        let (d, u) = (P::new(r.yaw.sin(), r.yaw.cos()), P::new(r.yaw.cos(), -r.yaw.sin()));
        for i in 0..5 {
            let q = r.at + u * (r.width * 0.94 * (f64::from(i) / 4. - 0.5) + 0.11);
            let seed = hash(seed(site, "bicycle", r.at), i as u64);
            if chance(seed, 0) > 0.55 || r.width < 1.6 && i % 2 == 1 || !site.free(q, CLEAR, 0.2, 1.) { continue; }
            let turn = if chance(seed, 1) < 0.7 { 0. } else { std::f64::consts::PI } + between(seed, 2, -0.09, 0.09);
            crowd.all.push(prop(Model::Bicycle, q + d * between(seed, 3, -0.1, 0.1), (r.yaw + turn).rem_euclid(std::f64::consts::TAU), [1., 1.7], Evidence::Procedural));
        }
    }
}

/// Grates or cobbles around trunks in paving. A street has one kind.
pub fn pits(site: &Site, strips: &Segments, crowd: &mut Crowd) {
    let mut taken = Points::default();
    let trees: Vec<P> = crowd.all.iter().filter(|p| matches!(p.model, Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm)).map(|p| p.at).collect();
    for p in trees {
        if site.asphalt.contains(p) || !site.walks.contains(p) && !strips.contains(p) && site.land.at(p) != Some(map_core::Material::Paving) { continue; }
        let room = [&site.asphalt, &site.solids, &site.wet].iter().filter_map(|s| s.nearest(p, 1.)).map(|n| n.2).fold(1., f64::min);
        let size = if room >= 0.95 { 1.7 } else { 1.05 };
        if taken.any(p, size) { continue; }
        taken.push(p, 0);
        let near = site.lines.nearest(p, 40.);
        let street = near.map_or(0, |(_, i, _)| { let r = site.road(i); if r.name.is_empty() { r.id.0 } else { r.name.bytes().fold(7, |h, b| hash(h, b.into())) } });
        let (model, d) = if hash(street, 60).is_multiple_of(2) { (Model::TreePit, None) } else { (Model::TreeGrate, near) };
        crowd.all.push(prop(model, p, d.map_or(0., |(q, ..)| yaw((q - p).normalize_or(P::Y))), [0.025, size], Evidence::Procedural));
    }
}

/// The stretch of a mapped way that is a street here, at a station: where it
/// runs, the way's direction and the road.
fn on_way<'a>(site: &'a Site, f: &Feature, line: &[P], s: f64) -> Option<(P, P, &'a Road)> {
    let (p, along) = at(line, s)?;
    let (_, i, _) = site.lines.nearest_of(p, 6., |r| site.road(r).id == f.id)?;
    let road = site.road(i);
    (is_street(road) && !road.unpaved && !matches!(road.class.as_str(), "motorway" | "trunk" | "motorway_link" | "trunk_link")).then_some((p, along, road))
}

/// Drains along the kerbs, covers in the lanes, and posts between a street
/// and a square.
pub fn streets(site: &Site, crowd: &mut Crowd) {
    let mut squares = Segments::new(&site.inputs.frame);
    for (i, f) in site.inputs.features.iter().enumerate() {
        if let Geometry::Area(a) = &f.geometry {
            if (f.is("highway", "pedestrian") || f.is("place", "square")) && !hidden(f) { squares.area(&a.rings, i as u32); }
        }
    }
    let mut trams = Segments::new(&site.inputs.frame);
    for f in site.inputs.features.iter().filter(|f| f.is("railway", "tram")) {
        if let Geometry::Line(nodes) = &f.geometry { trams.line(&nodes.iter().map(|n| n.1).collect::<Vec<_>>(), 0); }
    }
    let mut posts = Points::default();
    for f in &site.inputs.features {
        if one_of(f, "barrier", &["bollard", "gate", "lift_gate", "chain", "block", "planter"]) {
            if let Geometry::Point(p) = f.geometry { posts.push(p, 0); }
        }
    }
    let mut flush = Points::default();
    for f in &site.inputs.features {
        let (Geometry::Line(nodes), Some(class)) = (&f.geometry, f.tag("highway")) else { continue };
        let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
        if line.iter().all(|p| p.abs().max_element() > site.half + 40.) && line.len() < 3 { continue; }
        if class == "pedestrian" {
            gates(site, f, &line, &posts, crowd);
            continue;
        }
        let inner = |p: P, by: f64| site.asphalt.contains(p) && site.asphalt.nearest(p, by).is_none() && !site.keep.within(p, 0.3);
        for (k, s) in stations(&site.inputs.frame, &line, 27.).into_iter().enumerate() {
            let Some((p, along, road)) = on_way(site, f, &line, s) else { continue };
            for side in [1., -1.] {
                let Some((kerb, _, d)) = site.asphalt.nearest(p + along.perp() * side * road.width / 2., 2.5) else { continue };
                let q = kerb - along.perp() * side * 0.27;
                if d > 2.5 || (kerb - p).dot(along).abs() > 0.5 || !site.walks.within(kerb + along.perp() * side * 0.3, 0.3) || !inner(q, 0.2) || flush.any(q, 6.) { continue; }
                flush.push(q, 0);
                crowd.all.push(prop(Model::Drain, q, yaw(along.perp() * side), [0.008, 0.5], Evidence::Procedural));
            }
            let seed = hash(f.id.0, 200 + k as u64);
            if chance(seed, 0) > 0.7 { continue; }
            let Some((p, along, road)) = on_way(site, f, &line, s + between(seed, 1, 4., 13.)) else { continue };
            let q = p + along.perp() * between(seed, 2, -0.32, 0.32) * road.width;
            if inner(q, 0.7) && !flush.any(q, 6.) {
                flush.push(q, 0);
                crowd.all.push(prop(Model::Manhole, q, 0., [0.008, 0.76], Evidence::Procedural));
            }
        }
        for s in stations(&site.inputs.frame, &line, 3.) {
            let Some((p, along, road)) = on_way(site, f, &line, s) else { continue };
            if road.speed > 50 || road.left.parking + road.right.parking > 0. || trams.nearest(p, 12.).is_some() { continue; }
            for side in [1., -1.] {
                let out = along.perp() * side;
                let Some(q) = site.beside(p + out * (road.width / 2. + CLEAR + 0.05), CLEAR, 1.) else { continue };
                // Deep enough to be a square, not the way along it.
                if ![0.5, 5.].iter().all(|&d| squares.contains(q + out * d)) || posts.any(q, 12.) || !site.free(q, CLEAR - 0.01, 0.3, 0.9) || site.keep.within(q, 1.2) { continue; }
                crowd.try_add(prop(Model::Bollard, q, yaw(out), [0.9, 0.16], Evidence::Procedural));
            }
        }
    }
}

/// Posts across the end of a pedestrian street.
fn gates(site: &Site, f: &Feature, line: &[P], known: &Points, crowd: &mut Crowd) {
    if one_of(f, "motor_vehicle", &["yes", "designated", "permissive"]) || yes(f, "bridge") || yes(f, "tunnel") { return; }
    let back: Vec<P> = line.iter().rev().copied().collect();
    for line in [line, &back] {
        if !site.asphalt.contains(line[0]) || !site.lines.nearest(line[0], 1.).is_some_and(|n| is_street(site.road(n.1))) { continue; }
        let Some((p, along)) = (1..=36).filter_map(|i| at(line, f64::from(i) * 0.4)).find(|a| !site.asphalt.within(a.0, 1.1)) else { continue };
        if known.any(p, 14.) { continue; }
        for side in [1., -1.] {
            for k in 0..4 {
                if k == 0 && side < 0. { continue; }
                let q = p + along.perp() * side * 1.6 * f64::from(k);
                if !site.paved(q) || !site.free(q, 0.9, 0.35, 0.9) { break; }
                crowd.try_add(prop(Model::Bollard, q, yaw(-along), [0.9, 0.16], Evidence::Procedural));
            }
        }
    }
}
