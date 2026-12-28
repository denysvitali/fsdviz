//! Street lamps: the mapped ones, and inferred ones where a lit or built-up
//! street has none on the map. On masts at the kerb, on walls, on wires between
//! houses, or as lanterns.
use crate::index::{chance, hash, stations, yaw, Points};
use crate::land::path;
use crate::street::is_street;
use crate::tags::{direction, hidden, length, one_of};
use crate::wires::{between_walls, hanger};
use crate::{prop, Site, CLEAR};
use map_core::geom::{at, project};
use map_core::{Evidence, Feature, Geometry, Model, Prop, Wire, P};

/// Who maps a street's lamps maps those around, metres.
const MAPPED: f64 = 50.;
/// One that lights something else, such as a park, only this near.
const OTHER: f64 = 18.;

pub fn build(site: &Site, out: &mut Vec<Prop>) -> Vec<Wire> {
    let mut wires = vec![];
    let (mut mapped, mut serving) = (Points::default(), Points::default());
    for f in &site.inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.is("highway", "street_lamp") || hidden(f) { continue; }
        mapped.push(p, 0);
        if site.lines.nearest(p, 20.).is_some_and(|(_, i, d)| { let r = site.road(i); is_street(r) && r.class != "service" && d < r.width / 2. + 5. }) { serving.push(p, 0); }
        let hung = |values: &[&str]| one_of(f, "support", values) || one_of(f, "lamp_mount", values);
        if hung(&["ceiling"]) { continue; }
        if hung(&["wall", "wall_mounted"]) {
            if let Some((q, d)) = beside_wall(site, p, 3.) { out.push(prop(Model::LampWall, q, yaw(d), [length(f, "height").unwrap_or(5.).clamp(2.5, 12.), 1.1], f.evidence)); }
            continue;
        }
        if hung(&["suspended", "catenary", "wire"]) {
            let height = length(f, "height").unwrap_or(7.5).clamp(5.5, 14.);
            let along = site.lines.nearest(p, 25.).and_then(|(q, i, _)| Some(at(&site.road(i).line, project(&site.road(i).line, q).0)?.1));
            let Some(along) = along.filter(|_| !site.built(p, 0., height)) else { continue };
            wires.extend(between_walls(site, p, along, 22.).map(|ends| hanger(ends, p, height)));
            out.push(prop(Model::LampSuspended, p, yaw(along), [height, 0.7], f.evidence));
            continue;
        }
        let Some(q) = site.beside(p, CLEAR, 2.5) else { continue };
        let near = site.lines.nearest(q, 25.);
        let usual = near.map_or(4.5, |(_, i, _)| mast(&site.road(i).class));
        let height = length(f, "height").filter(|h| (2.0..30.).contains(h)).unwrap_or(usual);
        if !site.free(q, CLEAR - 0.01, 0.2, height) { continue; }
        let d = f.tag("light:direction").or_else(|| f.tag("direction")).and_then(direction)
            .or_else(|| near.and_then(|n| (n.0 - q).try_normalize()).map(yaw)).unwrap_or(0.);
        let lantern = height < 4.7 && near.is_none_or(|n| n.2 > 9.);
        out.push(if lantern { prop(Model::Lantern, q, d, [height, 0.48], f.evidence) } else { prop(Model::Lamp, q, d, [height, height * 0.2], f.evidence) });
    }
    let mut placed = Points::default();
    for p in out.iter() { placed.push(p.at, 0); }
    // Along whole ways, not roads: where those are cut may depend on ways that
    // only one of two units knows.
    for f in &site.inputs.features {
        let (Geometry::Line(nodes), Some(class)) = (&f.geometry, f.tag("highway")) else { continue };
        if hidden(f) { continue; }
        let class = class.trim_end_matches("_link");
        let lit = f.tag("lit");
        if class == "pedestrian" && lit != Some("no") || lit == Some("yes") && path(f).is_some() {
            on_foot(site, f, &mapped, &mut placed, out, &mut wires);
            continue;
        }
        let street = matches!(class, "primary" | "secondary" | "tertiary" | "unclassified" | "residential" | "living_street");
        if lit == Some("no") || !street && (lit.is_none() || matches!(class, "service" | "footway" | "path" | "cycleway" | "steps")) { continue; }
        let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
        let height = mast(class);
        let coin = chance(hash(f.id.0, 40), 0) < 0.5;
        let mut along_it = stations(&site.inputs.frame, &line, height * 4.2);
        // At junctions streets are cut into pieces shorter than that.
        if along_it.is_empty() { along_it.push(map_core::geom::length(&line) / 2.); }
        let real = |p: P| serving.any(p, MAPPED) || mapped.any(p, OTHER);
        for (i, s) in along_it.into_iter().enumerate() {
            // Between houses they hang above the middle.
            let above = at(&line, s).and_then(|(p, along)| {
                let (_, i_road, _) = site.lines.nearest_of(p, 1., |r| site.road(r).id == f.id)?;
                let road = site.road(i_road);
                if !is_street(road) || road.unpaved || road.width > 11. || lit.is_none() && road.speed > 60 { return None; }
                Some((p, along, between_walls(site, p, along, 11.).filter(|e| e.iter().all(|w| w.1 > 7.))?))
            });
            if let Some((p, along, ends)) = above {
                if real(p) || placed.any(p, 16.) { continue; }
                placed.push(p, 0);
                wires.push(hanger(ends, p, 7.));
                out.push(prop(Model::LampSuspended, p, yaw(along), [7., 0.7], Evidence::Inferred));
                continue;
            }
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
                // On the other one where the first has no room for a mast.
                [left, !left].into_iter().find_map(|left| {
                    let q = site.beside(p + along.perp() * if left { 1. } else { -1. } * (road.width / 2. + CLEAR + 0.1), CLEAR, 1.2)?;
                    site.free(q, CLEAR - 0.01, 0.3, height).then(|| (q, (p - q).normalize_or_zero()))
                })
            });
            let Some((q, d)) = found else { continue };
            let urban = lit.is_some() || site.solids.nearest(q, 35.).is_some();
            if !urban || real(q) || placed.any(q, height * 2.2) { continue; }
            placed.push(q, 0);
            out.push(prop(Model::Lamp, q, yaw(d), [height, height * 0.2], Evidence::Inferred));
        }
    }
    wires
}

/// The foot of the nearest wall, and the way out of it.
fn beside_wall(site: &Site, p: P, reach: f64) -> Option<(P, P)> {
    let (q, i, _) = site.solids.nearest(p, reach)?;
    if site.buildings[i as usize].min_height > 2. || site.buildings[i as usize].height < 5. { return None; }
    let out = (if site.solids.containing(p).contains(&i) { q - p } else { p - q }).try_normalize()?;
    Some((q + out * 0.05, out))
}

/// Lamps of alleys and lit paths: on a wire between the houses, on a wall, or
/// lanterns.
fn on_foot(site: &Site, f: &Feature, mapped: &Points, placed: &mut Points, out: &mut Vec<Prop>, wires: &mut Vec<Wire>) {
    let Geometry::Line(nodes) = &f.geometry else { return };
    let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
    let coin = if chance(hash(f.id.0, 41), 0) < 0.5 { 1. } else { -1. };
    let half = path(f).map_or(2., |p| p.1 / 2.);
    let evidence = if f.is("lit", "yes") { Evidence::Inferred } else { Evidence::Procedural };
    for s in stations(&site.inputs.frame, &line, 23.) {
        let Some((p, along)) = at(&line, s) else { continue };
        if mapped.any(p, 40.) || placed.any(p, 15.) || site.lines.nearest(p, 9.).is_some() || site.built(p, 0., 5.) || site.wet.contains(p) { continue; }
        if let Some(ends) = between_walls(site, p, along, 7.) {
            wires.push(hanger(ends, p, 6.));
            out.push(prop(Model::LampSuspended, p, yaw(along), [6., 0.7], evidence));
        } else if let Some((q, d)) = beside_wall(site, p, 4.) {
            out.push(prop(Model::LampWall, q, yaw(d), [4.6, 1.1], evidence));
        } else {
            let Some(q) = [coin, -coin].iter().map(|side| p + along.perp() * *side * (half + 0.4)).find(|&q| site.free(q, CLEAR, 0.3, 4.2)) else { continue };
            out.push(prop(Model::Lantern, q, yaw(along), [4.2, 0.48], evidence));
        }
        placed.push(p, 0);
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
