//! Street lamps: the mapped ones, and inferred ones where a lit or built-up
//! street has none on the map. On masts at the kerb, on walls, on wires between
//! houses, or as lanterns. Those of a bridge stand on its deck, those of a
//! tunnel hang below its ceiling.
use crate::index::{chance, hash, stations, yaw, Points};
use crate::land::path;
use crate::street::is_street;
use crate::tags::{direction, hidden, length, one_of};
use crate::wires::{between_walls, hanger};
use crate::{prop, Site, CLEAR};
use map_core::geom::{at, project};
use map_core::{Deck, Evidence, Feature, Geometry, Model, Prop, Structure, Wire, COVER, INSIDE, P, RAISED};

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
        // On a bridge if it is at the edge of one, and not said to be lower.
        let deck = site.roads.decks.iter().find(|d| d.structure == Structure::Bridge && d.outline.contains(p) && carries_street(site, d));
        if let Some(deck) = deck.filter(|_| f.tag("layer").is_none_or(|l| l != "0" && !l.starts_with('-'))) {
            let Some((middle, along)) = at(&deck.line, project(&deck.line, p).0) else { continue };
            let side = if along.perp_dot(p - middle) > 0. { 1. } else { -1. };
            let Some((q, foot)) = parapet(site, deck, p, along.perp() * side).filter(|(q, _)| q.distance(p) < 3.) else { continue };
            let height = length(f, "height").filter(|h| (2.0..14.).contains(h)).unwrap_or(7.5);
            out.push(Prop { foot: Some(foot), ..prop(Model::Lamp, q, yaw(-along.perp() * side), [height, height * 0.2], f.evidence) });
            continue;
        }
        let Some(q) = site.beside(p, CLEAR, 2.5) else { continue };
        let near = site.lines.nearest(q, 25.);
        let usual = near.map_or(4.5, |(_, i, _)| mast(&site.road(i).class));
        let height = length(f, "height").filter(|h| (2.0..30.).contains(h)).unwrap_or(usual);
        if !site.free(q, CLEAR - 0.01, 0.2, height) || trench(site, q) { continue; }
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
            if let Some((p, along, deck)) = at(&line, s).and_then(|(p, along)| Some((p, along, deck_of(site, f, p, Structure::Bridge)?))) {
                let left = coin != (i % 2 == 1);
                let found = [left, !left].into_iter().find_map(|left| {
                    let side = along.perp() * if left { 1. } else { -1. };
                    Some((parapet(site, deck, p, side)?, side))
                });
                let Some(((q, foot), side)) = found else { continue };
                if lit.is_none() && site.solids.nearest(q, 60.).is_none() || real(q) || placed.any(q, height * 2.2) { continue; }
                placed.push(q, 0);
                out.push(Prop { foot: Some(foot), ..prop(Model::Lamp, q, yaw(-side), [height, height * 0.2], Evidence::Inferred) });
                continue;
            }
            // Between houses they hang above the middle.
            let above = at(&line, s).and_then(|(p, along)| {
                let (_, i_road, _) = site.lines.nearest_of(p, 1., |r| site.road(r).id == f.id)?;
                let road = site.road(i_road);
                if !is_street(road) || road.unpaved || road.width > 11. || lit.is_none() && road.speed > 60 { return None; }
                Some((p, along, between_walls(site, p, along, 11.).filter(|e| e.iter().all(|w| w.1 > 7.))?))
            });
            if let Some((p, along, ends)) = above {
                if real(p) || placed.any(p, 16.) || covered(site, p) { continue; }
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
                    (site.free(q, CLEAR - 0.01, 0.3, height) && !trench(site, q)).then(|| (q, (p - q).normalize_or_zero()))
                })
            });
            let Some((q, d)) = found else { continue };
            let urban = lit.is_some() || site.solids.nearest(q, 35.).is_some();
            if !urban || real(q) || placed.any(q, height * 2.2) { continue; }
            placed.push(q, 0);
            out.push(prop(Model::Lamp, q, yaw(d), [height, height * 0.2], Evidence::Inferred));
        }
    }
    for f in &site.inputs.features { below_ground(site, f, out); }
    wires
}

fn carries_street(site: &Site, deck: &Deck) -> bool {
    deck.roads.iter().filter_map(|&r| site.roads.roads.get(r)).any(|r| !matches!(r.class.as_str(), "footway" | "path" | "cycleway" | "steps" | "track" | "pedestrian" | "bridleway" | "corridor"))
}

/// The deck that carries this way at a place on it.
fn deck_of<'a>(site: &Site<'a>, f: &Feature, p: P, structure: Structure) -> Option<&'a Deck> {
    site.roads.decks.iter().find(|d| d.structure == structure && d.outline.contains(p) && d.roads.iter().filter_map(|&r| site.roads.roads.get(r)).any(|r| r.id == f.id))
}

/// Whether a bridge is above.
fn covered(site: &Site, p: P) -> bool {
    site.roads.decks.iter().any(|d| d.structure == Structure::Bridge && d.outline.contains(p))
}

/// Whether the ground is open there, down to a road that goes below it.
fn trench(site: &Site, p: P) -> bool {
    site.roads.decks.iter().any(|d| d.structure == Structure::Tunnel && d.outline.contains(p) && site.ground.at(p) - d.height(p) < INSIDE + COVER)
}

/// Where a mast stands on a bridge, from a place on it to one side: just within
/// the railing, on whichever deck ends there. None where that isn't clear of
/// every lane.
fn parapet(site: &Site, deck: &Deck, p: P, side: P) -> Option<(P, f64)> {
    const STEP: f64 = 0.1;
    // Of the middle of the mast to the edge, and to the asphalt at least.
    const EDGE: f64 = 0.35;
    const LANE: f64 = 0.35;
    // Carriageways of one bridge have decks of their own, side by side.
    let level = deck.height(p);
    let bridge: Vec<&Deck> = site.roads.decks.iter().filter(|d| d.structure == Structure::Bridge && (d.height(p) - level).abs() < 1.5).collect();
    let on = |q: P| bridge.iter().find(|d| d.outline.contains(q)).copied();
    let steps = (0..=400).take_while(|k| on(p + side * (f64::from(*k) * STEP)).is_some()).last()?;
    let q = p + side * (f64::from(steps) * STEP - EDGE);
    let clear = (0..8).map(|k| P::from_angle(f64::from(k) * std::f64::consts::FRAC_PI_4) * LANE).chain([P::ZERO]).all(|d| bridge.iter().all(|b| !b.asphalt.contains(q + d)));
    // Not up into another one.
    let above = site.roads.decks.iter().any(|d| d.structure == Structure::Bridge && d.outline.contains(q) && d.height(q) > level + 1.5);
    (clear && !above && !site.built(q, 0.2, 9.)).then_some(())?;
    Some((q, on(q)?.height(q) + RAISED))
}

/// Lights below the ceiling of a tunnel that is longer than an underpass. Lower
/// than any other that hangs: the renderer tells them by that.
fn below_ground(site: &Site, f: &Feature, out: &mut Vec<Prop>) {
    const APART: f64 = 14.;
    const FEWEST: usize = 5;
    let (Geometry::Line(nodes), Some(_)) = (&f.geometry, f.tag("highway")) else { return };
    if f.tag("tunnel").is_none_or(|t| matches!(t, "no" | "building_passage")) || path(f).is_some() { return; }
    let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
    let roofed = |d: &Deck, p: P| d.outline.contains(p) && site.ground.at(p) - d.height(p) > INSIDE + COVER + 0.1;
    let lights: Vec<Prop> = stations(&site.inputs.frame, &line, APART).into_iter().filter_map(|s| {
        let (p, along) = at(&line, s)?;
        let deck = deck_of(site, f, p, Structure::Tunnel).filter(|d| carries_street(site, d))?;
        [p, p + along * 2., p - along * 2.].iter().all(|&q| roofed(deck, q)).then(|| Prop { foot: Some(deck.height(p)), ..prop(Model::LampSuspended, p, yaw(along), [INSIDE - 0.02, 0.7], Evidence::Inferred) })
    }).collect();
    if lights.len() >= FEWEST { out.extend(lights); }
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
        if mapped.any(p, 40.) || placed.any(p, 15.) || site.lines.nearest(p, 9.).is_some() || site.built(p, 0., 5.) || site.wet.contains(p) || covered(site, p) || trench(site, p) { continue; }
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
