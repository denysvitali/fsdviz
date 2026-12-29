//! Bearings at a bridge landing. The lower cut already gives us the
//! position of the retaining face, even when the two roads meet obliquely.
use super::{ends_of, mesh, on_rim, split, stations, wall, Builder, Local, Meshes, Surface, SLAB};
use map_core::{geom, Deck, Environment, Feature, Geometry, Inputs, Material, Polygon, Road, Roads, Shape, Structure, P};

pub struct Abutments {
    parts: Vec<(usize, Shape)>,
    pub soil: geom::Rows,
    pub aerial: geom::Rows,
}

fn fixed_span(f: &Feature) -> bool {
    matches!(f.tag("bridge:structure"), None | Some("beam" | "girder" | "box_girder"))
        && matches!(f.tag("bridge"), None | Some("yes" | "viaduct" | "true" | "1"))
        && f.tag("bridge:movable").is_none_or(|s| s == "no")
}

/// Expect a single paved continuation at grade, on the very same
/// node. A joint between two spans, a fork or a tunnel mouth isn't a bank.
fn approach(roads: &Roads, deck: &Deck, end: P, inward: P, surface: &Surface) -> bool {
    let node = |r: &Road| {
        if r.line.first()?.distance(end) < 0.1 { Some(r.from) }
        else if r.line.last()?.distance(end) < 0.1 { Some(r.to) }
        else { None }
    };
    let Some(joint) = deck.roads.iter().find_map(|&i| node(roads.roads.get(i)?)) else { return false };
    let mut ground = roads.roads.iter().filter(|r| r.structure == Structure::Ground && node(r).is_some());
    let Some(r) = ground.next() else { return false };
    if ground.next().is_some() || r.unpaved || r.roundabout || node(r) != Some(joint) { return false; }
    let forward = r.to == joint;
    let Some((_, dir)) = geom::at(&r.line, if forward { geom::length(&r.line) } else { 0. }) else { return false };
    let p = end - inward * 0.6;
    inward.dot(if forward { dir } else { -dir }) > 0.7
        && roads.asphalt.contains(p) && (surface.ground.floor(p) - deck.height(end)).abs() < 1.
        && !roads.decks.iter().any(|d| !std::ptr::eq(d, deck) && geom::project(&d.line, end).1 < 1.)
}

fn approaches<'a>(roads: &'a Roads, deck: &'a Deck, surface: &'a Surface) -> impl Iterator<Item = (P, P)> + 'a {
    [0., geom::length(&deck.line)].into_iter().filter_map(move |s| {
        let (p, dir) = geom::at(&deck.line, s)?;
        let inward = if s == 0. { dir } else { -dir };
        approach(roads, deck, p, inward, surface).then_some((p, inward))
    })
}

/// A ledge can project beyond the end of the approach. Close the open
/// edge between its kerb and the underside, leaving the road joint open.
pub(super) fn fascia(out: &mut Builder, local: &Local, surface: &Surface, roads: &Roads, deck: &Deck, walk: &Shape, height: &dyn Fn(P) -> f64) {
    if walk.is_empty() { return; }
    let ends: Vec<_> = approaches(roads, deck, surface).collect();
    if ends.is_empty() { return; }
    for [a, b] in ends_of(deck) {
        if !geom::overlaps(geom::bounds(&[a, b]), local.rim) { continue; }
        let inward = (b - a).normalize_or_zero().perp();
        if !ends.iter().any(|&(end, dir)| inward.dot(dir) > 0.99 && (a - end).dot(inward).abs() < 0.01) { continue; }
        out.edge();
        for panel in stations(surface, a, b).windows(2) {
            let (a, b) = (panel[0], panel[1]);
            let middle = a.midpoint(b);
            let owner = if on_rim(local, a, b) { middle + inward * 0.01 } else { middle };
            if !local.owns(owner) || a.distance_squared(b) < 1e-8 { continue; }
            // The kerb has a vertex at the edge of the asphalt. The
            // underside spans the whole panel, even on a crossfall.
            let mut points = vec![a, b];
            for &p in walk.0.iter().flat_map(|p| &p.rings).flatten() {
                if geom::project(panel, p).1 < 0.001 { split(&mut points, a, p); }
            }
            let [lo, hi] = [a, b].map(|p| height(p) - SLAB);
            let bottom = |p: P| lo + (hi - lo) * (p - a).dot(b - a) / a.distance_squared(b);
            for pair in points.windows(2) {
                let edge = [pair[0], pair[1]];
                let mid = edge[0].midpoint(edge[1]);
                let beyond = mid - inward * 0.03;
                if !walk.contains(mid + inward * 0.03) || roads.asphalt.contains(beyond)
                    || roads.decks.iter().any(|d| !std::ptr::eq(d, deck) && d.outline.contains(beyond)) { continue; }
                if edge.iter().all(|&p| surface.ground.floor(p) >= height(p) - 0.02) { continue; }
                wall(out, local, edge, edge.map(|p| bottom(p).min(height(p))), edge.map(height), 0);
            }
        }
    }
}

/// Where available, use the surveyed end of the bridge. At a skew
/// crossing it can run alongside the street for several grid cells.
fn landing(inputs: &Inputs, end: P, inward: P, length: f64, depth: f64) -> Shape {
    let inside = end + inward * (length / 2.).min(16.);
    let mut plane = (end, inward);
    let mut best = 6.;
    for f in &inputs.features {
        if !f.is("man_made", "bridge") { continue; }
        let Geometry::Area(area) = &f.geometry else { continue };
        if !area.contains(inside) { continue; }
        if !fixed_span(f) { return Shape::default(); }
        let ring = &area.rings[0];
        for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            let Some(along) = (b - a).try_normalize() else { continue };
            let normal = along.perp();
            let distance = geom::project(&[a, b], end).1;
            if normal.dot(inward) < 0.25 || distance >= best { continue; }
            plane = (end + normal * (a - end).dot(normal), normal);
            best = distance;
        }
    }
    let (origin, normal) = plane;
    let across = normal.perp() * (length / 3.).clamp(12., 36.);
    // The outside of the lower cut can sit just behind the mapped edge.
    // The finished slab, not this allowance, bounds the bearing.
    let a = origin - normal * 2.5;
    let b = origin + normal * depth;
    Polygon::quad([a - across, a + across, b + across, b - across]).into()
}

fn seat(inputs: &Inputs, roads: &Roads, deck: &Deck, surface: &Surface) -> Shape {
    for &i in &deck.roads {
        let r = &roads.roads[i];
        if let Ok(k) = inputs.features.binary_search_by_key(&r.id, |f| f.id) {
            if !fixed_span(&inputs.features[k]) { return Shape::default(); }
        }
    }
    let length = geom::length(&deck.line);
    let depth = surface.step().min(length / 3.);
    let mut seat = Shape::default();
    for (p, inward) in approaches(roads, deck, surface) {
        seat = seat.or(&landing(inputs, p, inward, length, depth));
    }
    seat.and(&deck.outline)
}

/// Only back the raised side of an existing retaining wall. Keep the
/// opening all the way to the original cut rim, including the footpath.
fn behind_cut(seat: &Shape, deck: &Deck, surface: &Surface) -> Shape {
    let ground = surface.ground;
    let bounds = seat.bounds();
    let mut strips = vec![];
    for cut in ground.cuts.iter().filter(|c| geom::overlaps(c.bounds, bounds)) {
        for ring in cut.shape.0.iter().flat_map(|p| &p.rings) {
            for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                if !geom::overlaps(geom::bounds(&[a, b]), bounds) { continue; }
                for pair in stations(surface, a, b).windows(2) {
                    if !geom::overlaps(geom::bounds(pair), bounds) { continue; }
                    let (a, b) = (pair[0], pair[1]);
                    let p = a.midpoint(b);
                    let floor = cut.at(ground, p);
                    let head = deck.height(p) - SLAB - floor;
                    if !(2.5..=10.).contains(&head) || surface.at(p) < floor + 1. { continue; }
                    strips.push(geom::stroke(&[a, b], 3., geom::Cap::Round));
                }
            }
        }
    }
    let strip = Shape::union(strips.into_iter().flat_map(|s| s.0));
    seat.and(&strip)
}

/// Grey ground inferred from an aerial can be the upper deck itself.
/// Protect mapped paths regardless of surface, even under such a patch
/// or when the compiler didn't lay a path (for instance a covered one).
fn crossings(inputs: &Inputs, roads: &Roads, bounds: [P; 2]) -> Shape {
    let mut occupied = vec![];
    let near = |edge: &[P], width: f64| geom::overlaps(geom::bounds(edge), [bounds[0] - width, bounds[1] + width]);
    // A measured surface may have gaps beneath an overpass. Reserve
    // the kerb-to-kerb width and the space in front of tunnel doors too.
    for r in roads.roads.iter().filter(|r| r.structure == Structure::Ground) {
        let width = r.width + 2. * r.left.sidewalk.max(r.right.sidewalk);
        if near(&r.line, width) { occupied.extend(geom::stroke(&r.line, width, geom::Cap::Butt).0); }
    }
    for d in roads.decks.iter().filter(|d| d.structure == Structure::Tunnel) {
        for end in ends_of(d) {
            if near(&end, 4.) { occupied.extend(geom::stroke(&end, 4., geom::Cap::Round).0); }
        }
    }
    for f in &inputs.features {
        let path = matches!(f.tag("highway"), Some("footway" | "path" | "steps" | "cycleway" | "bridleway" | "pedestrian" | "track" | "corridor" | "platform"));
        let route = path || f.tag("railway").is_some() || f.tag("waterway").is_some();
        match &f.geometry {
            Geometry::Area(p) if geom::overlaps(p.bounds(), bounds) && (route || f.tag("area:highway").is_some()
                || f.tag("survey:surface").is_some() || f.tag("amenity").is_some() || f.is("place", "square")
                || f.is("public_transport", "platform") || f.is("natural", "water")) => occupied.push(p.clone()),
            Geometry::Line(line) if route => {
                let width = f.tag("width").and_then(|s| s.trim_end_matches('m').trim().parse::<f64>().ok())
                    .filter(|v| v.is_finite()).unwrap_or_default().clamp(if path { 4. } else { 6. }, 100.);
                for segment in line.windows(2) {
                    let edge = [segment[0].1, segment[1].1];
                    if near(&edge, width) { occupied.extend(geom::stroke(&edge, width, geom::Cap::Round).0); }
                }
            }
            _ => {}
        }
    }
    Shape::union(occupied)
}

impl Abutments {
    pub fn new(inputs: &Inputs, roads: &Roads, surface: &Surface, env: &Environment, taken: &Shape) -> Self {
        let mut parts = vec![];
        let mut landings = vec![];
        // Reach across the graded shoulder and its fade on both roads.
        let reach = 5. * surface.step();
        // Aerial paving, when present, precedes the mapped layers.
        // Reserve mapped crossings independently, including when the
        // first layer is a real path because the aerial has a gap.
        let (grey, land) = match env.land.split_first() {
            Some(((Material::Paving, area), rest)) if inputs.photo.is_some() => (Some(area), rest),
            _ => (None, env.land.as_slice()),
        };
        for (i, d) in roads.decks.iter().enumerate() {
            if d.structure != Structure::Bridge { continue; }
            let seat = seat(inputs, roads, d, surface);
            if seat.is_empty() { continue; }
            let mut part = behind_cut(&seat, d, surface);
            if part.is_empty() { continue; }
            let fixed = [taken, &roads.asphalt, &roads.sidewalk, &roads.island, &roads.toll_slabs].into_iter()
                .chain(roads.decks.iter().filter(|deck| !std::ptr::eq(*deck, d)).map(|deck| &deck.outline))
                .chain(surface.ground.cuts.iter().map(|c| &c.shape))
                .chain(land.iter().filter(|(m, _)| matches!(m, Material::Asphalt | Material::Paving | Material::Gravel | Material::Rail
                    | Material::Ballast | Material::Pitch | Material::Water)).map(|l| &l.1));
            for shape in fixed { part = part.minus(shape); }
            if part.is_empty() { continue; }
            part = part.minus(&crossings(inputs, roads, part.bounds()));
            for platform in &env.platforms {
                if geom::overlaps(part.bounds(), platform.polygon.bounds()) { part = part.minus(&platform.polygon.clone().into()); }
            }
            // Leave a small setback even after rounding. A narrow scrap
            // between two exclusions cannot carry a bearing.
            part = part.buffer(-0.1);
            part.0.retain(|p| p.area() > 0.8 && p.area() > 0.18 * geom::length(&p.rings[0]));
            if !part.is_empty() {
                // Don't let a distant abutment outside another unit's
                // margin decide how the near bank looks in this one.
                landings.extend(seat.0.into_iter().filter(|end| {
                    let [lo, hi] = end.bounds();
                    part.0.iter().any(|p| geom::overlaps(p.bounds(), [lo - reach, hi + reach]))
                }));
                parts.push((i, part));
            }
        }
        let area = Shape::union(landings).buffer(reach);
        let mut aerial = grey.map(|s| s.and(&area)).unwrap_or_default();
        if !aerial.is_empty() {
            aerial = aerial.minus(&crossings(inputs, roads, aerial.bounds()));
            for (_, layer) in land.iter().filter(|l| l.0 == Material::Paving) {
                aerial = aerial.minus(layer);
            }
        }
        Self { parts, soil: geom::Rows::new(&area), aerial: geom::Rows::new(&aerial) }
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, roads: &Roads) {
        for (index, shape) in &self.parts {
            if !geom::overlaps(shape.bounds(), local.rim) { continue; }
            let d = &roads.decks[*index];
            let out = mesh(meshes, Material::Concrete);
            // The grid splits every tile boundary. Emit the sides of the
            // original footprint, never an end face at a tile cut.
            for ring in shape.0.iter().flat_map(|p| &p.rings) {
                for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                    out.edge();
                    for panel in stations(surface, a, b).windows(2) {
                        let edge = [panel[0], panel[1]];
                        let mut p = edge[0].midpoint(edge[1]);
                        if on_rim(local, edge[0], edge[1]) { p += (b - a).normalize_or_zero().perp() * 0.01; }
                        if !local.owns(p) { continue; }
                        let foot = edge.map(|q| surface.at(q) - 0.15);
                        let top = edge.map(|q| d.height(q) - SLAB + 0.1);
                        if top[0] <= foot[0] && top[1] <= foot[1] { continue; }
                        wall(out, local, edge, [foot[0].min(top[0]), foot[1].min(top[1])], top, 0);
                    }
                }
            }
        }
    }
}
