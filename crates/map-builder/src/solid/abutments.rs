//! Bearings at a bridge landing. The lower cut already gives us the
//! position of the retaining face, even when the two roads meet obliquely.
use super::{bank_limit, ends_of, mesh, on_rim, split, stations, wall, Builder, Local, Meshes, Surface, SLAB, THICK};
use map_core::{geom, Deck, Environment, Feature, Geometry, Inputs, Material, Polygon, Road, Roads, Shape, Structure, P};

pub struct Abutments {
    parts: Vec<(usize, Shape)>,
    pub beds: Vec<BridgeBed>,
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

/// Where a bank or the coping on its edge could break through the deck.
#[derive(Default)]
pub struct BridgeBed {
    pub clearance: Shape,
    pub split: bool,
    verge: Shape,
}

impl BridgeBed {
    fn new(deck: &Deck, surface: &Surface) -> Self {
        if deck.structure != Structure::Bridge { return Self::default(); }
        // Split a high bank exactly at the outline. Limit the height on
        // both sides of that line, including the thickness of a coping.
        // Even a centimetre between a cut and a skew joint can carry a
        // triangle from the high ground across the approach.
        let split = deck.outline.0.iter().flat_map(|p| &p.rings).any(|r| {
            r.iter().zip(r.iter().cycle().skip(1)).any(|(&a, &b)| stations(surface, a, b).into_iter().any(|p| surface.at(p) > bank_limit(deck, p)))
        });
        Self { clearance: deck.outline.buffer(THICK + 0.01), split, verge: Shape::default() }
    }

    /// The verge is inset by half the thickness of the coping. Leave
    /// a centimetre at the rim for the two overlays' rounding.
    fn centre(p: P, out: P) -> P { p + out * (THICK / 2. + 0.01) }

    pub(super) fn split_wall(&self, panels: &mut Vec<P>, edge: [P; 2], out: P) {
        for p in self.clearance.clip(&edge, true).into_iter().flatten() { split(panels, edge[0], p); }
        // A long wall panel can run off the verge, even when its
        // neighbour in the next tile is entirely inside. Cut both at
        // the actual limit of the free bank, measured along the coping.
        let line = edge.map(|p| Self::centre(p, out));
        for p in self.verge.clip(&line, true).into_iter().flatten() {
            let t = geom::project(&line, p).0;
            split(panels, edge[0], edge[0] + out.perp() * t);
        }
    }

    pub(super) fn on_verge(&self, p: P, out: P) -> bool {
        self.verge.contains(Self::centre(p, out))
    }

    /// A bank can climb a whole storey in the first cell behind the cut.
    /// Retain the rise left after allowing a 1 in 3 slope towards the road.
    /// Never reach across a mapped path or up to the underside of a span.
    pub(super) fn crest(&self, surface: &Surface, p: P, out: P) -> Option<f64> {
        let centre = Self::centre(p, out);
        let inside = |length| {
            let side = out.perp() * length;
            self.verge.clip(&[centre - side, centre + side], false).is_empty()
        };
        // Return to the ordinary parapet where the bank ends.
        if !inside(0.02) { return None; }
        let bank = |p| {
            let line = [Self::centre(p, out), p + out * surface.step()];
            let reach = self.verge.clip(&line, false).iter().flatten()
                .map(|q| q.distance(p)).fold(surface.step(), f64::min);
            stations(surface, p, p + out * reach).into_iter()
                .map(|q| surface.at(q) - p.distance(q) / 3.).fold(surface.at(p), f64::max)
        };
        let top = bank(p);
        // Span a single notch between neighbouring rows of the same bank.
        let along = out.perp() * surface.step();
        if !inside(surface.step()) { return Some(top); }
        Some(top.max((bank(p - along) + bank(p + along)) / 2.))
    }
}

impl Abutments {
    pub fn new(inputs: &Inputs, roads: &Roads, surface: &Surface, env: &Environment, taken: &Shape) -> Self {
        let mut parts = vec![];
        let mut beds: Vec<_> = roads.decks.iter().map(|d| BridgeBed::new(d, surface)).collect();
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
            let mut bank = seat.buffer(reach);
            let fixed = [taken, &roads.asphalt, &roads.sidewalk, &roads.island, &roads.toll_slabs].into_iter()
                .chain(roads.decks.iter().filter(|deck| !std::ptr::eq(*deck, d)).map(|deck| &deck.outline))
                .chain(land.iter().filter(|(m, _)| matches!(m, Material::Asphalt | Material::Paving | Material::Gravel | Material::Rail
                    | Material::Ballast | Material::Pitch | Material::Water)).map(|l| &l.1));
            for shape in fixed { bank = bank.minus(shape); }
            if bank.is_empty() { continue; }
            bank = bank.minus(&crossings(inputs, roads, bank.bounds()));
            for platform in &env.platforms {
                if geom::overlaps(bank.bounds(), platform.polygon.bounds()) { bank = bank.minus(&platform.polygon.clone().into()); }
            }
            let outside_cuts = |mut area: Shape| {
                for cut in &surface.ground.cuts { area = area.minus(&cut.shape); }
                area
            };
            // Leave a small setback even after rounding. A narrow scrap
            // between two exclusions cannot carry a bearing.
            part = outside_cuts(part.and(&bank)).buffer(-0.1);
            part.0.retain(|p| p.area() > 0.8 && p.area() > 0.18 * geom::length(&p.rings[0]));
            if !part.is_empty() {
                // Don't let a distant abutment outside another unit's
                // margin decide how the near bank looks in this one.
                let ends = Shape(seat.0.into_iter().filter(|end| {
                    let [lo, hi] = end.bounds();
                    part.0.iter().any(|p| geom::overlaps(p.bounds(), [lo - reach, hi + reach]))
                }).collect());
                // Set the wall back from paving, paths and other
                // structures, but let it meet its own cut and slab.
                let verge = bank.and(&ends.buffer(reach)).buffer(-0.05).and(&d.outline);
                beds[i].verge = outside_cuts(verge).buffer(-THICK / 2.);
                landings.extend(ends.0);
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
        Self { parts, beds, soil: geom::Rows::new(&area), aerial: geom::Rows::new(&aerial) }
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
