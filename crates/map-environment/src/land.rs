//! Ground cover and water.
use crate::index::{Lattice, Segments};
use crate::tags::{hidden, length, one_of, yes};
use map_core::geom::{offset, overlaps, ring_area, stroke, Cap};
use map_core::{Feature, Frame, Geometry, Ground, Id, Inputs, Material, Photo, Polygon, Roads, Shape, MARGIN, P};
use std::collections::{BTreeMap, BTreeSet};

/// Cells of the river surface along a unit's edge, about 13 m each.
const RIVER: i64 = 128;
/// Squares of one level in a lake along a unit's edge, some 425 m each. The
/// outermost lie half in the next unit, no deeper than the margin.
const SQUARES: i64 = 4;
/// Steps of a sloped river's surface, metres.
const STEP: f64 = 0.3;

/// What an area is covered with, and its rank: a higher one lies over a lower
/// one whatever their sizes.
fn area_cover(f: &Feature) -> Option<(u8, Material)> {
    use Material::*;
    // The road stage's own.
    if f.tags.contains_key("survey:surface") { return None; }
    if hidden(f) || one_of(f, "location", &["roof", "rooftop"]) || one_of(f, "parking", &["multi-storey", "underground", "rooftop"]) { return None; }
    if f.tag("building").is_some_and(|b| b != "no") || yes(f, "bridge") { return None; }
    let surface = f.tag("surface").and_then(surface);
    if let Some(leisure) = f.tag("leisure") {
        match leisure {
            "pitch" => return Some((3, if f.tag("surface") == Some("grass") { Grass } else { surface.unwrap_or(Pitch) })),
            "track" if f.is("area", "yes") => return Some((3, Pitch)),
            "park" | "garden" | "golf_course" | "dog_park" | "common" | "miniature_golf" => return Some((2, Grass)),
            "playground" => return Some((3, surface.unwrap_or(Sand))),
            "sports_centre" if f.is("sport", "swimming") => return Some((1, surface.unwrap_or(Grass))),
            "beach_resort" => return Some((1, surface.unwrap_or(Grass))),
            _ => {}
        }
    }
    if let Some(natural) = f.tag("natural") {
        match natural {
            "wood" => return Some((1, Woodland)),
            "grassland" | "heath" | "fell" | "tundra" | "wetland" | "scrub" | "shrubbery" => return Some((1, Grass)),
            "beach" | "sand" | "dune" => return Some((2, surface.unwrap_or(Sand))),
            "shingle" | "scree" => return Some((1, Gravel)),
            "bare_rock" | "cliff" | "rock" | "stone" | "glacier" => return Some((1, Rock)),
            "mud" => return Some((1, Sand)),
            _ => {}
        }
    }
    match f.tag("amenity") {
        Some("parking" | "motorcycle_parking") => return Some((4, surface.unwrap_or(Asphalt))),
        Some("parking_space" | "fuel" | "bus_station") => return Some((5, surface.unwrap_or(Asphalt))),
        Some("bicycle_parking") => return Some((5, surface.unwrap_or(Paving))),
        Some("grave_yard") => return Some((2, Grass)),
        _ => {}
    }
    if one_of(f, "highway", &["pedestrian", "footway", "path", "steps", "corridor", "platform"]) || f.is("place", "square")
        || f.is("railway", "platform") || f.is("public_transport", "platform")
        || one_of(f, "area:highway", &["footway", "pedestrian", "cycleway", "plaza", "steps", "path"]) {
        return Some((5, surface.unwrap_or(Paving)));
    }
    if one_of(f, "highway", &["service", "rest_area", "services"]) { return Some((4, surface.unwrap_or(Asphalt))); }
    if one_of(f, "aeroway", &["runway", "taxiway", "apron", "helipad"]) { return Some((4, surface.unwrap_or(Asphalt))); }
    let used = match f.tag("landuse") {
        Some("forest") => (1, Woodland),
        Some("grass" | "village_green" | "flowerbed" | "greenery") => (2, Grass),
        Some("meadow" | "cemetery" | "recreation_ground" | "allotments" | "greenfield" | "plant_nursery" | "orchard" | "vineyard") => (1, Grass),
        Some("farmland" | "greenhouse_horticulture") => (0, Farmland),
        Some("farmyard" | "quarry" | "landfill" | "construction" | "brownfield") => (0, Gravel),
        Some("winter_sports") => (0, Grass),
        _ => return f.is("barrier", "hedge").then_some((4, Woodland)),
    };
    Some((used.0, surface.filter(|_| used.1 == Gravel).unwrap_or(used.1)))
}

fn surface(value: &str) -> Option<Material> {
    use Material::*;
    Some(match value {
        "asphalt" | "chipseal" | "bitmac" => Asphalt,
        "concrete" | "concrete:plates" | "concrete:lanes" | "paved" | "paving_stones" | "sett" | "cobblestone" | "unhewn_cobblestone" | "bricks" | "stone" | "tiles" | "wood" | "metal" => Paving,
        "gravel" | "fine_gravel" | "compacted" | "pebblestone" | "unpaved" | "rock" | "stepping_stones" => Gravel,
        "ground" | "earth" | "dirt" | "mud" | "sand" | "woodchips" => Sand,
        "grass" | "grass_paver" => Grass,
        "tartan" | "clay" | "acrylic" | "artificial_turf" | "rubber" | "rubbercrumb" => Pitch,
        _ => return None,
    })
}

/// Paths for people on foot, which aren't roads: their material and width.
pub fn path(f: &Feature) -> Option<(Material, f64)> {
    let class = f.tag("highway")?;
    if !matches!(class, "footway" | "path" | "steps" | "cycleway" | "bridleway" | "pedestrian" | "track") || hidden(f) || yes(f, "bridge") || yes(f, "tunnel") { return None; }
    if one_of(f, "footway", &["sidewalk", "crossing", "link", "traffic_island"]) || one_of(f, "cycleway", &["crossing"]) { return None; }
    let (width, usual) = match class {
        "path" | "bridleway" => (1.2, Material::Gravel),
        "track" => (2.6, Material::Gravel),
        "pedestrian" => (4., Material::Paving),
        "cycleway" => (2.4, Material::Asphalt),
        _ => (1.8, Material::Paving),
    };
    Some((f.tag("surface").and_then(surface).unwrap_or(usual), length(f, "width").unwrap_or(width).clamp(0.8, 12.)))
}

fn line_of(f: &Feature) -> Option<Vec<P>> {
    match &f.geometry {
        Geometry::Line(nodes) if nodes.len() > 1 => Some(nodes.iter().map(|n| n.1).collect()),
        _ => None,
    }
}

pub fn is_track(f: &Feature) -> bool {
    one_of(f, "railway", &["rail", "light_rail", "narrow_gauge", "funicular"]) && !hidden(f) && !yes(f, "bridge") && !yes(f, "tunnel")
}

pub fn rails(f: &Feature, line: &[P]) -> [Shape; 2] {
    let gauge = length(f, "gauge").map_or(1.435, |g| g / 1000.).clamp(0.6, 1.7);
    [-0.5, 0.5].map(|side| stroke(&offset(line, gauge * side), 0.09, Cap::Butt))
}

struct Item {
    rank: u8,
    material: Material,
    size: f64,
    id: Id,
    shape: Shape,
}

pub struct Land {
    pub layers: Vec<(Material, Shape)>,
    index: Vec<(Material, Segments)>,
}

impl Land {
    /// What lies on top at a place.
    pub fn at(&self, p: P) -> Option<Material> {
        self.index.iter().rev().find(|l| l.1.contains(p)).map(|l| l.0)
    }
}

/// The unit and everything known around it.
fn window(frame: &Frame) -> Shape {
    Polygon::rectangle([P::splat(-frame.side / 2. - MARGIN), P::splat(frame.side / 2. + MARGIN)]).into()
}

pub fn land(inputs: &Inputs, roads: &Roads) -> Land {
    let window = window(&inputs.frame);
    let known: BTreeSet<Id> = roads.roads.iter().map(|r| r.id).collect();
    let mut items = vec![];
    let mut add = |rank, material, size, f: &Feature, shape: Shape| {
        let shape = shape.and(&window);
        if !shape.is_empty() { items.push(Item { rank, material, size, id: f.id, shape }); }
    };
    for f in &inputs.features {
        match &f.geometry {
            Geometry::Area(p) => if let Some((rank, material)) = area_cover(f) {
                add(rank, material, ring_area(&p.rings[0]), f, Shape(vec![p.clone()]));
            },
            Geometry::Line(_) => {
                let Some(line) = line_of(f) else { continue };
                if is_track(f) {
                    add(7, Material::Ballast, 0., f, stroke(&line, 4.4, Cap::Butt));
                    for rail in rails(f, &line) { add(8, Material::Rail, 0., f, rail); }
                } else if let Some((material, width)) = path(f).filter(|_| !known.contains(&f.id)) {
                    add(6, material, 0., f, stroke(&line, width, Cap::Round));
                } else if let Some(width) = stream(f) {
                    // Draped: a brook on a slope has no level.
                    add(5, Material::Water, 1., f, stroke(&line, width, Cap::Round));
                }
            }
            Geometry::Point(_) => {}
        }
    }
    items.sort_by(|a, b| a.rank.cmp(&b.rank).then(b.size.total_cmp(&a.size)).then(a.id.cmp(&b.id)));
    // Few layers: each item joins the lowest one of its material that is
    // above all it covers.
    struct Layer(Material, Vec<([P; 2], Polygon)>);
    let mut layers: Vec<Layer> = vec![];
    for item in items {
        for polygon in item.shape.0 {
            let bounds = polygon.bounds();
            let floor = layers.iter().rposition(|l| l.0 != item.material && l.1.iter().any(|q| overlaps(q.0, bounds))).map_or(0, |i| i + 1);
            match layers[floor..].iter_mut().find(|l| l.0 == item.material) {
                Some(layer) => layer.1.push((bounds, polygon)),
                None => layers.push(Layer(item.material, vec![(bounds, polygon)])),
            }
        }
    }
    let layers: Vec<_> = layers.into_iter().map(|Layer(m, polygons)| (m, Shape::union(polygons.into_iter().map(|p| p.1)))).collect();
    let index = layers.iter().map(|(m, s)| (*m, Segments::of(&inputs.frame, s))).collect();
    Land { layers, index }
}

/// The width of a waterway mapped as a line.
fn stream(f: &Feature) -> Option<f64> {
    if hidden(f) || yes(f, "bridge") || yes(f, "tunnel") || yes(f, "intermittent") { return None; }
    let usual = match f.tag("waterway")? {
        "river" => 6., "canal" => 4., "stream" => 1.4, "ditch" | "drain" => 0.8, _ => return None,
    };
    Some(length(f, "width").unwrap_or(usual).clamp(0.5, 60.))
}

/// Ground nobody mapped, near roads, as an aerial photo shows it.
pub fn unmapped(site: &crate::Site) -> Vec<(Material, Shape)> {
    let inputs = site.inputs;
    let Some(photo) = &inputs.photo else { return vec![] };
    let lattice = Lattice { frame: inputs.frame, n: 512 };
    let half = P::splat(inputs.frame.side / 2.);
    let step = lattice.step();
    let mut rows: BTreeMap<(i64, bool), Vec<i64>> = BTreeMap::new();
    for (x, y) in lattice.cells([-half, half], 12.) {
        let p = lattice.middle(x, y);
        if photo.at(p).is_none() || site.land.at(p).is_some() || site.solids.contains(p) { continue; }
        let Some((_, i, distance)) = site.lines.nearest(p, 60.) else { continue };
        let mut sum = [0f32; 3];
        let mut n = 0.;
        for (i, j) in [(0., 0.), (-1., -1.), (1., -1.), (-1., 1.), (1., 1.)] {
            if let Some(c) = photo.at(p + P::new(i, j) * step * 0.3) {
                for k in 0..3 { sum[k] += c[k]; }
                n += 1.;
            }
        }
        if n < 3. { continue; }
        let green = leafy(sum.map(|v| v / n));
        let [r, g, b] = sum.map(|v| v / n);
        let grey = r.max(g).max(b) - r.min(g).min(b) < 22. && r + g + b > 210.;
        // A mixed cell on the edge of a motorway often sees shoulder
        // asphalt. Do not extend it into patches of guessed sidewalk.
        let road = site.road(i);
        let verge = road.class == "motorway" && distance <= road.width / 2. + 2. * step;
        if green || (grey && !verge) { rows.entry((y, green)).or_default().push(x); }
    }
    let shape = |green: bool| {
        let cells = rows.iter().filter(|r| r.0.1 == green).flat_map(|(&(y, _), xs)| xs.chunk_by(|a, b| a + 1 == *b).map(move |run| {
            let r = step / 2.;
            Polygon::rectangle([lattice.middle(run[0], y) - r, lattice.middle(run[run.len() - 1], y) + r])
        }));
        // Rounds the cells' corners and drops single ones.
        Shape::union(cells).buffer(-step * 0.55).buffer(step * 1.1).buffer(-step * 0.45)
    };
    [(Material::Paving, shape(false)), (Material::Grass, shape(true))].into_iter().filter(|l| !l.1.is_empty()).collect()
}

pub fn leafy([r, g, b]: [f32; 3]) -> bool {
    g > r * 1.03 && g > b * 1.06 && g > 28.
}

/// A continuous strip of planting between two grey carriageways. Check
/// whole straight medians so that a single tree, shadow, or short patch of
/// missing photography cannot turn a paved pedestrian refuge into grass.
pub fn planted_median(photo: &Photo, island: &Polygon) -> bool {
    let [ring] = &island.rings[..] else { return false };
    // Bound the cost of the oriented box and reject winding strips.
    if photo.resolution > 0.3 || ring.len() > 256 || island.area() < 22. { return false; }
    let (centre, axis, half) = map_core::geom::oriented_box(ring);
    if half.x < 10. || half.x < 5. * half.y || !(0.65..=3.).contains(&half.y) || island.area() < 0.7 * 4. * half.x * half.y { return false; }

    // Three samples across the bed every 1.25 m. Also look beyond both
    // kerbs: a row of large overhanging crowns would colour those too.
    let steps = (half.x * 1.6).ceil().min(256.) as i32;
    let (mut seen, mut rows, mut leaves, mut outside) = (0, 0, 0, 0);
    let edge = half.y + 1.7;
    let offset = half.y * 0.4;
    for i in 0..steps {
        let p = centre + axis * (1.9 * half.x * ((f64::from(i) + 0.5) / f64::from(steps) - 0.5));
        if !island.contains(p) { continue; }
        let sample = |x: f64| photo.at(p + axis.perp() * x);
        let [Some(left), Some(a), Some(b), Some(c), Some(right)] = [-edge, -offset, 0., offset, edge].map(sample) else { continue };
        let green = [a, b, c].into_iter().filter(|&v| leafy(v) && v[1] - v[2] > 8.).count() as i32;
        seen += 1;
        rows += i32::from(green >= 2);
        leaves += green;
        outside += i32::from(leafy(left)) + i32::from(leafy(right));
    }
    seen * 10 >= steps * 9 && rows * 2 > seen && leaves * 2 > 3 * seen && outside * 3 < seen
}

pub fn tone(photo: &Photo, p: P) -> Option<[f32; 3]> {
    let mut sum = [0f32; 3];
    let mut n = 0.;
    for (i, j) in [(0., 0.), (-1., 0.), (1., 0.), (0., -1.), (0., 1.)] {
        let c = photo.at(p + P::new(i, j) * 0.8)?;
        for k in 0..3 { sum[k] += c[k]; }
        n += 1.;
    }
    Some(sum.map(|v| v / n))
}

/// A closed body with one level, or something that flows.
pub fn water_area(f: &Feature, polygon: &Polygon) -> Option<bool> {
    if hidden(f) || yes(f, "covered") { return None; }
    let water = f.is("natural", "water") || one_of(f, "waterway", &["riverbank", "dock"]) || one_of(f, "landuse", &["reservoir", "basin"])
        || f.is("leisure", "swimming_pool") && polygon.area() > 12. || f.is("amenity", "fountain") && polygon.area() > 6.;
    if !water || f.tag("building").is_some_and(|b| b != "no") || f.is("intermittent", "yes") { return None; }
    Some(match f.tag("water") {
        Some("river" | "stream" | "canal" | "rapids" | "moat" | "ditch") => false,
        Some(_) => true,
        None if f.is("waterway", "riverbank") => false,
        None => {
            // Long and thin: a river nobody called one.
            let around: f64 = polygon.rings.iter().map(|r| map_core::geom::length(r)).sum();
            polygon.area() / (around * around) > 0.008
        }
    })
}

/// Level surfaces and the original shoreline. Intersecting each height
/// band separately can round a shared edge to opposite sides of a grid
/// point. Joining them back up would turn those tiny cracks into banks.
pub fn water(inputs: &Inputs, ground: &Ground) -> (Vec<(Shape, f64)>, Shape) {
    let window = window(&inputs.frame);
    let height = |p: P| inputs.terrain.at(p).unwrap_or_else(|| ground.at(p));
    let mut lakes = vec![];
    let mut rivers = vec![];
    for f in &inputs.features {
        let Geometry::Area(polygon) = &f.geometry else { continue };
        let Some(still) = water_area(f, polygon) else { continue };
        let shape = Shape(vec![polygon.clone()]).and(&window);
        if shape.is_empty() { continue; }
        // A fountain's basin stands on the ground.
        if still { lakes.push((polygon, f.id, shape, if f.is("amenity", "fountain") { 0.38 } else { 0. })); } else { rivers.extend(shape.0); }
    }
    lakes.sort_by(|a, b| b.0.area().total_cmp(&a.0.area()).then(a.1.cmp(&b.1)));
    let mut out: Vec<(Shape, f64)> = vec![];
    let mut taken = Shape::default();
    let squares = Lattice { frame: inputs.frame, n: SQUARES };
    for (whole, _, shape, raised) in lakes {
        let shape = shape.minus(&taken);
        if shape.is_empty() { continue; }
        taken = taken.or(&shape);
        let [lo, hi] = whole.bounds();
        if (hi - lo).max_element() < MARGIN * 0.7 {
            out.push((shape.clone(), level(inputs, &shape, height) + raised));
            continue;
        }
        // No unit sees all of a lake, and terrain models aren't quite level
        // from one end to the other. So by squares about fixed places, which
        // everyone who draws a part of one knows in full.
        let mut parts: BTreeMap<i64, Vec<Polygon>> = BTreeMap::new();
        for (x, y) in squares.cells([lo - squares.step(), hi + squares.step()], MARGIN) {
            let around = squares.middle(x, y) - squares.step() / 2.;
            let within = |r: f64| shape.and(&Polygon::rectangle([around - r, around + r]).into());
            let part = within(squares.step() / 2.);
            if part.is_empty() { continue; }
            parts.entry((level(inputs, &within(MARGIN * 0.98), height) * 100.).round() as i64).or_default().extend(part.0);
        }
        for (cm, part) in parts { out.push((Shape::union(part), cm as f64 / 100.)); }
    }
    let rivers = Shape::union(rivers).minus(&taken);
    if rivers.is_empty() { return (out, taken); }
    // A river's surface is the lower part of the terrain around each cell,
    // cut into steps of equal height: bridges and banks stay out of it.
    let index = Segments::of(&inputs.frame, &rivers);
    let lattice = Lattice { frame: inputs.frame, n: RIVER };
    let half = P::splat(inputs.frame.side / 2. + MARGIN);
    let mut wet: BTreeMap<(i64, i64), Vec<f64>> = BTreeMap::new();
    let mut cells = vec![];
    for (x, y) in lattice.cells([-half, half], MARGIN) {
        let middle = lattice.middle(x, y);
        if !index.within(middle, lattice.step() * 0.75) { continue; }
        cells.push((x, y));
        let quarter = lattice.step() / 4.;
        let found = [(-1., -1.), (1., -1.), (-1., 1.), (1., 1.)].map(|(i, j)| middle + P::new(i, j) * quarter).into_iter()
            .filter(|&p| index.contains(p) && index.nearest(p, 0.8).is_none()).map(height);
        wet.insert((y, x), found.collect());
    }
    let mut bands: BTreeMap<i64, BTreeMap<i64, Vec<i64>>> = BTreeMap::new();
    for (x, y) in cells {
        let around = |r: i64| -> Vec<f64> { (y - r..=y + r).flat_map(|j| wet.range((j, x - r)..=(j, x + r))).flat_map(|c| c.1).copied().collect() };
        let mut found = around(2);
        if found.len() < 4 { found = around(5); }
        if found.is_empty() { found.push(height(lattice.middle(x, y))); }
        found.sort_by(f64::total_cmp);
        bands.entry((found[found.len() / 4] / STEP).round() as i64).or_default().entry(y).or_default().push(x);
    }
    let r = lattice.step() / 2.;
    for (band, rows) in bands {
        let area = Shape::union(rows.into_iter().flat_map(|(y, xs)| xs.chunk_by(|a, b| a + 1 == *b).map(|run| {
            Polygon::rectangle([lattice.middle(run[0], y) - r, lattice.middle(run[run.len() - 1], y) + r])
        }).collect::<Vec<_>>())).and(&rivers);
        if !area.is_empty() { out.push((area, band as f64 * STEP)); }
    }
    let shore = if taken.is_empty() { rivers } else { taken.or(&rivers) };
    (out, shore)
}

/// Terrain models are flat where they saw a lake, so its level is the height
/// most samples share, whichever part of it this unit sees. A pond too small
/// for that is as high as its low shore.
fn level(inputs: &Inputs, shape: &Shape, height: impl Fn(P) -> f64) -> f64 {
    let lattice = Lattice { frame: inputs.frame, n: if shape.area() > 40_000. { 128 } else { 1024 } };
    let index = Segments::of(&inputs.frame, shape);
    let inside = |gap: f64| -> Vec<f64> {
        lattice.cells(shape.bounds(), MARGIN).map(|(x, y)| lattice.middle(x, y))
            .filter(|&p| index.contains(p) && index.nearest(p, gap).is_none()).map(&height).collect()
    };
    let mut found = inside(6.);
    if found.len() < 12 { found = inside(0.5); }
    if found.is_empty() { found = shape.0.iter().flat_map(|p| p.rings[0].iter().copied()).map(&height).collect(); }
    found.sort_by(f64::total_cmp);
    let at = |t: f64| found[((found.len() - 1) as f64 * t) as usize];
    let mut end = 0;
    let (mut most, mut middle) = (0, at(0.2));
    for start in 0..found.len() {
        while end < found.len() && found[end] - found[start] < 0.12 { end += 1; }
        if end - start > most { (most, middle) = (end - start, found[(start + end - 1) / 2]); }
    }
    let level = if most * 2 > found.len() { middle } else { at(0.15) };
    (level * 100.).round() / 100.
}

/// Everything wet, for keeping things out.
pub fn wet(frame: &Frame, water: &[(Shape, f64)], land: &Land) -> Segments {
    let mut out = Segments::new(frame);
    let draped = land.layers.iter().filter(|l| l.0 == Material::Water).map(|l| &l.1);
    for (i, shape) in water.iter().map(|w| &w.0).chain(draped).enumerate() {
        out.area(shape.0.iter().flat_map(|p| &p.rings), i as u32);
    }
    out
}

