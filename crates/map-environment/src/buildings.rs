//! Volumes from footprints, with what tags leave open filled in from the use,
//! the size and the neighbours.
use crate::index::{between, chance, hash, Blocks, Points, Segments};
use crate::tags::{channels, colour, hidden, length, metres, one_of, pack, plausible, year, years};
use map_core::geom::{oriented_box, overlaps, ring_area, simplify, stroke, Cap};
use map_core::{Building, Country, Evidence, Feature, Front, Geometry, Ground, Id, Inputs, Note, Photo, Polygon, Road, Roads, Roof, Shape, Tags, MARGIN, P};
use std::collections::BTreeMap;

/// Whether a volume leaves room to walk below.
pub const HEADROOM: f64 = 2.2;
/// Clear height of a passage for vehicles, and for people.
const GATE: f64 = 4.2;
const ARCADE: f64 = 3.;
const SMALLEST: f64 = 4.;

struct Volume {
    id: Id,
    evidence: Evidence,
    tags: Tags,
    polygon: Polygon,
    /// Only the part below a volume that would float.
    under: Option<f64>,
    /// Whose levels these are, if not the mapper's.
    levels_evidence: Evidence,
}

impl Volume {
    fn tag(&self, key: &str) -> Option<&str> {
        self.tags.get(key).map(String::as_str)
    }

    fn metres(&self, key: &str) -> Option<f64> {
        self.tag(key).and_then(metres).filter(|v| (0.0..600.).contains(v))
    }

    fn usage(&self) -> &str {
        let known = |v: &&str| !matches!(*v, "yes" | "no" | "");
        let usage = self.tag("building:part").filter(known).or_else(|| self.tag("building").filter(known))
            .or_else(|| self.tag("man_made")).unwrap_or("yes");
        match usage {
            "yes" | "garage" | "garages" if self.tag("parking") == Some("multi-storey") => "parking",
            _ => usage,
        }
    }

    fn base(&self) -> f64 {
        self.metres("min_height").or_else(|| self.metres("building:min_level").map(|l| l * 3.)).unwrap_or(0.)
    }

    /// The height people wrote down, or that follows from levels.
    fn height(&self) -> Option<f64> {
        self.metres("height").or_else(|| self.metres("building:height")).or_else(|| self.metres("est_height")).filter(|h| *h > 0.5)
    }

    fn levels(&self) -> Option<f64> {
        self.metres("building:levels").filter(|l| (0.5..170.).contains(l))
    }
}

pub fn build(inputs: &Inputs, roads: &Roads, ground: &Ground, asphalt: &Segments, blocks: &Blocks, reach: f64, anchors: &[Id]) -> (Vec<Building>, Vec<Note>) {
    let half = P::splat(inputs.frame.side / 2. + reach);
    let mut volumes = volumes(inputs);
    register(inputs, &mut volumes);
    for v in &mut volumes { measured(v); }
    let mut known = Points::default();
    let heights: Vec<(f64, f64, bool)> = volumes.iter().map(|v| {
        let total = v.height().or_else(|| v.levels().map(|l| l * 3.1 + 1.)).unwrap_or(0.);
        (total, v.polygon.area(), is_house(v.usage()))
    }).collect();
    for (i, v) in volumes.iter().enumerate() {
        if heights[i].0 > 4. && v.base() == 0. && v.under.is_none() { known.push(v.polygon.centroid(), i as u32); }
    }
    let passages = passages(inputs, roads);
    let (mut out, mut notes) = (vec![], vec![]);
    for (i, v) in volumes.iter().enumerate() {
        if !overlaps(v.polygon.bounds(), [-half, half]) && !anchors.contains(&v.id) { continue; }
        let area = heights[i].1;
        let mut near: Vec<f64> = known.within(v.polygon.centroid(), 70.).map(|(_, j)| heights[j as usize])
            .filter(|h| h.2 == heights[i].2 && (area / 3.5..area * 3.5).contains(&h.1)).map(|h| h.0).collect();
        near.sort_by(f64::total_cmp);
        let near = (near.len() >= 3).then(|| near[near.len() / 2]);
        let building = describe(inputs, v, near);
        if matches!(building.usage.as_str(), "parking" | "parking_garage") {
            let bounds = building.polygon.bounds();
            let gates = passages.iter().filter(|p| overlaps(p.bounds, bounds)).map(|p| (&p.shape, p.clear));
            crate::garages::place(building, roads, ground, blocks, gates, &mut out);
        } else {
            clear(building, &passages, asphalt, blocks, &mut out, &mut notes);
        }
    }
    crate::tolls::canopies(inputs, roads, &mut out);
    ground_floors(inputs, &mut out);
    (out, notes)
}

/// The scan can predate a new building. Keep a mapped height or roof,
/// and reject a return incompatible with the known number of floors.
fn measured(v: &mut Volume) {
    let (Some(kind), Some(height), Some(rise)) = (v.tag("scan:roof"), v.metres("scan:height"), v.metres("scan:rise")) else { return };
    if v.height().is_some() || v.under.is_some() || v.base() > 0. || is_canopy(v.usage()) || is_small(v.usage())
        || v.tag("building:part").is_some() || v.tag("roof:shape").is_some() || height < 2.6 || rise > height * 0.5 { return; }
    if v.levels().is_some_and(|l| !(2.25..=5.).contains(&((height - rise) / l))) { return; }
    v.tags.insert("roof:shape".into(), kind.into());
    v.tags.insert("roof:height".into(), rise.to_string());
    v.tags.insert("height".into(), height.to_string());
    v.evidence = Evidence::Measured;
}

fn is_house(usage: &str) -> bool {
    matches!(usage, "house" | "detached" | "semidetached_house" | "bungalow" | "villa" | "cabin" | "farm" | "terrace")
}

fn is_canopy(usage: &str) -> bool {
    matches!(usage, "roof" | "carport" | "canopy")
}

fn is_small(usage: &str) -> bool {
    matches!(usage, "garage" | "garages" | "shed" | "hut" | "kiosk" | "service" | "toilets" | "container" | "carport" | "bunker" | "sty" | "boathouse" | "transformer_tower")
}

fn is_dwelling(usage: &str) -> bool {
    is_house(usage) || matches!(usage, "yes" | "apartments" | "residential" | "dormitory" | "hotel")
}

fn standing(f: &Feature) -> bool {
    const GONE: [&str; 8] = ["no", "ruins", "demolished", "construction", "proposed", "bridge", "underground", "collapsed"];
    let layer = f.tag("layer").and_then(|l| l.parse::<i32>().ok()).unwrap_or(0);
    let tower = one_of(f, "man_made", &["tower", "water_tower", "chimney", "silo", "storage_tank", "lighthouse", "cooling_tower", "gasometer", "bunker_silo"]);
    (f.tag("building").is_some_and(|b| !GONE.contains(&b)) || tower) && !hidden(f) && layer >= 0
}

/// Footprints without overlaps between a building and its parts.
fn volumes(inputs: &Inputs) -> Vec<Volume> {
    let half = P::splat(inputs.frame.side / 2. + MARGIN);
    let volume = |f: &Feature, tags: Tags, polygon: Polygon| Volume { id: f.id, evidence: f.evidence, tags, polygon, under: None, levels_evidence: f.evidence };
    let mut parts: Vec<(&Feature, Vec<Polygon>)> = vec![];
    // By extent: an outer way and its multipolygon are often both tagged.
    let mut outlines: BTreeMap<[i64; 4], (&Feature, Polygon)> = BTreeMap::new();
    let mut out = vec![];
    for f in &inputs.features {
        let polygon = match &f.geometry {
            Geometry::Area(polygon) => polygon.clone(),
            Geometry::Point(p) if one_of(f, "man_made", &["chimney", "water_tower", "lighthouse", "silo", "cooling_tower"]) => {
                let r = length(f, "diameter").unwrap_or(if f.is("man_made", "chimney") { 2.4 } else { 7. }) / 2.;
                Polygon::new(vec![(0..12).map(|i| p + P::from_angle(f64::from(i) * std::f64::consts::TAU / 12.) * r).collect()])
            }
            _ => continue,
        };
        let reach = polygon.bounds();
        if !overlaps(reach, [-half, half]) { continue; }
        if crate::garages::below_ground(f) { continue; }
        if f.tag("building:part").is_some_and(|p| p != "no") {
            if !hidden(f) { parts.push((f, Shape::union([polygon]).0)); }
        } else if standing(f) {
            let key = [reach[0].x, reach[0].y, reach[1].x, reach[1].y].map(|v| (v * 1000.).round() as i64);
            let twin = outlines.get(&key);
            if twin.is_none_or(|t| t.1.rings.len() < polygon.rings.len()) { outlines.insert(key, (f, polygon)); }
        }
    }
    let mut index = Segments::new(&inputs.frame);
    for (i, (_, polygons)) in parts.iter().enumerate() { index.area(polygons.iter().flat_map(|p| &p.rings), i as u32); }
    let mut parents: Vec<Option<&Feature>> = vec![None; parts.len()];
    let mut outlines: Vec<_> = outlines.into_values().collect();
    outlines.sort_by_key(|o| o.0.id);
    for (f, polygon) in outlines {
        let whole = Shape::union([polygon]);
        let mut inside = vec![];
        for i in index.around(whole.bounds()) {
            let polygons = &parts[i as usize].1;
            if polygons.first().is_some_and(|p| whole.contains(interior(p))) {
                parents[i as usize].get_or_insert(f);
                inside.push(i as usize);
            }
        }
        if inside.is_empty() {
            out.extend(whole.0.into_iter().map(|p| volume(f, f.tags.clone(), p)));
            continue;
        }
        let base = |i: usize| volume(parts[i].0, parts[i].0.tags.clone(), Polygon::default()).base();
        let merge = |high: bool| Shape::union(inside.iter().filter(|&&i| (base(i) > 0.) == high).flat_map(|&i| parts[i].1.iter().cloned()));
        let (grounded, raised) = (merge(false), merge(true));
        let covered = grounded.or(&raised);
        let left = whole.minus(&covered);
        if left.area() < whole.area() * 0.03 { continue; }
        // A scan fitted the whole footprint. Its ridge says nothing
        // about the shape or height of a remaining wing.
        let mut tags = f.tags.clone();
        tags.retain(|k, _| !k.starts_with("scan:"));
        out.extend(left.0.into_iter().map(|p| volume(f, tags.clone(), p)));
        // A steeple without a mapped lower half stands on its building. An
        // overhang at the height of a passage doesn't.
        for &i in &inside {
            let foot = base(i);
            if foot <= 6. { continue; }
            let hole = Shape(parts[i].1.clone()).minus(&grounded);
            if hole.area() < 0.5 * parts[i].1.iter().map(Polygon::area).sum::<f64>() { continue; }
            // Only the lowest of several on top of one another.
            if inside.iter().any(|&j| j != i && base(j) > 0. && base(j) < foot && parts[j].1.iter().any(|p| p.contains(interior(&hole.0[0])))) { continue; }
            out.extend(hole.0.into_iter().map(|p| Volume { under: Some(foot), ..volume(f, f.tags.clone(), p) }));
        }
    }
    for ((f, polygons), parent) in parts.into_iter().zip(parents) {
        let mut tags = f.tags.clone();
        // Looks carry over from the building, sizes don't.
        for (key, value) in parent.iter().flat_map(|p| &p.tags) {
            if matches!(key.as_str(), "building" | "building:colour" | "building:material" | "roof:colour" | "roof:material" | "amenity" | "parking") {
                tags.entry(key.clone()).or_insert_with(|| value.clone());
            }
        }
        out.extend(polygons.into_iter().map(|p| volume(f, tags.clone(), p)));
    }
    out.retain(|v| v.polygon.area() >= SMALLEST);
    out
}

/// Levels and years from an official register's points, where the map is
/// silent.
fn register(inputs: &Inputs, volumes: &mut [Volume]) {
    let mut entries: Points = Points::default();
    for (i, f) in inputs.features.iter().enumerate() {
        if let (Geometry::Point(p), true) = (&f.geometry, f.is("survey:register", "building")) { entries.push(*p, i as u32); }
    }
    for v in volumes.iter_mut().filter(|v| v.under.is_none() && !v.tags.contains_key("building:part")) {
        // A register point under a canopy belongs to the structure
        // below it. Its storey count says nothing about the canopy.
        if is_canopy(v.usage()) { continue; }
        let [lo, hi] = v.polygon.bounds();
        let mut inside: Vec<&Feature> = entries.within((lo + hi) / 2., lo.distance(hi) / 2.).filter(|e| v.polygon.contains(e.0))
            .map(|e| &inputs.features[e.1 as usize]).collect();
        // One outline may hold several entrances: the tallest counts.
        inside.sort_by_key(|f| (f.tag("building:levels").and_then(|l| l.parse::<u32>().ok()), f.id));
        let Some(entry) = inside.last() else { continue };
        if let Some(year) = entry.tag("start_date") { v.tags.entry("start_date".into()).or_insert_with(|| year.into()); }
        if v.levels().is_some() { continue; }
        if let Some(levels) = entry.tag("building:levels") {
            v.tags.insert("building:levels".into(), levels.into());
            v.levels_evidence = entry.evidence;
        }
    }
}

/// What the ground floor sells or serves, and how much it shows: shops have
/// windows, offices rarely.
fn trade(f: &Feature) -> Option<(u8, &str)> {
    if hidden(f) || one_of(f, "amenity", &["parking", "bicycle_parking", "shelter"]) { return None; }
    let is = |key: &str| f.tag(key).filter(|v| !matches!(*v, "no" | "vacant" | "yes"));
    let amenity = |list: &[&str]| f.tag("amenity").filter(|a| list.contains(a));
    is("shop").map(|v| (0, v)).or_else(|| f.is("shop", "yes").then_some((0, "shop")))
        .or_else(|| amenity(&FOOD).map(|v| (1, v)))
        .or_else(|| amenity(&["bank", "pharmacy", "post_office", "bureau_de_change", "cinema", "theatre", "library", "nightclub", "marketplace", "clinic", "doctors", "dentist", "veterinary", "kindergarten"]).map(|v| (2, v)))
        .or_else(|| is("craft").map(|v| (2, v))).or_else(|| is("office").map(|_| (3, "office"))).or_else(|| is("healthcare").map(|_| (3, "clinic")))
}

pub const FOOD: [&str; 8] = ["restaurant", "cafe", "bar", "pub", "fast_food", "ice_cream", "biergarten", "food_court"];

/// From what is mapped in a building or just outside its door.
fn ground_floors(inputs: &Inputs, out: &mut [Building]) {
    let mut walls = Segments::new(&inputs.frame);
    for (i, b) in out.iter().enumerate() { if b.min_height < 0.5 { walls.area(&b.polygon.rings, i as u32); } }
    let mut best: BTreeMap<u32, (u8, Id, &str)> = BTreeMap::new();
    for f in &inputs.features {
        let Some((rank, value)) = trade(f) else { continue };
        let owners = match &f.geometry {
            Geometry::Point(p) => match &walls.containing(*p)[..] { [] => walls.nearest(*p, 2.5).map(|n| n.1).into_iter().collect(), all => all.to_vec() },
            Geometry::Area(a) => walls.containing(interior(a)),
            Geometry::Line(_) => continue,
        };
        for i in owners {
            let new = (rank, f.id, value);
            best.entry(i).and_modify(|old| if new < *old { *old = new }).or_insert(new);
        }
    }
    for (i, (.., value)) in best { out[i as usize].ground_use = value.into(); }
}

/// A point inside, near the middle.
pub fn interior(polygon: &Polygon) -> P {
    let middle = polygon.centroid();
    if polygon.contains(middle) { return middle; }
    let mut cuts: Vec<f64> = polygon.rings.iter().flat_map(|r| (0..r.len()).filter_map(|i| {
        let (a, b) = (r[i], r[(i + 1) % r.len()]);
        ((a.y > middle.y) != (b.y > middle.y)).then(|| (b.x - a.x) * (middle.y - a.y) / (b.y - a.y) + a.x)
    })).collect();
    cuts.sort_by(f64::total_cmp);
    cuts.chunks_exact(2).max_by(|a, b| (a[1] - a[0]).total_cmp(&(b[1] - b[0]))).map_or(middle, |c| P::new((c[0] + c[1]) / 2., middle.y))
}

fn describe(inputs: &Inputs, v: &Volume, near: Option<f64>) -> Building {
    let usage = v.usage();
    let seed = hash(v.id.0, 1);
    let area = v.polygon.area();
    let at = interior(&v.polygon);
    let country = inputs.country_at(at);
    let south = southern(inputs, country, at);
    let size = 2. * oriented_box(&v.polygon.rings[0]).2;
    let boxy = v.polygon.rings.len() == 1 && ring_area(&v.polygon.rings[0]) > 0.86 * size.x * size.y;
    let compact = v.polygon.rings.len() == 1 && ring_area(&v.polygon.rings[0]) > 0.7 * size.x * size.y;
    let base = v.base();
    let church = matches!(usage, "church" | "chapel" | "cathedral" | "monastery" | "bell_tower" | "campanile" | "mosque" | "synagogue" | "temple");
    let canopy = is_canopy(usage);
    let small = is_small(usage) || area < 28.;
    let storey = match usage {
        "retail" | "supermarket" | "commercial" | "office" | "school" | "university" | "hospital" | "civic" | "public" | "government" => 3.5,
        "industrial" | "warehouse" | "manufacture" | "train_station" => 4.5,
        _ => 3.,
    };
    // Of an unknown building, up to its eaves: metres.
    let guess = || -> f64 {
        let levels = match usage {
            _ if canopy => return if usage == "carport" { 2.6 } else if area > 150. { 5.4 } else { 3.2 },
            "chimney" => return 30., "water_tower" | "tower" | "lighthouse" | "bell_tower" | "campanile" | "cooling_tower" => return 24.,
            "silo" | "storage_tank" | "gasometer" => return 9., "greenhouse" => return 3.4, "transformer_tower" => return 7.,
            _ if church => return if area > 600. { 15. } else if area > 200. { 11. } else { 6. },
            "stadium" | "grandstand" => return 11., "sports_hall" | "sports_centre" | "hangar" => return 9., "barn" | "stable" | "farm_auxiliary" => return 5.5,
            "industrial" | "warehouse" | "manufacture" | "train_station" => return if area > 1500. { 9.5 } else { 6.5 },
            "supermarket" => return 6., "retail" if area > 1200. => return 7.,
            _ if small => return between(seed, 2, 2.5, 3.),
            _ if is_house(usage) => 2.,
            "retail" | "kindergarten" | "public" | "civic" => 2., "school" | "commercial" => 3.,
            "parking" | "parking_garage" => crate::garages::guess(inputs, &v.polygon, &v.tags),
            "apartments" | "residential" | "dormitory" => if area < 150. { 3. } else if chance(seed, 3) < 0.6 { 4. } else { 5. },
            "hotel" | "hospital" | "office" | "university" | "government" => if area < 250. { 3. } else { 5. },
            _ if area < 60. => 1., _ if area < 200. => 2., _ if area < 420. => 3., _ => 4.,
        };
        levels * storey + 0.4
    };
    let tagged = v.tag("roof:shape").map(|s| match s {
        "flat" | "sawtooth" | "skillion" | "lean_to" | "round" | "many" => Roof::Flat,
        "pyramidal" | "onion" | "dome" | "cone" | "conical" | "spherical" => Roof::Pyramidal,
        "hipped" | "mansard" | "half-hipped" | "side_hipped" => Roof::Hipped,
        _ if boxy => Roof::Gabled,
        _ => Roof::Hipped,
    });
    let written = v.height();
    let tall = written.map_or_else(|| v.levels().map_or(0., |l| l * storey), |h| h - base);
    // Clay tiles need a slope.
    let photo = inputs.photo.as_ref().and_then(|p| roof_in(p, &v.polygon));
    let tiled = photo.is_some_and(|c| { let [r, _, b] = channels(c); r > b * 1.35 });
    let roof = tagged.unwrap_or_else(|| match usage {
        "tower" | "bell_tower" | "campanile" if church && size.y < 9. => Roof::Pyramidal,
        _ if church && boxy => Roof::Gabled,
        _ if church && compact => Roof::Hipped,
        "parking" | "parking_garage" => Roof::Flat,
        _ if v.under.is_some() || canopy || small || tall > 19. || base > 0. => Roof::Flat,
        "barn" | "stable" | "farm_auxiliary" | "farm" if boxy && size.y <= 18. => Roof::Gabled,
        _ if tiled && compact && size.y <= 22. => if boxy && size.y <= 14. && chance(seed, 5) < 0.4 { Roof::Gabled } else { Roof::Hipped },
        // A modern block says so by its depth and length.
        _ if is_dwelling(usage) && size.y <= 16. && size.x < 60. => {
            let flat = match v.tag("start_date").and_then(year) {
                Some(year) if year >= 1965 => if is_house(usage) { 0.25 } else { 0.65 },
                Some(_) => 0.06,
                None => if is_house(usage) { 0.12 } else if area > 350. { 0.45 } else { 0.2 },
            };
            if chance(seed, 4) < flat || !compact { Roof::Flat } else if boxy && chance(seed, 5) < if south { 0.3 } else { 0.65 } { Roof::Gabled } else { Roof::Hipped }
        }
        _ => Roof::Flat,
    });
    let pitch = v.metres("roof:angle").filter(|a| (3.0..75.).contains(a)).map_or(match (church, south) {
        (true, _) => 1.,
        (_, true) => 0.42,
        _ => 0.7,
    }, |a| a.to_radians().tan());
    let sloped = roof != Roof::Flat;
    let mut rise = match (sloped, v.metres("roof:height"), v.metres("roof:levels").filter(|l| *l > 0.)) {
        (false, ..) => 0.,
        (_, Some(h), _) => h,
        (_, _, Some(l)) => l * 2.6,
        _ if matches!(v.tag("roof:shape"), Some("onion" | "cone" | "conical")) => size.y * 1.3,
        _ if roof == Roof::Pyramidal && church => size.y * 1.1,
        _ => (size.y / 2. * pitch).clamp(0.8, if church { 9. } else { 6. }),
    };
    let (total, evidence) = match (v.under, written, v.levels()) {
        (Some(top), ..) => (top, Evidence::Inferred),
        (_, Some(h), _) => (h, if v.tag("height").is_some() || v.tag("building:height").is_some() { v.evidence } else { Evidence::Inferred }),
        (.., Some(l)) => ((l * storey + 0.4 + rise).max(base + 2.5), v.levels_evidence),
        _ if near.is_some() && !church && !canopy && !small && is_dwelling(usage) => {
            // Rounded to storeys, with some life in it.
            let levels = (near.unwrap_or(0.) / 3.1 + between(seed, 6, -0.6, 0.6)).round().max(1.);
            (base + (levels * storey + 0.4).max(rise + 2.6), Evidence::Inferred)
        }
        _ => (base + guess() + rise, Evidence::Inferred),
    };
    let total = if total <= base + 0.2 { base + if canopy { 0.4 } else { 3. } } else { total };
    // Someone has to fit below.
    let base = if canopy && base == 0. { (total - rise - 0.35).max(HEADROOM.min(total - 0.2)) } else { base };
    rise = rise.min((total - base) * if church || roof == Roof::Pyramidal { 0.85 } else { 0.55 });
    let walls = matches!(usage, "chimney" | "silo" | "storage_tank" | "gasometer" | "cooling_tower" | "garages" | "garage" | "bell_tower" | "campanile" | "transformer_tower" | "bunker" | "shed");
    let levels = if canopy || walls { 0. } else { v.levels().unwrap_or_else(|| ((total - base - rise) / storey).round().max(1.)) };
    let (wall_rgb, roof_rgb) = colours(v, usage, [south, sloped, church], country, photo, seed);
    Building {
        id: v.id, polygon: v.polygon.clone(), height: total, min_height: base, levels: levels.round() as u32, roof: if rise < 0.3 { Roof::Flat } else { roof },
        roof_height: if rise < 0.3 { 0. } else { rise }, wall_rgb, roof_rgb, front: front(v, usage, [south, rise >= 0.3, church], levels, seed), usage: usage.into(), height_evidence: evidence,
        levels_evidence: if v.levels().is_some() && levels > 0. { v.levels_evidence } else { Evidence::Inferred }, ground_use: String::new(),
        built: v.tag("start_date").map_or([0; 2], years),
    }
}

/// What people built for this use, then and there. Without a year a pitched
/// roof speaks for an old house.
fn front(v: &Volume, usage: &str, [south, sloped, church]: [bool; 3], levels: f64, seed: u64) -> Front {
    let year = v.tag("start_date").and_then(year);
    let old = year.map_or(sloped, |y| y < 1945);
    let modern = |glass: f64| if chance(seed, 8) < glass { Front::Glass } else if chance(seed, 9) < 0.6 { Front::Modern } else { Front::Plain };
    match v.tag("building:material") {
        Some("glass") => return Front::Glass,
        Some("stone" | "sandstone" | "limestone") if levels < 3. => return Front::Stone,
        _ => {}
    }
    match usage {
        _ if church => Front::Stone,
        "tower" | "castle" | "city_gate" | "ruins" => Front::Stone,
        "industrial" | "warehouse" | "manufacture" | "hangar" | "sports_hall" | "sports_centre" | "stadium" | "grandstand" | "barn" | "supermarket" => Front::Hall,
        _ if is_house(usage) || levels < 3. => if old || chance(seed, 9) < 0.55 { Front::Stucco } else { Front::Plain },
        "office" | "commercial" if !old => modern(if year.is_some_and(|y| y > 1985) { 0.45 } else { 0.18 }),
        _ if old => if chance(seed, 8) < if south { 0.6 } else { 0.4 } { Front::Palace } else { Front::Stucco },
        _ => modern(0.04),
    }
}

/// Whether render and roofs look Italian: also in Ticino and Moesa.
fn southern(inputs: &Inputs, country: Country, p: P) -> bool {
    let (lat, lon) = inputs.frame.unproject(p);
    country == Country::IT && !(lat > 46.35 && (10.4..12.5).contains(&lon)) || country == Country::CH && lat < 46.55 && (8.38..9.32).contains(&lon)
}

fn colours(v: &Volume, usage: &str, [south, sloped, church]: [bool; 3], country: Country, photo: Option<u32>, seed: u64) -> (u32, u32) {
    let pick = |salt: u64, palette: &[u32]| {
        let c = palette[(hash(seed, salt) % palette.len() as u64) as usize];
        let light = between(seed, salt + 1, 0.94, 1.04);
        pack(channels(c).map(|v| v * light))
    };
    const RENDER: [u32; 9] = [0xe9e4d8, 0xe4dccb, 0xdcd5c6, 0xefebe2, 0xd9cfb8, 0xe6d9b8, 0xd8d6d0, 0xcfc6b6, 0xe2cfb8];
    const WARM: [u32; 10] = [0xe8d3a6, 0xe3c48f, 0xdcb887, 0xe0b9a0, 0xd9a98f, 0xecdcbf, 0xf0e6d2, 0xe6cbb0, 0xd4b48a, 0xe9dfcf];
    let wall = v.tag("building:colour").and_then(colour).or_else(|| Some(match v.tag("building:material")? {
        "brick" => 0xa9705a, "wood" | "timber_framing" => 0x94704f, "stone" | "sandstone" | "limestone" => 0xb9ae98,
        "glass" => 0x8fa3ad, "concrete" => 0xb7b5af, "metal" | "steel" => 0xa9adb0, _ => return None,
    })).map_or_else(|| match usage {
        "industrial" | "warehouse" | "manufacture" | "hangar" | "storage_tank" | "silo" => pick(10, &[0xc9cbca, 0xb9bdbe, 0xd6d4cd, 0xa9b0b3]),
        "chimney" => pick(10, &[0xa6705a, 0xb8b4ac]),
        "office" | "commercial" | "parking" | "parking_garage" | "supermarket" | "retail" => pick(10, &[0xcfcdc6, 0xbfc1c0, 0xdcd8ce, 0xb6b2a8, 0xe2e0da]),
        "barn" | "stable" | "farm_auxiliary" | "hut" | "shed" | "cabin" => pick(10, &[0x8e7258, 0x7d6650, 0xa08a70, 0xb3a591]),
        "greenhouse" => 0xc4d3d0,
        _ if church => pick(10, if south { &[0xe6d9bd, 0xcdc0a6, 0xe9dfcb] } else { &[0xe8e4da, 0xc9c0ac, 0xd8d2c4] }),
        _ if south => pick(10, &WARM),
        _ => pick(10, &RENDER),
    }, plausible);
    let roof = v.tag("roof:colour").and_then(colour).or_else(|| Some(match v.tag("roof:material")? {
        "roof_tiles" | "tile" | "tiles" if !south => 0x9a5a45, "roof_tiles" | "tile" | "tiles" => 0xb06f52,
        "slate" | "stone" => 0x62666b, "metal" | "metal_sheet" | "tin" | "zinc" => 0x9aa1a4, "copper" => 0x7fa08f, "grass" | "plants" => 0x7d8a5c,
        "concrete" | "gravel" => 0xa5a39d, "tar_paper" | "bitumen" => 0x77777a, "glass" => 0xa9bcc0, "wood" => 0x86705a, "thatch" => 0x9d8a62, _ => return None,
    })).or(photo).map_or_else(|| match (sloped, south) {
        (true, true) => pick(20, &[0xb5714f, 0xa9654a, 0xbd8060, 0x9f6650, 0xb98a6c]),
        (true, _) if country == Country::FR => pick(20, &[0x6a6e76, 0x767a80, 0x9b6a54]),
        (true, _) => pick(20, &[0x95543f, 0x854a3b, 0x9f6650, 0x7a5347, 0x6b5a55, 0x5f5e60]),
        _ => pick(20, &[0xa8a59d, 0x98968f, 0xb5b2aa, 0x8a8a88]),
    }, plausible);
    (wall, roof)
}

/// The median colour within a footprint, if it is mostly one roof: not a
/// tree over it, a deep shadow or a terrace full of things.
fn roof_in(photo: &Photo, polygon: &Polygon) -> Option<u32> {
    let [lo, hi] = polygon.bounds();
    let step = ((hi - lo).max_element() / 14.).max(photo.resolution * 2.).max(0.4);
    let n = ((hi - lo) / step).floor();
    let mut found: Vec<[f32; 3]> = vec![];
    let mut tried = 0;
    for y in 0..=n.y as i32 {
        for x in 0..=n.x as i32 {
            let p = lo + (P::new(f64::from(x), f64::from(y)) + 0.5) * step;
            if !polygon.contains(p) { continue; }
            tried += 1;
            let Some(c) = photo.at(p) else { continue };
            let sum: f32 = c.iter().sum();
            if (130.0..690.).contains(&sum) && c[1] < c[0] * 1.06 + 4. { found.push(c); }
        }
    }
    if found.len() < 6 || found.len() * 5 < tried * 2 { return None; }
    let median = |mut v: Vec<f32>| { v.sort_by(f32::total_cmp); v[v.len() / 2] };
    let c: [f32; 3] = std::array::from_fn(|i| median(found.iter().map(|c| c[i]).collect()));
    let off = median(found.iter().map(|f| (0..3).map(|i| (f[i] - c[i]).abs()).fold(0., f32::max)).collect());
    if off > 34. { return None; }
    // Half the way from the photo's exposure to an average one.
    let mean = f64::from(c.iter().sum::<f32>()) / 3.;
    Some(pack(c.map(|v| f64::from(v) * mean.clamp(88., 176.) / mean)))
}

struct Passage {
    shape: Shape,
    bounds: [P; 2],
    clear: f64,
}

/// Ways through and along buildings.
fn passages(inputs: &Inputs, roads: &Roads) -> Vec<Passage> {
    let by_id: BTreeMap<Id, &Road> = roads.roads.iter().map(|r| (r.id, r)).collect();
    inputs.features.iter().filter_map(|f| {
        let Geometry::Line(nodes) = &f.geometry else { return None };
        let class = f.tag("highway").or_else(|| f.tag("railway").map(|_| "rail"))?;
        if !f.is("tunnel", "building_passage") && !one_of(f, "covered", &["arcade", "colonnade"]) || nodes.len() < 2 { return None; }
        let mut line: Vec<P> = nodes.iter().map(|n| n.1).collect();
        // Past the walls, where mappers put its ends.
        let n = line.len();
        let (first, last) = ((line[0] - line[1]).normalize_or_zero(), (line[n - 1] - line[n - 2]).normalize_or_zero());
        line[0] += first * 0.8;
        line[n - 1] += last * 0.8;
        let foot = matches!(class, "footway" | "path" | "steps" | "pedestrian" | "cycleway" | "corridor");
        let width = by_id.get(&f.id).map(|r| r.width + 0.8).or_else(|| length(f, "width")).unwrap_or(if foot { 2.8 } else { 4.4 }).clamp(1.5, 24.);
        let shape = stroke(&line, width, Cap::Butt);
        let clear = length(f, "maxheight").map_or(if foot { ARCADE } else { GATE }, |h| (h + 0.2).clamp(2.4, 6.));
        Some(Passage { bounds: shape.bounds(), shape, clear })
    }).collect()
}

pub(super) fn thick(shape: Shape) -> Vec<Polygon> {
    shape.0.into_iter().map(|p| Polygon::new(p.rings.iter().map(|r| {
        // From an end of the longest edge, since a ring has no fixed ends.
        let i = (0..r.len()).max_by(|&i, &j| r[i].distance(r[(i + 1) % r.len()]).total_cmp(&r[j].distance(r[(j + 1) % r.len()]))).unwrap_or(0);
        let mut turned: Vec<P> = r[i..].iter().chain(&r[..=i]).copied().collect();
        turned = simplify(&turned, 0.12);
        turned
    }).filter(|r| r.len() > 3).collect()))
        .filter(|p| !p.rings.is_empty() && p.area() >= SMALLEST && !Shape::from(p.clone()).buffer(-0.4).is_empty()).collect()
}

/// Makes room for roads: a gate through the building where one was mapped or
/// the road plainly runs through, else a wall moved back.
fn clear(b: Building, passages: &[Passage], asphalt: &Segments, blocks: &Blocks, out: &mut Vec<Building>, notes: &mut Vec<Note>) {
    let reach = b.polygon.bounds();
    if b.min_height >= HEADROOM { return out.push(b); }
    let gates: Vec<&Passage> = passages.iter().filter(|p| overlaps(p.bounds, reach)).collect();
    let close = asphalt.contains(interior(&b.polygon)) || b.polygon.rings.iter().any(|r| (0..r.len()).any(|i| {
        let (p, q) = (r[i], r[(i + 1) % r.len()]);
        let n = p.distance(q).ceil().max(1.);
        (0..n as u32).any(|k| asphalt.within(p.lerp(q, f64::from(k) / n), 0.3))
    }));
    if gates.is_empty() && !close { return out.push(b); }
    let whole = Shape::from(b.polygon.clone());
    let road = if close { blocks.near([reach[0] - 1., reach[1] + 1.]).buffer(0.3) } else { Shape::default() };
    let driven = whole.and(&road);
    let mut hole = Shape::default();
    let mut height = f64::INFINITY;
    for gate in &gates {
        let part = whole.and(&gate.shape);
        if part.area() < 1. { continue; }
        hole = hole.or(&part);
        height = height.min(gate.clear);
    }
    let mapped = !hole.is_empty();
    if !mapped && driven.area() < 0.05 { return out.push(b); }
    let hole = hole.or(&driven);
    let rest = thick(whole.minus(&hole));
    let left: f64 = rest.iter().map(Polygon::area).sum();
    let through = rest.iter().filter(|p| p.area() > whole.area() * 0.08).count() > 1 || left < whole.area() * 0.5 && whole.area() > 60.;
    let height = if height.is_finite() { height } else { GATE }.min(b.height - b.roof_height - 0.8);
    if height > 2. && (mapped || through && b.height > 6.) {
        if !mapped { notes.push(Note { at: interior(&b.polygon), stage: "environment", text: format!("{} spans a road without a mapped passage", b.id.describe()) }); }
        // The upper floors stay whole, so the roof does too. Their supports
        // reach a little into them: each stands on its own ground.
        out.extend(rest.into_iter().map(|polygon| Building { polygon, height: height + 0.3, roof: Roof::Flat, roof_height: 0., levels: 1, ..b.clone() }));
        out.push(Building { min_height: height, ..b });
        return;
    }
    if rest.is_empty() || left < whole.area() * 0.5 {
        notes.push(Note { at: interior(&b.polygon), stage: "environment", text: format!("{} lies mostly on a road", b.id.describe()) });
    }
    out.extend(rest.into_iter().map(|polygon| Building { polygon, ..b.clone() }));
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Kind};

    fn feature(id: u64, tags: &[(&str, &str)], [x, y, w, d]: [f64; 4]) -> Feature {
        Feature {
            id: Id::new(Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped,
            tags: tags.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect(),
            geometry: Geometry::Area(Polygon::rectangle([P::new(x, y), P::new(x + w, y + d)])),
        }
    }

    fn run(features: Vec<Feature>, asphalt: Shape) -> Vec<Building> {
        let inputs = Inputs { features, ..fixture::town() };
        let (edges, blocks) = (Segments::of(&inputs.frame, &asphalt), Blocks::new(&inputs.frame, &asphalt));
        let ground = Ground::new(&inputs.frame, &inputs.terrain);
        build(&inputs, &Roads { asphalt, ..Default::default() }, &ground, &edges, &blocks, 0., &[]).0
    }

    #[test]
    fn tags_decide_sizes_before_guesses() {
        let b = run(vec![
            feature(1, &[("building", "apartments"), ("building:levels", "5"), ("roof:shape", "gabled"), ("roof:levels", "1")], [0., 0., 30., 12.]),
            feature(2, &[("building", "office"), ("height", "31 m"), ("building:colour", "#808080")], [50., 0., 26., 22.]),
            feature(3, &[("building", "roof")], [100., 0., 20., 10.]),
            feature(4, &[("building", "yes")], [150., 0., 1.5, 2.]),
            feature(5, &[("building", "yes"), ("location", "underground")], [170., 0., 20., 20.]),
        ], Shape::default());
        assert_eq!(b.len(), 3);
        assert_eq!((b[0].roof, b[0].levels, b[0].height_evidence), (Roof::Gabled, 5, Evidence::Mapped));
        assert!((b[0].height - 18.).abs() < 0.01 && (b[0].roof_height - 2.6).abs() < 1e-9);
        assert_eq!((b[1].height, b[1].wall_rgb, b[1].roof), (31., 0x808080, Roof::Flat));
        assert!(b[2].min_height >= HEADROOM && b[2].levels == 0 && b[2].height > b[2].min_height);
        assert_eq!(b[2].height_evidence, Evidence::Inferred);
    }

    #[test]
    fn the_storeys_of_a_register_entry_do_not_raise_its_canopy() {
        let mut entry = feature(2, &[("survey:register", "building"), ("building:levels", "5")], [0.; 4]);
        entry.geometry = Geometry::Point(P::new(8., 4.));
        let roof = feature(1, &[("building", "roof")], [0., 0., 16., 8.]);
        let b = run(vec![roof, entry], Shape::default());
        assert_eq!(b[0].height, 3.2);
        assert_eq!(b[0].height_evidence, Evidence::Inferred);
    }

    #[test]
    fn parts_replace_their_parent() {
        let b = run(vec![
            feature(1, &[("building", "church"), ("height", "40")], [0., 0., 40., 16.]),
            feature(2, &[("building:part", "yes"), ("height", "12")], [0., 0., 30., 16.]),
            feature(3, &[("building:part", "tower"), ("height", "40"), ("min_height", "15")], [30., 4., 8., 8.]),
        ], Shape::default());
        let volume = |p: P| -> Vec<(f64, f64)> { let mut v: Vec<_> = b.iter().filter(|b| b.polygon.contains(p)).map(|b| (b.min_height, b.height)).collect(); v.sort_by(|a, b| a.0.total_cmp(&b.0)); v };
        assert_eq!(volume(P::new(10., 8.)), [(0., 12.)]);
        // The steeple gets the lower half nobody mapped.
        assert_eq!(volume(P::new(34., 8.)), [(0., 15.), (15., 40.)]);
        assert_eq!(volume(P::new(39., 2.)), [(0., 40.)]);
    }

    #[test]
    fn measured_roofs_yield_to_mapping_and_incompatible_storeys() {
        let house = |extra: (&str, &str)| {
            let tags = [("building", "apartments"), ("scan:height", "15.5"), ("scan:rise", "3.25"), ("scan:roof", "gabled"), extra];
            run(vec![feature(1, &tags, [0., 0., 22., 14.])], Shape::default()).remove(0)
        };
        let b = house(("building:levels", "4"));
        assert_eq!((b.height_evidence, b.height, b.roof, b.roof_height, b.levels), (Evidence::Measured, 15.5, Roof::Gabled, 3.25, 4));
        let tagged = house(("height", "12"));
        assert_eq!((tagged.height_evidence, tagged.height), (Evidence::Mapped, 12.));
        assert_eq!(house(("roof:shape", "flat")).roof, Roof::Flat);
        let newer = house(("building:levels", "8"));
        assert_eq!(newer.height_evidence, Evidence::Mapped);
        assert!(newer.height > 23.);
    }

    #[test]
    fn neighbours_inform_heights() {
        let mut all: Vec<_> = (0..5).map(|i| feature(i + 1, &[("building", "apartments"), ("building:levels", "7")], [30. * i as f64, 0., 20., 14.])).collect();
        all.push(feature(9, &[("building", "apartments")], [60., 30., 20., 14.]));
        let b = run(all, Shape::default());
        let guess = b.last().unwrap();
        assert!((6..=8).contains(&guess.levels) || guess.height > 17., "{guess:?}");
        assert_eq!(guess.height_evidence, Evidence::Inferred);
    }

    #[test]
    fn roads_cut_slivers_and_open_passages() {
        let road = |a: [f64; 2], b: [f64; 2]| Shape::from(Polygon::rectangle([P::from(a), P::from(b)]));
        let block = feature(1, &[("building", "apartments"), ("height", "17"), ("roof:shape", "flat")], [0., 0., 80., 20.]);
        let trimmed = run(vec![block.clone()], road([-10., -5.], [90., 1.5]));
        assert_eq!(trimmed.len(), 1);
        assert!((trimmed[0].polygon.bounds()[0].y - 1.8).abs() < 0.01 && trimmed[0].height == 17.);
        let gate = run(vec![block.clone()], road([35., -10.], [45., 40.]));
        assert_eq!(gate.len(), 3);
        assert!(gate.iter().all(|b| b.min_height >= HEADROOM || !b.polygon.contains(P::new(40., 10.))));
        assert!((gate[2].polygon.area() - 1600.).abs() < 0.1);
        let way = Feature {
            id: Id::new(Kind::OsmWay, 7), tags: [("highway", "footway"), ("tunnel", "building_passage")].map(|(k, v)| (k.into(), v.into())).into(),
            geometry: Geometry::Line(vec![(1, P::new(20., 0.)), (2, P::new(20., 20.))]), ..block.clone()
        };
        let foot = run(vec![block, way], Shape::default());
        assert!(foot.len() == 3 && foot[2].min_height == ARCADE);
    }

    fn block_polygon(f: &Feature) -> Polygon {
        let Geometry::Area(p) = &f.geometry else { unreachable!() };
        p.clone()
    }

    #[test]
    fn a_courtyard_survives_its_duplicate_outline() {
        let outline = feature(1, &[("building", "yes")], [0., 0., 40., 40.]);
        let mut relation = feature(2, &[("building", "yes")], [0., 0., 40., 40.]);
        relation.geometry = Geometry::Area(Polygon::new(vec![block_polygon(&outline).rings[0].clone(), Polygon::rectangle([P::splat(10.), P::splat(30.)]).rings[0].clone()]));
        let b = run(vec![outline, relation], Shape::default());
        assert!(b.len() == 1 && !b[0].polygon.contains(P::splat(20.)) && (b[0].polygon.area() - 1200.).abs() < 0.1);
    }
}
