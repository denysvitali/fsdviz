//! Trees and shrubs: the mapped ones, and plausible ones where a wood or park
//! is mapped as an area.
use crate::index::{between, chance, hash, stations, Lattice, Points, Segments};
use crate::land::{is_track, leafy, path, tone};
use crate::tags::{hidden, length, one_of};
use crate::{prop, Site, CLEAR};
use map_core::{Country, Evidence, Feature, Geometry, Material, Model, Photo, Polygon, Prop, P};
use std::f64::consts::TAU;

/// Cells of the lattice along a unit's edge that hold a tree at most, about
/// 6.6 m each.
const SPOTS: i64 = 256;
const CONIFERS: [&str; 17] = [
    "picea", "pinus", "abies", "larix", "cedrus", "cupressus", "thuja", "taxus", "sequoia", "sequoiadendron", "metasequoia", "juniperus",
    "chamaecyparis", "calocedrus", "cryptomeria", "pseudotsuga", "araucaria",
];
const PALMS: [&str; 7] = ["trachycarpus", "phoenix", "washingtonia", "chamaerops", "arecaceae", "butia", "palm"];

/// The model, and the genus in lower case.
fn kind(f: &Feature) -> Option<(Model, String)> {
    let name = ["genus", "species", "taxon", "genus:en", "species:en"].iter().find_map(|k| f.tag(k)).unwrap_or("").to_lowercase();
    let genus = name.split([' ', ';', '-']).next().unwrap_or("").to_string();
    let model = if PALMS.contains(&genus.as_str()) || name.contains("palm") || f.is("leaf_type", "palm") {
        Model::TreePalm
    } else if CONIFERS.contains(&genus.as_str()) || f.is("leaf_type", "needleleaved") {
        Model::TreeConifer
    } else if !genus.is_empty() || f.is("leaf_type", "broadleaved") {
        Model::TreeBroadleaf
    } else {
        return None;
    };
    Some((model, genus))
}

/// Height and crown, from tags as far as there are any.
fn size(f: &Feature, model: Model, genus: &str, seed: u64) -> [f64; 2] {
    let slim = genus == "cupressus" || f.tag("species").is_some_and(|s| s.contains("Fastigiata") || s.contains("Italica"));
    let ratio = match model {
        Model::TreePalm => between(seed, 1, 0.4, 0.55),
        _ if slim => 0.2,
        Model::TreeConifer => between(seed, 1, 0.34, 0.46),
        _ => between(seed, 1, 0.62, 0.85),
    };
    let crown = length(f, "diameter_crown").filter(|d| *d < 40.);
    let girth = length(f, "circumference").filter(|c| *c < 12.);
    let height = length(f, "height").filter(|h| *h < 60.).or_else(|| crown.map(|c| (c / ratio).clamp(3., 30.)))
        .or_else(|| girth.map(|c| (4. + 8. * c).min(28.)))
        .unwrap_or_else(|| match model { Model::TreePalm => between(seed, 2, 4., 8.), Model::TreeConifer => between(seed, 2, 9., 17.), _ => between(seed, 2, 6., 12.) });
    [height, crown.unwrap_or(height * ratio).clamp(0.6, 26.)]
}

/// Up to the leaves of a tree that a scan shows as an umbrella: green in winter,
/// with a wide and shallow crown on a bare trunk, as stone pines grow.
fn umbrella(f: &Feature, [height, width]: [f64; 2]) -> Option<f64> {
    /// Returns of the laser, which bare planes don't reach and conifers mostly do.
    const EVERGREEN: f64 = 55.;
    let foot = length(f, "scan:foot")?;
    let deep = height - foot;
    (f.tag("scan:shine")?.parse::<f64>().ok()? >= EVERGREEN && height > 9. && foot > 0.5 * height && width > 0.5 * height && deep < 0.75 * width).then_some(foot)
}

fn scanned(f: &Feature) -> bool {
    f.is("scan", "yes")
}

/// Trees that map-ingest found in a laser scan, and where it looked.
struct Scan<'a> {
    features: Vec<&'a Feature>,
    trees: Points,
    sheets: Vec<&'a Polygon>,
}

impl<'a> Scan<'a> {
    fn new(site: &Site<'a>) -> Self {
        let mut out = Self { features: vec![], trees: Points::default(), sheets: vec![] };
        for f in &site.inputs.features {
            match &f.geometry {
                Geometry::Point(p) if scanned(f) => {
                    out.trees.push(*p, out.features.len() as u32);
                    out.features.push(f);
                }
                Geometry::Area(area) if f.is("scan:coverage", "tree") => out.sheets.push(area),
                _ => {}
            }
        }
        out
    }

    fn covers(&self, p: P) -> bool {
        self.sheets.iter().any(|s| s.contains(p))
    }

    fn size(&self, i: u32) -> [f64; 2] {
        let f = self.features[i as usize];
        [length(f, "height").unwrap_or(8.).clamp(2., 60.), length(f, "diameter_crown").unwrap_or(5.).clamp(0.8, 26.)]
    }
}

/// Photos are newer than scans: whether one shows bright, bare ground where
/// the crown was.
fn felled(photo: &Photo, p: P, width: f64) -> bool {
    let (mut bare, mut all) = (0, 0);
    for y in -2..=2 {
        for x in -2..=2 {
            let Some(c) = photo.at(p + P::new(f64::from(x), f64::from(y)) * width * 0.14) else { return false };
            all += 1;
            bare += i32::from(!leafy(c) && c.iter().sum::<f32>() > 330.);
        }
    }
    bare * 10 > all * 8
}

pub fn props(site: &Site, out: &mut Vec<Prop>) {
    // Tunnel lanes are absent from the surface asphalt index. At a
    // portal the rendered roof can stand well above the bare terrain.
    let mut tunnels = None;
    for (i, d) in site.roads.decks.iter().enumerate() {
        if d.structure != map_core::Structure::Tunnel { continue; }
        let index = tunnels.get_or_insert_with(|| Segments::new(&site.inputs.frame));
        index.area(d.outline.0.iter().flat_map(|p| &p.rings), i as u32);
    }
    let mut taken = Points::default();
    for p in out.iter() { taken.push(p.at, 0); }
    let mut mapped = Points::default();
    let mut place = |at: P, seed: u64, model: Model, [height, width]: [f64; 2], evidence: Evidence| {
        // A crown doesn't grow into a wall.
        let room = site.solids.nearest(at, width / 2.).map_or(width, |(.., d)| (2. * d + 0.8).min(width));
        if let Some(index) = &tunnels {
            let exposed = |i: u32| {
                let deck = &site.roads.decks[i as usize];
                let depth = site.ground.floor(at) - deck.height(at);
                depth + height >= 0. && !deck.bore.buried(depth)
            };
            if index.nearest_of(at, room * 0.5, exposed).is_some() || index.containing(at).into_iter().any(exposed) { return; }
        }
        out.push(prop(model, at, chance(seed, 9) * TAU, [height, room], evidence));
    };
    let scan = Scan::new(site);
    let mut umbrellas: Vec<(P, f64)> = vec![];
    let mut rows = Points::default();
    for f in &site.inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        let shrub = f.is("natural", "shrub");
        if !shrub && !f.is("natural", "tree") || hidden(f) || scanned(f) { continue; }
        let Some(at) = site.beside(p, CLEAR, 1.6) else { continue };
        if !site.free(at, CLEAR - 0.01, 0.35, 3.) { continue; }
        mapped.push(at, 0);
        if !site.owns_near(at) || taken.any(at, 0.7) { continue; }
        let seed = hash(f.id.0, 30);
        if shrub {
            let h = length(f, "height").unwrap_or(between(seed, 1, 0.9, 1.7)).min(4.);
            place(at, seed, Model::Shrub, [h, h * 1.15], f.evidence);
            continue;
        }
        let known = kind(f);
        let (mut model, genus) = known.clone().unwrap_or((Model::TreeBroadleaf, String::new()));
        // The map knows the species, the scan how it has grown.
        let found = scan.trees.within(p, 2.5).min_by(|a, b| a.0.distance(p).total_cmp(&b.0.distance(p))).filter(|_| f.tag("height").is_none()).map(|(_, i)| i);
        let grown = found.map(|i| scan.size(i));
        if let (Some(i), Some(size)) = (found, grown) {
            // Unless the map says it is something else.
            if let Some(crown) = umbrella(scan.features[i as usize], size).filter(|_| known.as_ref().is_none_or(|k| k.0 == Model::TreeConifer)) {
                model = Model::TreeConifer;
                umbrellas.push((at, crown));
            }
        }
        place(at, seed, model, grown.unwrap_or_else(|| size(f, model, &genus, seed)), f.evidence);
    }
    for (i, f) in scan.features.iter().enumerate() {
        let Geometry::Point(p) = f.geometry else { continue };
        let Some(at) = site.beside(p, CLEAR, 1.6) else { continue };
        let [height, width] = scan.size(i as u32);
        if mapped.any(p, 2.5) || mapped.any(at, 1.5) || !site.free(at, CLEAR - 0.01, 0.35, height) || site.inputs.photo.as_ref().is_some_and(|photo| felled(photo, p, width)) { continue; }
        // Nobody sees every tree of a wood from its road. The search stays
        // within what both of two neighbouring units know.
        let seed = hash(f.id.0, 32);
        let mut thin = 1.;
        if site.land.at(p) == Some(Material::Woodland) {
            let far = site.lines.nearest(p, 200.).map_or(200., |(.., d)| d);
            thin = 1. - 0.7 * ((far - 40.) / 110.).clamp(0., 1.);
        }
        if chance(seed, 3) >= thin { continue; }
        rows.push(at, 0);
        if !site.owns_near(at) || taken.any(at, 0.7) { continue; }
        let crown = umbrella(f, [height, width]);
        let model = if crown.is_some() { Model::TreeConifer } else { kind(f).map_or(Model::TreeBroadleaf, |k| k.0) };
        place(at, seed, model, [height, width * (1. + 0.5 * (1. - thin))], Evidence::Measured);
        umbrellas.extend(crown.map(|c| (at, c)));
    }
    for f in &site.inputs.features {
        let Geometry::Line(nodes) = &f.geometry else { continue };
        if !f.is("natural", "tree_row") || hidden(f) { continue; }
        let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
        let (model, genus) = kind(f).unwrap_or((Model::TreeBroadleaf, String::new()));
        // Trees of a row were planted together.
        let [height, width] = size(f, model, &genus, hash(f.id.0, 31));
        for (i, s) in stations(&site.inputs.frame, &line, (width * 1.05).clamp(4., 11.)).into_iter().enumerate() {
            let seed = hash(f.id.0, 100 + i as u64);
            let Some(at) = map_core::geom::at(&line, s).and_then(|(p, _)| site.beside(p, CLEAR, 1.6)) else { continue };
            if scan.covers(at) || mapped.any(at, 3.5) || !site.free(at, CLEAR - 0.01, 0.35, 3.) { continue; }
            rows.push(at, 0);
            if !site.owns_near(at) || taken.any(at, 0.7) { continue; }
            place(at, seed, model, [height, width].map(|v| v * between(seed, 3, 0.88, 1.1)), Evidence::Inferred);
        }
    }
    fill(site, &scan, |p, r| mapped.any(p, r) || rows.any(p, r), |p, r| taken.any(p, r), &mut place);
    for (at, crown) in umbrellas {
        if let Some(p) = out.iter_mut().find(|p| p.at == at && p.model == Model::TreeConifer) { p.crown = crown; }
    }
}

/// What grows in an area, and its share of the lattice's cells beside a road.
#[derive(Clone, Copy)]
struct Growth {
    conifers: f64,
    share: f64,
    wood: bool,
    shrubs: f64,
    /// Not a wild height.
    tame: bool,
}

fn growth(f: &Feature, country: Country, altitude: f64) -> Option<Growth> {
    let conifers = match f.tag("leaf_type") {
        Some("needleleaved") => 1.,
        Some("mixed") => 0.45,
        Some("broadleaved") => 0.,
        // Beech and chestnut give way to spruce and larch.
        _ => ((altitude - 500.) / 900.).clamp(if country == Country::IT { 0.05 } else { 0.2 }, 0.9),
    };
    let g = |share, wood, shrubs, tame| Some(Growth { conifers, share, wood, shrubs, tame });
    if f.is("natural", "wood") || f.is("landuse", "forest") { return g(0.92, true, 0.08, false); }
    if f.is("natural", "scrub") { return g(0.5, false, 0.85, false); }
    if f.is("landuse", "orchard") { return g(0.45, false, 0., true); }
    if f.is("leisure", "park") || f.is("leisure", "garden") && !one_of(f, "garden:type", &["residential", "private"]) { return g(0.07, false, 0.25, false); }
    if one_of(f, "landuse", &["cemetery", "allotments"]) { return g(0.05, false, 0.5, true); }
    None
}

/// Whether a photo shows leaves above the ground there: dark and uneven,
/// where a lawn is bright and smooth. None without a photo.
fn canopy(photo: &Photo, p: P) -> Option<bool> {
    let (mut green, mut sum, mut squares) = (0, 0., 0.);
    for y in -3..=3 {
        for x in -3..=3 {
            let c = photo.at(p + P::new(f64::from(x), f64::from(y)) * 0.55)?;
            let light = c.iter().sum::<f32>() / 3.;
            green += i32::from(leafy(c));
            sum += light;
            squares += light * light;
        }
    }
    let mean = sum / 49.;
    let spread = (squares / 49. - mean * mean).max(0.).sqrt();
    Some(green >= 32 && mean < 105. && spread > 15. && spread > mean * 0.17)
}

fn fill(site: &Site, scan: &Scan, planted: impl Fn(P, f64) -> bool, taken: impl Fn(P, f64) -> bool, place: &mut impl FnMut(P, u64, Model, [f64; 2], Evidence)) {
    let frame = site.inputs.frame;
    let lattice = Lattice { frame, n: SPOTS };
    let mut areas = Segments::new(&frame);
    let mut growths = vec![];
    let mut routes = Segments::new(&frame);
    let mut widths = vec![];
    for f in &site.inputs.features {
        match &f.geometry {
            Geometry::Area(polygon) if !hidden(f) => {
                if growth(f, site.inputs.country, 0.).is_some() {
                    areas.area(&polygon.rings, growths.len() as u32);
                    growths.push(f);
                }
            }
            Geometry::Line(nodes) => {
                let width = if is_track(f) { 6.5 } else if let Some((_, w)) = path(f) { w } else { continue };
                routes.line(&nodes.iter().map(|n| n.1).collect::<Vec<_>>(), widths.len() as u32);
                widths.push(width);
            }
            _ => {}
        }
    }
    let half = P::splat(site.half + 20.);
    for (x, y) in lattice.cells([-half, half], half.x - frame.side / 2. + lattice.step()) {
        let seed = lattice.seed(x, y);
        let jitter = P::new(chance(seed, 1), chance(seed, 2)) - 0.5;
        let p = lattice.middle(x, y) + jitter * 0.8 * lattice.step();
        // What a scan didn't find isn't there.
        if !site.owns_near(p) || scan.covers(p) { continue; }
        let found = areas.containing(p);
        let seen = site.inputs.photo.as_ref().and_then(|photo| canopy(photo, p));
        if found.is_empty() && seen != Some(true) { continue; }
        // Of overlapping areas the one that is seen: a meadow in a wood, or a
        // wood in a park.
        let cover = site.land.at(p);
        let altitude = site.inputs.terrain.at(p).unwrap_or(500.);
        let country = site.inputs.country_at(p);
        let grown = found.iter().filter_map(|&i| growth(growths[i as usize], country, altitude))
            .find(|g| cover == Some(if g.wood { Material::Woodland } else { Material::Grass }));
        if seen == Some(true) && !grown.is_some_and(|g| g.wood) && !matches!(cover, Some(Material::Pitch | Material::Water | Material::Ballast | Material::Rail)) {
            let height = between(seed, 6, 6., 11.);
            let width = height * between(seed, 7, 0.55, 0.75);
            let blocked = routes.nearest(p, 4.5).is_some_and(|(_, i, d)| d < widths[i as usize] / 2. + 0.3);
            if !blocked && site.free(p, 0.8, 0.6, height) && !planted(p, 4.5) && !taken(p, 1.5) { place(p, seed, Model::TreeBroadleaf, [height, width], Evidence::Detected); }
            continue;
        }
        let Some(g) = grown.filter(|g| g.wood || seen.is_none()) else { continue };
        // Fewer where nobody drives. The search stays within what both of two
        // neighbouring units know.
        let far = site.lines.nearest(p, 200.).map_or(200., |(.., d)| d);
        let thin = if g.wood { 1. - 0.84 * ((far - 30.) / 110.).clamp(0., 1.) } else if far > 150. { 0.4 } else { 1. };
        if chance(seed, 3) >= g.share * thin { continue; }
        let shrub = chance(seed, 4) < g.shrubs;
        let conifer = chance(seed, 5) < g.conifers;
        let (model, height, ratio) = match (shrub, conifer) {
            (true, _) => (Model::Shrub, between(seed, 6, 0.8, if g.tame { 1.6 } else { 2.6 }), 1.1),
            (_, true) => (Model::TreeConifer, if g.wood { between(seed, 6, 13., 24.) } else { between(seed, 6, 8., 15.) }, between(seed, 7, 0.28, 0.4)),
            _ if g.tame => (Model::TreeBroadleaf, between(seed, 6, 3.5, 6.), 0.9),
            _ => (Model::TreeBroadleaf, if g.wood { between(seed, 6, 11., 20.) } else { between(seed, 6, 7., 15.) }, between(seed, 7, 0.5, 0.72)),
        };
        // Woods thinned out in the distance keep their canopy closed.
        let width = height * ratio * if g.wood { 1. + 0.5 * (1. - thin) } else { 1. };
        let trunk = if shrub { width / 2. } else { 0.5 };
        if !site.free(p, trunk.max(1.2), trunk.max(1.), height) || site.solids.nearest(p, (width * 0.35).min(3.)).is_some() { continue; }
        if planted(p, if g.wood { 3. } else { 9. }) || taken(p, 1.8) { continue; }
        if routes.nearest(p, 4.5).is_some_and(|(_, i, d)| d < widths[i as usize] / 2. + 0.6) { continue; }
        // A photo may show that nothing green is there. Shadows and winter say
        // nothing.
        let bare = site.inputs.photo.as_ref().and_then(|photo| tone(photo, p)).is_some_and(|c| !leafy(c) && c.iter().sum::<f32>() > if g.wood { 400. } else { 270. });
        if bare { continue; }
        place(p, seed, model, [height, width], Evidence::Procedural);
    }
}
