//! Refit on pinned OpenStreetMap extracts. Booth nodes are labels only.
//! Each canopy gets one vote, even if two extracts contain it, or the
//! ways under it are split at every gate.
use super::*;
use crate::{areas::Item, cache, Region};
use map_format::{TileId, UNIT};
use osmpbf::{Element, ElementReader};
use std::collections::{BTreeMap, HashMap};
use std::path::Path;

/// Read the ways before collecting just their nodes. Keep memory bounded
/// by the road and canopy networks, not the whole country's points.
fn extract(path: &Path) -> Vec<Item> {
    let mut ways = vec![];
    let mut nodes = HashMap::new();
    ElementReader::from_path(path).unwrap().for_each(|e| {
        let Element::Way(w) = e else { return };
        if !w.tags().any(|(k, v)| k == "highway" && highway(v) || k == "building" && v == "roof") { return; }
        let refs = w.refs().map(|n| n as u64).collect::<Vec<_>>();
        for &id in &refs { nodes.insert(id, None); }
        let tags = w.tags().map(|(k, v)| (k.to_owned(), v.to_owned())).collect::<Tags>();
        ways.push((w.id() as u64, tags, refs));
    }).unwrap();
    let mut items = vec![];
    ElementReader::from_path(path).unwrap().for_each(|e| {
        let (id, at, tags) = match e {
            Element::DenseNode(n) => (n.id() as u64, [n.lat(), n.lon()], n.tags().find(|&(k, v)| marker(k, v))),
            Element::Node(n) => (n.id() as u64, [n.lat(), n.lon()], n.tags().find(|&(k, v)| marker(k, v))),
            _ => return,
        };
        if let Some(p) = nodes.get_mut(&id) { *p = Some(at); }
        if let Some((k, v)) = tags {
            items.push(Item::point(id, Tags::from([(k.to_owned(), v.to_owned())]), at));
        }
    }).unwrap();
    items.extend(ways.into_iter().filter_map(|(id, tags, refs)| {
        let points = refs.into_iter().map(|n| Some((n, nodes[&n]?))).collect::<Option<Vec<_>>>()?;
        Item::way(id, tags, points)
    }));
    items
}

fn marker(k: &str, v: &str) -> bool {
    matches!((k, v), ("barrier", "toll_booth" | "border_control") | ("highway", "toll_gantry"))
}

/// The mapped stop can precede the eave. In the outer part of the
/// recognition radius require a node on the very way under the canopy.
/// A nearby booth on a parallel link cannot label this roof.
pub(super) fn labels_site(site: &Site<'_>, label: &Feature) -> bool {
    let Geometry::Point(p) = label.geometry else { return false };
    site.near(p, 5.) || site.near(p, 12.) && site.banks.iter().any(|bank| {
        matches!(&bank.way.geometry, Geometry::Line(line) if line.iter().any(|&(id, _)| id == label.id.number()))
    })
}

/// Index all corners of each way's bounds and the tiles in between.
/// Include neighbouring points so a label beyond a seam is still found.
fn samples(items: &[Item], rows: &mut BTreeMap<Id, Example>) {
    use crate::areas::Shape;
    let tile = |[lat, lon]: [f64; 2]| TileId::containing(lat.to_radians(), lon.to_radians(), UNIT);
    let mut roofs = BTreeMap::new();
    for item in items {
        if let Shape::Area(p) = &item.shape {
            roofs.entry(tile(p[0][0])).or_insert_with(Vec::new).push(item);
        }
    }
    let mut near = BTreeMap::new();
    for item in items {
        let (mut lo, mut hi) = ([u32::MAX; 2], [0; 2]);
        let mut extend = |p| {
            let t = tile(p);
            lo = [lo[0].min(t.x), lo[1].min(t.y)];
            hi = [hi[0].max(t.x), hi[1].max(t.y)];
        };
        match &item.shape {
            Shape::Point(p) => extend(*p),
            Shape::Line(line) => line.iter().for_each(|n| extend(n.1)),
            Shape::Area(_) => continue,
        }
        for x in lo[0].saturating_sub(1)..=hi[0]+1 {
            for y in lo[1].saturating_sub(1)..=hi[1]+1 {
                let t = TileId { x, y, z: UNIT };
                if roofs.contains_key(&t) { near.entry(t).or_insert_with(Vec::new).push(item); }
            }
        }
    }
    for (unit, local) in near {
        let frame = Frame::new(unit);
        let mut features: Vec<_> = local.iter().chain(&roofs[&unit]).filter_map(|s| s.feature(&frame, 0, Evidence::Mapped)).collect();
        features.sort_by_key(|f| f.id);
        let (labels, visible): (Vec<_>, _) = features.into_iter().partition(|f| f.is("barrier", "toll_booth"));
        for site in candidates(&frame, &visible) {
            let actual = labels.iter().any(|f| labels_site(&site, f));
            let [lo, hi] = site.outline.bounds();
            let (lat, lon) = frame.unproject((lo + hi) / 2.);
            rows.entry(site.roof.id).or_insert(Example {
                x: site.features(), actual, eligible: site.eligible(), lat, lon,
            });
        }
    }
}

struct Example {
    x: Features,
    actual: bool,
    eligible: bool,
    lat: f64,
    lon: f64,
}

impl Example {
    // Hold regions out in half-degree blocks so adjacent motorways, ramps
    // and neighbouring roofs are not independent test examples.
    fn fold(&self) -> i32 {
        ((self.lat * 2.).floor() as i32 + 3 * (self.lon * 2.).floor() as i32).rem_euclid(5)
    }
}

fn fit(data: &BTreeMap<Id, Example>, skip: i32) -> Features {
    let mut weights = Features::default();
    let train: Vec<_> = data.values().filter(|e| e.fold() != skip).collect();
    for _ in 0..2500 {
        let mut gradient = weights.map(|v| -v);
        gradient[0] = 0.;
        for e in &train {
            let error = f64::from(e.actual) - predict(weights, e.x);
            for (g, x) in gradient.iter_mut().zip(e.x) { *g += x * error; }
        }
        for (w, g) in weights.iter_mut().zip(gradient) { *w += g / train.len() as f64; }
    }
    weights.map(|w| (w * 1e6).round() / 1e6)
}

const TRAIN: [&str; 4] = ["it/a9-grandate", "at/bosruck", "si/hrusica", "ch/transit"];

fn dataset(regions: &[&str]) -> BTreeMap<Id, Example> {
    let cache = std::env::var_os("FSDVIZ_MAP_CACHE").expect("set FSDVIZ_MAP_CACHE to the map cache directory");
    let mut rows = BTreeMap::new();
    for region in regions {
        let r = Region::read(&Path::new("../../regions").join(format!("{region}.toml"))).unwrap();
        let start = rows.len();
        for osm in &r.osm {
            let path = Path::new(&cache).join("osm").join(osm.url.rsplit('/').next().unwrap());
            assert_eq!(cache::hash::<md5::Md5>(&path).unwrap().0, osm.md5);
            samples(&extract(&path), &mut rows);
        }
        println!("{region} added {} roofs", rows.len() - start);
    }
    rows
}

#[derive(Default)]
struct Evaluation {
    raw: [usize; 4],
    accepted: [usize; 4],
    squared_error: f64,
}

impl Evaluation {
    fn measure(&mut self, e: &Example, weights: Features) {
        let score = predict(weights, e.x);
        self.squared_error += (score - f64::from(e.actual)).powi(2);
        let positive = score >= THRESHOLD;
        let class = |v| 2 * usize::from(e.actual) + usize::from(v);
        self.raw[class(positive)] += 1;
        self.accepted[class(positive && e.eligible)] += 1;
    }

    fn check(self, name: &str, recall: usize) {
        let Self { raw, accepted, squared_error } = self;
        let brier = squared_error / raw.iter().sum::<usize>() as f64;
        println!("{name} [TN, FP, FN, TP] classifier {raw:?}, Brier {brier:.4}, after placement rules {accepted:?}");
        assert!(accepted[0] > 0 && accepted[3] > 0, "missing positive or negative examples");
        assert!(brier < 0.05, "poor canopy probability estimates");
        assert_eq!(accepted[1], 0, "placing booths at negative sites");
        assert!(accepted[3] * 100 >= recall * (accepted[2] + accepted[3]), "lost too many mapped canopies");
    }
}

#[test]
#[ignore = "requires pinned OSM extracts in FSDVIZ_MAP_CACHE"]
fn train_plazas() {
    let rows = dataset(&TRAIN);
    let mut results = Evaluation::default();
    for fold in 0..5 {
        let weights = fit(&rows, fold);
        for e in rows.values().filter(|e| e.fold() == fold) { results.measure(e, weights); }
    }
    let weights = fit(&rows, -1);
    println!("weights {weights:?}");
    results.check("Geographic folds", 60);
    assert_eq!(weights, WEIGHTS, "update the fitted model and review held-out rates");
}

#[test]
#[ignore = "requires all seven pinned OSM extracts in FSDVIZ_MAP_CACHE"]
fn evaluate_plazas() {
    let trained = dataset(&TRAIN);
    let test = dataset(&["it/transit-ne", "it/transit-centre", "it/transit-south"]);
    let mut results = Evaluation::default();
    // Geofabrik extracts can overlap. Keep the same roof and other
    // parts of the same interchange out of the evaluation.
    let tile = |e: &Example| TileId::containing(e.lat.to_radians(), e.lon.to_radians(), UNIT);
    let seen: Vec<_> = trained.values().map(tile).collect();
    for (id, e) in test {
        let t = tile(&e);
        if trained.contains_key(&id) || seen.iter().any(|p| t.x.abs_diff(p.x) <= 1 && t.y.abs_diff(p.y) <= 1) { continue; }
        results.measure(&e, WEIGHTS);
    }
    results.check("Separate Italian extracts", 49);
}
