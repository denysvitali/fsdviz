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
            let actual = labels.iter().any(|f| matches!(f.geometry, Geometry::Point(p) if site.near(p, 5.)));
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

#[test]
#[ignore = "requires pinned OSM extracts in FSDVIZ_MAP_CACHE"]
fn train_plazas() {
    let cache = std::env::var_os("FSDVIZ_MAP_CACHE").expect("set FSDVIZ_MAP_CACHE to the map cache directory");
    let mut rows = BTreeMap::new();
    for region in ["it/a9-grandate", "at/bosruck", "si/hrusica", "ch/transit"] {
        let r = Region::read(&Path::new("../../regions").join(format!("{region}.toml"))).unwrap();
        let start = rows.len();
        for osm in &r.osm {
            let path = Path::new(&cache).join("osm").join(osm.url.rsplit('/').next().unwrap());
            assert_eq!(cache::hash::<md5::Md5>(&path).unwrap().0, osm.md5);
            samples(&extract(&path), &mut rows);
        }
        println!("{region} added {} roofs", rows.len() - start);
    }
    let mut raw = [0; 4];
    let mut accepted = raw;
    for fold in 0..5 {
        let weights = fit(&rows, fold);
        for e in rows.values().filter(|e| e.fold() == fold) {
            let positive = predict(weights, e.x) >= THRESHOLD;
            let class = |v| 2 * usize::from(e.actual) + usize::from(v);
            raw[class(positive)] += 1;
            accepted[class(positive && e.eligible)] += 1;
        }
    }
    let weights = fit(&rows, -1);
    println!("Geographic folds [TN, FP, FN, TP] classifier {raw:?}, after placement rules {accepted:?}");
    println!("weights {weights:?}");
    assert_eq!(weights, WEIGHTS, "update the fitted model and review held-out rates");
    assert_eq!(accepted[1], 0, "placing booths at negative sites");
    assert!(accepted[3] * 100 >= 55 * (accepted[2] + accepted[3]), "lost too many mapped canopies");
}
