//! Keep the selected flights in the region lock. A runner can drop the large
//! aerial photos and still rebuild them from the same verified sheets without
//! asking the catalogue for every square kilometre again.
use crate::{cache::{sha256_hex, Attempts, Store}, Error};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

type Cell = (i64, i64);
/// Year, download URL and SHA-256 of a whole sheet.
pub type Flight = (String, String, String);
pub type Flights = BTreeMap<Cell, Flight>;
/// The query includes both the collection and its exact bounding box.
pub type Catalogue = BTreeMap<String, Vec<(Cell, Flight)>>;

fn latest(sheets: &mut Flights, cell: Cell, flight: Flight) {
    if sheets.get(&cell).is_none_or(|f| f.0 < flight.0) { sheets.insert(cell, flight); }
}

/// Both services use kilometre sheets in LV95. Image rows count south.
#[derive(Clone, Copy)]
pub enum Product { Photo, Scan }

impl Product {
    fn collection(self) -> &'static str {
        match self { Self::Photo => "swissimage-dop10", Self::Scan => "swisssurface3d" }
    }
    fn grid(self) -> &'static str {
        match self { Self::Photo => "images-swissimage-dop10.metadata", Self::Scan => "swisssurface3d.metadata" }
    }
    fn suffix(self) -> &'static str {
        match self { Self::Photo => "0.1_2056.tif", Self::Scan => "2056_5728.las.zip" }
    }
    fn cell(self, east: i64, north: i64) -> Cell {
        (east, match self { Self::Photo => -north - 1, Self::Scan => north })
    }

    // It is normal for a square to have only 25 cm imagery or a COPC scan.
    // A supported sheet without a valid URL and digest, on the other hand,
    // must fail the entire query so we never pin a hole in the coverage.
    fn flight(self, item: &Value) -> Result<Option<(Cell, Flight)>, Error> {
        let id = item["id"].as_str().ok_or_else(|| Error("STAC item without an id".into()))?;
        let bad = || Error(format!("{id}: incomplete STAC item"));
        let assets = item["assets"].as_object().ok_or_else(bad)?;
        let Some(asset) = (match self {
            Self::Photo => assets.get(&format!("{id}_{}", self.suffix())),
            Self::Scan => assets.iter().find(|(name, _)| name.ends_with(".las.zip")).map(|(_, v)| v),
        }) else { return Ok(None) };
        let mut parts = id.split('_').skip(1);
        let year = parts.next().ok_or_else(bad)?;
        let (e, n) = parts.next().and_then(|v| v.split_once('-')).ok_or_else(bad)?;
        let cell = self.cell(e.parse().map_err(|_| bad())?, n.parse().map_err(|_| bad())?);
        let url = asset["href"].as_str().filter(|s| !s.is_empty()).ok_or_else(bad)?;
        // v1 renamed checksum:multihash. 12 20 denotes 32 bytes of SHA-256.
        let hash = asset.get("file:checksum").unwrap_or(&asset["checksum:multihash"]).as_str().ok_or_else(bad)?;
        let sha = hash.strip_prefix("1220").and_then(sha256_hex).ok_or_else(bad)?;
        Ok(Some((cell, (year.into(), url.into(), sha))))
    }
}

/// One fetch of a region. Overlapping units share the same verified objects.
/// If STAC is down, use the Confederation's separate sheet index for the
/// remaining queries. Do not ask the failing service once per map unit.
pub struct Index<'a> {
    saved: &'a mut Catalogue,
    use_grid: bool,
    hashes: BTreeMap<String, Option<String>>,
    previous_scan: Option<u64>,
}

impl<'a> Index<'a> {
    pub fn new(saved: &'a mut Catalogue) -> Self {
        Self { saved, use_grid: false, hashes: BTreeMap::new(), previous_scan: None }
    }

    pub fn collect(&mut self, store: &Store, product: Product, [w, s, e, n]: [f64; 4], sheets: &mut Flights, keep: impl Fn(Cell) -> bool) -> Result<(), Error> {
        let bbox = format!("{w:.6},{s:.6},{e:.6},{n:.6}");
        let layer = product.collection();
        let url = format!("https://data.geo.admin.ch/api/stac/v1/collections/ch.swisstopo.{layer}/items?limit=100&bbox={bbox}");
        let old = url.replace("/v1/", "/v0.9/");
        let key = if self.saved.contains_key(&old) { old } else { url };
        if self.saved.contains_key(&key) || !self.use_grid {
            match collect(self.saved, key.clone(), sheets, |url| store.json(url, Attempts::Once), |item| Ok(product.flight(item)?.filter(|(c, _)| keep(*c)))) {
                Ok(()) => return Ok(()),
                Err(error) => {
                    eprintln!("{error}. Looking up the sheets in the federal map index.");
                    self.use_grid = true;
                }
            }
        }
        let layer = product.grid();
        let url = format!("https://api3.geo.admin.ch/rest/services/ech/MapServer/identify?geometryType=esriGeometryEnvelope&geometry={bbox}&imageDisplay=1000,1000,96&mapExtent={bbox}&tolerance=0&sr=4326&layers=all:ch.swisstopo.{layer}&returnGeometry=false&lang=en&limit=200");
        let page = store.json(&url, Attempts::Retry)?;
        let found = grid(&page, product, keep, &mut self.previous_scan, |path| {
            if let Some(sha) = self.hashes.get(path) { return Ok(sha.clone()); }
            let sha = store.published_sha256(path)?;
            self.hashes.insert(path.into(), sha.clone());
            Ok(sha)
        }).map_err(|e| Error(format!("{url}: {e}")))?;
        record(self.saved, key, sheets, found);
        Ok(())
    }
}

fn grid(
    page: &Value, product: Product, keep: impl Fn(Cell) -> bool, previous_scan: &mut Option<u64>,
    mut digest: impl FnMut(&str) -> Result<Option<String>, Error>,
) -> Result<Flights, Error> {
    // Fewer than 30 squares intersect a builder unit. Never lock a
    // truncated result as a complete selection.
    let bad = || Error("unexpected or truncated sheet index".into());
    let items = page["results"].as_array().filter(|v| v.len() < 200).ok_or_else(bad)?;
    let mut found = Flights::new();
    for item in items {
        let (a, b) = item["featureId"].as_str().and_then(|id| id.split_once('_')).ok_or_else(bad)?;
        let (east, north) = (a.parse().map_err(|_| bad())?, b.parse().map_err(|_| bad())?);
        let cell = product.cell(east, north);
        if !keep(cell) { continue; }
        let attrs = &item["attributes"];
        let stamp = match product {
            Product::Photo => {
                if attrs["resolution"].as_str().ok_or_else(bad)? != "10 cm" { continue; }
                attrs["datenstand"].as_str().and_then(|s| s.parse().ok()).ok_or_else(bad)?
            }
            Product::Scan => attrs["gpstime_max"].as_u64().ok_or_else(bad)?,
        };
        let mut years = vec![stamp];
        // The 2024 campaign introduced COPC. For a new COPC square, the
        // LAS archive read by the builder is from the 2017–24 survey.
        // Neighbouring squares usually flew in the same season.
        if matches!(product, Product::Scan) && stamp >= 2024 {
            years.extend(*previous_scan);
            years.extend((2017..=2024).rev());
        }
        let collection = product.collection();
        for year in years {
            let name = format!("{collection}_{year}_{east}-{north}");
            let url = format!("https://data.geo.admin.ch/ch.swisstopo.{collection}/{name}/{name}_{}", product.suffix());
            if let Some(sha) = digest(&url)? {
                if matches!(product, Product::Scan) { *previous_scan = Some(year); }
                latest(&mut found, cell, (year.to_string(), url, sha));
                break;
            }
            if matches!(product, Product::Photo) { return Err(Error(format!("{url}: missing 10 cm sheet"))); }
        }
    }
    Ok(found)
}

fn collect(
    catalogue: &mut Catalogue, url: String, sheets: &mut Flights,
    load: impl Fn(&str) -> Result<Value, Error>, parse: impl Fn(&Value) -> Result<Option<(Cell, Flight)>, Error>,
) -> Result<(), Error> {
    if let Some(found) = catalogue.get(&url) {
        for (cell, flight) in found { latest(sheets, *cell, flight.clone()); }
        return Ok(());
    }
    let mut found = Flights::new();
    let mut seen = BTreeSet::new();
    let mut next = Some(url.clone());
    while let Some(link) = next {
        if !seen.insert(link.clone()) { return Err(Error(format!("{link}: repeated catalogue page"))); }
        let page = load(&link)?;
        let items = page["features"].as_array().ok_or_else(|| Error(format!("{link}: unexpected content")))?;
        for item in items {
            if let Some((cell, flight)) = parse(item)? { latest(&mut found, cell, flight); }
        }
        next = match page["links"].as_array().and_then(|v| v.iter().find(|l| l["rel"] == "next")) {
            Some(l) => Some(l["href"].as_str().ok_or_else(|| Error(format!("{link}: missing next page URL")))?.into()),
            None => None,
        };
    }
    record(catalogue, url, sheets, found);
    Ok(())
}

fn record(catalogue: &mut Catalogue, url: String, sheets: &mut Flights, found: Flights) {
    // A failed or empty query must be retried, including for optional scans.
    if !found.is_empty() {
        catalogue.insert(url, found.iter().map(|(c, f)| (*c, f.clone())).collect());
        for (cell, flight) in found { latest(sheets, cell, flight); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cache::Lock;
    use serde_json::json;

    fn parse(v: &Value) -> Result<Option<(Cell, Flight)>, Error> {
        Ok(Some(((v[0].as_i64().unwrap(), 0), (v[1].as_str().unwrap().into(), "sheet".into(), "checksum".into()))))
    }

    #[test]
    fn lock_restores_complete_queries_and_only_those() {
        let mut lock: Lock = serde_json::from_value(json!({"config":"a","sources":[],"files":{},"missing":[]})).unwrap();
        let mut sheets = Flights::new();
        let first = json!({"features":[[1,"2021"]],"links":[{"rel":"next","href":"second"}]});
        let down = |_: &str| Err(Error("offline".into()));
        let partial = |s: &str| if s == "first" { Ok(first.clone()) } else { down(s) };
        assert!(collect(&mut lock.catalogue, "first".into(), &mut sheets, partial, parse).is_err());
        assert!(sheets.is_empty() && lock.catalogue.is_empty());
        let all = |s: &str| if s == "first" { Ok(first.clone()) } else { Ok(json!({"features":[[1,"2024"],[2,"2020"]]})) };
        collect(&mut lock.catalogue, "first".into(), &mut sheets, all, parse).unwrap();
        assert_eq!(sheets[&(1, 0)].0, "2024");
        let mut saved: Lock = serde_json::from_slice(&serde_json::to_vec(&lock).unwrap()).unwrap();
        let mut restored = Flights::new();
        collect(&mut saved.catalogue, "first".into(), &mut restored, down, parse).unwrap();
        assert_eq!(restored, sheets);
        assert!(collect(&mut saved.catalogue, "other".into(), &mut restored, down, parse).is_err());
    }

    #[test]
    fn legacy_multihash_remains_readable() {
        let item = serde_json::json!({
            "id": "swissimage-dop10_2024_2683-1247",
            "assets": { "swissimage-dop10_2024_2683-1247_0.1_2056.tif": { "href": "https://example.org/a.tif", "checksum:multihash": format!("1220{}", "AB".repeat(32)) } },
        });
        assert_eq!(Product::Photo.flight(&item).unwrap(), Some(((2683, -1248), ("2024".into(), "https://example.org/a.tif".into(), "ab".repeat(32)))));
    }

    #[test]
    fn malformed_pages_and_missing_digests_do_not_pin_partial_coverage() {
        let mut catalogue = Catalogue::new();
        let mut sheets = Flights::new();
        let broken = |_: &str| Ok(json!({"features":[[1,"2021"]],"links":[{"rel":"next"}]}));
        assert!(collect(&mut catalogue, "first".into(), &mut sheets, broken, parse).is_err());
        let mut scan = json!({"id":"swisssurface3d_2021_2683-1247","assets":{"a.copc.laz":{}}});
        assert!(Product::Scan.flight(&scan).unwrap().is_none());
        let url = "https://example.org/a.las.zip";
        let mut good = scan.clone();
        good["assets"]["a.las.zip"] = json!({"href":url, "file:checksum":format!("1220{}", "AB".repeat(32))});
        assert_eq!(Product::Scan.flight(&good).unwrap().unwrap().1.2, "ab".repeat(32));
        for hash in ["1220ab".into(), "1220".to_owned() + &"Z".repeat(64)] {
            scan["assets"]["a.las.zip"] = json!({"href":url, "file:checksum":hash});
            let page = |_: &str| Ok(json!({"features":[good, scan]}));
            assert!(collect(&mut catalogue, "scan".into(), &mut sheets, page, |v| Product::Scan.flight(v)).is_err());
        }
        assert!(sheets.is_empty() && catalogue.is_empty());
    }

    #[test]
    fn sheet_index_agrees_with_stac_and_must_be_complete() {
        let mut last = None;
        let index = json!({"results": [
            {"featureId":"2683_1247", "attributes":{"datenstand":"2025","resolution":"10 cm"}},
            {"featureId":"2684_1247", "attributes":{"datenstand":"2024","resolution":"25 cm"}}
        ]});
        let id = "swissimage-dop10_2025_2683-1247";
        let path = format!("{id}_0.1_2056.tif");
        let url = format!("https://data.geo.admin.ch/ch.swisstopo.swissimage-dop10/{id}/{path}");
        let sha = "456789ac".repeat(8);
        let item = json!({"id": id, "assets": { (path): {"href": url, "file:checksum": format!("1220{sha}")} } });
        let from_stac = Product::Photo.flight(&item).unwrap().unwrap();
        let found = grid(&index, Product::Photo, |_| true, &mut last, |link| {
            assert_eq!(link, url);
            Ok(Some(sha.clone()))
        }).unwrap();
        assert_eq!(from_stac.0, (2683, -1248));
        assert_eq!(found, Flights::from([from_stac]));
        let absent = |_: &str| Ok(None);
        assert!(grid(&index, Product::Photo, |_| true, &mut last, absent).is_err());
        let truncated = json!({"results":vec![index["results"][1].clone(); 200]});
        assert!(grid(&truncated, Product::Photo, |_| true, &mut last, absent).is_err());
    }

    #[test]
    fn lidar_keeps_the_las_edition_and_does_not_mask_download_errors() {
        let index = json!({"results": [
            {"featureId":"2683_1247", "attributes":{"gpstime_max":2024}},
            {"featureId":"2684_1247", "attributes":{"gpstime_max":2024}}
        ]});
        let mut last = None;
        let found = grid(&index, Product::Scan, |(x, _)| x == 2683, &mut last, |url| {
            assert!(url.ends_with("2683-1247_2056_5728.las.zip"));
            Ok(url.contains("_2018_").then(|| "a".repeat(64)))
        }).unwrap();
        assert_eq!(found[&(2683, 1247)].0, "2018");
        assert_eq!(last, Some(2018));
        assert!(grid(&index, Product::Scan, |_| true, &mut last, |_| Err(Error("offline".into()))).is_err());
    }
}
