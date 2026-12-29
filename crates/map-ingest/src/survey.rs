//! Land surveys and registers: exact where OpenStreetMap is sketched.
use crate::areas::{Item, Place, Shape};
use crate::cache::{Check, Store};
use crate::crs::Crs;
use crate::{Error, LocalFile, SourceInfo, SurveySource};
use map_core::world::{Id, Kind};
use map_core::{Frame, Tags, MARGIN, P};
use map_format::TileId;
use md5::Md5;
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::io::BufRead;
use std::path::Path;

mod archive;
mod land;

const CANTONS: [(&str, &str); 3] = [
    ("BE", "Amtliche Vermessung vereinfacht © Amt für Geoinformation des Kantons Bern"),
    ("TI", "Misurazione ufficiale © Cantone Ticino"),
    ("ZH", "Amtliche Vermessung © GIS-ZH, Kanton Zürich"),
];

/// See the crate's table.
fn surface_tags(surface: &str) -> Option<Tags> {
    let highway = match surface {
        "road" => "road",
        "walk" => "footway",
        "island" => "traffic_island",
        "crossing" => "crossing",
        "lake" | "parking" | "bus" | "rail" => "",
        _ => return None,
    };
    let mut tags = Tags::from([("survey:surface".into(), surface.into())]);
    if !highway.is_empty() { tags.insert("area:highway".into(), highway.into()); }
    Some(tags)
}

/// A survey polygon has no lasting number: the same class and corners give
/// the same id in every unit.
fn area(surface: &str, rings: Vec<Vec<Place>>) -> Option<Item> {
    let rings: Vec<Vec<Place>> = rings.into_iter().map(|mut r| { if r.first() == r.last() { r.pop(); } r }).filter(|r| r.len() > 2).collect();
    if rings.is_empty() { return None; }
    let mut hash = Sha256::new();
    hash.update(surface);
    // To a centimetre.
    for p in rings.iter().flatten() { for v in p { hash.update(((v * 1e7).round() as i64).to_le_bytes()); } }
    let hash = hash.finalize();
    let number = u64::from_le_bytes(std::array::from_fn(|i| hash[i]));
    Some(Item::new(Id::new(Kind::Survey, number), surface_tags(surface)?, Shape::Area(rings)))
}

/// Rings of a GeoJSON polygon or several.
fn polygons(geometry: &Value, place: impl Fn([f64; 2]) -> Place) -> Vec<Vec<Vec<Place>>> {
    let ring = |r: &Value| r.as_array().into_iter().flatten().filter_map(|p| Some(place([p[0].as_f64()?, p[1].as_f64()?]))).collect();
    let polygon = |p: &Value| p.as_array().into_iter().flatten().map(ring).collect();
    match geometry["type"].as_str() {
        Some("Polygon") => vec![polygon(&geometry["coordinates"])],
        Some("MultiPolygon") => geometry["coordinates"].as_array().into_iter().flatten().map(polygon).collect(),
        _ => vec![],
    }
}

fn features(path: &Path) -> Result<Vec<Value>, Error> {
    let mut page: Value = serde_json::from_slice(&std::fs::read(path).map_err(Error::at(path))?).map_err(Error::at(path))?;
    match page["features"].take() {
        Value::Array(features) => Ok(features),
        _ => Err(Error(format!("{}: no features", path.display()))),
    }
}

/// An operator may publish the number and width of the passages before
/// lane-level mapping or the next aerial survey. The point identifies a
/// canopy. It is neither a road node nor the location of an island.
fn toll_plaza(geometry: &Value, properties: &Value) -> Option<Item> {
    #[derive(serde::Deserialize)]
    #[serde(deny_unknown_fields)]
    struct Plaza {
        kind: String,
        bearing: f64,
        forward: u32,
        backward: u32,
        clear_width: f64,
        #[serde(default)]
        green_left: bool,
        #[serde(default)]
        timber: bool,
        #[serde(default)]
        solar: bool,
        height: Option<f64>,
    }
    let [lon, lat]: [f64; 2] = serde_json::from_value(geometry.get("coordinates")?.clone()).ok()?;
    let p: Plaza = serde_json::from_value(properties.clone()).ok()?;
    if geometry.get("type")? != "Point" || p.kind != "toll_plaza"
        || !(-85. ..=85.).contains(&lat) || !(-180. ..=180.).contains(&lon)
        || !(0. ..360.).contains(&p.bearing) || !(3. ..=4.5).contains(&p.clear_width)
        || ![p.forward, p.backward].iter().all(|n| (2..=24).contains(n))
        || p.height.is_some_and(|h| !(5.5..=16.).contains(&h)) { return None; }
    let mut tags = Tags::from([
        ("survey:register".into(), p.kind),
        ("direction".into(), p.bearing.to_string()),
        ("channels:forward".into(), p.forward.to_string()),
        ("channels:backward".into(), p.backward.to_string()),
        ("clear_width".into(), p.clear_width.to_string()),
    ]);
    if p.green_left { tags.insert("colour:left".into(), "green".into()); }
    if p.timber { tags.insert("building:material".into(), "wood".into()); }
    if p.solar { tags.insert("roof:solar".into(), "yes".into()); }
    if let Some(h) = p.height { tags.insert("height".into(), h.to_string()); }
    let id = Id::derived("toll_register", lat, lon);
    Some(Item::new(Id::new(Kind::Survey, id.number()), tags, Shape::Point([lat, lon])))
}

impl SurveySource {
    fn canton<'a>(id: &'a str, kind: &str) -> Option<(&'a str, &'static str)> {
        let canton = id.strip_prefix(kind)?;
        CANTONS.iter().find(|c| c.0.eq_ignore_ascii_case(canton)).map(|c| (id, c.1))
    }

    pub fn check(&self) -> Result<(), Error> {
        match self {
            Self::Named(id) if Self::canton(id, "av-").is_none() && register(id).is_none() => Err(Error(format!("Unknown survey provider {id}"))),
            _ => Ok(()),
        }
    }

    pub fn fetch(&self, store: &Store, region: &str, units: &[TileId]) -> Result<SourceInfo, Error> {
        let id = match self {
            Self::File(file) => return crate::photo::adopt(store, file, "survey"),
            Self::Named(id) => id,
        };
        if let Some(canton) = register(id) { return fetch_register(store, id, &canton, region, units); }
        let (_, credit) = Self::canton(id, "av-").ok_or_else(|| Error(format!("Unknown survey provider {id}")))?;
        land::fetch(store, id, credit, region, units)
    }

    /// What of it concerns these units, once each.
    pub fn items(&self, cache: &Path, region: &str) -> Result<Vec<Item>, Error> {
        let mut items = vec![];
        match self {
            Self::File(file) => {
                for f in features(&cache.join(file.cached("survey")))? {
                    let properties = &f["properties"];
                    let Some(surface) = properties["surface"].as_str().or(properties["kind"].as_str()) else { continue };
                    if surface == "toll_plaza" {
                        let entry = toll_plaza(&f["geometry"], properties)
                            .ok_or_else(|| Error(format!("{}: invalid toll plaza record", file.path.display())))?;
                        if items.iter().any(|i: &Item| i.id == entry.id) {
                            return Err(Error(format!("{}: duplicate toll plaza record", file.path.display())));
                        }
                        items.push(entry);
                    } else {
                        items.extend(polygons(&f["geometry"], |[lon, lat]| [lat, lon]).into_iter().filter_map(|p| area(surface, p)));
                    }
                }
            }
            Self::Named(id) if register(id).is_some() => items = read_register(&cache.join(register_path(region, id)))?,
            Self::Named(id) => items = land::read(cache, region, id)?,
        }
        items.sort_by_key(|i| i.id);
        items.dedup_by_key(|i| i.id);
        Ok(items)
    }
}

/// Whole metres around a unit and its margin: west, south, east, north.
pub fn window(unit: TileId) -> [i64; 4] {
    let frame = Frame::new(unit);
    let reach = frame.side / 2. + MARGIN;
    let corners = [(-1., -1.), (1., -1.), (-1., 1.), (1., 1.)].map(|(x, y)| {
        let (lat, lon) = frame.unproject(P::new(x, y) * reach);
        P::from(Crs::Lv95.project(lat, lon))
    });
    let [lo, hi] = map_core::geom::bounds(&corners);
    [lo.x.floor() as i64, lo.y.floor() as i64, hi.x.ceil() as i64, hi.y.ceil() as i64]
}

/// "gwr-ti" is the federal register of buildings, for Ticino.
fn register(id: &str) -> Option<String> {
    id.strip_prefix("gwr-").filter(|c| c.len() == 2 && c.bytes().all(|b| b.is_ascii_lowercase())).map(Into::into)
}

fn register_path(region: &str, id: &str) -> String {
    format!("regions/{region}/{id}.tsv")
}

/// The register comes as one archive for a canton. Keeps the few columns and
/// buildings needed.
fn fetch_register(store: &Store, id: &str, canton: &str, region: &str, units: &[TileId]) -> Result<SourceInfo, Error> {
    let url = format!("https://public.madd.bfs.admin.ch/{canton}.zip");
    let archive = store.root.join(format!("registers/{id}.zip"));
    if !archive.exists() && store.download::<Md5>(&archive, &url, Check::Starts(b"PK"))?.is_none() {
        return Err(Error(format!("{url}: not found")));
    }
    let bytes = std::fs::read(&archive).map_err(Error::at(&archive))?;
    let table = archive::unzip(&bytes, "gebaeude_batiment_edificio.csv").ok_or_else(|| Error(format!("{}: unexpected content", archive.display())))?;
    let windows: Vec<_> = units.iter().map(|u| window(*u)).collect();
    let (rows, date) = select(std::io::BufReader::new(table), |e, n| {
        windows.iter().any(|w| (w[0] as f64..w[2] as f64).contains(&e) && (w[1] as f64..w[3] as f64).contains(&n))
    }).map_err(Error::at(&archive))?;
    let path = register_path(region, id);
    crate::cache::write(&store.root.join(&path), rows.as_bytes())?;
    store.made(&path)?;
    Ok(SourceInfo {
        id: id.into(), version: date, credit: "Federal Register of Buildings and Dwellings © Federal Statistical Office".into(),
        license: "https://www.housing-stat.ch/en/data/supply/public.html".into(), url,
    })
}

const COLUMNS: [&str; 7] = ["EGID", "GKODE", "GKODN", "GASTW", "GBAUJ", "GSTAT", "GBAUP"];

/// The register's construction periods from code 8011 on, as OpenStreetMap
/// writes them. Many older houses have no year.
const PERIODS: [&str; 13] = [
    "..1918", "1919..1945", "1946..1960", "1961..1970", "1971..1980", "1981..1985", "1986..1990", "1991..1995", "1996..2000", "2001..2005",
    "2006..2010", "2011..2015", "2016..",
];

/// Existing buildings with a known number of storeys, by number. Also the
/// date of the export.
fn select(table: impl BufRead, near: impl Fn(f64, f64) -> bool) -> std::io::Result<(String, String)> {
    let bad = || std::io::Error::other("unexpected columns");
    let mut lines = table.lines();
    let header = lines.next().ok_or_else(bad)??;
    let column = |name: &str| header.trim_start_matches('\u{feff}').split('\t').position(|c| c.trim() == name).ok_or_else(bad);
    let mut at = [0; COLUMNS.len()];
    for (at, name) in at.iter_mut().zip(COLUMNS) { *at = column(name)?; }
    let export = column("GEXPDAT")?;
    let (mut rows, mut date) = (vec![], String::new());
    for line in lines {
        let line = line?;
        let cells: Vec<&str> = line.split('\t').map(str::trim).collect();
        let [id, e, n, storeys, year, status, period] = at.map(|i| cells.get(i).copied().unwrap_or_default());
        if date.is_empty() { date = cells.get(export).copied().unwrap_or_default().into(); }
        let (Ok(id), Ok(east), Ok(north), Ok(_)) = (id.parse::<u64>(), e.parse(), n.parse(), storeys.parse::<u32>()) else { continue };
        let period = || PERIODS.get(period.parse::<usize>().ok()?.checked_sub(8011)?).copied();
        let year = if year.is_empty() { period().unwrap_or_default() } else { year };
        // 1004: standing.
        if status == "1004" && near(east, north) { rows.push((id, format!("{id}\t{e}\t{n}\t{storeys}\t{year}\n"))); }
    }
    rows.sort();
    rows.dedup_by_key(|r| r.0);
    Ok((rows.into_iter().map(|r| r.1).collect(), date))
}

fn read_register(path: &Path) -> Result<Vec<Item>, Error> {
    let text = std::fs::read_to_string(path).map_err(Error::at(path))?;
    Ok(text.lines().filter_map(|line| {
        let mut cells = line.split('\t');
        let mut next = || cells.next();
        let (id, e, n, storeys, year) = (next()?, next()?.parse().ok()?, next()?.parse().ok()?, next()?, next()?);
        let (lat, lon) = Crs::Lv95.unproject([e, n], (46.8, 8.2));
        let mut tags = Tags::from([("survey:register".into(), "building".into()), ("building:levels".into(), storeys.into())]);
        if !year.is_empty() { tags.insert("start_date".into(), year.into()); }
        Some(Item::new(Id::new(Kind::Survey, id.parse().ok()?), tags, Shape::Point([lat, lon])))
    }).collect())
}

impl LocalFile {
    pub fn id(&self) -> Result<String, Error> {
        let stem = self.path.file_stem().and_then(|s| s.to_str()).unwrap_or_default();
        if stem.is_empty() || !stem.bytes().all(|b| b.is_ascii_alphanumeric() || b"-_".contains(&b)) {
            return Err(Error(format!("{}: only letters, digits, - and _ in the name", self.path.display())));
        }
        Ok(stem.into())
    }

    /// Where the cache keeps it.
    pub fn cached(&self, folder: &str) -> String {
        format!("{folder}/local/{}", self.path.file_name().unwrap_or_default().to_string_lossy())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_toll_register_records_passages_independently_of_road_lanes() {
        let geom = serde_json::json!({ "type": "Point", "coordinates": [8.54, 47.37] });
        let p = serde_json::json!({
            "kind": "toll_plaza", "bearing": 80., "forward": 4, "backward": 3,
            "clear_width": 3.4, "solar": true
        });
        let item = toll_plaza(&geom, &p).unwrap();
        assert_eq!(item.shape, Shape::Point([47.37, 8.54]));
        assert_eq!(item.tags["channels:forward"], "4");
        assert_eq!(item.tags["channels:backward"], "3");
        assert_eq!(item.tags["roof:solar"], "yes");
        assert!(!item.tags.contains_key("lanes"));
        for (key, bad) in [("bearing", 360), ("forward", 0), ("backward", 25), ("clear_width", 9), ("typo", 1)] {
            let mut other = p.clone();
            other[key] = bad.into();
            assert!(toll_plaza(&geom, &other).is_none(), "{key}");
        }
    }

    #[test]
    fn local_surveys() {
        let temp = crate::cache::tests::Temp::new("geojson");
        let ring = serde_json::json!([[8.54, 47.37], [8.541, 47.37], [8.541, 47.371], [8.54, 47.37]]);
        let page = serde_json::json!({ "features": [
            { "properties": { "surface": "island" }, "geometry": { "type": "MultiPolygon", "coordinates": [[ring]] } },
            { "properties": { "kind": "garden" }, "geometry": { "type": "Polygon", "coordinates": [ring] } },
        ] });
        let file = LocalFile { path: temp.0.join("town.geojson"), credit: String::new(), license: String::new() };
        std::fs::write(&file.path, page.to_string()).unwrap();
        crate::photo::adopt(&Store::new(&temp.0), &file, "survey").unwrap();
        let items = SurveySource::File(file).items(&temp.0, "x").unwrap();
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].tags["area:highway"], "traffic_island");
    }

    #[test]
    fn register_rows() {
        let table = "EGID\tGKODE\tGKODN\tGSTAT\tGBAUJ\tGASTW\tGEXPDAT\tGBAUP\n\
            9\t2683000.5\t1248000.5\t1004\t1931\t5\t2026-01-02\t8012\n3\t2683001\t1248001\t1004\t\t2\t2026-01-02\t8011\n\
            4\t2683001\t1248001\t1007\t\t2\t2026-01-02\n5\t2683001\t1248001\t1004\t\t\t2026-01-02\n6\t1\t1\t1004\t\t2\t2026-01-02\n";
        let (rows, date) = select(table.as_bytes(), |e, _| e > 2.6e6).unwrap();
        assert_eq!((rows.as_str(), date.as_str()), ("3\t2683001\t1248001\t2\t..1918\n9\t2683000.5\t1248000.5\t5\t1931\n", "2026-01-02"));
        let temp = crate::cache::tests::Temp::new("register");
        std::fs::write(temp.0.join("a.tsv"), rows).unwrap();
        let items = read_register(&temp.0.join("a.tsv")).unwrap();
        assert_eq!(items[1].id, Id::new(Kind::Survey, 9));
        assert_eq!((items[1].tags["building:levels"].as_str(), items[1].tags["start_date"].as_str()), ("5", "1931"));
    }
}
