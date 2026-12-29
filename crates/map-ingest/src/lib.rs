//! Open geodata in one shape.
//!
//! [`fetch`] downloads what a region's file names into a cache and locks the
//! exact versions. [`Library`] turns the cache into [`Inputs`], without the
//! network and the same every time.
//!
//! | Provider | Features | Tags |
//! |---|---|---|
//! | OpenStreetMap | nodes, ways, multipolygons | as mapped. Closed ways are areas or lines by the usual rules |
//! | `av-ti`, `av-zh`, `av-be` | areas of the official land survey | below |
//! | `swisssurface3d` | trees and measurements on existing footprints | `scan:foot`, `scan:shine`, `scan:roof`, `scan:height`, `scan:rise` |
//! | `gwr-ti` and other cantons | a point in each building | `survey:register=building`, `building:levels`, `start_date` |
//!
//! | `survey:surface` | `area:highway` | |
//! |---|---|---|
//! | `road` | `road` | carriageways and paths, also private ones |
//! | `walk` | `footway` | sidewalks |
//! | `island` | `traffic_island` | refuges and medians |
//! | `crossing` | `crossing` | a crossing's footprint. Only in local files, as are the next |
//! | `parking`, `bus`, `rail` | | |
//! | `lake` | | the official shore, cut at parcels |
//!
//! Photos: `swissimage`, `lombardy`, `bolzano-2023`, `lazio-2020`, `campania-2020`,
//! `berlin`, `stuttgart`, `france`,
//! `austria`, `slovenia`, `slovenia-2023`. Photos (projected GeoTIFF) and surveys (GeoJSON in
//! degrees with a `surface`) can also be local files.
mod areas;
mod border;
mod spans;
mod cache;
mod crs;
mod dem;
mod library;
mod osm;
mod photo;
mod plazas;
mod scan;
mod stac;
mod survey;

pub use library::{fetch, Library};
pub use plazas::recognize_plazas;

use map_core::Country;
use map_format::{TileId, UNIT};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// What went wrong, for people.
#[derive(Clone, Debug, PartialEq)]
pub struct Error(pub String);

impl Error {
    /// Says where.
    fn at<E: std::fmt::Display>(place: impl AsRef<Path>) -> impl FnOnce(E) -> Self {
        move |e| Self(format!("{}: {e}", place.as_ref().display()))
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SourceInfo {
    pub id: String,
    /// What exactly was used: a date, flight years, or a hash of the content.
    pub version: String,
    pub credit: String,
    pub license: String,
    pub url: String,
}

/// A place to build, from regions/<country>/<name>.toml.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    /// <country>-<name>, as in the path.
    pub id: String,
    pub name: String,
    pub country: Country,
    /// Latitude, longitude and heading, degrees.
    pub start: (f64, f64, f32),
    /// Those the bounds touch, sorted.
    pub units: Vec<TileId>,
    /// Kilometres around the units that are drawn as distant terrain.
    backdrop: f64,
    osm: Vec<OsmSource>,
    photo: Vec<PhotoSource>,
    /// When set, only fetch imagery around toll plazas in these bounds.
    plaza_photo_bbox: Option<PlazaBounds>,
    survey: Vec<SurveySource>,
    scan: Vec<String>,
    neighbour: Option<Country>,
    /// Corridors are split before extraction, ordinary boxes after settlement.
    corridor: bool,
    /// The first is 1, of how many.
    part: Option<(usize, usize)>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct OsmSource {
    /// A dated extract. The hash pins it.
    url: String,
    md5: String,
}

/// A provider list can cover separate stretches of a corridor. Key
/// the coverage by source so changing fallback order cannot move it.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(untagged)]
enum PlazaBounds {
    All([f64; 4]),
    BySource(std::collections::BTreeMap<String, [f64; 4]>),
}

impl PlazaBounds {
    fn covers(&self, id: Option<&str>, lat: f64, lon: f64) -> bool {
        let inside = |&[west, south, east, north]: &[f64; 4]| {
            (west..=east).contains(&lon) && (south..=north).contains(&lat)
        };
        match self {
            Self::All(area) => inside(area),
            Self::BySource(areas) => match id {
                Some(name) => areas.get(name).is_some_and(inside),
                None => areas.values().any(inside),
            },
        }
    }
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(untagged)]
enum PhotoSource {
    Named(String),
    File(LocalFile),
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(untagged)]
enum SurveySource {
    Named(String),
    File(LocalFile),
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct LocalFile {
    /// From the region's folder.
    path: PathBuf,
    credit: String,
    license: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RegionFile {
    id: String,
    name: String,
    country: String,
    start: (f64, f64, f32),
    /// West, south, east, north.
    bbox: Option<[f64; 4]>,
    /// Sparse z14 columns [x, first y, last y], inclusive.
    columns: Option<Vec<[u32; 3]>>,
    #[serde(default = "backdrop")]
    backdrop: f64,
    #[serde(deserialize_with = "one_or_many")]
    osm: Vec<OsmSource>,
    #[serde(default)]
    photo: Vec<PhotoSource>,
    /// When set, only fetch imagery around toll plazas in these bounds.
    plaza_photo_bbox: Option<PlazaBounds>,
    #[serde(default)]
    survey: Vec<SurveySource>,
    /// Laser scans to find trees in.
    #[serde(default)]
    scan: Vec<String>,
    /// Whose rules hold across the Swiss border.
    #[serde(default)]
    neighbour: Option<String>,
    /// Into how many jobs CI cuts it (scripts/maps-plan.mjs).
    #[serde(default, rename = "parts")]
    _parts: u32,
}

fn backdrop() -> f64 {
    12.
}

fn one_or_many<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Vec<OsmSource>, D::Error> {
    struct Visit;
    impl<'de> serde::de::Visitor<'de> for Visit {
        type Value = Vec<OsmSource>;
        fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
            f.write_str("an OSM extract or a list of extracts")
        }
        fn visit_map<A: serde::de::MapAccess<'de>>(self, map: A) -> Result<Self::Value, A::Error> {
            Ok(vec![OsmSource::deserialize(serde::de::value::MapAccessDeserializer::new(map))?])
        }
        fn visit_seq<A: serde::de::SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
            let mut out = vec![];
            while let Some(item) = seq.next_element()? { out.push(item); }
            Ok(out)
        }
    }
    d.deserialize_any(Visit)
}

impl Region {
    pub fn read(path: &Path) -> Result<Self, Error> {
        let text = std::fs::read_to_string(path).map_err(Error::at(path))?;
        let folder = path.parent().unwrap_or(Path::new(""));
        let region = Self::parse(&text, folder).map_err(Error::at(path))?;
        // Unique, and what people type.
        let name = |p: &Path| p.file_stem().unwrap_or_default().to_string_lossy().into_owned();
        let id = format!("{}-{}", name(folder), name(path));
        if region.id != id { return Err(Error(format!("{}: id must be {id}", path.display()))); }
        Ok(region)
    }

    /// A share of its units, as a region with a cache of its own.
    pub fn part(self, i: usize, n: usize) -> Result<Self, Error> {
        if !(1..=n).contains(&i) { return Err(Error(format!("part {i} of {n}"))); }
        let id = format!("{}.{i}-{n}", self.id);
        if !self.corridor { return Ok(Self { id, part: Some((i, n)), ..self }); }
        if n > self.units.len() { return Err(Error("more parts than corridor units".into())); }
        // A country-wide extract won't fit in a region job. Split along
        // the longer axis until only this job's local box remains.
        let mut units = self.units;
        let (mut i, mut n) = (i, n);
        while n > 1 {
            let span = |axis: fn(&TileId) -> u32| units.iter().map(axis).max().unwrap() - units.iter().map(axis).min().unwrap();
            if span(|t| t.x) >= span(|t| t.y) { units.sort(); } else { units.sort_by_key(|t| (t.y, t.x)); }
            let half = n / 2;
            let cut = units.len() * half / n;
            if i <= half {
                units.truncate(cut);
                n = half;
            } else {
                units = units.split_off(cut);
                i -= half;
                n -= half;
            }
        }
        units.sort();
        Ok(Self { id, units, ..self })
    }

    fn parse(text: &str, folder: &Path) -> Result<Self, Error> {
        let mut file: RegionFile = toml::from_str(text).map_err(|e| Error(e.to_string()))?;
        let bad = |text: &str| Err(Error(text.into()));
        if file.id.is_empty() || !file.id.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-') {
            return bad("id: only lower case letters, digits and -");
        }
        let country = |code: &str| match code.as_bytes() {
            &[a, b] if a.is_ascii_uppercase() && b.is_ascii_uppercase() => Ok(Country([a, b])),
            _ => Err(Error("country: two capital letters".into())),
        };
        let neighbour = file.neighbour.as_deref().map(country).transpose()?;
        let country = country(&file.country)?;
        if let Some(neighbour) = neighbour {
            if (country != Country::CH && neighbour != Country::CH) || neighbour == country {
                return bad("neighbour: only the Swiss border is known");
            }
        }
        if file.osm.is_empty() { return bad("osm: at least one extract"); }
        if !(0. ..=60.).contains(&file.backdrop) { return bad("backdrop: 0 to 60 km"); }
        let tile = |lat: f64, lon: f64| TileId::containing(lat.to_radians(), lon.to_radians(), UNIT);
        let corridor = file.columns.is_some();
        let valid = |[west, south, east, north]: [f64; 4]| {
            -180. <= west && west < east && east <= 180. && -85. < south && south < north && north < 85.
        };
        if let Some(bounds) = &file.plaza_photo_bbox {
            if file.photo.is_empty() { return bad("plaza_photo_bbox needs an aerial photo provider"); }
            let valid = match bounds {
                PlazaBounds::All(area) => valid(*area),
                PlazaBounds::BySource(areas) => {
                    if areas.len() != file.photo.len() || !areas.keys().all(|key| {
                        file.photo.iter().any(|source| matches!(source, PhotoSource::Named(name) if name == key))
                    }) {
                        return bad("plaza_photo_bbox needs one area for each named photo provider");
                    }
                    areas.values().copied().all(valid)
                }
            };
            if !valid { return bad("plaza_photo_bbox: west, south, east, north in degrees"); }
        }
        let columns = match (file.bbox, file.columns) {
            (Some([west, south, east, north]), None) => {
                if !valid([west, south, east, north]) {
                    return bad("bbox: west, south, east, north in degrees");
                }
                let (nw, se) = (tile(north, west), tile(south, east));
                (nw.x..=se.x).map(|x| [x, nw.y, se.y]).collect()
            }
            (None, Some(columns)) => columns,
            _ => return bad("give either bbox or columns"),
        };
        let mut units = vec![];
        for [x, first, last] in columns {
            if first > last || TileId::new(UNIT, x, last).is_none() { return bad("invalid z14 column"); }
            if units.len() + (last - first + 1) as usize > 4096 { return bad("more than 4096 units"); }
            units.extend((first..=last).map(|y| TileId { z: UNIT, x, y }));
        }
        units.sort();
        if units.windows(2).any(|w| w[0] == w[1]) { return bad("overlapping columns"); }
        if !units.contains(&tile(file.start.0, file.start.1)) { return bad("start: outside the region"); }
        for source in &mut file.photo {
            match source {
                PhotoSource::Named(id) => { photo::Provider::named(id)?; }
                PhotoSource::File(f) => { f.path = folder.join(&f.path); f.id()?; }
            }
        }
        for source in &mut file.survey {
            if let SurveySource::File(f) = source { f.path = folder.join(&f.path); f.id()?; }
            source.check()?;
        }
        if let Some(id) = file.scan.iter().find(|id| !scan::known(id)) { return bad(&format!("Unknown scan {id}")); }
        Ok(Self {
            id: file.id, name: file.name, country, start: file.start, units, corridor,
            backdrop: file.backdrop, osm: file.osm, photo: file.photo, plaza_photo_bbox: file.plaza_photo_bbox,
            survey: file.survey, scan: file.scan, neighbour, part: None,
        })
    }
}

/// Terrain far from any unit, as a grid over a tile.
#[derive(Clone, Debug, PartialEq)]
pub struct Relief {
    /// Metres above sea level at the corners of the cells, row by row from
    /// the north-west.
    pub heights: Vec<f32>,
    /// From an aerial or satellite photo. Empty without one.
    pub rgb: Vec<[u8; 3]>,
}

#[cfg(test)]
mod tests {
    use super::*;

    pub const REGION: &str = r#"
        id = "town"
        name = "Town"
        country = "CH"
        start = [47.377, 8.54, 90.0]
        bbox = [8.53, 47.375, 8.54, 47.378]
        photo = ["swissimage", { path = "a.tif", credit = "A", license = "B" }]
        survey = ["av-zh"]
        osm = { url = "https://example.org/x.osm.pbf", md5 = "00" }
    "#;

    #[test]
    fn plaza_photo_coverage_is_independent_of_the_region_bounds() {
        let region = |area: &str| Region::parse(&format!("{REGION}\nplaza_photo_bbox = [{area}]"), Path::new(""));
        assert!(region("8.535, 47.375, 8.56, 47.38").is_ok());
        assert!(region("8.56, 47.375, 8.535, 47.38").is_err());
        assert!(region("8.55, 47.4, 8.56, 47.4").is_err());
        assert!(region("8.55, 47.4, 8.56, 91.0").is_err());
    }

    #[test]
    fn per_provider_plaza_coverage_checks_every_source_and_every_box() {
        let base = REGION.lines().filter(|line| !line.contains("photo =")).collect::<Vec<_>>().join("\n");
        let parse = |areas: &str| Region::parse(&format!("{base}\nphoto = ['swissimage', 'lombardy']\n[plaza_photo_bbox]\n{areas}"), Path::new(""));
        let first = "swissimage = [8.5, 47.3, 8.55, 47.4]";
        let second = "lombardy = [8.55, 47.3, 8.6, 47.4]";
        let area = parse(&format!("{first}\n{second}")).unwrap().plaza_photo_bbox.unwrap();
        assert!(area.covers(None, 47.35, 8.58));
        assert!(area.covers(Some("lombardy"), 47.35, 8.58));
        assert!(!area.covers(Some("swissimage"), 47.35, 8.58));
        assert!(!area.covers(None, 47.35, 8.62));
        assert!(area.covers(Some("swissimage"), 47.35, 8.55));
        assert!(area.covers(Some("lombardy"), 47.35, 8.55));
        let duplicated = format!("{base}\nphoto = ['swissimage', 'swissimage']\n[plaza_photo_bbox]\n{first}\n{second}");
        assert!(Region::parse(&duplicated, Path::new("")).is_err());
        assert!(parse(first).is_err());
        assert!(parse(&format!("{first}\n{second}\nextra = [8.5, 47.3, 8.6, 47.4]")).is_err());
        assert!(parse(&format!("{first}\nlombardy = [8.6, 47.3, 8.5, 47.4]")).is_err());
    }

    #[test]
    fn reads_regions() {
        let region = Region::parse(REGION, Path::new("/regions/ch")).unwrap();
        assert_eq!(region.units, [TileId { z: 14, x: 8580, y: 5737 }]);
        assert_eq!((region.country, region.backdrop), (Country::CH, 12.));
        assert!(matches!(&region.photo[1], PhotoSource::File(f) if f.path == Path::new("/regions/ch/a.tif")));
        for (from, to) in [("swissimage", "nowhere"), ("av-zh", "av-xx"), ("\"CH\"", "\"ch\""), ("8.54, 90", "9.54, 90"), ("name", "nam"), ("47.378", "47.3")] {
            assert!(Region::parse(&REGION.replace(from, to), Path::new("")).is_err(), "{from} {to}");
        }
        assert_eq!(region.osm.len(), 1);
    }

    #[test]
    fn parses_multiple_osm_extracts_and_border_neighbours() {
        let multi = REGION.replace(
            r#"osm = { url = "https://example.org/x.osm.pbf", md5 = "00" }"#,
            "[[osm]]\nurl = \"https://example.org/ch.osm.pbf\"\nmd5 = \"00\"\n[[osm]]\nurl = \"https://example.org/it.osm.pbf\"\nmd5 = \"11\"",
        );
        let region = Region::parse(&multi, Path::new("")).unwrap();
        assert_eq!(region.osm.len(), 2);
        assert_eq!(region.osm[1].md5, "11");
        let empty = REGION.replace(r#"osm = { url = "https://example.org/x.osm.pbf", md5 = "00" }"#, "osm = []");
        assert!(Region::parse(&empty, Path::new("")).is_err());
        let foreign = REGION.replace("country = \"CH\"", "country = \"IT\"\nneighbour = \"CH\"");
        let foreign = Region::parse(&foreign, Path::new("")).unwrap();
        assert_eq!((foreign.country, foreign.neighbour), (Country::IT, Some(Country::CH)));
        assert!(Region::parse(&REGION.replace("country = \"CH\"", "country = \"IT\"\nneighbour = \"FR\""), Path::new("")).is_err());
        assert!(Region::parse(&REGION.replace("country = \"CH\"", "country = \"CH\"\nneighbour = \"CH\""), Path::new("")).is_err());
    }

    #[test]
    fn corridor_parts_are_disjoint_and_exhaustive() {
        let input = REGION.replace("bbox = [8.53, 47.375, 8.54, 47.378]", "columns = [[8580,5735,5739],[8581,5736,5737]]");
        let region = Region::parse(&input, Path::new("")).unwrap();
        let mut pieces: Vec<_> = (1..=3).flat_map(|i| region.clone().part(i, 3).unwrap().units).collect();
        pieces.sort();
        assert_eq!(pieces, region.units);
        assert!(region.part(1, 8).is_err());
        assert!(Region::parse(&input.replace("8581", "8580"), Path::new("")).is_err());
    }

    #[test]
    fn the_checked_in_regions_are_valid() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../regions");
        let mut ids = std::collections::BTreeSet::new();
        let mut files = std::collections::BTreeSet::new();
        let mut surveys = std::collections::BTreeSet::new();
        let cache = cache::tests::Temp::new("regions");
        let store = cache::Store::new(&cache.0);
        for country in std::fs::read_dir(root).unwrap() {
            for file in std::fs::read_dir(country.unwrap().path()).unwrap() {
                let path = file.unwrap().path();
                if path.extension().is_some_and(|s| s == "geojson") {
                    files.insert(path);
                    continue;
                }
                let region = Region::read(&path).unwrap();
                for source in &region.survey {
                    if let SurveySource::File(f) = source {
                        surveys.insert(f.path.clone());
                        source.fetch(&store, &region.id, &region.units).unwrap();
                        assert!(!source.items(&cache.0, &region.id).unwrap().is_empty());
                    }
                }
                assert!(ids.insert(region.id));
            }
        }
        assert_eq!(surveys, files);
        assert!(ids.contains("ch-lugano"));
    }
}
