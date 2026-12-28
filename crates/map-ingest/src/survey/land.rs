//! Swiss cadastral surveys (DM.01-AV-CH), one ZIP per municipality.
//! Keep only the polygons around this region's roads in the offline lock.
use super::{archive, area, window};
use crate::areas::{Item, Place};
use crate::cache::{self, Check, Store};
use crate::crs::Crs;
use crate::{Error, SourceInfo};
use map_core::Frame;
use map_format::TileId;
use sha2::{Digest, Sha256};
use shapefile::{dbase, Polygon, PolygonRing, PolygonZ};
use std::collections::BTreeSet;
use std::io::{Cursor, Read, Seek};
use std::path::Path;

type Area = (String, Vec<Vec<Place>>);
type Window = ([i64; 4], (f64, f64));

const BOUNDARIES: &str = "https://data.geo.admin.ch/ch.swisstopo.swissboundaries3d/swissboundaries3d_2026-01/swissboundaries3d_2026-01_2056_5728.shp.zip";
const SHA: &str = "a467d7eec8395d746253c68095c75a2540b52064bc83a6b35cf101efb625733d";
const SURVEY: &str = "https://api3.geo.admin.ch/featureattachments/ch.swisstopo-vd.amtliche-vermessung/DM01AVCH24D/SHP";

fn path(region: &str, id: &str) -> String {
    format!("regions/{region}/{id}.json")
}

fn nearby(windows: &[Window], left: f64, bottom: f64, right: f64, top: f64) -> Option<(f64, f64)> {
    windows.iter().find(|([w, s, e, n], _)| {
        left <= *e as f64 && bottom <= *n as f64 && right >= *w as f64 && top >= *s as f64
    }).map(|&(_, near)| near)
}

/// The boundary layer supplies the identifiers, including any municipalities
/// that only touch a unit's margin. No addresses or parcel queries.
fn municipalities(store: &Store, canton: &str, windows: &[Window]) -> Result<BTreeSet<u32>, Error> {
    let number = match canton {
        "ZH" => 1, "BE" => 2, "TI" => 21,
        _ => return Err(Error(format!("Unknown canton {canton}"))),
    };
    let path = store.root.join("survey/swissboundaries3d-2026-01.zip");
    if !cache::hash::<Sha256>(&path).is_ok_and(|h| h.0 == SHA) && store.download::<Sha256>(&path, BOUNDARIES, Check::Sha256(SHA))?.is_none() {
        return Err(Error(format!("{BOUNDARIES}: not found")));
    }
    let data = std::fs::read(&path).map_err(Error::at(&path))?;
    let layer = |suffix| {
        let name = format!("swissBOUNDARIES3D_1_5_TLM_HOHEITSGEBIET.{suffix}");
        let mut file = archive::unzip(&data, &name).ok_or_else(|| Error(format!("{}: missing {name}", path.display())))?;
        let mut bytes = Vec::new();
        file.read_to_end(&mut bytes).map_err(Error::at(&path))?;
        Ok::<_, Error>(Cursor::new(bytes))
    };
    let shapes = shapefile::ShapeReader::new(layer("shp")?).map_err(Error::at(&path))?;
    let fields = dbase::Reader::new(layer("dbf")?).map_err(Error::at(&path))?;
    let mut reader = shapefile::Reader::new(shapes, fields);
    let mut ids = BTreeSet::new();
    for entry in reader.iter_shapes_and_records_as::<PolygonZ, dbase::Record>() {
        let (shape, record) = entry.map_err(Error::at(&path))?;
        let b = shape.bbox();
        if nearby(windows, b.min.x, b.min.y, b.max.x, b.max.y).is_none() { continue; }
        if !matches!(record.get("OBJEKTART"), Some(dbase::FieldValue::Character(Some(kind))) if kind == "Gemeindegebiet") { continue; }
        if !matches!(record.get("KANTONSNUM"), Some(dbase::FieldValue::Numeric(Some(n))) if *n == f64::from(number)) { continue; }
        let Some(dbase::FieldValue::Numeric(Some(id))) = record.get("BFS_NUMMER") else { return Err(Error("Missing municipality number".into())) };
        ids.insert(*id as u32);
    }
    Ok(ids)
}

/// Read only ART_TXT. A blank polygon can have "-" in the numeric
/// QUALITAET column, which is invalid as a number even for an empty row.
struct LandCover(Option<String>);
const CLASS: usize = 7;

impl dbase::ReadableRecord for LandCover {
    fn read_using<R: Read + Seek, M: Read + Seek>(fields: &mut dbase::FieldIterator<R, M>) -> Result<Self, dbase::FieldError> {
        for _ in 0..CLASS { fields.skip_next_field()?; }
        Ok(Self(fields.read_next_field_as()?.value))
    }
}

fn collect(store: &Store, url: &str, windows: &[Window], areas: &mut Vec<Area>) -> Result<(), Error> {
    let [shp, dbf] = archive::layer(store, url, "de/Bo_BoFlaeche_A")?;
    let shapes = shapefile::ShapeReader::new(shp).map_err(Error::at(url))?;
    let fields = dbase::Reader::new(dbf).map_err(Error::at(url))?;
    if fields.fields().get(CLASS).map(|f| f.name()) != Some("ART_TXT") {
        return Err(Error(format!("{url}: unexpected land cover fields")));
    }
    let mut reader = shapefile::Reader::new(shapes, fields);
    for row in reader.iter_shapes_and_records_as::<Polygon, LandCover>() {
        let (shape, LandCover(class)) = row.map_err(Error::at(url))?;
        let Some(class) = class else { continue };
        let surface = match class.as_str() {
            "befestigt.Strasse_Weg" => "road",
            "befestigt.Trottoir" => "walk",
            "befestigt.Verkehrsinsel" => "island",
            "Gewaesser.stehendes" => "lake",
            _ => continue,
        };
        let b = shape.bbox();
        if let Some(near) = nearby(windows, b.min.x, b.min.y, b.max.x, b.max.y) {
            polygons(areas, surface, &shape, near)?;
        }
    }
    Ok(())
}

pub(super) fn fetch(store: &Store, id: &str, credit: &str, region: &str, units: &[TileId]) -> Result<SourceInfo, Error> {
    let canton = id[3..].to_ascii_uppercase();
    let windows: Vec<_> = units.iter().map(|&u| (window(u), Frame::new(u).unproject(map_core::P::ZERO))).collect();
    let mut areas = vec![];
    for bfs in municipalities(store, &canton, &windows)? {
        collect(store, &format!("{SURVEY}/{canton}/{bfs}.zip"), &windows, &mut areas)?;
    }
    if !units.is_empty() && !areas.iter().any(|(kind, _)| kind == "road") {
        return Err(Error(format!("{region}: {id} has no road polygons")));
    }
    let path = path(region, id);
    let bytes = serde_json::to_vec(&areas).map_err(Error::at(&path))?;
    cache::write(&store.root.join(&path), &bytes)?;
    store.made(&path)?;
    Ok(SourceInfo {
        id: id.into(), version: cache::hex(&Sha256::digest(&bytes)[..6]), credit: format!("{credit}, swissBOUNDARIES3D © swisstopo"),
        license: "https://data.geo.admin.ch/ch.swisstopo-vd.amtliche-vermessung/data.zip".into(),
        url: "https://data.geo.admin.ch/ch.swisstopo-vd.amtliche-vermessung/meta.txt".into(),
    })
}

/// Each outer ring starts a polygon, followed by its holes.
fn polygons(out: &mut Vec<Area>, surface: &str, shape: &Polygon, near: (f64, f64)) -> Result<(), Error> {
    let start = out.len();
    for ring in shape.rings() {
        if matches!(ring, PolygonRing::Outer(_)) { out.push((surface.into(), vec![])); }
        let (_, rings) = out[start..].last_mut().ok_or_else(|| Error("land cover polygon starts with a hole".into()))?;
        rings.push(ring.points().iter().map(|p| Crs::Lv95.unproject([p.x, p.y], near).into()).collect());
    }
    Ok(())
}

pub(super) fn read(cache: &Path, region: &str, id: &str) -> Result<Vec<Item>, Error> {
    let path = cache.join(path(region, id));
    let areas: Vec<Area> = serde_json::from_slice(&std::fs::read(&path).map_err(Error::at(&path))?).map_err(Error::at(&path))?;
    Ok(areas.into_iter().filter_map(|(surface, rings)| area(&surface, rings)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use shapefile::Point;

    #[test]
    fn islands_and_disjoint_parts_survive_the_offline_cache() {
        let temp = cache::tests::Temp::new("land");
        let square = |x: f64, d: f64| [(0., 0.), (0., d), (d, d), (d, 0.)].map(|(a, b)| Point::new(2683000. + x + a, 1248000. + x + b)).to_vec();
        let shape = Polygon::with_rings(vec![
            PolygonRing::Outer(square(0., 10.)), PolygonRing::Inner(square(2., 3.)), PolygonRing::Outer(square(20., 4.)),
        ]);
        let mut areas = vec![];
        let frame = Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        polygons(&mut areas, "road", &shape, frame.unproject(map_core::P::ZERO)).unwrap();
        cache::write(&temp.0.join(path("town", "av-zh")), &serde_json::to_vec(&areas).unwrap()).unwrap();
        let items = read(&temp.0, "town", "av-zh").unwrap();
        assert_eq!(items.len(), 2);
        assert_eq!(items[0].tags["area:highway"], "road");
        let feature = items[0].feature(&frame, 1, map_core::Evidence::Surveyed).unwrap();
        let map_core::Geometry::Area(polygon) = feature.geometry else { panic!() };
        assert!((polygon.area() - 91.).abs() < 0.5);
    }
}
