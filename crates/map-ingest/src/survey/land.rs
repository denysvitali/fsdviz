//! The cantonal MOpublic land cover layer, distributed as one shapefile.
//! Keep only the polygons around this region's roads in the offline lock.
use super::{area, unzip, window};
use crate::areas::{Item, Place};
use crate::cache::{self, Check, Store};
use crate::crs::Crs;
use crate::{Error, SourceInfo};
use map_core::Frame;
use map_format::TileId;
use sha2::{Digest, Sha256};
use shapefile::{dbase, Polygon, PolygonRing};
use std::io::{Cursor, Read};
use std::path::Path;

type Area = (String, Vec<Vec<Place>>);

fn path(region: &str, id: &str) -> String {
    format!("regions/{region}/{id}.json")
}

pub(super) fn fetch(store: &Store, id: &str, credit: &str, region: &str, units: &[TileId]) -> Result<SourceInfo, Error> {
    let canton = id[3..].to_ascii_uppercase();
    let name = format!("av_{canton}_shp_lv95.zip");
    let url = format!("https://geodienste.ch/downloads/shapefile/av/{canton}/deu/{name}");
    let archive = store.root.join("archives").join(name);
    if !archive.exists() && store.download::<Sha256>(&archive, &url, Check::Starts(b"PK"))?.is_none() {
        return Err(Error(format!("{url}: not found")));
    }
    let data = std::fs::read(&archive).map_err(Error::at(&archive))?;
    let layer = |suffix| {
        let name = format!("shapefiles/av/lcsf.{suffix}");
        let mut file = unzip(&data, &name).ok_or_else(|| Error(format!("{}: missing {name}", archive.display())))?;
        let mut bytes = Vec::new();
        file.read_to_end(&mut bytes).map_err(Error::at(&archive))?;
        Ok::<_, Error>(Cursor::new(bytes))
    };
    let shapes = shapefile::ShapeReader::new(layer("shp")?).map_err(Error::at(&archive))?;
    let fields = dbase::Reader::new(layer("dbf")?).map_err(Error::at(&archive))?;
    drop(data);
    let mut reader = shapefile::Reader::new(shapes, fields);
    let windows: Vec<_> = units.iter().map(|&u| (window(u), Frame::new(u).unproject(map_core::P::ZERO))).collect();
    let mut areas = vec![];
    for row in reader.iter_shapes_and_records_as::<Polygon, dbase::Record>() {
        let (shape, record) = row.map_err(Error::at(&archive))?;
        let Some(dbase::FieldValue::Character(Some(class))) = record.get("Art") else { continue };
        let surface = match class.as_str() {
            "Strasse_Weg" => "road",
            "Trottoir" => "walk",
            "Verkehrsinsel" => "island",
            "Gewaesser_stehendes" => "lake",
            _ => continue,
        };
        let b = shape.bbox();
        if let Some(&(_, near)) = windows.iter().find(|([w, s, e, n], _)| {
            b.min.x <= *e as f64 && b.max.x >= *w as f64 && b.min.y <= *n as f64 && b.max.y >= *s as f64
        }) {
            polygons(&mut areas, surface, &shape, near)?;
        }
    }
    if !units.is_empty() && !areas.iter().any(|(kind, _)| kind == "road") {
        return Err(Error(format!("{region}: {id} has no road polygons")));
    }
    let path = path(region, id);
    let bytes = serde_json::to_vec(&areas).map_err(Error::at(&path))?;
    cache::write(&store.root.join(&path), &bytes)?;
    store.made(&path)?;
    Ok(SourceInfo {
        id: id.into(), version: cache::hex(&Sha256::digest(&bytes)[..6]), credit: format!("{credit}, via geodienste.ch"),
        license: "https://geodienste.ch/services/av/info".into(), url,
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
