//! Precomputed, measured streets from scripts/surfaces/live.py. Like ordinary
//! detail tiles, these stay in tile units until cut around the car.
use super::{feature, layer, lines, overture, polygon_rings, segments, surfaces, zigzag, Buildings, Error, Result, Value};
use crate::protobuf::Reader;
use crate::scenery::{regional::MAX_DECOMPRESSED, details::{Class, Crossing, Details, Road, Tree}};
use std::sync::Arc;

#[derive(Debug, Default, Clone)]
pub struct Region {
    /// Covered rectangle, min then max. Leave the rest to the base map.
    pub bounds: [[f32; 2]; 2],
    pub paint: Vec<Paint>,
    pub furniture: Vec<Fixture>,
    pub wires: Vec<Wire>,
    /// A measured tile may have no buildings. None means decoding failed.
    pub buildings: Option<Arc<Buildings>>,
}

/// Static map scenery. Never entered into a list of detected objects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Item { Bollard, Bench, Railing, Lamp, Rack, Mast(u16) }

/// A span of overhead line. Ends share the road tile's coordinates.
/// The two elevations are metres above the local street, independent
/// of the vertical datum of the city that supplied the data.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wire {
    pub ends: [[f32; 2]; 2],
    pub heights: [f32; 2],
    pub contact: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fixture {
    /// Tile coordinates until cut, like the trees and street lamps.
    pub at: [f32; 2],
    /// Centre to one end, always in east/north metres. For a lamp this
    /// spans the foot of the mast, pointing toward its lantern.
    pub half: [f32; 2],
    pub kind: Item,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Colour {
    #[default]
    White,
    Yellow,
    Red,
}

#[derive(Debug, Default, Clone)]
pub struct Paint {
    /// One simple polygon, without a repeated closing vertex.
    pub points: Vec<[f32; 2]>,
    pub colour: Colour,
}

fn checked(points: &[[f32; 2]]) -> Result<()> {
    if points.iter().flatten().any(|v| !(0.0..=1.0).contains(v)) {
        return Err(Error::Malformed("outside regional tile"));
    }
    Ok(())
}

fn coverage(tile: &[u8]) -> Result<[[f32; 2]; 2]> {
    let bad = Error::Malformed("regional coverage");
    let Some(layer) = layer(tile, b"coverage")? else { return Err(bad) };
    let mut bounds: [[f32; 2]; 2] = [[1.; 2], [0.; 2]];
    if layer.features.is_empty() || layer.features.len() > 64 { return Err(bad); }
    for f in layer.features {
        let (3, _, geom) = feature(f)? else { return Err(bad) };
        let mut points = Vec::new();
        polygon_rings(&mut points, geom, layer.scale, 4, 1)?;
        checked(&points)?;
        if points.len() != 4 { return Err(bad); }
        for (i, p) in points.iter().enumerate() {
            let q = points[(i + 1) % 4];
            if (p[0] == q[0]) == (p[1] == q[1]) { return Err(bad); }
            for (axis, &v) in p.iter().enumerate() {
                bounds[0][axis] = bounds[0][axis].min(v);
                bounds[1][axis] = bounds[1][axis].max(v);
            }
        }
    }
    Ok(bounds)
}

fn markings(tile: &[u8]) -> Result<Vec<Paint>> {
    let mut paint = Vec::new();
    let mut remaining = 1 << 18;
    for (name, colour) in [(b"white" as &[u8], Colour::White), (b"yellow", Colour::Yellow), (b"red", Colour::Red)] {
        let Some(layer) = layer(tile, name)? else { continue };
        for f in layer.features {
            let (3, _, geom) = feature(f)? else { return Err(Error::Malformed("paint polygon")) };
            let mut points = Vec::new();
            let rings = polygon_rings(&mut points, geom, layer.scale, remaining.min(4096), 128)?;
            remaining -= points.len();
            checked(&points)?;
            if rings.len() == 1 {
                if points.first() == points.last() { points.pop(); }
                paint.push(Paint { points, colour });
                continue;
            }
            // Quantization can split a feature or collapse it entirely.
            for (range, _) in rings {
                let mut ring = points[range].to_vec();
                if ring.first() == ring.last() { ring.pop(); }
                paint.push(Paint { points: ring, colour });
            }
        }
    }
    Ok(paint)
}

fn props(tile: &[u8], out: &mut Details) -> Result<Vec<Fixture>> {
    let mut remaining = 1 << 16;
    let mut furniture = Vec::new();
    for name in [b"tree" as &[u8], b"lamp", b"crossing", b"post", b"bench", b"rail", b"rack", b"mast"] {
        let Some(layer) = layer(tile, name)? else { continue };
        if layer.features.len() > remaining { return Err(Error::TooLarge); }
        remaining -= layer.features.len();
        for &f in &layer.features {
            let bad = Error::Malformed("regional point");
            let (1, tags, geom) = feature(f)? else { return Err(bad) };
            let mut ints = Reader::packed(geom);
            let mut next = || ints.next().ok_or(bad.clone())?.map_err(Error::from);
            if next()? != 9 { return Err(bad); }
            let at = [next()?, next()?].map(|v| zigzag(v) as f32 * layer.scale);
            if ints.next().is_some() { return Err(bad); }
            checked(&[at])?;
            let mut height = 0.;
            let (mut yaw, mut length) = (None, None);
            let mut crossing = Crossing { at, zebra: false, yellow: false, signals: false, island: false };
            layer.tags(tags, |key, v| match (key, v) {
                (b"height", Value::Number(h)) if name == b"tree" && (0.0..=80.0).contains(&h) => height = h as f32,
                (b"height", Value::Number(cm)) if name == b"mast" && (400.0..=1800.0).contains(&cm) && cm.fract() == 0.0 => height = cm as f32,
                (b"zebra", Value::Bool(b)) => crossing.zebra = b,
                (b"yellow", Value::Bool(b)) => crossing.yellow = b,
                (b"island", Value::Bool(b)) => crossing.island = b,
                (b"signals", Value::Bool(b)) => crossing.signals = b,
                (b"yaw", Value::Number(n)) if n.abs() <= 6284. && n.fract() == 0. => yaw = Some(n as f32 * 0.001),
                (b"length", Value::Number(n)) if (10.0..=500.0).contains(&n) && n.fract() == 0. => length = Some(n as f32 * 0.01),
                _ => {}
            })?;
            match name {
                b"tree" => out.trees.push(Tree { at, height, conifer: false }),
                b"mast" if height >= 400. => {
                    let (sin, cos) = yaw.unwrap_or(0.).sin_cos();
                    furniture.push(Fixture { at, half: [sin * 0.085, -cos * 0.085], kind: Item::Mast(height as u16) });
                }
                b"lamp" => {
                    // Only inventoried positions carry an orientation.
                    // Keep all the points for the recorded light layer.
                    out.lamps.push(at);
                    if let Some(yaw) = yaw {
                        // The explorer arm runs down local -X.
                        let (sin, cos) = yaw.sin_cos();
                        furniture.push(Fixture { at, half: [-cos * 0.09, -sin * 0.09], kind: Item::Lamp });
                    }
                }
                b"crossing" => out.crossings.push(crossing),
                b"post" => furniture.push(Fixture { at, half: [0., -0.04], kind: Item::Bollard }),
                _ => {
                    // The bench, panel and stands run along the explorer's
                    // local +Z axis (south before rotation about +Y).
                    let Some(yaw) = yaw else { continue };
                    let (kind, span) = match (name, length) {
                        (b"bench", _) => (Item::Bench, 2.),
                        (b"rail", Some(length)) => (Item::Railing, length),
                        // Four 62 cm gaps between the five hoops.
                        (b"rack", _) => (Item::Rack, 2.48),
                        _ => continue,
                    };
                    let (sin, cos) = yaw.sin_cos();
                    furniture.push(Fixture { at, half: [sin * span * 0.5, -cos * span * 0.5], kind });
                }
            }
        }
    }
    Ok(furniture)
}

fn streets(tile: &[u8], out: &mut Details) -> Result<()> {
    let Some(layer) = layer(tile, b"street")? else { return Ok(()) };
    let mut remaining = 1 << 17;
    for &f in &layer.features {
        let (2, tags, geom) = feature(f)? else { return Err(Error::Malformed("regional street")) };
        let (mut class, mut width) = (None, 0.);
        let (mut link, mut oneway, mut structure, mut roundabout) = (false, false, false, false);
        layer.tags(tags, |key, v| match (key, v) {
            (b"class", Value::Text(raw)) => {
                link = raw.ends_with(b"_link");
                class = match raw {
                    b"road" => Some(Class::Unclassified),
                    _ => segments::class(raw.strip_suffix(b"_link").unwrap_or(raw)),
                };
            }
            (b"width", Value::Number(w)) if (0.0..=80.0).contains(&w) => width = w as f32,
            (b"oneway", Value::Bool(b)) => oneway = b,
            (b"structure", Value::Bool(b)) => structure = b,
            (b"roundabout", Value::Bool(b)) => roundabout = b,
            _ => {}
        })?;
        let Some(class) = class else { continue };
        lines(geom, layer.scale, &mut remaining, |line| {
            checked(&line)?;
            out.roads.push(Road {
                line, class, width, oneway, link, structure, roundabout,
                unpaved: false, covered: false, tunnel: false,
            });
            Ok(())
        })?;
    }
    Ok(())
}

fn trams(tile: &[u8], out: &mut Details) -> Result<()> {
    let Some(layer) = layer(tile, b"tram")? else { return Ok(()) };
    let mut remaining = 32_768;
    for &f in &layer.features {
        let (2, tags, geom) = feature(f)? else { return Err(Error::Malformed("regional tram")) };
        let mut gauge = None;
        let mut bed = super::ground::TrackBed::Street;
        layer.tags(tags, |key, v| match (key, v) {
            (b"bridge", Value::Bool(true)) => bed = super::ground::TrackBed::Bridge,
            (b"gauge", Value::Number(mm)) if (600.0..=2000.0).contains(&mm) && mm.fract() == 0.0 => {
                gauge = Some(mm as f32 / 1000.)
            }
            _ => {}
        })?;
        let Some(gauge) = gauge else { continue };
        lines(geom, layer.scale, &mut remaining, |line| {
            checked(&line)?;
            out.land.track(line, gauge, bed, 1.);
            Ok(())
        })?;
    }
    Ok(())
}

fn overhead(tile: &[u8]) -> Result<Vec<Wire>> {
    let Some(layer) = layer(tile, b"wire")? else { return Ok(vec![]) };
    let mut remaining = 32_768;
    if layer.features.len() > remaining / 2 { return Err(Error::TooLarge); }
    let mut out = Vec::with_capacity(layer.features.len());
    for &f in &layer.features {
        let (2, tags, geom) = feature(f)? else { return Err(Error::Malformed("regional wire")) };
        let mut contact = None;
        let mut heights = [0.; 2];
        layer.tags(tags, |key, value| match (key, value) {
            (b"contact", Value::Bool(b)) => contact = Some(b),
            (b"height" | b"end", Value::Number(cm)) if (400.0..=1600.0).contains(&cm) && cm.fract() == 0.0 => {
                heights[usize::from(key == b"end")] = cm as f32 * 0.01;
            }
            _ => {}
        })?;
        let Some(contact) = contact else { continue };
        if heights.iter().any(|&h| h == 0. || contact && h > 7.) { continue; }
        lines(geom, layer.scale, &mut remaining, |line| {
            checked(&line)?;
            let [a, b] = line[..] else { return Err(Error::Malformed("regional wire span")) };
            if a != b { out.push(Wire { ends: [a, b], heights, contact }); }
            Ok(())
        })?;
    }
    Ok(out)
}

fn read(tile: &[u8]) -> Result<Details> {
    if tile.len() > MAX_DECOMPRESSED { return Err(Error::TooLarge); }
    let bounds = coverage(tile)?;
    let paint = markings(tile)?;
    let mut out = Details::default();
    let furniture = props(tile, &mut out)?;
    let wires = overhead(tile)?;
    streets(tile, &mut out)?;
    trams(tile, &mut out)?;
    surfaces::decode(tile, &mut out);
    surfaces::cover(tile, &mut out);
    checked(&out.land.points)?;
    let buildings = overture::buildings(tile).ok().filter(|b| checked(&b.points).is_ok()).map(Arc::new);
    out.regional = Some(Region { bounds, paint, furniture, wires, buildings });
    Ok(out)
}

/// Accept a decompressed tile atomically. A broken tile must not suppress
/// underlying streets, and a broken building layer can fall back separately.
pub fn decode(tile: &[u8], out: &mut Details) {
    if let Ok(details) = read(tile) { *out = details; }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protobuf::build::{nested, varint};
    use crate::scenery::mvt::ground::Surface;

    // Western half of the tile, extent 131072.
    const RECT: &[u64] = &[9, 0, 0, 26, 131072, 0, 0, 262144, 131071, 0, 15];
    const AT: &[u64] = &[9, 65536, 131072];

    fn one(name: &[u8], kind: u8, geom: &[u64], attrs: &[(&[u8], &[u8])]) -> Vec<u8> {
        let mut body = nested(1, name);
        let mut tags = Vec::new();
        for (i, (key, value)) in attrs.iter().enumerate() {
            body.extend(nested(3, key));
            body.extend(nested(4, value));
            tags.extend([i as u8, i as u8]);
        }
        let mut feature = nested(2, &tags);
        feature.extend([24, kind]);
        feature.extend(nested(4, &geom.iter().copied().flat_map(varint).collect::<Vec<_>>()));
        body.extend(nested(2, &feature));
        body.push(40);
        body.extend(varint(1 << 17));
        nested(3, &body)
    }

    #[test]
    fn requires_two_measured_ends_and_rejects_unsafe_wire_heights() {
        let cm = |n| [vec![40], varint(n)].concat();
        for (contact, height, end, good) in [
            (true, 550, 575, true), (false, 580, 870, true),
            (true, 399, 500, false), (true, 500, 701, false), (false, 400, 1601, false),
        ] {
            let mut tile = one(b"coverage", 3, RECT, &[]);
            tile.extend(one(b"wire", 2, &[9, 1024, 1024, 10, 2048, 0], &[
                (b"contact", &[56, u8::from(contact)]), (b"height", &cm(height)), (b"end", &cm(end)),
            ]));
            tile.extend(one(b"mast", 1, AT, &[(b"height", &cm(880))]));
            let d = read(&tile).unwrap();
            let r = d.regional.unwrap();
            assert_eq!(r.wires.len(), usize::from(good));
            if good {
                assert_eq!(r.wires[0].contact, contact);
                assert_eq!(r.wires[0].heights, [height as f32 * 0.01, end as f32 * 0.01]);
                assert!(r.wires[0].ends[1][0] > r.wires[0].ends[0][0]);
            }
            assert_eq!(r.furniture[0].kind, Item::Mast(880));
            assert!(d.lamps.is_empty() && d.roads.is_empty() && d.trees.is_empty() && r.paint.is_empty());
        }
    }

    #[test]
    fn street_furniture_keeps_its_metric_span_and_signed_orientation() {
        let mut tile = one(b"coverage", 3, RECT, &[]);
        // Signed zigzag -1571 mrad and unsigned 210 cm.
        let west = [vec![48], varint(3141)].concat();
        let span = [vec![40], varint(210)].concat();
        tile.extend(one(b"post", 1, AT, &[]));
        tile.extend(one(b"bench", 1, AT, &[(b"yaw", &west)]));
        tile.extend(one(b"rail", 1, AT, &[(b"yaw", &[40, 0]), (b"length", &span)]));
        tile.extend(one(b"rack", 1, AT, &[(b"yaw", &west)]));
        let details = read(&tile).unwrap();
        assert!(details.crossings.is_empty() && details.lamps.is_empty() && details.trees.is_empty());
        let f = details.regional.unwrap().furniture;
        assert_eq!(f.iter().map(|p| p.kind).collect::<Vec<_>>(), [Item::Bollard, Item::Bench, Item::Railing, Item::Rack]);
        assert_eq!(f[0].at, [0.25, 0.5]);
        assert!((f[1].half[0] + 1.).abs() < 0.001 && f[1].half[1].abs() < 0.001);
        assert_eq!(f[2].half, [0., -1.05]);
        assert!((f[3].half[0] + 1.24).abs() < 0.001 && f[3].half[1].abs() < 0.001);
    }

    #[test]
    fn only_oriented_lamp_points_stand_as_static_masts() {
        let angle = [vec![48], varint(3141)].concat(); // -1.571 rad
        let invalid = [vec![40], varint(6285)].concat();
        for (yaw, mapped) in [(angle, true), (invalid, false)] {
            let mut tile = one(b"coverage", 3, RECT, &[]);
            tile.extend(one(b"lamp", 1, AT, &[(b"yaw", &yaw)]));
            let details = read(&tile).unwrap();
            assert_eq!(details.lamps, [[0.25, 0.5]]);
            let f = details.regional.unwrap().furniture;
            assert_eq!(f.len(), usize::from(mapped));
            if mapped {
                assert_eq!(f[0].kind, Item::Lamp);
                assert_eq!(f[0].at, [0.25, 0.5]);
                assert!(f[0].half[0].abs() < 0.001 && (f[0].half[1] - 0.09).abs() < 0.001);
            }
        }
    }

    #[test]
    fn incomplete_furniture_does_not_replace_the_underlying_street() {
        let mut tile = one(b"coverage", 3, RECT, &[]);
        tile.extend(one(b"rail", 1, AT, &[(b"yaw", &[40, 0]), (b"length", &[40, 0])]));
        tile.extend(one(b"bench", 1, AT, &[]));
        tile.extend(one(b"rack", 1, AT, &[]));
        tile.extend(one(b"lamp", 1, AT, &[]));
        let details = read(&tile).unwrap();
        assert!(details.regional.unwrap().furniture.is_empty());
        assert_eq!(details.lamps, [[0.25, 0.5]]);
    }

    #[test]
    fn offline_lakes_and_parks_share_car_coordinates_without_creating_streets() {
        let mut tile = one(b"coverage", 3, RECT, &[]);
        for layer in [b"wood" as &[u8], b"grass", b"water", b"park", b"paving"] {
            tile.extend(one(layer, 3, RECT, &[]));
        }
        let details = read(&tile).unwrap();
        assert!(details.roads.is_empty());
        assert!(details.regional.unwrap().paint.is_empty());
        let materials: Vec<_> = details.land.patches.iter().map(|p| p.surface).collect();
        assert_eq!(materials, [Surface::Water, Surface::Grass, Surface::Grass, Surface::Wood, Surface::Paving]);
        assert_eq!(details.land.points[0], [0., 0.]);
        assert_eq!(details.land.points[2], [0.5, 1.]);
    }

    #[test]
    fn court_boundaries_stay_under_streets_and_out_of_lane_paint() {
        let mut tile = one(b"coverage", 3, RECT, &[]);
        tile.extend(one(b"road", 3, RECT, &[]));
        tile.extend(one(b"court_white", 3, RECT, &[]));
        tile.extend(one(b"court_red", 3, RECT, &[]));
        tile.extend(one(b"court_green", 3, RECT, &[]));
        let details = read(&tile).unwrap();
        let materials: Vec<_> = details.land.patches.iter().map(|p| p.surface).collect();
        assert_eq!(materials, [Surface::CourtGreen, Surface::CourtRed, Surface::CourtWhite, Surface::Carriageway]);
        assert!(details.regional.unwrap().paint.is_empty());
    }

    #[test]
    fn streets_and_paint_share_tile_coordinates() {
        let mut tile = one(b"coverage", 3, RECT, &[]);
        tile.extend(one(b"yellow", 3, RECT, &[]));
        tile.extend(one(b"white", 3, RECT, &[]));
        tile.extend(one(b"red", 3, RECT, &[]));
        tile.extend(one(b"walk", 3, RECT, &[]));
        tile.extend(one(b"building", 3, RECT, &[(b"height", &[40, 12])]));
        tile.extend(one(b"lamp", 1, AT, &[]));
        tile.extend(one(b"tree", 1, AT, &[(b"height", &[40, 8])]));
        tile.extend(one(b"crossing", 1, AT, &[
            (b"zebra", &[56, 1]), (b"yellow", &[56, 1]), (b"signals", &[56, 0]), (b"island", &[56, 1]),
        ]));
        tile.extend(one(b"street", 2, &[9, 0, 0, 10, 65536, 131072], &[
            (b"class", &nested(1, b"primary_link")), (b"width", &[40, 7]),
            (b"oneway", &[56, 1]), (b"structure", &[56, 1]), (b"roundabout", &[56, 0]),
        ]));
        let out = read(&tile).unwrap();
        let at = [0.25, 0.5];
        assert_eq!(out.lamps, [at]);
        assert_eq!(out.trees, [Tree { at, height: 8., conifer: false }]);
        assert_eq!(out.crossings, [Crossing { at, zebra: true, yellow: true, island: true, signals: false }]);
        let road = &out.roads[0];
        assert_eq!(road.line, [[0., 0.], at]);
        assert_eq!((road.class, road.width), (Class::Primary, 7.));
        assert!(road.oneway && road.link && road.structure && !road.roundabout);
        let region = out.regional.unwrap();
        assert_eq!(region.bounds, [[0., 0.], [0.5, 1.]]);
        assert_eq!(region.paint.iter().map(|p| p.colour).collect::<Vec<_>>(), [Colour::White, Colour::Yellow, Colour::Red]);
        assert_eq!(region.paint[0].points, [[0., 0.], [0.5, 0.], [0.5, 1.], [0., 1.]]);
        assert_eq!(region.paint[1].points, out.land.points);
        assert_eq!(out.land.patches[0].surface, Surface::Sidewalk);
        assert_eq!(region.buildings.unwrap().footprints[0].height, 12.);
    }

    #[test]
    fn measured_empty_area_differs_from_failed_building_layer() {
        let mut tile = one(b"coverage", 3, RECT, &[]);
        let mut out = Details::default();
        decode(&tile, &mut out);
        assert!(!out.is_empty());
        assert!(out.regional.unwrap().buildings.unwrap().footprints.is_empty());
        tile.extend(one(b"building", 3, &[9, 1], &[]));
        assert!(read(&tile).unwrap().regional.unwrap().buildings.is_none());
    }

    #[test]
    fn bridge_trams_remain_on_the_road_deck() {
        let mut tile = one(b"coverage", 3, RECT, &[]);
        tile.extend(one(b"tram", 2, &[9, 0, 0, 10, 65536, 131072], &[
            (b"gauge", &[40, 232, 7]), (b"bridge", &[56, 1]),
        ]));
        let land = read(&tile).unwrap().land;
        assert_eq!(land.tracks[0].bed, crate::scenery::mvt::ground::TrackBed::Bridge);
    }

    #[test]
    fn tram_gauge_uses_millimetres_and_shares_the_land_point_buffer() {
        for mm in [599, 600, 1000, 1435, 2000, 2001] {
            let mut tile = one(b"coverage", 3, RECT, &[]);
            let gauge = [vec![40], varint(mm)].concat();
            tile.extend(one(b"tram", 2, &[9, 0, 0, 10, 65536, 131072], &[(b"gauge", &gauge)]));
            tile.extend(one(b"road", 3, RECT, &[]));
            let land = read(&tile).unwrap().land;
            if (600..=2000).contains(&mm) {
                let track = &land.tracks[0];
                assert_eq!(track.gauge, mm as f32 / 1000.);
                assert_eq!(track.bed, crate::scenery::mvt::ground::TrackBed::Street);
                assert_eq!(land.points[track.line.clone()], [[0., 0.], [0.25, 0.5]]);
                assert_eq!(land.rings[0], 2..6);
            } else {
                assert!(land.tracks.is_empty());
                assert_eq!(land.rings[0], 0..4);
            }
        }
    }

    #[test]
    fn invalid_coverage_and_bad_geometry_cannot_hide_fallback_streets() {
        let mut out = Details::default();
        decode(&one(b"road", 3, RECT, &[]), &mut out);
        decode(&one(b"coverage", 3, &[9, 0, 0, 18, 2, 0, 0, 2, 15], &[]), &mut out);
        for broken in [
            one(b"lamp", 1, &[9, 1, 0], &[]),
            one(b"tree", 1, &[9, 0], &[]),
            one(b"white", 3, &[9, 0, 0, 26, 2, 0], &[]),
        ] {
            let mut tile = one(b"coverage", 3, RECT, &[]);
            tile.extend(broken);
            decode(&tile, &mut out);
        }
        assert!(out.is_empty());
        assert!(matches!(read(&vec![0; MAX_DECOMPRESSED + 1]), Err(Error::TooLarge)));
    }
}
