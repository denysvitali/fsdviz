use super::*;
use crate::protobuf::build::{nested, varint};

/// OpenFreeMap z14/8549/5810 (Valais, near Visp), unmodified.
/// © OpenStreetMap contributors (ODbL) · OpenMapTiles · OpenFreeMap.
const TILE: &[u8] = include_bytes!("../testdata/14-8549-5810.pbf");

fn field(out: &mut Vec<u8>, n: u64, bytes: &[u8]) {
    out.extend(nested(n, bytes));
}

/// Adds string values to a layer.
fn texts(layer: &mut Vec<u8>, words: &[&[u8]]) {
    words.iter().for_each(|word| field(layer, 4, &nested(1, word)));
}

fn packed(values: &[u64]) -> Vec<u8> {
    values.iter().flat_map(|&v| varint(v)).collect()
}

/// A tile of one primary road.
pub fn way(id: u64, points: &[[i64; 2]], flags: &str) -> Vec<u8> {
    let mut geom = vec![9, zz(points[0][0]), zz(points[0][1]), (points.len() as u64 - 1) << 3 | 2];
    geom.extend(points.windows(2).flat_map(|w| [zz(w[1][0] - w[0][0]), zz(w[1][1] - w[0][1])]));
    let (mut feature, mut layer, mut tile) = (packed(&[1 << 3, id]), vec![], vec![]);
    field(&mut feature, 2, &packed(&[0, 0, 1, 1]));
    feature.extend([3 << 3, 2]);
    field(&mut feature, 4, &packed(&geom));
    field(&mut layer, 1, segments::LAYER);
    field(&mut layer, 2, &feature);
    for (key, value) in [("class", "primary"), ("road_flags", flags)] {
        field(&mut layer, 3, key.as_bytes());
        texts(&mut layer, &[value.as_bytes()]);
    }
    field(&mut tile, 3, &layer);
    tile
}

fn zz(v: i64) -> u64 {
    ((v << 1) ^ (v >> 63)) as u64
}

/// A one-feature tile: a 10×10 square with a 2×2 hole, plus tags.
fn synthetic(tags: &[u64]) -> Vec<u8> {
    polygon(b"building", tags, [b"render_height", b"render_min_height", b"colour", b"hide_3d"])
}

fn polygon(name: &[u8], tags: &[u64], keys: [&[u8]; 4]) -> Vec<u8> {
    let ring = |x: i64, y: i64, w: i64, cw: bool| {
        let steps: [(i64, i64); 3] = if cw { [(w, 0), (0, w), (-w, 0)] } else { [(0, w), (w, 0), (0, -w)] };
        let mut g = vec![9, zz(x), zz(y), 3 << 3 | 2];
        for (dx, dy) in steps {
            g.extend([zz(dx), zz(dy)]);
        }
        g.push(15);
        g
    };
    let mut geom = ring(100, 100, 10, true);
    // Cursor is at (100, 110) after the outline.
    geom.extend(ring(4, -6, 2, false));
    let mut feature = vec![];
    field(&mut feature, 2, &packed(tags));
    feature.extend(varint(3 << 3));
    feature.extend(varint(3));
    field(&mut feature, 4, &packed(&geom));
    let mut layer = vec![];
    field(&mut layer, 1, name);
    field(&mut layer, 2, &feature);
    for k in keys {
        field(&mut layer, 3, k);
    }
    let mut v = vec![];
    v.extend(varint(3 << 3 | 1));
    v.extend(12.5f64.to_le_bytes());
    field(&mut layer, 4, &v);
    let mut v = vec![];
    v.extend(varint(6 << 3));
    v.extend(varint(zz(3)));
    field(&mut layer, 4, &v);
    texts(&mut layer, &[b"#a0B1c2"]);
    field(&mut layer, 4, &[7 << 3, 1]);
    texts(&mut layer, &[b"office", b"house", b"#102030"]);
    layer.extend(varint(5 << 3));
    layer.extend(varint(4096));
    let mut tile = vec![];
    field(&mut tile, 3, &nested(1, b"water"));
    field(&mut tile, 3, &layer);
    tile
}

#[test]
fn ballast_lies_along_the_tracks_on_the_ground() {
    let mut layer = vec![];
    field(&mut layer, 1, b"transportation");
    // Class, subclass and perhaps a bridge or layer, at y = 1000, 1100…
    let tracks: [&[u64]; 7] = [
        &[0, 0, 1, 0, 3, 6], &[0, 0, 1, 1], &[0, 0, 1, 2], &[0, 0, 1, 0, 2, 3, 3, 6], &[0, 4, 1, 5], &[0, 0, 1, 0, 3, 7], &[0, 4, 1, 5, 2, 3],
    ];
    for (i, tags) in tracks.iter().enumerate() {
        let mut line = vec![];
        field(&mut line, 2, &packed(tags));
        line.extend([3 << 3, 2]);
        field(&mut line, 4, &packed(&[9, zz(0), zz(1000 + 100 * i as i64), 2 << 3 | 2, zz(2048), zz(0), zz(2048), zz(0)]));
        field(&mut layer, 2, &line);
    }
    [&b"class"[..], b"subclass", b"brunnel", b"layer"].iter().for_each(|k| field(&mut layer, 3, k));
    texts(&mut layer, &[b"rail", b"narrow_gauge", b"funicular", b"bridge", b"transit", b"tram"]);
    for level in [1, -4] {
        field(&mut layer, 4, &packed(&[6 << 3, zz(level)]));
    }
    let mut tile = vec![];
    field(&mut tile, 3, &layer);
    let land = ground::decode(&tile, 1024.);
    // A layer alone lifts no railway, but a negative one is underground.
    let tracks: Vec<_> = land.tracks.iter().map(|t| ((land.points[t.line.start][1] * 4096.).round(), t.line.len(), t.gauge, t.bed == super::ground::TrackBed::Ballast)).collect();
    assert_eq!(tracks, [(1000., 3, 1.435, true), (1100., 3, 1., true), (1400., 3, 1.435, false)]);
    assert_eq!(land.patches.iter().map(|p| p.surface).collect::<Vec<_>>(), [ground::Surface::Ballast; 2]);
    let ring = &land.points[land.rings[0].clone()];
    assert!(((ring[0][1] - ring[5][1]).abs() * 1024. - 6.).abs() < 0.01);
}

#[test]
fn parts_inherit_the_buildings_use_and_colours_only_when_missing() {
    let parent = polygon(b"building", &[0, 2, 1, 3, 2, 4, 3, 2], [b"id", b"has_parts", b"class", b"facade_color"]);
    let keys: [&[u8]; 4] = [b"building_id", b"num_floors", b"class", b"facade_color"];
    let part = |tags: &[u64]| {
        let mut tile = parent.clone();
        tile.extend(polygon(b"building_part", tags, keys));
        let mut buildings = overture::buildings(&tile).unwrap();
        assert_eq!(buildings.footprints.len(), 1);
        buildings.footprints.pop().unwrap()
    };
    let wing = part(&[0, 2, 1, 1]);
    assert_eq!(wing.design.floors, 3);
    assert_eq!((wing.design.usage, wing.colour), (overture::Use::Commercial, Some([0xa0, 0xb1, 0xc2])));
    let house = part(&[0, 2, 1, 1, 2, 5, 3, 6]);
    assert_eq!((house.design.usage, house.colour), (overture::Use::House, Some([0x10, 0x20, 0x30])));
}

#[test]
fn overture_draws_parts_once_and_preserves_heights_and_colours() {
    let mut tile = polygon(b"building", &[2, 2, 3, 3], [b"height", b"min_height", b"id", b"has_parts"]);
    // Keep the outline if the provider has omitted the parts layer.
    assert_eq!(overture::buildings(&tile).unwrap().footprints.len(), 1);
    let keys: [&[u8]; 4] = [b"height", b"min_height", b"roof_color", b"building_id"];
    tile.extend(polygon(b"building_part", &[0, 0, 1, 1, 2, 2, 3, 2], keys));
    let b = overture::buildings(&tile).unwrap();
    assert_eq!(b.footprints.len(), 1);
    let f = &b.footprints[0];
    assert_eq!(f.rings, 0..2);
    assert_eq!((f.height, f.min_height, f.design.roof_colour), (12.5, 3.0, Some([0xa0, 0xb1, 0xc2])));
    let keys: [&[u8]; 4] = [b"height", b"num_floors", b"facade_color", b"is_underground"];
    let floor = polygon(b"building", &[1, 1, 2, 2], keys);
    let b = overture::buildings(&floor).unwrap();
    let f = &b.footprints[0];
    assert!((f.height - 11.7).abs() < 0.001);
    assert_eq!(f.design.floors, 3);
    assert_eq!(f.colour, Some([0xa0, 0xb1, 0xc2]));
    assert!(overture::buildings(&polygon(b"building", &[3, 3], keys)).unwrap().footprints.is_empty());
    assert!(overture::buildings(&tile[..tile.len() - 1]).is_err());
}

#[test]
fn decodes_outlines_holes_heights_and_colours() {
    let b = buildings(&synthetic(&[0, 0, 1, 1, 2, 2])).unwrap();
    assert_eq!(b.footprints.len(), 1);
    let f = &b.footprints[0];
    assert_eq!((f.height, f.min_height, f.colour), (12.5, 3.0, Some([0xa0, 0xb1, 0xc2])));
    assert_eq!(f.rings, 0..2);
    assert_eq!(b.rings, vec![0..4, 4..8]);
    assert_eq!(b.points[0], [100.0 / 4096.0, 100.0 / 4096.0]);
    assert_eq!(b.points[4], [104.0 / 4096.0, 104.0 / 4096.0]);
    assert!(area(&b.points[0..4]) > 0.0 && area(&b.points[4..8]) < 0.0);
    // hide_3d outlines are skipped; missing heights take the default.
    assert!(buildings(&synthetic(&[3, 3])).unwrap().footprints.is_empty());
    let missing = buildings(&synthetic(&[])).unwrap();
    assert_eq!(missing.footprints[0].height, DEFAULT_HEIGHT);
    assert_eq!(missing.footprints[0].design.height, overture::Height::Missing);
    assert_eq!(f.design.height, overture::Height::Mapped);
    assert!(buildings(&synthetic(&[9, 0])).is_err());
    assert!(buildings(&synthetic(&[0])).is_err());
    assert_eq!(buildings(&[]).unwrap(), Buildings::default());
}

#[test]
fn finds_filling_stations_and_shops_among_the_points() {
    let point = |class: u64, at: [i64; 2]| {
        let mut f = vec![];
        field(&mut f, 2, &packed(&[0, class]));
        f.extend(varint(3 << 3));
        f.extend(varint(1));
        field(&mut f, 4, &packed(&[9, zz(at[0]), zz(at[1])]));
        f
    };
    let mut layer = vec![];
    field(&mut layer, 1, b"poi");
    for f in [point(0, [100, 200]), point(1, [300, 400])] { field(&mut layer, 2, &f); }
    field(&mut layer, 3, b"class");
    texts(&mut layer, &[b"cafe", b"fuel"]);
    let mut tile = synthetic(&[]);
    field(&mut tile, 3, &layer);
    let b = buildings(&tile).unwrap();
    assert_eq!((b.fuel, b.shops, b.footprints.len()), (vec![[300. / 4096., 400. / 4096.]], vec![[100. / 4096., 200. / 4096.]], 1));
}

#[test]
fn decodes_a_real_openfreemap_tile() {
    let b = buildings(TILE).unwrap();
    assert!(b.footprints.len() > 20, "{} footprints", b.footprints.len());
    for f in &b.footprints {
        assert!(f.rings.start < f.rings.end && f.rings.end <= b.rings.len());
        assert!(f.height >= f.min_height && f.height > 0.0);
        let outline = &b.points[b.rings[f.rings.start].clone()];
        assert!(outline.len() >= 3 && area(outline) > 0.0);
        assert!(outline.iter().all(|p| (-0.1..1.1).contains(&p[0]) && (-0.1..1.1).contains(&p[1])));
    }
    assert!(b.rings.iter().all(|r| r.end <= b.points.len() && r.len() >= 3));
}

#[test]
fn restricted_local_streets_still_align_the_map() {
    let mut layer = vec![];
    field(&mut layer, 1, b"transportation");
    for key in [b"class".as_slice(), b"access"] { field(&mut layer, 3, key); }
    texts(&mut layer, &[b"minor", b"no", b"private"]);
    for tags in [&[0, 0][..], &[0, 0, 1, 1], &[1, 2, 0, 0]] {
        let mut f = vec![3 << 3, 2];
        field(&mut f, 2, tags);
        field(&mut f, 4, &packed(&[9, 0, 0, 10, 40, 0]));
        field(&mut layer, 2, &f);
    }
    let mut tile = vec![];
    field(&mut tile, 3, &layer);
    let data = transportation(&tile).unwrap();
    assert!(data.streets.iter().all(|r| r.align));
    assert_eq!(data.streets.iter().map(|r| r.class).collect::<Vec<_>>(), [Class::Residential, Class::Restricted, Class::Restricted]);
}

#[test]
fn structures_follow_the_route_and_only_two_way_streets_can_align() {
    let mut layer = vec![];
    field(&mut layer, 1, b"transportation");
    for k in [b"class".as_slice(), b"brunnel", b"layer", b"oneway", b"ramp"] {
        field(&mut layer, 3, k);
    }
    texts(&mut layer, &[b"primary", b"bridge", b"tunnel"]);
    field(&mut layer, 4, &[6 << 3, 4]); // sint64 2
    field(&mut layer, 4, &[6 << 3, 2]); // sint64 1
    texts(&mut layer, &[b"rail", b"transit"]);
    for tags in [
        &[0, 0, 1, 1, 2, 3][..], // bridge
        &[0, 0, 1, 2], // tunnel
        &[0, 0, 2, 3], // raised
        &[0, 0, 3, 4], // one way
        &[0, 0, 4, 4], // ramp
        &[0, 0], // street
        &[0, 5, 1, 1], // railway bridge, never a street
        &[0, 5], // surface railway, never a bridge
        &[0, 6, 1, 1], // tram bridge
    ] {
        let mut f = vec![3 << 3, 2];
        field(&mut f, 2, tags);
        field(&mut f, 4, &packed(&[9, 0, 0, 10, 40, 0, 9, 0, 60, 10, 39, 0]));
        field(&mut layer, 2, &f);
    }
    let mut tile = synthetic(&[]);
    field(&mut tile, 3, &layer);
    let data = transportation(&tile).unwrap();
    // Two lines each, in feature order.
    let structures: Vec<_> = data.streets.iter().map(|r| r.structure).step_by(2).collect();
    assert_eq!(structures, [true, true, true, false, false, false]);
    assert_eq!(data.streets.iter().map(|r| r.tunnel).step_by(2).collect::<Vec<_>>(), [false, true, false, false, false, false]);
    assert_eq!(data.streets.iter().filter(|r| r.align).count(), 2);
    assert!(data.streets.iter().all(|r| r.align != (r.oneway || r.ramp || r.structure)));
    let ways = data.bridges;
    assert_eq!(ways.iter().map(|w| w.railway).step_by(2).collect::<Vec<_>>(), [false, true, true]);
    assert_eq!(ways[0].layer, 2);
    assert_eq!(ways[1].line, [[20.0 / 4096.0, 30.0 / 4096.0], [0.0, 30.0 / 4096.0]]);
    assert_eq!(buildings(&tile).unwrap().footprints.len(), 1);
    let real = transportation(TILE).unwrap();
    assert!(!real.bridges.is_empty() && !real.streets.is_empty());
}

#[test]
fn rejects_truncated_and_over_budget_bridge_lines() {
    for bad in [&[9, 0, 0, 10, 4][..], &[10, 0, 0], &[9, 0, 0, 18, 1, 1, 1, 1]] {
        let mut budget = 2;
        assert!(lines(bad, 0.01, &mut budget, |_| Ok(())).is_err());
    }
}

#[test]
fn mutated_tiles_never_panic() {
    // Deterministic byte flips, truncations and splices.
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    for round in 0..3000 {
        let mut t = if round % 2 == 0 { TILE.to_vec() } else { synthetic(&[0, 0, 1, 1, 2, 2]) };
        for _ in 0..1 + next() % 8 {
            let i = (next() as usize) % t.len();
            match next() % 3 {
                0 => t[i] = next() as u8,
                1 => t.truncate(i),
                _ => t.insert(i, next() as u8),
            }
            if t.is_empty() {
                break;
            }
        }
        let _ = ground::decode(&t, 1600.);
        if let Ok(data) = transportation(&t) {
            for align in [true, false] {
                let streets = data.streets.iter().filter(|r| r.align == align);
                assert!(streets.clone().count() <= MAX_STREETS);
                assert!(streets.map(|r| r.line.len()).sum::<usize>() <= MAX_STREET_POINTS);
            }
            let ways = data.bridges;
            assert!(ways.len() <= MAX_BRIDGES);
            assert!(ways.iter().map(|w| w.line.len()).sum::<usize>() <= MAX_BRIDGE_POINTS);
        }
        if let Ok(b) = buildings(&t) {
            assert!(b.points.len() <= MAX_POINTS && b.rings.len() <= MAX_RINGS);
            assert!(b.rings.iter().all(|r| r.end <= b.points.len()));
            assert!(b.footprints.iter().all(|f| f.rings.end <= b.rings.len()));
        }
    }
}
