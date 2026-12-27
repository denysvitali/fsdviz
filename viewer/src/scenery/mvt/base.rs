//! Overture `base`: trees, lamps, crossings, barriers and land polygons.
//! Tile units, 0..1 only: neighbours repeat what lies in their buffer.
use super::ground::{Patch, Surface};
use super::{feature, layer, lines, Value};
use crate::scenery::details::{Crossing, Details, Fence, Tree};
use crate::scenery::tile::TileId;

/// One is decoded per frame.
pub const LAYERS: [&[u8]; 4] = [b"land", b"land_use", b"water", b"infrastructure"];

const MAX_POINTS: usize = 1 << 16;
const LAND_POINTS: usize = 1 << 17;
const LAND_RINGS: usize = 1 << 14;
const LINE_POINTS: usize = 1 << 16;
/// Between the trunks of a mapped row, metres.
const ROW_STEP: f32 = 9.;

/// A string value in Overture's JSON tag map. Escapes are not decoded.
fn tag<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    json.match_indices(key).find_map(|(i, _)| {
        let rest = json[i + key.len()..].strip_prefix("\":\"")?;
        json[..i].ends_with('"').then(|| rest.split('"').next())?
    })
}

fn metres(text: &str) -> f32 {
    let end = text.find(|c: char| !c.is_ascii_digit() && c != '.').unwrap_or(text.len());
    // Feet and inches carry other units after the number.
    if !matches!(text[end..].trim(), "" | "m") { return 0. }
    text[..end].parse().ok().filter(|h| (0.5..=80.).contains(h)).unwrap_or(0.)
}

#[derive(Default)]
struct Tags<'a> {
    class: &'a [u8],
    subtype: &'a [u8],
    json: &'a str,
    level: f64,
    height: f32,
    underground: bool,
    intermittent: bool,
}

impl<'a> Tags<'a> {
    fn read(&mut self, key: &[u8], value: Value<'a>) {
        match (key, value) {
            (b"class", Value::Text(t)) => self.class = t,
            (b"subtype", Value::Text(t)) => self.subtype = t,
            (b"source_tags", Value::Text(t)) => self.json = std::str::from_utf8(t).unwrap_or_default(),
            (b"level", Value::Number(n)) => self.level = n,
            (b"height", Value::Number(n)) if (0.5..=80.).contains(&n) => self.height = n as f32,
            (b"is_underground", Value::Bool(b)) => self.underground = b,
            (b"is_intermittent", Value::Bool(b)) => self.intermittent = b,
            _ => {}
        }
    }

    fn tree(&self, at: [f32; 2]) -> Tree {
        let height = if self.height > 0. { self.height } else { tag(self.json, "height").map_or(0., metres) };
        Tree { at, height, conifer: tag(self.json, "leaf_type") == Some("needleleaved") }
    }

    fn crossing(&self, at: [f32; 2], swiss: bool) -> Crossing {
        let kind = tag(self.json, "crossing").unwrap_or_default();
        let zebra = match tag(self.json, "crossing:markings") {
            Some("yes") | None => matches!(kind, "zebra" | "marked" | "uncontrolled") || tag(self.json, "crossing_ref") == Some("zebra"),
            Some(m) => m.starts_with("zebra"),
        };
        let yellow = tag(self.json, "crossing:markings:colour").map_or(swiss, |c| c == "yellow");
        let signals = kind == "traffic_signals" || tag(self.json, "crossing:signals") == Some("yes");
        let island = kind == "island" || tag(self.json, "crossing:island") == Some("yes");
        Crossing { at, zebra, yellow, signals, island }
    }

    /// The least and the greatest share of conifers. Woods of needles have
    /// a few others, and a mixed one can be mostly of either.
    fn needles(&self) -> Option<[f32; 2]> {
        match tag(self.json, "leaf_type")? {
            "needleleaved" => Some([0.95; 2]),
            "broadleaved" => Some([0.; 2]),
            "mixed" => Some([0.25, 0.8]),
            _ => None,
        }
    }

    fn fence(&self) -> Option<Fence> {
        Some(match self.class {
            b"hedge" => Fence::Hedge,
            b"fence" => Fence::Fence,
            b"wall" if tag(self.json, "wall") == Some("noise_barrier") => Fence::Screen,
            b"wall" | b"retaining_wall" | b"city_wall" => Fence::Wall,
            b"guard_rail" => Fence::GuardRail,
            _ => return None,
        })
    }
}

fn surface(layer: &[u8], subtype: &[u8], class: &[u8]) -> Option<Surface> {
    use Surface::*;
    Some(match (layer, subtype, class) {
        // No surface level or enclosing rim. Do not drape a pool over a hill.
        (b"water", b"human_made", b"swimming_pool" | b"reflecting_pool") => return None,
        (b"water", _, _) | (_, _, b"water_hazard") => Water,
        (_, _, b"bunker" | b"beach" | b"sand") => Sand,
        (b"land", b"forest", _) => Wood,
        (b"land", b"shrub", _) => Scrub,
        (b"land", b"grass", b"grass") => Grass,
        (b"land", b"grass", _) => Meadow,
        (b"land", b"rock", _) => Rock,
        (b"land", b"wetland", _) => Wetland,
        (b"land_use", b"residential", _) => Residential,
        (b"land_use", b"education" | b"medical" | b"religious", _) => Campus,
        (b"land_use", b"developed", b"commercial" | b"retail") => Commercial,
        (b"land_use", b"developed", b"industrial" | b"works") => Industrial,
        (b"land_use", b"agriculture", b"meadow") => Meadow,
        (b"land_use", b"agriculture", b"farmland") => Field,
        (b"land_use", b"horticulture", b"garden" | b"flowerbed") => Grass,
        (b"land_use", b"horticulture", _) => Field,
        (b"land_use", b"cemetery", _) => Cemetery,
        (b"land_use", b"recreation", b"pitch" | b"track" | b"stadium") => Pitch,
        (b"land_use", b"recreation", b"playground") => Playground,
        (b"land_use", b"recreation", b"recreation_ground") => Grass,
        (b"land_use", b"managed" | b"golf" | b"park", _) => Grass,
        (b"land_use", b"transportation", b"railway") => Railway,
        (b"land_use", b"pedestrian", _) => Paving,
        _ => return None,
    })
}

fn first_point(geom: &[u8], scale: f32) -> Option<[f32; 2]> {
    let mut ints = crate::protobuf::Reader::packed(geom);
    let command = ints.next()?.ok()?;
    if command & 7 != 1 { return None; }
    let mut next = || Some(super::zigzag(ints.next()?.ok()?) as f32 * scale);
    let at = [next()?, next()?];
    at.iter().all(|v| (0.0..1.).contains(v)).then_some(at)
}

fn row(out: &mut Vec<Tree>, line: &[[f32; 2]], tree: Tree, width: f32) {
    let mut left = 0.;
    for w in line.windows(2) {
        let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
        let length = d[0].hypot(d[1]) * width;
        while left < length && out.len() < MAX_POINTS {
            let t = left / length;
            let at = [w[0][0] + d[0] * t, w[0][1] + d[1] * t];
            if at.iter().all(|v| (0.0..1.).contains(v)) { out.push(Tree { at, ..tree }); }
            left += ROW_STEP;
        }
        left -= length;
    }
}

fn waterway_half(subtype: &[u8], class: &[u8], intermittent: bool) -> Option<f32> {
    Some(match (subtype, class) {
        (b"river", _) | (_, b"river") => 5.5,
        (b"canal", _) | (_, b"canal") => 4.5,
        (b"stream", _) | (_, b"stream") if !intermittent => 2.2,
        (b"drain" | b"ditch", _) | (_, b"drain" | b"ditch") if !intermittent => 1.1,
        (b"water", _) if !intermittent => 3.5,
        _ => return None,
    })
}

/// Adds one of [`LAYERS`]. Malformed features are skipped.
pub fn decode(tile: &[u8], name: &[u8], id: TileId, out: &mut Details) {
    let Ok(Some(layer)) = layer(tile, name) else { return };
    let width = id.width_m() as f32;
    let mut line_points = LINE_POINTS;
    let water = name == b"water";
    for f in &layer.features {
        let Ok((kind, raw, geom)) = feature(f) else { continue };
        let mut tags = Tags::default();
        if layer.tags(raw, |k, v| tags.read(k, v)).is_err() || tags.underground || (!water && tags.level < 0.) { continue; }
        match (kind, tags.class) {
            (1, b"tree") if out.trees.len() < MAX_POINTS => out.trees.extend(first_point(geom, layer.scale).map(|at| tags.tree(at))),
            (1, b"street_lamp") if out.lamps.len() < MAX_POINTS => out.lamps.extend(first_point(geom, layer.scale)),
            (1, b"crossing") if out.crossings.len() < MAX_POINTS => {
                out.crossings.extend(first_point(geom, layer.scale).map(|at| {
                    let location = id.lat_lon(f64::from(at[0]), f64::from(at[1]));
                    let rules = crate::analysis::road_paint::paint_rules(Some(location));
                    tags.crossing(at, rules.yellow_crossings)
                }));
            }
            (2, b"tree_row") => {
                let tree = tags.tree([0.; 2]);
                let _ = lines(geom, layer.scale, &mut line_points, |line| {
                    row(&mut out.trees, &line, tree, width);
                    Ok(())
                });
            }
            (2, _) if water => {
                let Some(half) = waterway_half(tags.subtype, tags.class, tags.intermittent) else { continue };
                let _ = lines(geom, layer.scale, &mut line_points, |line| {
                    out.land.path_with(line, half / width, Surface::Water, LAND_POINTS, LAND_RINGS);
                    Ok(())
                });
            }
            (2, _) => {
                let Some(fence) = tags.fence() else { continue };
                let _ = lines(geom, layer.scale, &mut line_points, |line| {
                    out.barriers.extend(super::segments::clip(&line).into_iter().map(|l| (fence, l)));
                    Ok(())
                });
            }
            (3, _) => {
                let Some(s) = surface(name, tags.subtype, tags.class) else { continue };
                // Over budget or malformed: skip this one, smaller ones may still fit.
                let _ = out.land.polygon(geom, layer.scale, LAND_POINTS, LAND_RINGS, Patch { needles: tags.needles(), ..Patch::new(0..0, s) });
            }
            _ => {}
        }
    }
    // As in ground.rs: zones and broad cover first.
    out.land.patches.sort_by_key(|p| p.surface);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pool_is_not_open_water_on_the_ground() {
        assert_eq!(surface(b"water", b"human_made", b"swimming_pool"), None);
        assert_eq!(surface(b"water", b"human_made", b"reflecting_pool"), None);
        assert_eq!(surface(b"water", b"human_made", b"canal"), Some(Surface::Water));
        assert_eq!(surface(b"water", b"pond", b"pond"), Some(Surface::Water));
    }

    #[test]
    fn linear_waterways_become_water_polygons() {
        use crate::protobuf::build::{nested, varint};
        let zz = |v: i64| ((v << 1) ^ (v >> 63)) as u64;
        let packed = |values: &[u64]| values.iter().flat_map(|&v| varint(v)).collect::<Vec<_>>();
        let mut layer = vec![];
        layer.extend(nested(1, b"water"));
        // river (layer=-1), canal, underground river, intermittent stream
        let cases: [&[u64]; 4] = [
            &[0, 0, 1, 0, 2, 4],
            &[0, 1, 1, 1],
            &[0, 0, 1, 0, 3, 5],
            &[0, 2, 1, 2, 4, 5],
        ];
        for (i, tags) in cases.iter().enumerate() {
            let mut f = vec![];
            f.extend(nested(2, &packed(tags)));
            f.extend([3 << 3, 2]);
            f.extend(nested(4, &packed(&[9, zz(0), zz(400 + 200 * i as i64), 1 << 3 | 2, zz(2048), zz(0)])));
            layer.extend(nested(2, &f));
        }
        for key in [b"subtype".as_slice(), b"class", b"level", b"is_underground", b"is_intermittent"] {
            layer.extend(nested(3, key));
        }
        for word in [b"river".as_slice(), b"canal", b"stream", b"unused"] {
            layer.extend(nested(4, &nested(1, word)));
        }
        layer.extend(nested(4, &packed(&[6 << 3, zz(-1)])));
        layer.extend(nested(4, &[7 << 3, 1]));
        let mut tile = vec![];
        tile.extend(nested(3, &layer));
        let mut details = Details::default();
        let id = TileId { z: 13, x: 4285, y: 2879 };
        decode(&tile, b"water", id, &mut details);
        assert_eq!(details.land.patches.iter().map(|p| p.surface).collect::<Vec<_>>(), [Surface::Water; 2]);
    }

    #[test]
    fn tag_matches_whole_keys() {
        let json = r#"{"crossing":"marked","crossing:markings":"zebra","note":"crossing","height":"12.5 m"}"#;
        assert_eq!(tag(json, "crossing"), Some("marked"));
        assert_eq!(tag(json, "crossing:markings"), Some("zebra"));
        assert_eq!(tag(json, "markings"), None);
        assert_eq!(tag(r#"{"crossing":"#, "crossing"), None);
        assert_eq!(tag(json, "height").map(metres), Some(12.5));
        assert_eq!((metres("40 ft"), metres("tall"), metres("")), (0., 0., 0.));
    }

    #[test]
    fn crossings_say_only_what_is_mapped() {
        let read = |json| Tags { json, ..Tags::default() }.crossing([0.; 2], true);
        let zebra = read(r#"{"crossing":"uncontrolled","crossing:markings:colour":"white"}"#);
        assert!(zebra.zebra && !zebra.yellow && !zebra.signals);
        assert!(!read(r#"{"crossing":"uncontrolled","crossing:markings":"no"}"#).zebra);
        assert!(!read(r#"{"crossing":"unmarked"}"#).zebra);
        let lights = read(r#"{"crossing":"traffic_signals"}"#);
        assert!(lights.signals && lights.yellow && !lights.zebra);
    }

    #[test]
    fn a_wood_says_what_leaves_it_has() {
        let read = |json| Tags { json, ..Tags::default() }.needles();
        assert!(read(r#"{"landuse":"forest","leaf_type":"needleleaved"}"#) > read(r#"{"leaf_type":"mixed"}"#));
        assert_eq!((read(r#"{"landuse":"forest"}"#), read(r#"{"leaf_type":"leafless"}"#)), (None, None));
    }

    #[test]
    fn a_noise_barrier_is_no_garden_wall() {
        let read = |json| Tags { class: b"wall", json, ..Tags::default() }.fence();
        assert_eq!(read(r#"{"barrier":"wall","wall":"noise_barrier"}"#), Some(Fence::Screen));
        assert_eq!(read(r#"{"barrier":"wall","wall":"dry_stone"}"#), Some(Fence::Wall));
    }

    #[test]
    fn rows_keep_their_step_round_corners() {
        let mut trees = vec![];
        let tree = Tree { at: [0.; 2], height: 0., conifer: false };
        row(&mut trees, &[[0., 0.], [0.0125, 0.], [0.0125, 0.0125]], tree, 1000.);
        assert_eq!(trees.len(), 3);
        assert!((trees[2].at[1] - 0.0055).abs() < 1e-6);
    }
}
