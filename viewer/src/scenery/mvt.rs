//! Mapbox Vector Tile decoder for OpenMapTiles and Overture buildings, streets and bridges.
//! Untrusted input: every length is checked,
//! nothing panics and output is capped ([`MAX_POINTS`], [`MAX_RINGS`]).
use super::details::{Class, Road};
use crate::protobuf::{Malformed, Reader};
use std::ops::Range;

pub mod base;
pub mod ground;
mod medians;
pub mod overture;
mod roundabouts;
pub mod segments;

/// Points kept per tile (8 MiB of coordinates).
pub const MAX_POINTS: usize = 1 << 20;
pub const MAX_RINGS: usize = 1 << 18;
/// Height when a feature has no `render_height` (OpenMapTiles' default).
pub const DEFAULT_HEIGHT: f32 = 5.0;
/// Taller values are data errors.
const MAX_HEIGHT: f32 = 1000.0;
const LAYER: &[u8] = b"building";

/// One building (part): its rings in [`Buildings::rings`]. The first is
/// the outline, the rest are holes.
#[derive(Clone, Debug, PartialEq)]
pub struct Footprint {
    pub rings: Range<usize>,
    /// Roof and base above ground, metres (`render_height`, `render_min_height`).
    pub height: f32,
    pub min_height: f32,
    /// OpenMapTiles `colour` when it is `#rrggbb`.
    pub colour: Option<[u8; 3]>,
    pub design: overture::Design,
}

/// A tile's buildings. Points are in tile units: u right, v down, the
/// tile spans 0..1 (geometry may reach a little beyond: the tile buffer).
/// Rings don't repeat their first point. Outlines have positive
/// shoelace area in (u, v), i.e. wind clockwise seen from above; holes
/// wind the other way.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Buildings {
    pub points: Vec<[f32; 2]>,
    /// Ranges into `points`.
    pub rings: Vec<Range<usize>>,
    pub footprints: Vec<Footprint>,
    /// Mapped filling stations. Overture's tiles come without.
    pub fuel: Vec<[f32; 2]>,
    /// Shops, restaurants and the like, from the same layer.
    pub shops: Vec<[f32; 2]>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// Malformed protobuf or geometry.
    Malformed(&'static str),
    /// More than [`MAX_POINTS`] or [`MAX_RINGS`].
    TooLarge,
}

type Result<T> = std::result::Result<T, Error>;

impl From<Malformed> for Error {
    fn from(Malformed(why): Malformed) -> Self {
        Error::Malformed(why)
    }
}

/// The attribute values we read.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Value<'a> {
    Number(f64),
    Bool(bool),
    Text(&'a [u8]),
    Other,
}

fn value(b: &[u8]) -> Result<Value<'_>> {
    let mut r = Reader::new(b);
    let mut v = Value::Other;
    while !r.done() {
        let (field, wire) = r.key()?;
        v = match (field, wire) {
            (1, 2) => Value::Text(r.bytes()?),
            (2, 5) => Value::Number(f64::from(f32::from_le_bytes(r.take(4)?.try_into().unwrap_or_default()))),
            (3, 1) => Value::Number(f64::from_le_bytes(r.take(8)?.try_into().unwrap_or_default())),
            (4, 0) => Value::Number(r.varint()? as i64 as f64),
            (5, 0) => Value::Number(r.varint()? as f64),
            (6, 0) => {
                let z = r.varint()?;
                Value::Number(((z >> 1) as i64 ^ -((z & 1) as i64)) as f64)
            }
            (7, 0) => Value::Bool(r.varint()? != 0),
            _ => {
                r.skip(wire)?;
                continue;
            }
        };
    }
    Ok(v)
}

fn colour(text: &[u8]) -> Option<[u8; 3]> {
    let hex = text.strip_prefix(b"#").filter(|h| h.len() == 6)?;
    let digit = |c: u8| (c as char).to_digit(16).map(|d| d as u8);
    let mut out = [0; 3];
    for (o, pair) in out.iter_mut().zip(hex.chunks_exact(2)) {
        *o = digit(pair[0])? << 4 | digit(pair[1])?;
    }
    Some(out)
}

fn zigzag(v: u64) -> i64 {
    (v >> 1) as i64 ^ -((v & 1) as i64)
}

/// Twice the signed shoelace area in (u, v).
fn area(points: &[[f32; 2]]) -> f64 {
    let n = points.len();
    (0..n)
        .map(|i| {
            let (a, b) = (points[i], points[(i + 1) % n]);
            f64::from(a[0]) * f64::from(b[1]) - f64::from(b[0]) * f64::from(a[1])
        })
        .sum()
}

fn polygon_rings(points: &mut Vec<[f32; 2]>, data: &[u8], scale: f32, limit: usize, remaining: usize) -> Result<Vec<(Range<usize>, f64)>> {
    let (mut x, mut y) = (0i64, 0i64);
    let mut ints = Reader::packed(data);
    // Rings of this feature: (range into points, area).
    let mut rings: Vec<(Range<usize>, f64)> = Vec::new();
    let mut ring_start = None;
    while let Some(cmd) = ints.next() {
        let cmd = cmd?;
        let (id, count) = (cmd & 7, cmd >> 3);
        match id {
            1 | 2 => {
                if id == 1 && count != 1 {
                    return Err(Error::Malformed("MoveTo count"));
                }
                if id == 2 && ring_start.is_none() {
                    return Err(Error::Malformed("LineTo before MoveTo"));
                }
                for _ in 0..count {
                    let dx = zigzag(ints.next().ok_or(Error::Malformed("truncated geometry"))??);
                    let dy = zigzag(ints.next().ok_or(Error::Malformed("truncated geometry"))??);
                    x = x.saturating_add(dx);
                    y = y.saturating_add(dy);
                    if id == 1 {
                        // An unclosed previous ring is dropped.
                        points.truncate(ring_start.unwrap_or(points.len()));
                        ring_start = Some(points.len());
                    }
                    if points.len() >= limit {
                        return Err(Error::TooLarge);
                    }
                    points.push([x as f32 * scale, y as f32 * scale]);
                }
            }
            7 => {
                let Some(s) = ring_start.take() else { return Err(Error::Malformed("ClosePath before MoveTo")) };
                let ring = &points[s..];
                let a = if ring.len() >= 3 { area(ring) } else { 0.0 };
                if a == 0.0 {
                    points.truncate(s);
                } else {
                    if rings.len() >= remaining {
                        return Err(Error::TooLarge);
                    }
                    rings.push((s..points.len(), a));
                }
            }
            _ => return Err(Error::Malformed("geometry command")),
        }
    }
    if let Some(s) = ring_start {
        points.truncate(s);
    }
    Ok(rings)
}

/// Appends one polygon feature's footprints.
fn geometry(out: &mut Buildings, data: &[u8], scale: f32, attrs: (f32, f32, Option<[u8; 3]>)) -> Result<()> {
    let rings = polygon_rings(&mut out.points, data, scale, MAX_POINTS, MAX_RINGS - out.rings.len())?;
    // Outlines have positive area; tolerate encoders that invert all.
    let sign = rings.first().map_or(1.0, |r| r.1.signum());
    let (height, min_height, colour) = attrs;
    for (range, a) in rings {
        if a * sign > 0.0 {
            out.footprints.push(Footprint { rings: out.rings.len()..out.rings.len(), height, min_height, colour, design: Default::default() });
        }
        out.rings.push(range);
        if let Some(f) = out.footprints.last_mut() {
            f.rings.end = out.rings.len();
        }
    }
    Ok(())
}

/// One bridge centreline, in tile units. OpenMapTiles gives relative order,
/// not surveyed elevations or widths.
#[derive(Clone, Debug, PartialEq)]
pub struct Bridge {
    pub line: Vec<[f32; 2]>,
    pub half_width: f32,
    pub layer: u8,
    pub railway: bool,
    pub path: bool,
    /// One way, along the line.
    pub oneway: bool,
}

const MAX_BRIDGES: usize = 512;
const MAX_BRIDGE_POINTS: usize = 8192;

/// Separate budgets for alignment streets, context and bridges. Service
/// roads must not crowd out a match or a crossing in a dense tile.
#[derive(Default)]
pub struct Transportation {
    pub bridges: Vec<Bridge>,
    pub streets: Vec<GroundRoad>,
}

pub struct GroundRoad {
    pub line: Vec<[f32; 2]>,
    pub class: Class,
    pub oneway: bool,
    pub ramp: bool,
    /// Ramps and split carriageways are useful context but ambiguous for matching.
    pub align: bool,
    /// Bridges and tunnels are at ground level only along the driven route.
    pub structure: bool,
    pub tunnel: bool,
}

impl GroundRoad {
    /// The same road along `line` in metres. This source has no widths.
    pub fn placed(&self, line: Vec<[f32; 2]>) -> Road {
        Road {
            line, class: self.class, width: 0., oneway: self.oneway, link: self.ramp,
            structure: self.structure, roundabout: false, unpaved: false, covered: false, tunnel: self.tunnel,
        }
    }
}

const MAX_STREET_POINTS: usize = 16384;
const MAX_STREETS: usize = 2048;

fn lines(data: &[u8], scale: f32, remaining: &mut usize, mut emit: impl FnMut(Vec<[f32; 2]>) -> Result<()>) -> Result<()> {
    let mut ints = Reader::packed(data);
    let (mut x, mut y) = (0i64, 0i64);
    let mut line = Vec::new();
    while let Some(cmd) = ints.next() {
        let cmd = cmd?;
        let count = cmd >> 3;
        match cmd & 7 {
            1 if count == 1 => {
                if line.len() >= 2 {
                    emit(std::mem::take(&mut line))?;
                }
                line.clear();
            }
            2 if count > 0 && !line.is_empty() => {}
            _ => return Err(Error::Malformed("line command")),
        }
        for _ in 0..count {
            *remaining = remaining.checked_sub(1).ok_or(Error::TooLarge)?;
            let mut delta = || ints.next().ok_or(Malformed("truncated line"))?.map(zigzag);
            x = x.saturating_add(delta()?);
            y = y.saturating_add(delta()?);
            let p = [x as f32 * scale, y as f32 * scale];
            if !p.iter().all(|v| (-0.5..=1.5).contains(v)) {
                return Err(Error::Malformed("line coordinates"));
            }
            line.push(p);
        }
    }
    if line.len() >= 2 {
        emit(line)?;
    }
    Ok(())
}

struct Layer<'a> {
    keys: Vec<&'a [u8]>,
    values: Vec<Value<'a>>,
    features: Vec<&'a [u8]>,
    scale: f32,
}

fn layer<'a>(tile: &'a [u8], wanted: &[u8]) -> Result<Option<Layer<'a>>> {
    let mut r = Reader::new(tile);
    while !r.done() {
        match r.key()? {
            (3, 2) => {
                if let Some(found) = read_layer(r.bytes()?, wanted)? {
                    return Ok(Some(found));
                }
            }
            (_, wire) => r.skip(wire)?,
        }
    }
    Ok(None)
}

fn read_layer<'a>(b: &'a [u8], wanted: &[u8]) -> Result<Option<Layer<'a>>> {
    let mut r = Reader::new(b);
    let (mut name, mut extent) = (None, 4096u64);
    let (mut keys, mut values, mut features) = (Vec::new(), Vec::new(), Vec::new());
    while !r.done() {
        match r.key()? {
            (1, 2) => name = Some(r.bytes()?),
            (2, 2) => features.push(r.bytes()?),
            (3, 2) => keys.push(r.bytes()?),
            (4, 2) => values.push(value(r.bytes()?)?),
            (5, 0) => extent = r.varint()?,
            (_, wire) => r.skip(wire)?,
        }
        // Skip other layers before collecting their features.
        if name.is_some_and(|n| n != wanted) {
            return Ok(None);
        }
    }
    if name != Some(wanted) {
        return Ok(None);
    }
    if !(1..=1 << 20).contains(&extent) {
        return Err(Error::Malformed("extent"));
    }
    Ok(Some(Layer { keys, values, features, scale: 1.0 / extent as f32 }))
}

fn feature(f: &[u8]) -> Result<(u64, &[u8], &[u8])> {
    let mut r = Reader::new(f);
    let (mut kind, mut tags, mut geom) = (0, &[][..], &[][..]);
    while !r.done() {
        match r.key()? {
            (2, 2) => tags = r.bytes()?,
            (3, 0) => kind = r.varint()?,
            (4, 2) => geom = r.bytes()?,
            (_, wire) => r.skip(wire)?,
        }
    }
    Ok((kind, tags, geom))
}

/// The feature's number, which it has in every tile.
fn id(f: &[u8]) -> Option<u64> {
    let mut r = Reader::new(f);
    while !r.done() {
        match r.key().ok()? {
            (1, 0) => return r.varint().ok(),
            (_, wire) => r.skip(wire).ok()?,
        }
    }
    None
}

impl<'a> Layer<'a> {
    fn tags(&self, tags: &[u8], mut visit: impl FnMut(&[u8], Value<'a>)) -> Result<()> {
        let mut pairs = Reader::packed(tags);
        while let Some(k) = pairs.next() {
            let v = pairs.next().ok_or(Error::Malformed("odd tags"))??;
            let key = usize::try_from(k?).ok().and_then(|k| self.keys.get(k)).ok_or(Error::Malformed("tag key"))?;
            let value = usize::try_from(v).ok().and_then(|v| self.values.get(v)).ok_or(Error::Malformed("tag value"))?;
            visit(key, *value);
        }
        Ok(())
    }
}

/// Classes of the `poi` layer that have a front with a window to the street.
const TRADES: [&[u8]; 20] = [
    b"shop", b"clothing_store", b"grocery", b"hairdresser", b"restaurant", b"fast_food", b"cafe", b"bar", b"beer", b"bakery",
    b"butcher", b"pharmacy", b"bank", b"alcohol_shop", b"ice_cream", b"laundry", b"optician", b"car", b"post", b"art_gallery",
];

/// The points of the `poi` layer that sell fuel and those that sell
/// anything else, in tile units.
fn points(tile: &[u8]) -> Result<[Vec<[f32; 2]>; 2]> {
    let mut out = [vec![], vec![]];
    let Some(layer) = layer(tile, b"poi")? else { return Ok(out) };
    for &f in &layer.features {
        let (kind, tags, geom) = feature(f)?;
        let mut sells = None;
        layer.tags(tags, |key, value| if let (b"class", Value::Text(class)) = (key, value) {
            sells = if class == b"fuel" { Some(0) } else { TRADES.contains(&class).then_some(1) };
        })?;
        let mut at = Reader::packed(geom);
        // One MoveTo: a command and two zigzag steps.
        if let (Some(of), 1, Some(_), Some(x), Some(y)) = (sells, kind, at.next(), at.next(), at.next()) {
            out[of].push([x?, y?].map(|v| zigzag(v) as f32 * layer.scale));
        }
    }
    Ok(out)
}

/// Decodes the `building` layer of a tile. A tile without it is empty.
pub fn buildings(tile: &[u8]) -> Result<Buildings> {
    let [fuel, shops] = points(tile).unwrap_or_default();
    let mut out = Buildings { fuel, shops, ..Default::default() };
    let Some(layer) = layer(tile, LAYER)? else { return Ok(out) };
    for &f in &layer.features {
        let (kind, tags, geom) = feature(f)?;
        if kind != 3 {
            continue;
        }
        let (mut height, mut min_height, mut colour_value, mut hidden) = (None, 0.0, None, false);
        layer.tags(tags, |key, value| match (key, value) {
            (b"render_height", Value::Number(n)) if n.is_finite() => height = Some(n as f32),
            (b"render_min_height", Value::Number(n)) if n.is_finite() => min_height = n as f32,
            (b"hide_3d", Value::Bool(b)) => hidden = b,
            (b"colour", Value::Text(t)) => colour_value = colour(t),
            _ => {}
        })?;
        // Outlines of buildings drawn by their parts.
        if hidden {
            continue;
        }
        let missing = height.is_none();
        let height = height.unwrap_or(DEFAULT_HEIGHT).clamp(0.0, MAX_HEIGHT);
        let min_height = min_height.clamp(0.0, height);
        let start = out.footprints.len();
        geometry(&mut out, geom, layer.scale, (height, min_height, colour_value))?;
        // OpenFreeMap groups the fallback-height buildings of a tile into
        // one multipolygon. Preserve an individually tagged five-metre roof.
        let group = &mut out.footprints[start..];
        if missing || (height == DEFAULT_HEIGHT && group.len() > 1) {
            for footprint in group {
                footprint.design.height = overture::Height::Missing;
            }
        }
    }
    Ok(out)
}

/// Decode independently so a bad transportation feature cannot hide buildings.
pub fn transportation(tile: &[u8]) -> Result<Transportation> {
    let mut out = Transportation::default();
    let Some(layer) = layer(tile, b"transportation")? else { return Ok(out) };
    let mut bridges = MAX_BRIDGE_POINTS;
    let mut streets = [(MAX_STREET_POINTS, MAX_STREETS); 2];
    for &f in &layer.features {
        let (kind, tags, geom) = feature(f)?;
        if kind != 2 {
            continue;
        }
        let (mut structure, mut class) = (None, &[][..]);
        let mut restricted = false;
        let (mut ramp, mut one_way, mut order) = (false, 0.0, None);
        layer.tags(tags, |key, value| match (key, value) {
            (b"brunnel", Value::Text(t)) => structure = Some(t),
            (b"class", Value::Text(c)) => class = c,
            (b"access", Value::Text(b"private" | b"no")) => restricted = true,
            (b"ramp", Value::Number(1.0)) => ramp = true,
            (b"oneway", Value::Number(n)) => one_way = n,
            (b"layer", Value::Number(n)) if n.is_finite() => order = Some(n),
            _ => {}
        })?;
        let raised = structure.is_some() || order.unwrap_or(0.0) != 0.0;
        'ground: {
            let oneway = one_way != 0.0;
            let tunnel = structure == Some(b"tunnel".as_slice());
            let align = !raised && !oneway && !ramp && matches!(class, b"primary" | b"secondary" | b"tertiary" | b"minor");
            let class = match class {
                b"motorway" => Class::Motorway,
                b"trunk" => Class::Trunk,
                b"primary" => Class::Primary,
                b"secondary" => Class::Secondary,
                b"tertiary" => Class::Tertiary,
                b"minor" if restricted => Class::Restricted,
                b"minor" => Class::Residential,
                b"service" => Class::Service,
                _ => break 'ground,
            };
            let (remaining, count) = &mut streets[usize::from(align)];
            if *remaining == 0 || *count == 0 { break 'ground; }
            let start = out.streets.len();
            if lines(geom, layer.scale, remaining, |mut line| {
                if *count > 0 {
                    *count -= 1;
                    // -1 runs against the line.
                    if one_way < 0.0 {
                        line.reverse();
                    }
                    out.streets.push(GroundRoad { line, class, oneway, ramp, align, structure: raised, tunnel });
                }
                Ok(())
            }).is_err() {
                out.streets.truncate(start);
                *remaining = 0;
            }
        }
        if structure != Some(b"bridge".as_slice()) || order.is_some_and(|n| n < 0.0) {
            continue;
        }
        let half_width = match class {
            b"motorway" | b"trunk" if ramp => 3.6,
            b"motorway" | b"trunk" => 6.0,
            b"primary" | b"secondary" => 5.1,
            b"tertiary" | b"minor" => 4.2,
            b"service" | b"track" => 2.8,
            b"rail" | b"transit" => 2.4,
            b"path" => 1.8,
            _ => continue,
        };
        let level = order.unwrap_or(1.0).clamp(1.0, 3.0) as u8;
        lines(geom, layer.scale, &mut bridges, |mut line| {
            if out.bridges.len() >= MAX_BRIDGES {
                return Err(Error::TooLarge);
            }
            if one_way < 0.0 { line.reverse(); }
            out.bridges.push(Bridge { line, half_width, layer: level, railway: matches!(class, b"rail" | b"transit"), path: class == b"path", oneway: one_way != 0.0 });
            Ok(())
        })?;
    }
    Ok(out)
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    /// OpenFreeMap z14/8549/5810 (Valais, near Visp), unmodified.
    /// © OpenStreetMap contributors (ODbL) · OpenMapTiles · OpenFreeMap.
    const TILE: &[u8] = include_bytes!("testdata/14-8549-5810.pbf");

    fn varint(out: &mut Vec<u8>, mut v: u64) {
        while v >= 0x80 {
            out.push(v as u8 | 0x80);
            v >>= 7;
        }
        out.push(v as u8);
    }

    fn field(out: &mut Vec<u8>, n: u64, bytes: &[u8]) {
        varint(out, n << 3 | 2);
        varint(out, bytes.len() as u64);
        out.extend_from_slice(bytes);
    }

    fn packed(values: &[u64]) -> Vec<u8> {
        let mut out = vec![];
        values.iter().for_each(|&v| varint(&mut out, v));
        out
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
            let mut text = vec![];
            field(&mut text, 1, value.as_bytes());
            field(&mut layer, 4, &text);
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
        varint(&mut feature, 3 << 3);
        varint(&mut feature, 3);
        field(&mut feature, 4, &packed(&geom));
        let mut layer = vec![];
        field(&mut layer, 1, name);
        field(&mut layer, 2, &feature);
        for k in keys {
            field(&mut layer, 3, k);
        }
        let mut v = vec![];
        varint(&mut v, 3 << 3 | 1);
        v.extend(12.5f64.to_le_bytes());
        field(&mut layer, 4, &v);
        let mut v = vec![];
        varint(&mut v, 6 << 3);
        varint(&mut v, zz(3));
        field(&mut layer, 4, &v);
        let mut v = vec![];
        field(&mut v, 1, b"#a0B1c2");
        field(&mut layer, 4, &v);
        field(&mut layer, 4, &[7 << 3, 1]);
        for word in [b"office".as_slice(), b"house", b"#102030"] {
            let mut text = vec![];
            field(&mut text, 1, word);
            field(&mut layer, 4, &text);
        }
        varint(&mut layer, 5 << 3);
        varint(&mut layer, 4096);
        let mut tile = vec![];
        field(&mut tile, 3, &{
            let mut other = vec![];
            field(&mut other, 1, b"water");
            other
        });
        field(&mut tile, 3, &layer);
        tile
    }

    #[test]
    fn ballast_lies_along_the_tracks_on_the_ground() {
        let mut layer = vec![];
        field(&mut layer, 1, b"transportation");
        let words: [&[u8]; 6] = [b"rail", b"narrow_gauge", b"funicular", b"bridge", b"transit", b"tram"];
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
        for word in words {
            let mut v = vec![];
            field(&mut v, 1, word);
            field(&mut layer, 4, &v);
        }
        for level in [1, -4] {
            field(&mut layer, 4, &packed(&[6 << 3, zz(level)]));
        }
        let mut tile = vec![];
        field(&mut tile, 3, &layer);
        let land = ground::decode(&tile, 1024.);
        // A layer alone lifts no railway, but a negative one is underground.
        let tracks: Vec<_> = land.tracks.iter().map(|t| ((land.points[t.line.start][1] * 4096.).round(), t.line.len(), t.gauge, t.ballast)).collect();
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
            varint(&mut f, 3 << 3);
            varint(&mut f, 1);
            field(&mut f, 4, &packed(&[9, zz(at[0]), zz(at[1])]));
            f
        };
        let mut layer = vec![];
        field(&mut layer, 1, b"poi");
        for f in [point(0, [100, 200]), point(1, [300, 400])] { field(&mut layer, 2, &f); }
        field(&mut layer, 3, b"class");
        for class in [&b"cafe"[..], b"fuel"] {
            let mut v = vec![];
            field(&mut v, 1, class);
            field(&mut layer, 4, &v);
        }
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
        for text in [b"minor".as_slice(), b"no", b"private"] {
            let mut v = vec![];
            field(&mut v, 1, text);
            field(&mut layer, 4, &v);
        }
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
        for text in [b"primary".as_slice(), b"bridge", b"tunnel"] {
            let mut v = vec![];
            field(&mut v, 1, text);
            field(&mut layer, 4, &v);
        }
        field(&mut layer, 4, &[6 << 3, 4]); // sint64 2
        field(&mut layer, 4, &[6 << 3, 2]); // sint64 1
        let mut rail = vec![];
        field(&mut rail, 1, b"rail");
        field(&mut layer, 4, &rail);
        let mut transit = vec![];
        field(&mut transit, 1, b"transit");
        field(&mut layer, 4, &transit);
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
}
