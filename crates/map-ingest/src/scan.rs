//! Single trees and building heights from a classified airborne laser scan.
//!
//! A sheet of swissSURFACE3D has some 20 million returns. One pass over it
//! leaves vegetation and roof heights above ground in half-metre cells.
//! A crown is where that is highest and farthest from
//! its edge. Each decision looks at most [`APRON`] cells around, so trees near
//! a sheet's edge come out the same whoever asks.
use crate::areas::{Item, Shape};
use crate::cache::{hash, write, Check, Store};
use crate::crs::Crs;
use crate::survey::window;
use crate::{Error, SourceInfo};
use flate2::read::DeflateDecoder;
use map_core::{Frame, Id, Tags, P};
use map_format::TileId;
use rayon::prelude::*;
use sha2::Sha256;
use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::{BufReader, Read};
use std::path::Path;

pub(crate) mod roofs;

/// Raise it when a sheet's raster holds something else than before.
const RASTER: u32 = 2;
/// Cells along a sheet's edge, half a metre each.
const SIDE: usize = 2000;
const CELL: f64 = 0.5;
/// Farther than any crown reaches, in cells.
const APRON: usize = 60;
/// Lower plants aren't trees, metres.
const LOW: f32 = 2.4;
const GROUND: u8 = 2;
const PLANT: u8 = 3;
const BUILDING: u8 = 6;

/// Kilometres east and north in LV95.
type Cell = (i64, i64);

/// By column from the west and row from the south. Metres, 0 without plants.
struct Raster {
    top: Vec<f32>,
    /// The lowest leaves or twigs.
    foot: Vec<f32>,
    /// Strength of the returns. The scans are flown in winter, when only
    /// evergreens have leaves to reflect them.
    shine: Vec<f32>,
    /// Top of a building in quarter metres, 0 where absent and 255 if clipped.
    roofs: Vec<u8>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Tree {
    east: f64,
    north: f64,
    height: f32,
    width: f32,
    foot: f32,
    shine: f32,
}

pub fn known(id: &str) -> bool {
    id == "swisssurface3d"
}

fn list(region: &str) -> String {
    format!("regions/{region}/trees.tsv")
}

pub fn fetch(store: &Store, region: &str, units: &[TileId], items: &[Item]) -> Result<SourceInfo, Error> {
    let mut sheets: BTreeMap<Cell, (String, String, String)> = BTreeMap::new();
    for &unit in units { catalogue(store, unit, &mut sheets)?; }
    if sheets.is_empty() { return Err(Error("no coverage".into())); }
    let path = |cell: &Cell, sheet: &(String, String, String)| format!("scan/{}/{}-{}-v{RASTER}.png", sheet.0, cell.0, cell.1);
    // One at a time: a sheet takes up to 200 MB on disk and in memory.
    for (cell, sheet) in &sheets {
        let kept = store.root.join(path(cell, sheet));
        if kept.exists() { continue; }
        let archive = store.root.join(format!("scan/{}-{}.zip", cell.0, cell.1));
        if !hash::<Sha256>(&archive).is_ok_and(|h| h.0 == sheet.2) && store.download::<Sha256>(&archive, &sheet.1, Check::Sha256(&sheet.2))?.is_none() {
            return Err(Error(format!("{}: not found", sheet.1)));
        }
        let raster = rasterise(&mut unzip(&archive)?, *cell).map_err(Error::at(&archive))?;
        write(&kept, &raster.png())?;
        let _ = std::fs::remove_file(archive);
    }
    // A sheet at a time with those around it: all of a canton's would take
    // tens of gigabytes.
    let mut near: BTreeMap<Cell, Raster> = BTreeMap::new();
    let mut trees: Vec<Tree> = vec![];
    let outlines = roofs::outlines(items);
    let mut heights = String::new();
    for &cell in sheets.keys() {
        let around = |c: &Cell| (c.0 - cell.0).abs() <= 1 && (c.1 - cell.1).abs() <= 1;
        near.retain(|c, _| around(c));
        for (c, sheet) in sheets.iter().filter(|s| around(s.0)) {
            if !near.contains_key(c) { near.insert(*c, Raster::read(&store.root.join(path(c, sheet)))?); }
        }
        trees.extend(find(&near, cell));
        if let Some(houses) = outlines.get(&cell) { roofs::measure(houses, &near, &mut heights); }
    }
    trees.sort_by(|a, b| a.east.total_cmp(&b.east).then(a.north.total_cmp(&b.north)));
    let mut text = String::new();
    for (e, n) in sheets.keys() { text += &format!("sheet\t{e}\t{n}\n"); }
    for t in &trees { text += &format!("{:.2}\t{:.2}\t{:.1}\t{:.1}\t{:.1}\t{:.0}\n", t.east, t.north, t.height, t.width, t.foot, t.shine); }
    write(&store.root.join(list(region)), text.as_bytes())?;
    store.made(&list(region))?;
    let path = roofs::list(region);
    write(&store.root.join(&path), heights.as_bytes())?;
    store.made(&path)?;
    Ok(SourceInfo {
        id: "swisssurface3d".into(), version: sheets.values().map(|s| s.0.as_str()).collect::<BTreeSet<_>>().into_iter().collect::<Vec<_>>().join(", "),
        credit: "© swisstopo".into(), license: "https://www.swisstopo.admin.ch/en/terms-of-use-free-geodata-and-geoservices".into(),
        url: "https://www.swisstopo.admin.ch/en/height-model-swisssurface3d".into(),
    })
}

/// Trees as in OpenStreetMap, and where the scan would have shown any.
pub fn items(cache: &Path, region: &str, units: &[TileId]) -> Result<Vec<Item>, Error> {
    let path = cache.join(list(region));
    let text = std::fs::read_to_string(&path).map_err(Error::at(&path))?;
    let near = units.first().map(|u| Frame::new(*u).unproject(P::ZERO)).unwrap_or_default();
    let place = |e: f64, n: f64| { let (lat, lon) = Crs::Lv95.unproject([e, n], near); [lat, lon] };
    let bad = || Error(format!("{}: unexpected content", path.display()));
    let tags = |list: &[(&str, String)]| -> Tags { list.iter().map(|(k, v)| (k.to_string(), v.clone())).collect() };
    text.lines().map(|line| {
        let mut fields = line.split('\t');
        let sheet = line.starts_with("sheet");
        if sheet { fields.next(); }
        let v = fields.map(|f| f.parse().ok()).collect::<Option<Vec<f64>>>().ok_or_else(bad)?;
        if sheet {
            let &[e, n] = &v[..] else { return Err(bad()) };
            let ring = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)].map(|(x, y)| place((e + x) * 1000., (n + y) * 1000.)).to_vec();
            return Ok(Item::new(Id::derived("tree scan", ring[0][0], ring[0][1]), tags(&[("scan:coverage", "tree".into())]), Shape::Area(vec![ring])));
        }
        let &[e, n, height, width, foot, shine] = &v[..] else { return Err(bad()) };
        let at = place(e, n);
        let leaves = leaves(height, width, shine);
        // Of two crowns grown into one the scan shows a slice.
        let width = if leaves == Some("needleleaved") { width } else { width.max((height / 3.2 * 10.).round() / 10.) };
        let mut all = vec![("natural", "tree".to_string()), ("scan", "yes".into()), ("height", height.to_string()), ("diameter_crown", width.to_string()), ("scan:foot", foot.to_string()), ("scan:shine", shine.to_string())];
        if let Some(leaves) = leaves { all.push(("leaf_type", leaves.into())); }
        Ok(Item::new(Id::derived("scanned tree", at[0], at[1]), tags(&all), Shape::Point(at)))
    }).collect()
}

/// Bare branches in winter return little. A slim evergreen may be a palm, but
/// is more often something else.
fn leaves(height: f64, width: f64, shine: f64) -> Option<&'static str> {
    if shine < 33. { return Some("broadleaved"); }
    (height > 13. && width < 0.55 * height).then_some("needleleaved")
}

fn catalogue(store: &Store, unit: TileId, sheets: &mut BTreeMap<Cell, (String, String, String)>) -> Result<(), Error> {
    let [w, s, e, n] = window(unit);
    let near = Frame::new(unit).unproject(P::ZERO);
    let ((south, west), (north, east)) = (Crs::Lv95.unproject([w as f64, s as f64], near), Crs::Lv95.unproject([e as f64, n as f64], near));
    let url = format!("https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swisssurface3d/items?limit=100&bbox={west:.6},{south:.6},{east:.6},{north:.6}");
    let page = store.json(&url)?;
    for item in page["features"].as_array().ok_or_else(|| Error(format!("{url}: unexpected content")))? {
        // swisssurface3d_2020_2717-1095
        let Some((cell, year)) = item["id"].as_str().and_then(|id| {
            let mut parts = id.split('_').skip(1);
            let (year, (e, n)) = (parts.next()?, parts.next()?.split_once('-')?);
            Some(((e.parse::<i64>().ok()?, n.parse::<i64>().ok()?), year))
        }) else { continue };
        if cell.0 * 1000 > e || (cell.0 + 1) * 1000 < w || cell.1 * 1000 > n || (cell.1 + 1) * 1000 < s { continue; }
        let Some((url, sha)) = item["assets"].as_object().and_then(|a| a.iter().find(|a| a.0.ends_with(".las.zip"))).and_then(|(_, a)| {
            Some((a["href"].as_str()?, a["checksum:multihash"].as_str()?.to_lowercase().strip_prefix("1220")?.to_owned()))
        }) else { continue };
        if sheets.get(&cell).is_none_or(|s| s.0.as_str() < year) { sheets.insert(cell, (year.into(), url.into(), sha)); }
    }
    Ok(())
}

/// The one file of an archive.
fn unzip(path: &Path) -> Result<impl Read, Error> {
    let mut file = BufReader::with_capacity(1 << 20, File::open(path).map_err(Error::at(path))?);
    let mut head = [0; 30];
    file.read_exact(&mut head).map_err(Error::at(path))?;
    let short = |i: usize| u16::from_le_bytes([head[i], head[i + 1]]);
    if head[..4] != *b"PK\x03\x04" || short(8) != 8 { return Err(Error(format!("{}: unexpected archive", path.display()))); }
    std::io::copy(&mut (&mut file).take(u64::from(short(26)) + u64::from(short(28))), &mut std::io::sink()).map_err(Error::at(path))?;
    Ok(BufReader::with_capacity(1 << 20, DeflateDecoder::new(file)))
}

fn rasterise(las: &mut impl Read, cell: Cell) -> std::io::Result<Raster> {
    let bad = |what: &str| std::io::Error::new(std::io::ErrorKind::InvalidData, what.to_string());
    let mut head = vec![0; 227];
    las.read_exact(&mut head)?;
    let u16_at = |i: usize| u16::from_le_bytes([head[i], head[i + 1]]);
    let u32_at = |i: usize| u32::from_le_bytes([head[i], head[i + 1], head[i + 2], head[i + 3]]);
    let f64_at = |i: usize| f64::from_le_bytes(head[i..i + 8].try_into().unwrap_or_default());
    // Compressed points have the top bit set.
    if head[..4] != *b"LASF" || head[104] > 10 { return Err(bad("not a plain LAS file")); }
    let (offset, record) = (u32_at(96) as u64, u16_at(105) as usize);
    let class = if head[104] < 6 { 15 } else { 16 };
    let (scale, shift) = ([131, 139, 147].map(f64_at), [155, 163, 171].map(f64_at));
    if record < 20 || offset < 227 { return Err(bad("damaged LAS header")); }
    std::io::copy(&mut las.take(offset - 227), &mut std::io::sink())?;

    let n = SIDE * SIDE;
    let mut ground = vec![f32::NAN; n];
    let mut roof = vec![f32::NAN; n];
    let (mut top, mut foot) = (vec![f32::NEG_INFINITY; n], vec![f32::INFINITY; n]);
    let (mut shine, mut count) = (vec![0f32; n], vec![0u16; n]);
    let mut batch = vec![0; record * 16384];
    loop {
        let mut filled = 0;
        while filled < batch.len() {
            match las.read(&mut batch[filled..])? { 0 => break, k => filled += k }
        }
        for p in batch[..filled].chunks_exact(record) {
            let kind = if class == 15 { p[15] & 31 } else { p[16] };
            if !matches!(kind, GROUND | PLANT | BUILDING) { continue; }
            let at = |i: usize| f64::from(i32::from_le_bytes([p[i * 4], p[i * 4 + 1], p[i * 4 + 2], p[i * 4 + 3]])) * scale[i] + shift[i];
            let (x, y) = ((at(0) - cell.0 as f64 * 1000.) / CELL, (at(1) - cell.1 as f64 * 1000.) / CELL);
            if !(0. ..SIDE as f64).contains(&x) || !(0. ..SIDE as f64).contains(&y) { continue; }
            let (i, z) = (y as usize * SIDE + x as usize, at(2) as f32);
            if kind == GROUND {
                ground[i] = ground[i].max(z);
            } else if kind == BUILDING {
                roof[i] = roof[i].max(z);
            } else {
                (top[i], foot[i]) = (top[i].max(z), foot[i].min(z));
                shine[i] += f32::from(u16::from_le_bytes([p[12], p[13]]));
                count[i] = count[i].saturating_add(1);
            }
        }
        if filled < batch.len() { break; }
    }
    fill(&mut ground);
    for i in 0..n {
        if count[i] == 0 || ground[i].is_nan() {
            (top[i], foot[i], shine[i]) = (0., 0., 0.);
            continue;
        }
        (top[i], foot[i], shine[i]) = ((top[i] - ground[i]).max(0.), (foot[i] - ground[i]).max(0.), shine[i] / f32::from(count[i]));
    }
    // Missing returns and unknown ground both give NaN, which casts to 0.
    let roofs = roof.iter().zip(ground).map(|(top, g)| ((top - g) * 4.).round() as u8).collect();
    Ok(Raster { top, foot, shine, roofs })
}

/// Spreads known ground into the gaps under crowns and buildings, a ring of
/// cells at a time.
fn fill(ground: &mut [f32]) {
    let around = |i: usize| {
        let (x, y) = (i % SIDE, i / SIDE);
        [(x > 0).then(|| i - 1), (x + 1 < SIDE).then(|| i + 1), (y > 0).then(|| i - SIDE), (y + 1 < SIDE).then(|| i + SIDE)].into_iter().flatten()
    };
    let mut ring: Vec<usize> = (0..ground.len()).filter(|&i| ground[i].is_nan() && around(i).any(|j| !ground[j].is_nan())).collect();
    while !ring.is_empty() {
        let values: Vec<f32> = ring.iter().map(|&i| {
            let (sum, n) = around(i).map(|j| ground[j]).filter(|v| !v.is_nan()).fold((0., 0.), |(s, n), v| (s + v, n + 1.));
            sum / n
        }).collect();
        for (&i, v) in ring.iter().zip(values) { ground[i] = v; }
        ring = ring.iter().flat_map(|&i| around(i)).filter(|&i| ground[i].is_nan()).collect();
        ring.sort_unstable();
        ring.dedup();
    }
}

impl Raster {
    /// Steps of 0.2 m, which is finer than leaves move in the wind.
    fn png(&self) -> Vec<u8> {
        let step = |v: f32| (v * 5.).round().clamp(0., 255.) as u8;
        let data: Vec<u8> = (0..SIDE * SIDE).flat_map(|i| [step(self.top[i]), step(self.foot[i]), self.shine[i].round().clamp(0., 255.) as u8, self.roofs[i]]).collect();
        let mut out = vec![];
        let mut encoder = png::Encoder::new(&mut out, SIDE as u32, SIDE as u32);
        encoder.set_color(png::ColorType::Rgba);
        encoder.write_header().and_then(|mut w| w.write_image_data(&data)).expect("writing to memory");
        out
    }

    fn read(path: &Path) -> Result<Self, Error> {
        let file = BufReader::new(File::open(path).map_err(Error::at(path))?);
        let mut reader = png::Decoder::new(file).read_info().map_err(Error::at(path))?;
        let mut data = vec![0; SIDE * SIDE * 4];
        if reader.output_buffer_size() != Some(data.len()) { return Err(Error(format!("{}: unexpected size", path.display()))); }
        reader.next_frame(&mut data).map_err(Error::at(path))?;
        let channel = |k: usize, by: f32| data.iter().skip(k).step_by(4).map(|&v| f32::from(v) * by).collect();
        Ok(Self { top: channel(0, 0.2), foot: channel(1, 0.2), shine: channel(2, 1.), roofs: data.iter().skip(3).step_by(4).copied().collect() })
    }
}

/// A sheet with its surroundings.
struct Field {
    width: usize,
    v: Vec<f32>,
}

impl Field {
    fn blur(&self, r: usize) -> Self {
        let pass = |v: &[f32]| -> Vec<f32> {
            // Along the rows, transposed, so that two passes make a square.
            let mut out = vec![0.; v.len()];
            for (y, row) in v.chunks(self.width).enumerate() {
                let mut sum: f32 = row[..r].iter().sum();
                for x in 0..self.width {
                    sum += row.get(x + r).unwrap_or(&0.) - if x > r { row[x - r - 1] } else { 0. };
                    out[x * self.width + y] = sum / (2 * r + 1) as f32;
                }
            }
            out
        };
        Self { width: self.width, v: pass(&pass(&self.v)) }
    }
}

/// The trees whose trunks stand on a sheet.
fn find(sheets: &BTreeMap<Cell, Raster>, cell: Cell) -> Vec<Tree> {
    let width = SIDE + 2 * APRON;
    let gather = |of: fn(&Raster) -> &Vec<f32>| {
        let mut v = vec![0.; width * width];
        for (y, row) in v.chunks_mut(width).enumerate() {
            for (x, v) in row.iter_mut().enumerate() {
                let (gx, gy) = (x as i64 - APRON as i64, y as i64 - APRON as i64);
                let side = SIDE as i64;
                let Some(sheet) = sheets.get(&(cell.0 + gx.div_euclid(side), cell.1 + gy.div_euclid(side))) else { continue };
                *v = of(sheet)[(gy.rem_euclid(side) * side + gx.rem_euclid(side)) as usize];
            }
        }
        Field { width, v }
    };
    let (top, foot, shine) = (gather(|r| &r.top), gather(|r| &r.foot), gather(|r| &r.shine));
    let covered = Field { width, v: top.v.iter().map(|&h| f32::from(h >= LOW)).collect() };
    let share = covered.blur(1);
    // Gaps between twigs belong to the crown, single returns to no crown.
    let mask: Vec<bool> = share.v.iter().map(|&s| s > 0.5).collect();
    let raised = Field { width, v: top.v.iter().zip(&mask).map(|(&h, &m)| if m && h >= LOW { h } else { 0. }).collect() };
    let weight = Field { width, v: raised.v.iter().map(|&h| f32::from(h > 0.)).collect() };
    let (sum, all) = (raised.blur(2).blur(1), weight.blur(2).blur(1));
    let height: Vec<f32> = sum.v.iter().zip(&all.v).map(|(s, w)| s / w.max(0.2)).collect();
    let depth = Field { width, v: depth(&mask, width) }.blur(1);
    // The middle of a crown is far from its edge and usually its highest part.
    // Clipped crowns are flat, so neither works alone.
    let score: Vec<f32> = depth.v.iter().zip(&height).map(|(d, h)| d.min(7.) + 0.3 * h).collect();
    let reach = |h: f32| (0.18 * h + 1.).clamp(1.45, 5.5) / CELL as f32;
    (APRON..APRON + SIDE).into_par_iter().flat_map_iter(|y| {
        let (score, height, mask, top, foot, shine) = (&score, &height, &mask, &top, &foot, &shine);
        (APRON..APRON + SIDE).filter_map(move |x| {
            let i = y * width + x;
            if !mask[i] { return None; }
            let r = reach(height[i]);
            let n = r.ceil() as i64;
            let around = move |r: f32| (-n..=n).flat_map(move |dy| (-n..=n).map(move |dx| (dx, dy))).filter(move |(dx, dy)| ((dx * dx + dy * dy) as f32) <= r * r)
                .map(move |(dx, dy)| ((y as i64 + dy) * width as i64 + x as i64 + dx) as usize);
            // Of equals the first counts.
            if around(r).any(|j| score[j] > score[i] || score[j] == score[i] && j < i) { return None; }
            let radius = extent(mask, height, width, x, y, r)?;
            let mut tops: Vec<f32> = around(radius).filter(|&j| mask[j]).map(|j| top.v[j]).collect();
            let mut feet: Vec<f32> = around(radius).filter(|&j| mask[j] && top.v[j] >= LOW).map(|j| foot.v[j]).collect();
            let mut echoes: Vec<f32> = around(radius).filter(|&j| shine.v[j] > 0.).map(|j| shine.v[j]).collect();
            let tall = percentile(&mut tops, 0.96)?;
            if tall < LOW { return None; }
            let at = |v: usize, km: i64| km as f64 * 1000. + (v as f64 - APRON as f64 + 0.5) * CELL;
            Some(Tree {
                east: at(x, cell.0), north: at(y, cell.1), height: tall, width: 2. * radius * CELL as f32,
                foot: percentile(&mut feet, 0.25).unwrap_or(0.), shine: percentile(&mut echoes, 0.5).unwrap_or(0.),
            })
        })
    }).collect()
}

/// How far the crown reaches, in cells: to its edge or the dip before the
/// next one. None for what is long and thin, like a hedge or a wall.
fn extent(mask: &[bool], height: &[f32], width: usize, x: usize, y: usize, reach: f32) -> Option<f32> {
    let mut rays: Vec<f32> = (0..16).map(|k| {
        let (dy, dx) = (std::f32::consts::TAU * k as f32 / 16.).sin_cos();
        let (mut low, mut s) = (f32::INFINITY, 0.);
        while s < 1.5 * reach + 1. {
            let j = (y as f32 + dy * s).round() as usize * width + (x as f32 + dx * s).round() as usize;
            // A crown has dips of its own, more so a big one.
            if !mask[j] || height[j] > low + 0.4 + 0.06 * height[y * width + x] { break; }
            low = low.min(height[j]);
            s += 1.;
        }
        s
    }).collect();
    let thin = (0..8).map(|k| rays[k] + rays[k + 8]).fold(f32::INFINITY, f32::min);
    let long = (0..8).map(|k| rays[k] + rays[k + 8]).fold(0., f32::max);
    if thin < 0.25 * long { return None; }
    percentile(&mut rays, 0.75).filter(|r| *r >= 1.8)
}

/// Metres to the edge of the mask, up to 7 or so.
fn depth(mask: &[bool], width: usize) -> Vec<f32> {
    const FAR: f32 = 15.;
    let mut d: Vec<f32> = mask.iter().map(|&m| if m { FAR } else { 0. }).collect();
    let rows = d.len() / width;
    for forward in [true, false] {
        for a in 0..d.len() {
            let i = if forward { a } else { d.len() - 1 - a };
            let (x, y) = (i % width, i / width);
            if x == 0 || y == 0 || x == width - 1 || y == rows - 1 { continue; }
            let near = if forward { [i - 1, i - width, i - width - 1, i - width + 1] } else { [i + 1, i + width, i + width + 1, i + width - 1] };
            for (k, j) in near.into_iter().enumerate() { d[i] = d[i].min(d[j] + if k < 2 { 1. } else { 1.414 }); }
        }
    }
    d.into_iter().map(|v| v * CELL as f32).collect()
}

fn percentile(v: &mut [f32], share: f32) -> Option<f32> {
    if v.is_empty() { return None; }
    let k = ((v.len() - 1) as f32 * share).round() as usize;
    Some(*v.select_nth_unstable_by(k, f32::total_cmp).1)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Round crowns on a slope, as LAS points of format 1.
    fn las(cell: Cell, trees: &[[f64; 4]]) -> Vec<u8> {
        let mut head = vec![0u8; 227];
        head[..4].copy_from_slice(b"LASF");
        head[96..100].copy_from_slice(&227u32.to_le_bytes());
        (head[104], head[105]) = (1, 28);
        for (i, v) in [0.01, 0.01, 0.01, 2_700_000., 1_000_000., 0.].into_iter().enumerate() { head[131 + 8 * i..139 + 8 * i].copy_from_slice(&f64::to_le_bytes(v)); }
        let mut point = |x: f64, y: f64, z: f64, kind: u8| {
            let mut p = [0u8; 28];
            for (i, v) in [x - 2_700_000., y - 1_000_000., z].into_iter().enumerate() { p[4 * i..4 * i + 4].copy_from_slice(&((v * 100.).round() as i32).to_le_bytes()); }
            (p[12], p[15]) = (20, kind);
            head.extend(p);
        };
        let (e, n) = (cell.0 as f64 * 1000., cell.1 as f64 * 1000.);
        for i in 0..200 * 200 {
            let (x, y) = (f64::from(i % 200) * 0.5 + 0.2, f64::from(i / 200) * 0.5 + 0.2);
            let ground = 300. + 0.1 * x;
            let crown = trees.iter().filter_map(|&[tx, ty, h, r]| { let d = (x - tx).hypot(y - ty) / r; (d < 1.).then_some(h * (1. - 0.4 * d * d)) }).fold(0., f64::max);
            if (10. ..30.).contains(&x) && (38. ..50.).contains(&y) {
                point(e + x, n + y, ground + 10.25, BUILDING);
                point(e + x, n + y, ground + 8., BUILDING);
            }
            if crown > 0. { point(e + x, n + y, ground + crown, PLANT); }
            if crown == 0. || i % 7 == 0 { point(e + x, n + y, ground, GROUND); }
        }
        head
    }

    #[test]
    fn finds_each_crown_with_its_size() {
        let cell = (2717, 1095);
        // A pair whose crowns touch, a big one, a hedge-like shrub too low.
        let trees = [[20., 20., 9., 3.], [25.5, 20., 9., 3.], [60., 50., 18., 5.], [80., 80., 1.8, 2.]];
        let raster = rasterise(&mut &las(cell, &trees)[..], cell).unwrap();
        let path = std::env::temp_dir().join(format!("scan-{}.png", std::process::id()));
        std::fs::write(&path, raster.png()).unwrap();
        let sheets = BTreeMap::from([(cell, Raster::read(&path).unwrap())]);
        std::fs::remove_file(path).unwrap();
        // A roof in a different class survives both rasterisation and
        // caching without growing any more trees. Keep the highest return.
        let base = map_core::P::new(2_717_000., 1_095_000.);
        let building = map_core::Polygon::rectangle([base + map_core::P::new(10., 38.), base + map_core::P::new(30., 50.)]);
        let mut out = String::new();
        roofs::measure(&[(Id(42), building)], &sheets, &mut out);
        assert_eq!(out, "42\tflat\t10.25\t0.00\n");
        let found = find(&sheets, cell);
        assert_eq!(found.len(), 3, "{found:?}");
        for [x, y, h, r] in &trees[..3] {
            let t = found.iter().find(|t| (t.east - 2_717_000. - x).hypot(t.north - 1_095_000. - y) < 0.9).unwrap_or_else(|| panic!("{x} {y}: {found:?}"));
            assert!((f64::from(t.height) - h).abs() < 0.8 && (f64::from(t.width) - 2. * r).abs() < 1.6, "{t:?}");
        }
        assert!(rasterise(&mut &b"LASF"[..], cell).is_err());
    }
}
