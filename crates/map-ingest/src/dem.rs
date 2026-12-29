//! Heights and distant colours from Mapterhorn: 512² WebP tiles, heights in
//! the Terrarium encoding.
use crate::cache::{Check, Entry, Store};
use crate::{Error, Relief};
use map_core::{Frame, Terrain, MARGIN, P};
use map_format::TileId;
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::Path;

const SIDE: usize = 512;
/// Finest level, 0.8 m a pixel in central Europe. Beyond it there is only
/// noise. Places without it use the finest there is, down to `COARSE`, which
/// covers the world.
const FINE: u8 = 16;
pub const COARSE: u8 = 12;
/// Terrain beyond the margin, for the slope at its end.
pub const APRON: f64 = 300.;
/// Samples along a unit's edge, under 2.4 m apart. They lie on the same places
/// of the globe in every unit, or walls would differ between neighbours.
const SAMPLES: usize = 1024;
/// Heights on land, metres. Anything else is a gap in the source.
const PLAUSIBLE: std::ops::Range<f32> = -430. ..8900.;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    Terrain,
    Imagery,
}

type Files = BTreeMap<String, Entry>;

impl Layer {
    fn path(self, tile: TileId) -> String {
        format!("{}/{tile}.webp", if self == Self::Terrain { "terrain" } else { "imagery" })
    }

    fn url(self, tile: TileId) -> String {
        format!("https://tiles.mapterhorn.com/{}{tile}.webp", if self == Self::Terrain { "" } else { "imagery/" })
    }

    /// The tile or the finest one around it.
    fn find(self, files: &Files, tile: TileId) -> Option<TileId> {
        (COARSE..=tile.z).rev().map(|z| tile.ancestor(z)).find(|t| files.contains_key(&self.path(*t)))
    }

    /// Stages tiles, or what there is instead.
    pub fn fetch(self, store: &Store, tiles: &BTreeSet<TileId>) -> Result<(), Error> {
        let mut tiles = tiles.clone();
        while !tiles.is_empty() {
            tiles = tiles.into_par_iter().map(|tile| {
                let found = store.get(&self.path(tile), &self.url(tile), Check::Starts(b"RIFF"))?;
                Ok((!found && tile.z > COARSE).then(|| tile.ancestor(tile.z - 1)))
            }).filter_map(Result::transpose).collect::<Result<_, Error>>()?;
        }
        Ok(())
    }
}

/// For [`terrain`].
pub fn terrain_tiles(unit: TileId) -> BTreeSet<TileId> {
    let frame = Frame::new(unit);
    let reach = (frame.side / 2. + MARGIN + APRON + 5.) / frame.side;
    let n = f64::from(1u32 << (FINE - unit.z));
    let range = |t: u32| {
        let at = |s: f64| ((f64::from(t) + 0.5 + s * reach) * n) as u32;
        at(-1.)..=at(1.)
    };
    range(unit.x).flat_map(|x| range(unit.y).map(move |y| TileId { z: FINE, x, y })).collect()
}

/// For [`relief`]: the neighbours too, which share its edge.
pub fn relief_tiles(tile: TileId) -> impl Iterator<Item = TileId> {
    (-1..=1).flat_map(move |dy| (-1..=1).filter_map(move |dx| TileId::new(tile.z, tile.x.checked_add_signed(dx)?, tile.y.checked_add_signed(dy)?)))
}

/// Hashes of the files behind these tiles.
pub fn hashes(files: &Files, layer: Layer, tiles: impl IntoIterator<Item = TileId>) -> BTreeSet<&str> {
    tiles.into_iter().filter_map(|t| Some(files[&layer.path(layer.find(files, t)?)].sha256.as_str())).collect()
}

/// Decoded tiles of any levels.
struct Mosaic<T>(HashMap<TileId, Vec<T>>);

impl<T: Copy + Send> Mosaic<T> {
    fn read(cache: &Path, files: &Files, layer: Layer, tiles: impl IntoIterator<Item = TileId>, pixel: fn(&[u8]) -> T) -> Result<Self, Error> {
        let found: BTreeSet<TileId> = tiles.into_iter().filter_map(|t| layer.find(files, t)).collect();
        found.into_par_iter().map(|tile| {
            let path = cache.join(layer.path(tile));
            let bytes = std::fs::read(&path).map_err(Error::at(&path))?;
            Ok((tile, decode(&bytes, pixel).map_err(Error::at(&path))?))
        }).collect::<Result<_, Error>>().map(Self)
    }

    /// A pixel by its global position at a level, from it or a coarser one.
    fn pixel(&self, z: u8, x: i64, y: i64) -> Option<T> {
        let n = SIDE as i64;
        let tile = TileId::new(z, u32::try_from(x.div_euclid(n)).ok()?, u32::try_from(y.div_euclid(n)).ok()?)?;
        (COARSE.min(z)..=z).rev().find_map(|level| {
            let d = z - level;
            let data = self.0.get(&tile.ancestor(level))?;
            Some(data[((y >> d).rem_euclid(n) * n + (x >> d).rem_euclid(n)) as usize])
        })
    }
}

impl Mosaic<f32> {
    /// Between the four nearest pixels of the finest tile at a place, in
    /// tiles of [`FINE`]. NaN if unknown.
    fn at(&self, u: f64, v: f64) -> f32 {
        let tile = TileId { z: FINE, x: u as u32, y: v as u32 };
        let Some((z, data)) = (COARSE..=FINE).rev().find_map(|z| Some((z, self.0.get(&tile.ancestor(z))?))) else { return f32::NAN };
        let scale = SIDE as f64 / f64::from(1u32 << (FINE - z));
        let (x, y) = (u * scale - 0.5, v * scale - 0.5);
        let (i, j) = (x.floor(), y.floor());
        let (fx, fy) = ((x - i) as f32, (y - j) as f32);
        let mix = |[a, b, c, d]: [f32; 4]| { let (n, s) = (a + (b - a) * fx, c + (d - c) * fx); n + (s - n) * fy };
        // Nearly always all four are in the tile.
        let (col, line) = ((i as i64).rem_euclid(SIDE as i64) as usize, (j as i64).rem_euclid(SIDE as i64) as usize);
        let k = line * SIDE + col;
        if col + 1 < SIDE && line + 1 < SIDE { return mix([data[k], data[k + 1], data[k + SIDE], data[k + SIDE + 1]]); }
        // Beside the last staged tile the rim repeats.
        let own = |i: f64, t: u32| (i as i64).clamp(i64::from(t >> (FINE - z)) * SIDE as i64, (i64::from(t >> (FINE - z)) + 1) * SIDE as i64 - 1);
        let px = |dx: f64, dy: f64| {
            let (i, j) = (i + dx, j + dy);
            self.pixel(z, i as i64, j as i64).or_else(|| self.pixel(z, own(i, tile.x), own(j, tile.y))).unwrap_or(f32::NAN)
        };
        mix([px(0., 0.), px(1., 0.), px(0., 1.), px(1., 1.)])
    }
}

fn decode<T>(webp: &[u8], pixel: fn(&[u8]) -> T) -> Result<Vec<T>, String> {
    let mut image = image_webp::WebPDecoder::new(std::io::Cursor::new(webp)).map_err(|e| e.to_string())?;
    if image.dimensions() != (SIDE as u32, SIDE as u32) || image.is_animated() { return Err("unexpected image size".into()); }
    let mut pixels = vec![0; image.output_buffer_size().ok_or("unexpected image size")?];
    image.read_image(&mut pixels).map_err(|e| e.to_string())?;
    Ok(pixels.chunks_exact(pixels.len() / (SIDE * SIDE)).map(pixel).collect())
}

fn height(p: &[u8]) -> f32 {
    let metres = f32::from(p[0]) * 256. + f32::from(p[1]) + f32::from(p[2]) / 256. - 32768.;
    if PLAUSIBLE.contains(&metres) { metres } else { f32::NAN }
}

/// Around a unit.
pub fn terrain(cache: &Path, files: &Files, unit: TileId) -> Result<Terrain, Error> {
    let mosaic = Mosaic::read(cache, files, Layer::Terrain, terrain_tiles(unit), height)?;
    Ok(sample(unit, |u, v| mosaic.at(u, v)))
}

/// The four pixels a sample may touch, including at a tile corner.
pub fn point_tiles([lat, lon]: [f64; 2]) -> impl Iterator<Item = TileId> {
    let [x, y] = map_format::geo::mercator(lat.to_radians(), lon.to_radians(), FINE);
    let near = |p: f64| {
        let r = 0.5 / SIDE as f64;
        (p - r) as u32..=(p + r) as u32
    };
    near(x).flat_map(move |i| near(y).filter_map(move |j| TileId::new(FINE, i, j)))
}

/// A few samples outside the unit's own terrain, such as remote portals.
pub fn points(cache: &Path, files: &Files, places: &[[f64; 2]]) -> Result<Vec<f64>, Error> {
    let tiles = places.iter().copied().flat_map(point_tiles);
    let mosaic = Mosaic::read(cache, files, Layer::Terrain, tiles, height)?;
    Ok(places.iter().map(|[lat, lon]| {
        let [x, y] = map_format::geo::mercator(lat.to_radians(), lon.to_radians(), FINE);
        f64::from(mosaic.at(x, y))
    }).collect())
}

/// Heights by position in tiles of [`FINE`].
fn sample(unit: TileId, at: impl Fn(f64, f64) -> f32 + Sync) -> Terrain {
    let side = Frame::new(unit).side;
    let step = side / SAMPLES as f64;
    let half = ((side / 2. + MARGIN + APRON) / step).ceil() as i64;
    let columns = 2 * half as usize + 1;
    let n = f64::from(1u32 << (FINE - unit.z));
    // Exact: the divisor is a power of two.
    let place = |tile: u32, k: i64| (f64::from(tile) + (k + SAMPLES as i64 / 2) as f64 / SAMPLES as f64) * n;
    let heights = (0..columns * columns).into_par_iter().map(|i| {
        at(place(unit.x, (i % columns) as i64 - half), place(unit.y, half - (i / columns) as i64))
    }).collect();
    Terrain { origin: P::splat(-half as f64 * step), step, columns, heights }
}

pub fn relief(cache: &Path, files: &Files, tile: TileId, cells: usize) -> Result<Option<Relief>, Error> {
    let heights = Mosaic::read(cache, files, Layer::Terrain, relief_tiles(tile), height)?;
    let mut heights = nodes(tile, cells, |x, y| heights.pixel(tile.z, x, y).filter(|h| h.is_finite()).map(|h| [h]));
    if heights.iter().all(Option::is_none) { return Ok(None); }
    fill(&mut heights, cells + 1);
    let colours = Mosaic::read(cache, files, Layer::Imagery, relief_tiles(tile), |p| [p[0], p[1], p[2]])?;
    let mut rgb = nodes(tile, cells, |x, y| colours.pixel(tile.z, x, y).map(|c| c.map(f32::from)));
    if rgb.iter().all(Option::is_none) { rgb.clear(); }
    fill(&mut rgb, cells + 1);
    Ok(Some(Relief {
        heights: heights.into_iter().flatten().map(|h| h[0]).collect(),
        rgb: rgb.into_iter().flatten().map(|c| c.map(|v| v.round() as u8)).collect(),
    }))
}

/// Means over a cell about each node. The window lies in the global raster,
/// so tiles agree along their common edge.
fn nodes<const N: usize>(tile: TileId, cells: usize, pixel: impl Fn(i64, i64) -> Option<[f32; N]> + Sync) -> Vec<Option<[f32; N]>> {
    let half = (SIDE / cells / 2).max(1) as i64;
    let at = |tile: u32, i: usize| i64::from(tile) * SIDE as i64 + (i * SIDE / cells) as i64;
    (0..(cells + 1) * (cells + 1)).into_par_iter().map(|i| {
        let (x, y) = (at(tile.x, i % (cells + 1)), at(tile.y, i / (cells + 1)));
        let (mut sum, mut n) = ([0.; N], 0.);
        for p in (y - half..y + half).flat_map(|y| (x - half..x + half).map(move |x| (x, y))).filter_map(|(x, y)| pixel(x, y)) {
            sum = std::array::from_fn(|k| sum[k] + p[k]);
            n += 1.;
        }
        (n > 0.).then(|| sum.map(|s| s / n))
    }).collect()
}

/// Spreads known nodes into gaps, a cell at a time.
fn fill<const N: usize>(grid: &mut [Option<[f32; N]>], columns: usize) {
    while grid.iter().any(Option::is_none) && grid.iter().any(Option::is_some) {
        let known = grid.to_vec();
        for (i, slot) in grid.iter_mut().enumerate().filter(|s| s.1.is_none()) {
            let (x, y) = ((i % columns) as i64, (i / columns) as i64);
            let near = [(1, 0), (-1, 0), (0, 1), (0, -1)].into_iter().filter_map(|(dx, dy)| {
                let (x, y) = (x + dx, y + dy);
                (0..columns as i64).contains(&x).then(|| known.get(usize::try_from(y * columns as i64 + x).ok()?).copied().flatten())?
            }).collect::<Vec<_>>();
            if !near.is_empty() { *slot = Some(std::array::from_fn(|k| near.iter().map(|c| c[k]).sum::<f32>() / near.len() as f32)); }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const UNIT: TileId = TileId { z: 14, x: 8580, y: 5737 };

    /// Writes a tile whose height is a plane over the world, metres from the
    /// tile corner of `UNIT`.
    fn write(cache: &Path, files: &mut Files, tile: TileId, gap: bool) {
        let mut pixels = vec![];
        for i in 0..SIDE * SIDE {
            let at = |t: u32, i: usize| (f64::from(t) + (i as f64 + 0.5) / SIDE as f64) / f64::from(1u32 << tile.z) * 16384.;
            let (u, v) = (at(tile.x, i % SIDE) - f64::from(UNIT.x), at(tile.y, i / SIDE) - f64::from(UNIT.y));
            let h = ((1000. + 100. * u + 50. * v + 32768.) * 256.).round() as u32;
            pixels.extend(if gap && i % SIDE < 100 { [0; 3] } else { [(h >> 16) as u8, (h >> 8) as u8, h as u8] });
        }
        let mut webp = vec![];
        image_webp::WebPEncoder::new(&mut webp).encode(&pixels, SIDE as u32, SIDE as u32, image_webp::ColorType::Rgb8).unwrap();
        for layer in [Layer::Terrain, Layer::Imagery] {
            crate::cache::write(&cache.join(layer.path(tile)), &webp).unwrap();
            files.insert(layer.path(tile), Entry { sha256: tile.to_string(), bytes: 0, url: String::new() });
        }
    }

    #[test]
    fn terrain_falls_back_to_coarser_tiles() {
        let temp = crate::cache::tests::Temp::new("dem");
        let mut files = Files::new();
        for t in terrain_tiles(UNIT) {
            // The west only has a coarser level.
            write(&temp.0, &mut files, if t.ancestor(14).x < UNIT.x { t.ancestor(15) } else { t }, false);
        }
        let terrain = terrain(&temp.0, &files, UNIT).unwrap();
        let side = Frame::new(UNIT).side;
        for p in [P::new(0.3, 0.7), P::new(-1350., 1200.), P::new(1300., -1300.), P::new(-side / 2. + 1., 0.)] {
            let expected = 1000. + 100. * (p.x / side + 0.5) + 50. * (0.5 - p.y / side);
            assert!((terrain.at(p).unwrap() - expected).abs() < 0.08, "{p} {:?} {expected}", terrain.at(p));
        }
        assert!(hashes(&files, Layer::Terrain, terrain_tiles(UNIT)).iter().any(|h| h.starts_with("15/")));
    }

    #[test]
    fn neighbours_sample_the_same_places() {
        // As rough as it gets: any other place gives another height.
        let rough = |u: f64, v: f64| ((u * 7919.).sin() * 100. + (v * 6151.).cos() * 100.) as f32;
        let a = sample(UNIT, rough);
        for (dx, dy) in [(1, 0), (0, 1)] {
            let b = sample(TileId { z: UNIT.z, x: UNIT.x + dx, y: UNIT.y + dy }, rough);
            // Rows of tiles differ a little in size, so in columns too.
            let (ha, hb) = (a.columns as i64 / 2, b.columns as i64 / 2);
            let n = SAMPLES as i64;
            let at = |t: &Terrain, h: i64, x: i64, y: i64| t.heights[((y + h) * t.columns as i64 + x + h) as usize];
            for k in -n / 2..=n / 2 {
                for off in [-300, -1, 0, 1, 300] {
                    let (x, y) = if dx > 0 { (n / 2 + off, k) } else { (k, off - n / 2) };
                    assert_eq!(at(&a, ha, x, y), at(&b, hb, x - i64::from(dx) * n, y + i64::from(dy) * n));
                }
            }
        }
    }

    #[test]
    fn relief_agrees_at_edges_and_fills_gaps() {
        let temp = crate::cache::tests::Temp::new("relief");
        let mut files = Files::new();
        let east = TileId { x: UNIT.x + 1, ..UNIT };
        for t in relief_tiles(UNIT).chain(relief_tiles(east)).collect::<BTreeSet<_>>() { write(&temp.0, &mut files, t, t == UNIT); }
        let at = |t| relief(&temp.0, &files, t, 16).unwrap().unwrap();
        let (a, b) = (at(UNIT), at(east));
        assert_eq!((a.heights.len(), a.rgb.len()), (17 * 17, 17 * 17));
        for row in 0..17 {
            assert_eq!(a.heights[row * 17 + 16], b.heights[row * 17]);
            assert_eq!(a.rgb[row * 17 + 16], b.rgb[row * 17]);
        }
        // North-west first.
        assert!((a.heights[16] - 1100.).abs() < 0.05 && (a.heights[16 * 17 + 16] - 1150.).abs() < 0.05);
        assert!(a.heights.iter().all(|h| (990. ..1160.).contains(h)));
        assert!(relief(&temp.0, &files, TileId { x: 100, ..UNIT }, 16).unwrap().is_none());
    }
}
