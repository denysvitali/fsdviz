//! Terrain heights from Mapterhorn: 512² lossless WebP tiles in the
//! Terrarium encoding. Decoded here and not by a canvas, whose pixels some
//! privacy settings alter: one step of red is 256 m.
use super::tile::{mercator, TileId};
use std::sync::mpsc::{channel, Receiver, TryRecvError};

/// The level that resolves a terrace beside the road, 1.7 m a pixel in
/// central Europe. Coarser ones are survey data blurred over the road, or a
/// global surface that includes the roofs. Places without this level stay flat.
pub const ZOOM: u8 = 15;
const SIDE: usize = 512;
/// Heights on land, metres. Anything else is a gap in the source.
const PLAUSIBLE: std::ops::Range<f32> = -430. ..8900.;

/// One tile's heights in metres above the sea, NaN where unknown.
pub struct Heights {
    pub tile: TileId,
    metres: Vec<f32>,
}

impl Heights {
    pub fn decode(tile: TileId, webp: &[u8]) -> Option<Self> {
        Some(Self { tile, metres: metres(webp)? })
    }

    /// Between the four nearest pixels, `u` and `v` in tile coordinates of
    /// [`ZOOM`]. The rim repeats: half a pixel is less than a metre.
    #[cfg(test)]
    fn at(&self, u: f64, v: f64) -> f32 {
        self.between(pixel(u), pixel(v))
    }

    fn between(&self, (x, fx): (usize, f32), (y, fy): (usize, f32)) -> f32 {
        let row = |y: usize| {
            let i = y * SIDE + x;
            self.metres[i] + (self.metres[i + 1] - self.metres[i]) * fx
        };
        row(y) + (row(y + 1) - row(y)) * fy
    }
}

/// The pixel before a tile coordinate and how far on to the next.
fn pixel(t: f64) -> (usize, f32) {
    let t = (t * SIDE as f64 - 0.5).clamp(0., (SIDE - 1) as f64);
    let i = (t as usize).min(SIDE - 2);
    (i, (t - i as f64) as f32)
}

fn metres(webp: &[u8]) -> Option<Vec<f32>> {
    let mut image = image_webp::WebPDecoder::new(std::io::Cursor::new(webp)).ok()?;
    if image.dimensions() != (SIDE as u32, SIDE as u32) || image.is_animated() { return None; }
    let mut pixels = vec![0; image.output_buffer_size()?];
    image.read_image(&mut pixels).ok()?;
    Some(pixels.chunks_exact(pixels.len() / (SIDE * SIDE)).map(|p| {
        let metres = f32::from(p[0]) * 256. + f32::from(p[1]) + f32::from(p[2]) / 256. - 32768.;
        if PLAUSIBLE.contains(&metres) { metres } else { f32::NAN }
    }).collect())
}

/// A tile on its way through one of the page's spare decoders, or a thread of
/// the AP pane: it would take a frame most of its time.
pub struct Decoding {
    pub tile: TileId,
    /// Hung up if the worker is gone or the tile broken.
    metres: Receiver<Vec<f32>>,
}

impl Decoding {
    /// None where the page has no decoder to spare.
    #[cfg(target_arch = "wasm32")]
    pub fn begin(tile: TileId, webp: &[u8]) -> Option<Self> {
        use js_sys::{Function, Promise, Uint8Array};
        use wasm_bindgen::{JsCast, JsValue};
        use wasm_bindgen_futures::{spawn_local, JsFuture};

        let hook = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_TERRAIN__".into()).ok()?.dyn_into::<Function>().ok()?;
        let promise = hook.call2(&JsValue::NULL, &wasm_bindgen::module(), &Uint8Array::from(webp)).ok()?.dyn_into::<Promise>().ok()?;
        let (to, metres) = channel();
        spawn_local(async move {
            let Some(data) = JsFuture::from(promise).await.ok().and_then(|v| v.dyn_into::<Uint8Array>().ok()) else { return };
            if data.length() as usize != 4 * SIDE * SIDE { return; }
            let mut metres = vec![0.; SIDE * SIDE];
            data.copy_to(bytemuck::cast_slice_mut(&mut metres));
            let _ = to.send(metres);
        });
        Some(Self { tile, metres })
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn begin(tile: TileId, webp: &[u8]) -> Option<Self> {
        let (to, received) = channel();
        let webp = webp.to_vec();
        std::thread::Builder::new().name("terrain".into()).spawn(move || metres(&webp).map(|m| to.send(m))).ok()?;
        Some(Self { tile, metres: received })
    }

    /// The heights once they are there, None if they won't come.
    pub fn done(&self) -> Option<Option<Heights>> {
        match self.metres.try_recv() {
            Ok(metres) => Some(Some(Heights { tile: self.tile, metres })),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => Some(None),
        }
    }
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen::prelude::wasm_bindgen(js_name = decodeTerrain)]
pub fn decode_terrain(webp: &[u8]) -> Result<Vec<u8>, wasm_bindgen::JsValue> {
    Ok(bytemuck::cast_slice(&metres(webp).ok_or("Invalid terrain")?).to_vec())
}

/// Heights on a square grid about `anchor` (lat, lon), rows from the south.
pub fn grid(tiles: &[&Heights], anchor: (f64, f64), side: usize, step: f64) -> Vec<f32> {
    // Mercator is straight across a few hundred metres.
    let far = side as f64 * step / 2.;
    let at = |e: f64, n: f64| {
        let (lat, lon) = crate::analysis::route::geographic(anchor, e, n);
        mercator(lat, lon, ZOOM)
    };
    let ((x, y), (east, _), (_, north)) = (at(0., 0.), at(far, 0.), at(0., far));
    let columns: Vec<_> = (0..side).map(|i| {
        let u = x + (east - x) * ((i as f64 + 0.5) * step / far - 1.);
        (u as u32, pixel(u.fract()))
    }).collect();
    let mut out = Vec::with_capacity(side * side);
    for j in 0..side {
        let v = y + (north - y) * ((j as f64 + 0.5) * step / far - 1.);
        let row = pixel(v.fract());
        for run in columns.chunk_by(|a, b| a.0 == b.0) {
            match tiles.iter().find(|t| (run[0].0, v as u32) == (t.tile.x, t.tile.y)) {
                Some(t) => out.extend(run.iter().map(|&(_, column)| t.between(column, row))),
                None => out.resize(out.len() + run.len(), f32::NAN),
            }
        }
    }
    out
}

/// The tiles under that grid, at most four.
pub fn under(anchor: (f64, f64), span: f64) -> Vec<TileId> {
    let mut tiles = vec![];
    for (e, n) in [(-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5), (0.5, 0.5)] {
        let (lat, lon) = crate::analysis::route::geographic(anchor, e * span, n * span);
        let id = TileId::containing(lat, lon, ZOOM);
        if !tiles.contains(&id) { tiles.push(id); }
    }
    tiles
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::analysis::route::geographic;

    /// A tile with `metres` at each pixel (column, row from the north).
    pub fn encoded(metres: impl Fn(usize, usize) -> f32) -> Vec<u8> {
        let mut rgb = Vec::with_capacity(SIDE * SIDE * 3);
        for y in 0..SIDE {
            for x in 0..SIDE {
                let v = ((metres(x, y) + 32768.) * 256.).round() as u32;
                rgb.extend([(v >> 16) as u8, (v >> 8) as u8, v as u8]);
            }
        }
        let mut webp = vec![];
        image_webp::WebPEncoder::new(&mut webp).encode(&rgb, SIDE as u32, SIDE as u32, image_webp::ColorType::Rgb8).unwrap();
        webp
    }

    #[test]
    fn heights_survive_the_encoding_and_line_up_across_a_tile_border() {
        let id = TileId::containing(47.378_f64.to_radians(), 8.54_f64.to_radians(), ZOOM);
        let east = TileId { x: id.x + 1, ..id };
        // A slope to the east, through both tiles.
        let tile = |id: TileId, from: f32| Heights::decode(id, &encoded(|x, _| from + x as f32 * 0.25)).unwrap();
        let (a, b) = (tile(id, 400.), tile(east, 528.));
        assert!((a.at(0.5, 0.5) - 463.875).abs() < 0.01 && Heights::decode(id, b"no").is_none());
        let begun = |webp: &[u8]| {
            let job = Decoding::begin(id, webp).unwrap();
            std::iter::repeat_with(|| job.done()).inspect(|_| std::thread::yield_now()).flatten().next().unwrap()
        };
        assert_eq!(begun(&encoded(|x, _| 400. + x as f32 * 0.25)).unwrap().metres, a.metres);
        assert!(begun(b"no").is_none());
        let corner = id.lat_lon(1., 0.5);
        assert_eq!(under(corner, 384.), [id, east]);
        let grid = grid(&[&a, &b], corner, 256, 1.5);
        let pixel = id.width_m() as f32 / SIDE as f32;
        for (i, j) in [(0, 0), (60, 200), (128, 40), (250, 128)] {
            let east = (i as f32 + 0.5) * 1.5 - 192.;
            let expected = 527.875 + east / pixel * 0.25;
            assert!((grid[j * 256 + i] - expected).abs() < 0.13, "{i} {j}: {} {expected}", grid[j * 256 + i]);
        }
        // Off both tiles nothing is known.
        assert!(super::grid(&[&a], corner, 256, 1.5)[255].is_nan());
        let nodata = Heights::decode(id, &encoded(|_, _| -32768.)).unwrap();
        assert!(super::grid(&[&nodata], geographic(corner, -200., 0.), 256, 1.5).iter().all(|h| h.is_nan()));
    }
}
