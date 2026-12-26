//! The ground tiles of the road shader (daylight.ts `landscape`): asphalt,
//! grass and turf, decoded by the browser into linear RGBA8 with mips,
//! sampled with repeat like three.js's flipped image textures (rows are
//! uploaded bottom up). The asphalt loses its cracks and packs its two
//! neighbouring heights into G and B (`packAggregate`) for Full's bump and
//! its lit grain into A. Generated noise
//! tiles stand in until an image arrives, and for good if it fails.
//!
//! Fast rendering's CPU road view also reads the sky photo (2048 × 1024),
//! asphalt and turf (512²) as top-down RGBA ([`CpuMaps`], loaded on first
//! use: 9 MiB of WebAssembly memory, Fast only).
use super::env_gpu::Kit;
#[cfg(target_arch = "wasm32")]
use super::env_sky::HILLS;
use std::cell::RefCell;
use std::rc::Rc;
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::JsValue;

/// A photo of the ground, `asphalt`, `turf` or `grass`. The page fetches it.
#[cfg(target_arch = "wasm32")]
use crate::render::assets::photo;

/// The AP pane has the two it draws built in.
#[cfg(feature = "native")]
fn photo(name: &str) -> Embedded {
    Embedded(match name {
        "asphalt" => include_bytes!("../../../../assets/landscape/asphalt.webp"),
        _ => include_bytes!("../../../../assets/landscape/turf.webp"),
    })
}

#[cfg(feature = "native")]
struct Embedded(&'static [u8]);

#[cfg(feature = "native")]
impl Embedded {
    async fn bytes(self) -> Result<&'static [u8], String> {
        Ok(self.0)
    }
}

/// The three tiles on the GPU. `version` bumps when one is replaced.
pub struct RoadMaps {
    pub asphalt: wgpu::TextureView,
    pub grass: wgpu::TextureView,
    pub turf: wgpu::TextureView,
    /// The asphalt carries packed neighbour heights (Full, decoded).
    pub packed: bool,
    /// The photos are loading or in place.
    photos: bool,
    /// The live look's photographed aggregate, once decoded. The road keeps
    /// the generated one unless the light is recorded.
    photo: Option<wgpu::TextureView>,
    pub version: u32,
    /// Images the browser couldn't decode (Layers lists them).
    pub missing: Vec<&'static str>,
    /// GPU bytes of the three tiles with mips.
    pub bytes: u64,
}

pub type SharedMaps = Rc<RefCell<RoadMaps>>;

/// daylight.ts `groundTile`: 128² grey noise around `mean`, the same
/// generator, so a missing image looks the same in both viewers.
#[cfg(target_arch = "wasm32")]
fn ground_tile(mean: u8) -> Vec<u8> {
    // Alpha: unmodulated, as in `light_grain`.
    let mut pixels = vec![180u8; 128 * 128 * 4];
    let mut seed: u32 = 721;
    for px in pixels.chunks_exact_mut(4) {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        let v = (i32::from(mean) + (seed >> 26) as i32 - 32).clamp(0, 255) as u8;
        px[..3].fill(v);
    }
    pixels
}

/// `packAggregate`: G = mean height of the next two texels along x, B along y
/// (wrapping), rounded like a Uint8ClampedArray store. A = the grain lit from
/// one side, using those neighbours. Unity is 180, so the mip chain converges
/// on unmodulated asphalt. The page waits for this: plain rows of one channel
/// each fit the vector instructions.
fn pack_aggregate(heights: &[u8], width: usize, contrast: f32) -> Vec<u8> {
    // Half to even.
    let half = |a: u8, b: u8| {
        let s = u16::from(a) + u16::from(b);
        ((s + (s >> 1 & 1)) >> 1) as u8
    };
    let count = heights.len() / width;
    let row = |y: usize| &heights[y % count * width..][..width];
    let mut out = vec![0; 4 * width * count];
    let [mut wrapped, mut g, mut b, mut a] = [vec![0u8; width + 2], vec![0; width], vec![0; width], vec![0; width]];
    for (y, out) in out.chunks_exact_mut(4 * width).enumerate() {
        let own = row(y);
        wrapped[..width].copy_from_slice(own);
        wrapped[width..].copy_from_slice(&own[..2]);
        for ((g, p), q) in g.iter_mut().zip(&wrapped[1..]).zip(&wrapped[2..]) { *g = half(*p, *q); }
        for ((b, p), q) in b.iter_mut().zip(row(y + 1)).zip(row(y + 2)) { *b = half(*p, *q); }
        for (((lit, a), b), c) in a.iter_mut().zip(own).zip(&g).zip(&b) {
            let [a, b, c] = [*a, *b, *c].map(f32::from);
            let gain = (contrast * (a - LEVEL) + 0.6 * (0.81 * (b - a) - 0.59 * (c - a))) / 255.;
            let gain = if gain < -0.29 { -0.29 } else { gain };
            let gain = if gain > 0.34 { 0.34 } else { gain };
            *lit = (180. * (1. + gain) + 0.5) as u32 as u8;
        }
        for ((((p, r), g), b), a) in out.as_chunks_mut::<4>().0.iter_mut().zip(own).zip(&g).zip(&b).zip(&a) { *p = [*r, *g, *b, *a]; }
    }
    out
}

#[cfg(target_arch = "wasm32")]
fn flip_rows(bytes: &mut [u8], width: usize, height: usize) {
    let row = width * 4;
    for y in 0..height / 2 {
        let (top, bottom) = bytes.split_at_mut((height - 1 - y) * row);
        top[y * row..(y + 1) * row].swap_with_slice(&mut bottom[..row]);
    }
}

/// A repeating linear tile with a full mip chain from RGBA rows.
fn tile(kit: &Kit, width: u32, height: u32, rgba: &[u8]) -> wgpu::TextureView {
    let size = wgpu::Extent3d { width, height, depth_or_array_layers: 1 };
    let texture = kit.device.create_texture(&wgpu::TextureDescriptor {
        label: Some("road tile"),
        size,
        mip_level_count: size.max_mips(wgpu::TextureDimension::D2),
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST | wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
        texture_binding_view_dimension: None,
    });
    kit.queue.write_texture(
        texture.as_image_copy(),
        rgba,
        wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * width), rows_per_image: None },
        size,
    );
    kit.mips.generate(&kit.device, &kit.queue, &texture);
    texture.create_view(&Default::default())
}

/// Repeats a tile, trilinear.
pub fn sampler(kit: &Kit, anisotropy: u16) -> wgpu::Sampler {
    kit.device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("road tile"),
        address_mode_u: wgpu::AddressMode::Repeat,
        address_mode_v: wgpu::AddressMode::Repeat,
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        mipmap_filter: wgpu::MipmapFilterMode::Linear,
        anisotropy_clamp: kit.anisotropy(anisotropy),
        ..Default::default()
    })
}

fn tile_bytes(w: u32, h: u32) -> u64 {
    u64::from(w) * u64::from(h) * 4 * 4 / 3
}

/// Decodes `bytes` (WebP) and reads it back top-down at `size` (or its own).
#[cfg(target_arch = "wasm32")]
async fn pixels(bytes: Result<Vec<u8>, String>, size: Option<(u32, u32)>) -> Result<(Vec<u8>, u32, u32), String> {
    let array = js_sys::Uint8Array::from(&bytes?[..]);
    let bag = web_sys::BlobPropertyBag::new();
    bag.set_type("image/webp");
    let blob = web_sys::Blob::new_with_u8_array_sequence_and_options(&js_sys::Array::of1(&array), &bag)
        .map_err(|e| format!("{e:?}"))?;
    let image = crate::render::texture::bitmap(&JsValue::from(blob), None).await?;
    let (w, h) = size.unwrap_or((image.width(), image.height()));
    let data = crate::render::texture::rgba8(&image, w, h);
    image.close();
    Ok((data?, w, h))
}

#[cfg(feature = "native")]
async fn pixels(bytes: Result<&[u8], String>, _: Option<(u32, u32)>) -> Result<(Vec<u8>, u32, u32), String> {
    let image = image::load_from_memory_with_format(bytes?, image::ImageFormat::WebP).map_err(|e| e.to_string())?.into_rgba8();
    let (w, h) = image.dimensions();
    Ok((image.into_raw(), w, h))
}

// A small seamless height field replaces the landscape photograph in
// Live. It contains aggregate and mottling only. Repeating cracks in a
// photograph can look like reported markings across the carriageway.
const GRAIN: usize = 512;

fn live_aggregate() -> Vec<u8> {
    let mut rgba = vec![255; GRAIN * GRAIN * 4];
    let mut seed = 721_u32;
    // Each octave tiles exactly. Mipmaps average out the finer grains
    // first as the observation recedes from the camera.
    for (step, amplitude) in [(1, 0.35), (4, 0.16), (32, 0.09)] {
        let edge = GRAIN / step;
        let noise: Vec<_> = (0..edge * edge).map(|_| {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            ((seed >> 24) as f32 - 127.5) * amplitude
        }).collect();
        let at = |x: usize, y: usize| noise[(y % edge) * edge + x % edge];
        for (i, px) in rgba.chunks_exact_mut(4).enumerate() {
            let (x, y) = (i % GRAIN, i / GRAIN);
            let (s, t) = ((x % step) as f32 / step as f32, (y % step) as f32 / step as f32);
            let (u, v) = (x / step, y / step);
            let row = |j| (1. - s) * at(u, j) + s * at(u + 1, j);
            let base = if step == 1 { LEVEL } else { f32::from(px[0]) };
            px[0] = (base + (1. - t) * row(v) + t * row(v + 1)).round() as u8;
        }
    }
    pack_aggregate(&rgba.iter().step_by(4).copied().collect::<Vec<_>>(), GRAIN, 1.06)
}

/// Mean height of the aggregate.
const LEVEL: f32 = 91.;

/// The asphalt photo as a seamless aggregate for recorded light. Its cracks
/// would repeat along the road and read as markings, so sound cells of the
/// same photo cover them. Broad stains are levelled for the same reason.
fn photo_aggregate(rgba: &[u8], width: usize, height: usize) -> Vec<u8> {
    const CELL: usize = 8;
    let (cols, rows) = (width / CELL, height / CELL);
    let red: Vec<f32> = rgba.chunks_exact(4).map(|p| f32::from(p[0])).collect();
    let mut cells = vec![0f32; cols * rows];
    for (y, row) in red.chunks_exact(width).take(rows * CELL).enumerate() {
        for (cell, values) in cells[y / CELL * cols..].iter_mut().zip(row.as_chunks::<CELL>().0) {
            *cell += values.iter().sum::<f32>() / (CELL * CELL) as f32;
        }
    }
    let around = |field: &dyn Fn(usize) -> f32, x: usize, y: usize, r: usize| {
        let side = 2 * r + 1;
        (0..side * side).map(|k| field((y + rows + k / side - r) % rows * cols + (x + cols + k % side - r) % cols)).sum::<f32>()
            / (side * side) as f32
    };
    let broad: Vec<f32> = (0..cols * rows).map(|i| around(&|j| cells[j], i % cols, i / cols, 4)).collect();
    let dark: Vec<f32> = cells.iter().zip(&broad).map(|(c, b)| if b - c > 11. { 1. } else { 0. }).collect();
    let cracked: Vec<bool> = (0..cols * rows).map(|i| around(&|j| dark[j], i % cols, i / cols, 1) > 0.).collect();
    // Interpolated between cell centres, so no cell edge shows. The page waits
    // for all of this: work out where a pixel lies once per column and row.
    let between = |v: usize, n: usize| {
        let p = (v as f32 + 0.5) / CELL as f32 - 0.5 + n as f32;
        (p as usize % n, (p as usize + 1) % n, p.fract())
    };
    let across: Vec<_> = (0..width).map(|x| between(x, cols)).collect();
    let mut level = vec![0f32; width];
    // A sound cell along the row. The fixed stride keeps neighbours together.
    let source = |x: usize, y: usize| {
        (0..cols).map(|k| y * cols + (x + k * 11) % cols).find(|&i| !cracked[i]).unwrap_or(y * cols + x)
    };
    let sources: Vec<usize> = (0..cols * rows).map(|i| source(i % cols, i / cols)).collect();
    let mut heights: Vec<u8> = rgba.iter().step_by(4).copied().collect();
    for (y, out) in heights.chunks_exact_mut(width).take(rows * CELL).enumerate() {
        let (j, below, v) = between(y, rows);
        let [top, bottom] = [j, below].map(|j| &broad[j * cols..][..cols]);
        for (level, &(i, right, u)) in level.iter_mut().zip(&across) {
            *level = (top[i] * (1. - u) + top[right] * u) * (1. - v) + (bottom[i] * (1. - u) + bottom[right] * u) * v;
        }
        let row = &red[y * width..][..width];
        for (cell, &source) in out.as_chunks_mut::<CELL>().0.iter_mut().zip(&sources[y / CELL * cols..][..cols]) {
            let from = source % cols * CELL..(source % cols + 1) * CELL;
            for ((p, red), level) in cell.iter_mut().zip(&row[from.clone()]).zip(&level[from]) {
                let height = LEVEL + (red - level) + 0.5;
                let height = if height < 0. { 0. } else { height };
                *p = if height > 255. { 255. } else { height } as u32 as u8;
            }
        }
    }
    pack_aggregate(&heights, width, 1.)
}

impl RoadMaps {
    pub fn live(kit: &Kit) -> SharedMaps {
        let edge = GRAIN as u32;
        let asphalt = tile(kit, edge, edge, &live_aggregate());
        // The shared pipeline needs valid bindings, even for the two
        // landscape samplers that Live never reads.
        Rc::new(RefCell::new(Self {
            grass: asphalt.clone(),
            turf: asphalt.clone(),
            asphalt,
            packed: true,
            photos: false,
            photo: None,
            version: 1,
            missing: vec![],
            bytes: tile_bytes(edge, edge),
        }))
    }

    /// The photographed ground in the live look: the map's asphalt and lawns
    /// (ground.wgsl) and, under `recorded` light, the road too.
    pub fn use_photos(kit: &Kit, maps: &SharedMaps, recorded: bool) {
        {
            let mut m = maps.borrow_mut();
            if let Some(photo) = m.photo.clone().filter(|p| recorded && *p != m.asphalt) {
                m.asphalt = photo;
                m.version += 1;
            }
            if std::mem::replace(&mut m.photos, true) {
                return;
            }
        }
        let (kit, maps) = (kit.clone(), maps.clone());
        crate::render::spawn_local(async move {
            // Both on their way at once.
            let [asphalt, turf] = ["asphalt", "turf"].map(photo);
            let asphalt = pixels(asphalt.bytes().await, None).await;
            let turf = pixels(turf.bytes().await, None).await;
            let mut m = maps.borrow_mut();
            match asphalt {
                Ok((rgba, w, h)) => {
                    let rgba = photo_aggregate(&rgba, w as usize, h as usize);
                    m.photo = Some(tile(&kit, w, h, &rgba));
                    m.bytes += tile_bytes(w, h);
                }
                Err(_) => m.missing.push("asphalt"),
            }
            match turf {
                Ok((rgba, w, h)) => {
                    m.turf = tile(&kit, w, h, &rgba);
                    m.bytes += tile_bytes(w, h);
                }
                Err(_) => m.missing.push("turf"),
            }
        });
    }

    /// The asphalt beside the recorded road.
    pub fn ground(&self) -> &wgpu::TextureView {
        self.photo.as_ref().unwrap_or(&self.asphalt)
    }

    /// Noise tiles now; the images replace them as they decode.
    #[cfg(target_arch = "wasm32")]
    pub fn load(kit: &Kit, full: bool) -> SharedMaps {
        let noise = |mean| tile(kit, 128, 128, &ground_tile(mean));
        let maps = Rc::new(RefCell::new(RoadMaps {
            asphalt: noise(96),
            grass: noise(88),
            turf: noise(115),
            packed: false,
            photos: true,
            photo: None,
            version: 0,
            missing: vec![],
            bytes: 3 * tile_bytes(128, 128),
        }));
        for name in ["asphalt", "grass", "turf"] {
            let (kit, maps) = (kit.clone(), maps.clone());
            crate::render::spawn_local(async move {
                match pixels(photo(name).bytes().await, None).await {
                    Ok((mut rgba, w, h)) => {
                        let (wu, hu) = (w as usize, h as usize);
                        flip_rows(&mut rgba, wu, hu);
                        if name == "asphalt" {
                            rgba = photo_aggregate(&rgba, wu, hu);
                        }
                        let view = tile(&kit, w, h, &rgba);
                        let mut m = maps.borrow_mut();
                        m.bytes += tile_bytes(w, h) - tile_bytes(128, 128);
                        match name {
                            "asphalt" => {
                                m.asphalt = view;
                                m.packed = full;
                            }
                            "grass" => m.grass = view,
                            _ => m.turf = view,
                        }
                        m.version += 1;
                    }
                    Err(_) => maps.borrow_mut().missing.push(name),
                }
            });
        }
        maps
    }
}

/// Top-down RGBA for Fast rendering's CPU road view (`road_view::Scenery`).
pub struct CpuMaps {
    pub sky: Vec<u8>,
    pub tar: Vec<u8>,
    pub lawn: Vec<u8>,
}

pub type SharedCpuMaps = Rc<RefCell<Option<CpuMaps>>>;

/// The skyGradient fallback of daylight.ts, at the road view's size.
#[cfg(target_arch = "wasm32")]
fn sky_gradient() -> Vec<u8> {
    let stops: [(f64, [f64; 3]); 4] = [
        (0.0, [0x64 as f64, 0x97 as f64, 0xc9 as f64]),
        (0.48, [0xd6 as f64, 0xe5 as f64, 0xef as f64]),
        (0.56, [0x6a as f64, 0x77 as f64, 0x53 as f64]),
        (1.0, [0x43 as f64, 0x44 as f64, 0x49 as f64]),
    ];
    let (w, h) = (2048, 1024);
    let mut out = vec![255u8; w * h * 4];
    for y in 0..h {
        let t = (y as f64 + 0.5) / h as f64;
        let k = stops.windows(2).position(|s| t <= s[1].0).unwrap_or(2);
        let ((a, ca), (b, cb)) = (stops[k], stops[k + 1]);
        let f = ((t - a) / (b - a)).clamp(0.0, 1.0);
        let c: [u8; 3] = std::array::from_fn(|i| (ca[i] + (cb[i] - ca[i]) * f).round() as u8);
        for px in out[y * w * 4..(y + 1) * w * 4].chunks_exact_mut(4) {
            px[..3].copy_from_slice(&c);
        }
    }
    out
}

/// Starts decoding the CPU copies; the slot fills when all three are ready.
#[cfg(target_arch = "wasm32")]
pub fn load_cpu() -> SharedCpuMaps {
    let slot: SharedCpuMaps = Rc::new(RefCell::new(None));
    let out = slot.clone();
    wasm_bindgen_futures::spawn_local(async move {
        let sky = pixels(photo(HILLS).bytes().await, Some((2048, 1024))).await.map_or_else(|_| sky_gradient(), |p| p.0);
        let noise = |mean| {
            // The 128² noise tile repeated to 512².
            let t = ground_tile(mean);
            let mut big = vec![0u8; 512 * 512 * 4];
            for y in 0..512 {
                for x in 0..512 {
                    let (i, j) = ((y * 512 + x) * 4, ((y % 128) * 128 + x % 128) * 4);
                    big[i..i + 4].copy_from_slice(&t[j..j + 4]);
                }
            }
            big
        };
        let tar = pixels(photo("asphalt").bytes().await, Some((512, 512))).await.map_or_else(|_| noise(96), |p| p.0);
        let lawn = pixels(photo("turf").bytes().await, Some((512, 512))).await.map_or_else(|_| noise(115), |p| p.0);
        *out.borrow_mut() = Some(CpuMaps { sky, tar, lawn });
    });
    slot
}

// The native AP view uses the plain road shader, without the landscape
// projection or its sky and ground photographs.
#[cfg(feature = "native")]
pub fn load_cpu() -> SharedCpuMaps {
    Default::default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cracked_photo_becomes_level_aggregate() {
        const N: usize = 256;
        // Speckle over a stain, with a six pixel crack from edge to edge.
        let mut rgba = vec![255u8; N * N * 4];
        for (i, p) in rgba.chunks_exact_mut(4).enumerate() {
            let (x, y) = (i % N, i / N);
            let stain = 8. * (std::f32::consts::TAU * y as f32 / N as f32).sin();
            let speckle = ((x * 7919 + y * 104_729) % 41) as f32 - 20.;
            p[0] = if (60..66).contains(&x) { 12 } else { (84. + stain + speckle) as u8 };
        }
        let rgba = photo_aggregate(&rgba, N, N);
        let mean = |x: std::ops::Range<usize>, y: std::ops::Range<usize>, c: usize| {
            let count = (x.len() * y.len()) as f32;
            y.flat_map(|y| x.clone().map(move |x| (x, y))).map(|(x, y)| f32::from(rgba[4 * (y * N + x) + c])).sum::<f32>() / count
        };
        assert!((mean(60..66, 0..N, 0) - LEVEL).abs() < 4., "{}", mean(60..66, 0..N, 0));
        assert!((mean(0..N, 48..80, 0) - mean(0..N, 176..208, 0)).abs() < 3.);
        // Neutral on average: distant asphalt keeps its colour.
        assert!((mean(0..N, 0..N, 3) - 180.).abs() < 4., "{}", mean(0..N, 0..N, 3));
    }
}
