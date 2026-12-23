//! Parking scans, Autopark bays and the 360° contour. Geometry comes from
//! `analysis::parking`; strips are instances of one unit quad, voxels of
//! one unit cube, all unlit in their layer colours. Recordings keep JPEGs
//! in the file. Live decodes just the inline surface paint, off-thread.
use super::traffic_mesh::affine;
use crate::analysis::parking::{bay_outline, contour, CONTOUR_HEIGHTS};
use crate::log::model::Bay;
use glam::{Mat4, Vec3};

#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub(super) mod paving;

/// Contour bands (outer edge low, inner edge high) as unit-quad transforms.
pub fn contour_strips(ring: &[i16]) -> Vec<Mat4> {
    let (lo, hi) = (CONTOUR_HEIGHTS[0] as f32, CONTOUR_HEIGHTS[1] as f32);
    contour(ring)
        .iter()
        .map(|[a, a_in, b, _]| {
            let p = |q: [f64; 2], y: f32| Vec3::new(q[0] as f32, y, q[1] as f32);
            let origin = p(*a, lo);
            affine(origin, p(*b, lo) - origin, p(*a_in, hi) - origin)
        })
        .collect()
}

/// Bay outlines: four 9 cm bands each, 10.4 cm up.
pub fn bay_strips(bays: &[Bay]) -> Vec<Mat4> {
    let mut out = vec![];
    for bay in bays {
        for [a, a_in, b, _] in bay_outline(bay) {
            let p = |q: [f64; 2]| Vec3::new(q[0] as f32, 0.104, q[1] as f32);
            out.push(affine(p(a), p(b) - p(a), p(a_in) - p(a)));
        }
    }
    out
}

/// 0.75 m cells of broad paint in the visible scan. Check for duplicate
/// symbols without retaining an image or reading back the GPU.
#[derive(Default, Clone, Copy)]
pub struct PaintCells {
    ink: [u32; 32],
    // In the same grid, areas where the observed paint replaces fitted strokes.
    stencil: [u32; 32],
    // Widest row of recognised zebra bars, in scan pixels.
    zebra: [u16; 3],
}

impl PaintCells {
    pub fn from_mask(rgba: &[u8]) -> Self {
        let mut cells = Self::default();
        let [width, height] = crate::analysis::parking::SURFACE;
        if rgba.len() != width * height * 4 { return cells; }
        // A thin parking stripe can run next to an arrow. Look for
        // strokes spanning 7 pixels (26 cm) in both directions, as at
        // an arrowhead. Sample every other pixel of the alpha mask.
        for y in (3..height - 3).step_by(2) {
            let row = &mut cells.ink[y / 20];
            let (mut left, mut right) = (width, 0);
            for x in (3..width - 3).step_by(2) {
                let i = y * width + x;
                if rgba[i * 4 + 3] > 96 && crate::analysis::parking::broad_ink(rgba, i, 96) {
                    *row |= 1 << (x / 20);
                    if rgba[i * 4 + 2] == 0 {
                        cells.stencil[y / 20] |= 1 << (x / 20);
                        left = left.min(x);
                        right = right.max(x);
                    }
                }
            }
            let [a, b, _] = cells.zebra;
            if right.saturating_sub(left) > usize::from(b - a).max(80) {
                cells.zebra = [left as u16, right as u16, y as u16];
            }
        }
        // Close single-cell gaps between the bars. Keep clear space at
        // the ends of the crossing and a traffic island in the middle.
        let bars = cells.stencil;
        for (i, row) in cells.stencil.iter_mut().enumerate() {
            *row |= (bars[i] << 1) & (bars[i] >> 1);
            if i > 0 && i + 1 < bars.len() { *row |= bars[i - 1] & bars[i + 1]; }
        }
        cells
    }

    fn crossing(&self, [c, s, x, z]: [f32; 4]) -> Option<[glam::Vec2; 2]> {
        let [left, right, y] = self.zebra;
        if right == 0 || c * c + s * s < 0.5 { return None; }
        let [w, h] = crate::analysis::parking::SURFACE;
        Some([left, right].map(|u| {
            let a = (f32::from(u) - (w - 1) as f32 * 0.5) * 0.0375;
            let b = (f32::from(y) - (h - 1) as f32 * 0.5) * 0.0375;
            glam::Vec2::new(x + a * c + b * s, z + b * c - a * s)
        }))
    }

    pub fn near(&self, [c, s, x, z]: [f32; 4], point: [f64; 3]) -> bool {
        if c * c + s * s < 0.5 { return false; }
        let (dx, dz) = (point[0] as f32 - x, point[2] as f32 - z);
        let [w, h] = crate::analysis::parking::SURFACE;
        // Inverse of the plane transform, also used by fs_paint.
        let u = (dx * c - dz * s) / 0.75 + w as f32 / 40.;
        let v = (dz * c + dx * s) / 0.75 + h as f32 / 40.;
        // Objects can place the centre over a metre from the paint,
        // even just outside the scan. Clip the search, not the centre.
        let span = |v: f32, limit: usize| {
            let cell = v.floor();
            ((cell - 2.) as usize).min(limit)..((cell + 3.) as usize).min(limit)
        };
        let columns = span(u, w.div_ceil(20));
        self.ink[span(v, h.div_ceil(20))].iter()
            .any(|row| columns.clone().any(|i| row & (1 << i) != 0))
    }
}

#[test]
fn the_registered_crossing_follows_the_scan_plane() {
    let [w, h] = crate::analysis::parking::SURFACE;
    let mut mask = vec![0; w * h * 4];
    for y in 180..260 {
        for x in [160, 188, 216, 244, 272, 300, 328] {
            for u in x..x + 14 { mask[(y * w + u) * 4] = 230; }
        }
    }
    let cells = PaintCells::from_mask(&crate::analysis::parking::paint_mask(mask));
    assert_eq!(cells.stencil[11], 0b1_1111_1111 << 8);
    assert_eq!(cells.stencil[8] | cells.stencil[13], 0);
    assert!(cells.crossing([0.; 4]).is_none());
    let [a, b] = cells.crossing([1., 0., 0., 0.]).unwrap();
    assert!(a.x < -3. && b.x > 3.);
    let [c, d] = cells.crossing([0., 1., 2., 1.]).unwrap();
    assert!((c.x - 2. - a.y).abs() < 1e-4 && (d.y - 1. + b.x).abs() < 1e-4);
}

#[test]
fn only_visible_aligned_paint_displaces_an_arrow() {
    let [w, h] = crate::analysis::parking::SURFACE;
    let mut mask = vec![0; w * h * 4];
    // Thin line next to the report, arrowhead farther across the lane.
    for j in 0..h {
        for i in 0..5 { mask[4 * (w / 2 + i + j * w) + 3] = 235; }
    }
    let index = (h / 2) * w + w / 2 + 80;
    for j in 0..14 {
        for i in 0..14 {
            mask[4 * (index + i + j * w) + 3] = 220;
            mask[4 * (w / 2 + i + j * w) + 3] = 220;
        }
    }
    let cells = PaintCells::from_mask(&mask);
    assert!(cells.near([1., 0., 0., 0.], [3., 0., 0.]));
    assert!(cells.near([1., 0., 0., 0.], [1.6, 0., 0.]));
    assert!(!cells.near([1., 0., 0., 0.], [0., 0., 0.]));
    assert!(cells.near([0., 1., 1., 0.], [1., 0., -3.]));
    assert!(!cells.near([0.; 4], [3., 0., 0.]));
    // Only the lower part of the arrow is visible across the scan edge.
    assert!(cells.near([1., 0., 0., 0.], [0., 0., -12.8]));
    assert!(!cells.near([1., 0., 0., 0.], [0., 0., -14.]));
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::{Parking, ParkingPaint};

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::parking::{fitted_mask, surface_center, Bars, Triangle, BAY_COLOR, CONTOUR_COLOR, SURFACE};
    #[cfg(target_arch = "wasm32")]
    use crate::{analysis::parking::{voxel_color, voxels, MAX_VOXELS}, render::frame::RecordFile};
    use crate::analysis::pose::{crosses_pose_gap, interpolate, relative, with_poses, PoseSample, Poses};
    use crate::analysis::route::route_index;
    use crate::log::model::{Blob, Log, Parking as Keyframe};
    #[cfg(target_arch = "wasm32")]
    use crate::log::model::Tile;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::glb::Part;
    use crate::render::layers::traffic_mesh::{set_instances, unit_box, unit_quad, unlit};
    use crate::render::material::{Alpha, Lamp, MaterialParams};
    use crate::render::model::GpuModel;
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::texture;
    use crate::render::uniforms::Instance;
    use std::cell::RefCell;
    use std::rc::Rc;
    #[cfg(target_arch = "wasm32")]
    use wasm_bindgen::JsCast;
    #[cfg(target_arch = "wasm32")]
    use wasm_bindgen_futures::JsFuture;

    // Blob offsets are local to one history window. Use the recording
    // clock and keyframe ID to find a decoded scan in the overlap.
    #[derive(Clone, Copy, PartialEq)]
    struct ScanKey {
        time: f64,
        id: u32,
    }

    const PAINT_LIFE: f64 = 0.5;
    const CROSSING_LIFE: f64 = 2.;

    impl ScanKey {
        fn at(log: &Log, now: f64, volume: bool) -> Option<(Self, &Keyframe)> {
            // Only the height slices need time to join the surface packet.
            let i = log.parking.index_at(if volume { now - 0.1 } else { now })?;
            let time = log.parking.time(i);
            let frame = log.parking.value(i);
            (now - time < PAINT_LIFE).then_some((Self { time, id: frame.id }, frame))
        }

        fn frame(self, log: &Log) -> Option<&Keyframe> {
            let i = log.parking.index_at(self.time)?;
            let frame = log.parking.value(i);
            (log.parking.time(i) == self.time && frame.id == self.id).then_some(frame)
        }

        fn matches(self, log: &Log, current: &Keyframe, volume: bool) -> bool {
            self.frame(log).is_some_and(|old| {
                old.surface.jpeg == current.surface.jpeg && (!volume || old.dense == current.dense)
            })
        }

        // A decoded surface stays fixed to the road between observations,
        // including while a new JPEG is pending and when scans stop as
        // speed increases. Always start from this image's registration.
        fn registered_paint<'a>(self, log: &'a Log, now: f64, poses: Poses, pose: Option<&PoseSample>, life: f64) -> Option<(&'a Keyframe, Mat4)> {
            if !(0.0..life).contains(&(now - self.time)) {
                return None;
            }
            let previous = self.frame(log)?;
            let origin = with_poses!(poses, p => {
                if crosses_pose_gap(p, route_index(p, self.time), route_index(p, now)) {
                    return None;
                }
                interpolate(p, self.time)
            });
            // With no motion sample, limit registration to one nominal
            // surface interval instead of dragging a stale mask along.
            if (origin.is_none() || pose.is_none()) && now - self.time > 0.1 {
                return None;
            }
            if now - self.time >= PAINT_LIFE
                && (!matches!(poses, Poses::Local(_)) || now - pose?.time > 0.1 || self.time - origin?.time > 0.1) {
                return None;
            }
            let transform = relative(origin.as_ref(), pose);
            let shift = Mat4::from_translation(Vec3::new(transform.dx as f32, 0., transform.dz as f32));
            Some((previous, shift * Mat4::from_rotation_y(transform.s.atan2(transform.c) as f32)))
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::analysis::route::LocalPose;
        use crate::log::model::{Tile, Transform};

        fn frame(id: u32, start: u32) -> Keyframe {
            let jpeg = Blob::Memory { chunk: 0, start, len: 10 };
            let surface = Tile { jpeg, x: 0., y: 0., z: 0., layers: 1, dense: false };
            Keyframe { id, surface, pose: Transform::default(), dense: [None; crate::log::DENSE_TILES] }
        }

        #[test]
        fn pending_scan_keeps_the_registered_paint_through_a_history_swap() {
            let mut log = Log::default();
            log.parking.push(1., frame(11, 20));
            let (shown, _) = ScanKey::at(&log, 1., false).unwrap();
            assert!(ScanKey::at(&log, 1., true).is_none());

            let mut next = Log::default();
            // The old JPEG now lives at another offset. The next packet
            // reuses the old offset for different paint.
            next.parking.push(1., frame(11, 0));
            next.parking.push(1.05, frame(12, 20));
            let (new, pending) = ScanKey::at(&next, 1.06, false).unwrap();
            assert!(!shown.matches(&next, pending, false));
            assert!(new.matches(&next, pending, false));
            let mut poses = [1., 1.06].map(|time| LocalPose {
                time, frame: 1, east: (time - 1.) * 10., north: 0., ox: 0., oy: 0.,
                heading: 0., meters: 0., gap: false,
            });
            let now = PoseSample::of(&poses[1]);
            let (previous, placement) = shown.registered_paint(&next, 1.06, Poses::Local(&poses), Some(&now), PAINT_LIFE).unwrap();
            assert_eq!(previous.id, 11);
            assert!((placement.w_axis.z - 0.6).abs() < 0.0001);
            poses[1].gap = true;
            assert!(shown.registered_paint(&next, 1.06, Poses::Local(&poses), Some(&now), PAINT_LIFE).is_none());
            assert!(shown.registered_paint(&next, 0.99, Poses::Local(&[]), None, PAINT_LIFE).is_none());
            assert!(shown.registered_paint(&next, 1.5, Poses::Local(&poses), Some(&now), PAINT_LIFE).is_none());
            assert!(shown.registered_paint(&Log::default(), 1.01, Poses::Local(&[]), None, PAINT_LIFE).is_none());
        }

        #[test]
        fn last_scan_stays_on_the_road_as_the_car_pulls_away() {
            let mut log = Log::default();
            log.parking.push(1., frame(12, 20));
            let poses = [1., 1.2, 1.4].map(|time| LocalPose {
                time, frame: 1, east: (time - 1.) * 5., north: 0., ox: 0., oy: 0.,
                heading: 0., meters: 0., gap: false,
            });
            for p in &poses {
                let (key, _) = ScanKey::at(&log, p.time, false).unwrap();
                let now = PoseSample::of(p);
                let (_, placement) = key.registered_paint(&log, p.time, Poses::Local(&poses), Some(&now), PAINT_LIFE).unwrap();
                assert!((f64::from(placement.w_axis.z) - p.east).abs() < 0.0001);
            }
            let (key, _) = ScanKey::at(&log, 1.4, false).unwrap();
            assert!(key.registered_paint(&log, 1.4, Poses::Local(&[]), None, PAINT_LIFE).is_none());
            assert!(ScanKey::at(&log, 1.5, false).is_none());
        }

        #[test]
        fn crossing_survives_a_speed_cutoff_only_with_continuous_motion() {
            let mut log = Log::default();
            log.parking.push(1., frame(12, 20));
            let (key, _) = ScanKey::at(&log, 1., false).unwrap();
            let mut poses = [1., 1.3, 1.6, 1.9, 2.2].map(|time| LocalPose {
                time, frame: 1, east: (time - 1.) * 5., north: 0., ox: 0., oy: 0.,
                heading: 0., meters: 0., gap: false,
            });
            let now = PoseSample::of(&poses[4]);
            let paint = |poses: &[LocalPose], time| key.registered_paint(&log, time, Poses::Local(poses), Some(&now), CROSSING_LIFE);
            let (_, placement) = paint(&poses, 2.2).unwrap();
            assert!((placement.w_axis.z - 6.).abs() < 1e-4);
            assert!(paint(&poses, 2.5).is_none());
            assert!(paint(&poses, 3.).is_none());
            poses[2].gap = true;
            assert!(paint(&poses, 2.2).is_none());
        }

        #[test]
        fn repeated_surface_can_supply_paint_but_not_another_scans_voxels() {
            let mut log = Log::default();
            log.parking.push(0., frame(0, 0));
            let (shown, _) = ScanKey::at(&log, 0., false).unwrap();
            let mut other = frame(1, 0);
            other.dense[0] = Some(Tile { dense: true, ..frame(1, 10).surface });
            log.parking.push(0.1, other);
            let (_, current) = ScanKey::at(&log, 0.21, true).unwrap();
            assert!(shown.matches(&log, current, false));
            assert!(!shown.matches(&log, current, true));
            assert!(ScanKey::at(&log, 0.61, false).is_none());
        }
    }

    type Paint = (Vec<u8>, Option<Bars>);

    /// Decoded scan of one keyframe.
    struct Scan {
        key: ScanKey,
        /// RGBA of the surface mask and the strongest fitted crossing.
        mask: Option<Paint>,
        /// Voxel centres (keyframe frame) and linear colours.
        voxels: Vec<(Vec3, [f32; 3])>,
    }

    #[cfg(target_arch = "wasm32")]
    async fn bytes(file: &RecordFile, blob: Blob, inline: Option<Vec<u8>>) -> Result<Vec<u8>, String> {
        if let Some(b) = inline {
            return Ok(b);
        }
        let (offset, size) = blob.record().ok_or("Blob is neither in memory nor in the file")?;
        let record = file.read(offset, size).await?;
        crate::log::decode::extract(blob, &record)
    }

    #[cfg(target_arch = "wasm32")]
    async fn offscreen(jpeg: &[u8], width: u32, height: u32) -> Option<Vec<u8>> {
        let hook = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_TILE__".into()).ok()?;
        let task = hook.dyn_ref::<js_sys::Function>()?.call3(
            &wasm_bindgen::JsValue::NULL, &js_sys::Uint8Array::from(jpeg), &width.into(), &height.into(),
        ).ok()?;
        let bytes = JsFuture::from(task.dyn_into::<js_sys::Promise>().ok()?).await.ok()?.dyn_into::<js_sys::Uint8Array>().ok()?;
        (bytes.length() == width * height * 4).then(|| bytes.to_vec())
    }

    /// Read pixels on a dedicated worker with a reusable canvas when supported.
    #[cfg(target_arch = "wasm32")]
    async fn pixels(jpeg: &[u8], width: u32, height: u32) -> Result<Vec<u8>, String> {
        if let Some(rgba) = offscreen(jpeg, width, height).await {
            return Ok(rgba);
        }
        let err = |e: wasm_bindgen::JsValue| format!("{e:?}");
        let array = js_sys::Array::of1(&js_sys::Uint8Array::from(jpeg));
        let options = web_sys::BlobPropertyBag::new();
        options.set_type("image/jpeg");
        let blob = web_sys::Blob::new_with_u8_array_sequence_and_options(&array, &options).map_err(err)?;
        let window = web_sys::window().ok_or("no window")?;
        let bitmap: web_sys::ImageBitmap = JsFuture::from(window.create_image_bitmap_with_blob(&blob).map_err(err)?).await.map_err(err)?.unchecked_into();
        if bitmap.width() != width || bitmap.height() != height {
            bitmap.close();
            return Err("Unexpected parking tile size".into());
        }
        let data = crate::render::texture::rgba8(&bitmap, width, height);
        bitmap.close();
        data
    }

    /// Surface mask, then (when wanted) every dense slice above 10 cm.
    #[cfg(target_arch = "wasm32")]
    async fn scan(file: RecordFile, key: ScanKey, tile: Tile, surface: Option<Vec<u8>>, dense: Vec<(Tile, Option<Vec<u8>>)>) -> Scan {
        let warn = |e: String| web_sys::console::warn_1(&e.into());
        let mut out = Scan { key, mask: None, voxels: vec![] };
        if let Ok(jpeg) = bytes(&file, tile.jpeg, surface).await.map_err(warn) {
            if let Ok(rgba) = pixels(&jpeg, SURFACE[0] as u32, SURFACE[1] as u32).await.map_err(warn) {
                out.mask = Some(fitted_mask(rgba));
            }
        }
        for (tile, inline) in dense {
            let Ok(jpeg) = bytes(&file, tile.jpeg, inline).await.map_err(warn) else { continue };
            let height = 311 * u32::from(tile.layers);
            let Ok(rgba) = pixels(&jpeg, 255, height).await.map_err(warn) else { continue };
            voxels(&tile, &rgba, |x, y, z| {
                if out.voxels.len() < MAX_VOXELS {
                    out.voxels.push((Vec3::new(-y as f32, z as f32, -x as f32), voxel_color(z)));
                }
            });
        }
        out
    }

    #[cfg(feature = "native")]
    mod native {
        use super::*;
        use image::{codecs::jpeg::JpegDecoder, DynamicImage, ImageDecoder};
        use std::sync::mpsc::{sync_channel, Receiver, SyncSender};

        fn decode(jpeg: &[u8]) -> Option<Paint> {
            let image = JpegDecoder::new(std::io::Cursor::new(jpeg)).ok()?;
            // Match the checked scan metadata before allocating pixels.
            if image.dimensions() != (SURFACE[0] as u32, SURFACE[1] as u32) {
                return None;
            }
            let rgba = DynamicImage::from_decoder(image).ok()?.into_rgba8();
            Some(fitted_mask(rgba.into_raw()))
        }

        // Lazily start one JPEG worker. The pane only requests a scan
        // when the previous one has completed, so a busy GPU never queues
        // a backlog. The worker owns its JPEG across history changes.
        pub(super) struct Worker {
            pub submit: SyncSender<(ScanKey, Vec<u8>)>,
            pub ready: Receiver<Scan>,
        }

        impl Worker {
            pub fn new() -> Self {
                let (submit, jobs) = sync_channel::<(ScanKey, Vec<u8>)>(1);
                let (send, ready) = sync_channel(1);
                std::thread::spawn(move || {
                    while let Ok((key, jpeg)) = jobs.recv() {
                        let scan = Scan { key, mask: decode(&jpeg), voxels: vec![] };
                        if send.send(scan).is_err() {
                            break;
                        }
                    }
                });
                Self { submit, ready }
            }
        }

        #[test]
        fn worker_rejects_wrong_sizes_and_recovers_after_bad_jpeg() {
            use image::codecs::jpeg::JpegEncoder;
            use std::time::Duration;
            let jpeg = |width, height| {
                let mut bytes = vec![];
                JpegEncoder::new(&mut bytes)
                    .encode(&vec![255; (width * height) as usize], width, height, image::ExtendedColorType::L8)
                    .unwrap();
                bytes
            };
            let worker = Worker::new();
            let scan = |bytes: Vec<u8>| {
                let key = ScanKey { time: 1., id: 42 };
                assert!(worker.submit.try_send((key, bytes)).is_ok());
                let result = worker.ready.recv_timeout(Duration::from_secs(5)).unwrap();
                assert!(result.key == key && result.voxels.is_empty());
                result.mask
            };
            assert!(scan(vec![0xff, 0xd8, 0xff]).is_none());
            assert!(scan(jpeg(8, 8)).is_none());
            let (mask, _) = scan(jpeg(510, 622)).unwrap();
            assert_eq!(mask.len(), 510 * 622 * 4);
            assert!(mask.chunks_exact(4).all(|p| p == [255, 255, 255, 235]));
        }
    }

    /// The surface paint plane, 3.75 cm cells, rows from the far forward bound.
    fn surface_model(r: &mut Renderer) -> (ModelId, wgpu::Texture) {
        let (w, h) = (SURFACE[0] as f32 * 0.0375, SURFACE[1] as f32 * 0.0375);
        let positions = [[-w / 2.0, 0.0, -h / 2.0], [w / 2.0, 0.0, -h / 2.0], [-w / 2.0, 0.0, h / 2.0], [w / 2.0, 0.0, h / 2.0]];
        let part = Part::from_arrays(&positions, &[[0.0, 1.0, 0.0]; 4], &[[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]], &[0, 2, 1, 1, 2, 3]);
        let texture = texture::pixel_texture(&r.gpu.device, SURFACE[0] as u32, SURFACE[1] as u32, wgpu::TextureFormat::Rgba8UnormSrgb);
        let view = texture.create_view(&Default::default());
        let params = MaterialParams {
            lamp: Lamp { surface: Lamp::SURFACE_PAINT, ..Lamp::default() },
            paint: true, alpha: Alpha::Blend, base_texture: Some(0), order: 2, ..unlit(true)
        };
        let model = GpuModel::from_parts(&r.uploader(), &[(part, params)], Some(&view));
        (r.add_model(model), texture)
    }

    struct Models {
        strips: ModelId,
        cubes: ModelId,
        surface: Option<(ModelId, wgpu::Texture)>,
    }

    /// Remove only paint that follows a drawn stripe. Work in the scan's
    /// pixels, preserving transverse bars and symbols even inside the tile.
    fn merge(mask: &mut [u8], original: &[u8], stencil: &[u32; 32], [a, b]: [[f32; 2]; 2]) {
        use glam::Vec2;
        let [w, h] = SURFACE;
        let (a, b) = (Vec2::from(a), Vec2::from(b));
        let dir = (b - a).normalize_or_zero();
        if dir == Vec2::ZERO { return; }
        let size = Vec2::new(w as f32, h as f32);
        let at = |p: Vec2| ((p.y as usize) * w + p.x as usize) * 4 + 3;
        let ink = |p: Vec2| p.min_element() >= 0. && p.cmplt(size).all() && original[at(p)] > 60;
        // 30 cm across the fitted centre. Test along the line so we
        // don't cut holes in a perpendicular stripe.
        let lo = (a.min(b) - 8.).max(Vec2::ZERO).to_array().map(|v| v as usize);
        let hi = (a.max(b) + 9.).min(size).to_array().map(|v| v as usize);
        for y in lo[1]..hi[1] {
            for x in lo[0]..hi[0] {
                let p = Vec2::new(x as f32, y as f32);
                let k = at(p);
                if mask[k] == 0 || original[k - 1] == 0 || stencil[y / 20] & (1 << (x / 20)) != 0 { continue; }
                let d = p - a;
                let u = d.dot(dir);
                if u < -1. || u > (b - a).length() + 1. || d.perp_dot(dir).abs() > 8. { continue; }
                let side = dir.perp() * 10.;
                if ink(p - side) || ink(p + side) { continue; }
                if ink(p - dir * 8.) || ink(p + dir * 8.) { mask[k] = 0; }
            }
        }
    }

    #[test]
    fn parking_mask_keeps_stop_bars_and_unmatched_stripes() {
        let [w, h] = SURFACE;
        let mut image = [255, 255, 255, 0].repeat(w * h);
        for y in 100..400 {
            for x in 70..200 {
                if (100..109).contains(&x) || (150..159).contains(&x) || (210..223).contains(&y) {
                    image[4 * (y * w + x) + 3] = 230;
                }
            }
        }
        // A measured crossing runs parallel to part of the fit.
        image[4 * (300 * w + 104) + 2] = 0;
        let mut out = image.clone();
        let mut stencil = [0; 32];
        stencil[13] = 1 << 5;
        merge(&mut out, &image, &stencil, [[104., 50.], [104., 450.]]);
        let alpha = |x: usize, y: usize| out[4 * (y * w + x) + 3];
        assert_eq!(alpha(104, 170), 0);
        assert_eq!(alpha(154, 170), 230);
        assert_eq!(alpha(104, 215), 230);
        assert_eq!(alpha(104, 300), 230);
        assert_eq!(alpha(104, 264), 230);
    }

    /// Soften coarse mask pixels that spill past both kerbs. With no
    /// registered map, or during a parking manoeuvre, retain the scan.
    fn edge_fade(mask: &mut [u8], plane: Mat4, beyond: impl Fn([f32; 2]) -> Option<f32>) {
        let [w, h] = SURFACE;
        for (i, pixel) in mask.chunks_exact_mut(4).enumerate() {
            if pixel[3] == 0 { continue; }
            let x = (i % w) as f32 - (w - 1) as f32 * 0.5;
            let z = (i / w) as f32 - (h - 1) as f32 * 0.5;
            let p = plane.transform_point3(Vec3::new(x, 0., z) * 0.0375);
            if let Some(d) = beyond([p.x, p.z]) {
                pixel[3] = (f32::from(pixel[3]) * (0.7 - d * 2.).clamp(0., 1.)) as u8;
            }
        }
    }

    #[test]
    fn stop_bar_ends_at_the_kerb_when_both_roads_agree() {
        let [w, h] = SURFACE;
        let mut mask = vec![0; w * h * 4];
        let at = |x: usize| 4 * (w * (h / 2) + x) + 3;
        for x in 0..w { mask[at(x)] = 255; }
        edge_fade(&mut mask, Mat4::IDENTITY, |[x, _]| Some(x.abs() - 3.));
        assert_eq!((mask[at(100)], mask[at(255)], mask[at(400)]), (0, 255, 0));
    }

    /// Road knows the fitted geometry when it submits the paint plane.
    #[derive(Default)]
    pub struct ParkingPaint {
        model: Option<ModelId>,
        plane: Option<Instance>,
        coverage: [f32; 4],
        cells: PaintCells,
        texture: Option<wgpu::Texture>,
        original: Vec<u8>,
        paving: Option<Rc<[u8]>>,
        strokes: Option<(u64, paving::Placement)>,
        merged: Vec<u8>,
        uploaded: Option<Option<(u64, u64)>>,
    }

    impl ParkingPaint {
        /// The live surface decal takes precedence over traced strokes.
        /// The cached field is in the same coordinates as the paint, so
        /// registration and fade can change without another upload.
        pub fn pavement(&mut self) -> Option<paving::Placement> {
            if let Some((_, p)) = &self.strokes {
                return Some(paving::Placement { rows: p.rows, field: p.field.clone() });
            }
            let p = self.plane.as_ref()?;
            if self.coverage == [0.; 4] || p.lamps[2] == 0 || p.lamps[1] == 0 { return None; }
            let rows = paving::rows(self.coverage, f32::from(p.lamps[1]) / 255.);
            let mask = self.paving.get_or_insert_with(|| paving::distance(&self.original).into());
            Some(paving::Placement { rows, field: mask.clone() })
        }

        /// The same plane and opacity as the visible surface decal. A
        /// missing, expired or raw scan must never cut a fitted stripe.
        pub fn stripe_mask(&self, blend: bool) -> ([f32; 4], [u32; 32], f32) {
            let Some(p) = self.plane.filter(|p| blend && p.lamps[2] != 0 && p.lamps[1] != 0) else {
                return Default::default();
            };
            if self.coverage == [0.; 4] || self.cells.stencil == [0; 32] { return Default::default(); }
            (self.coverage, self.cells.stencil, f32::from(p.lamps[1]) / 255.)
        }

        pub fn crossing(&self) -> Option<[glam::Vec2; 2]> {
            self.cells.crossing(self.coverage)
        }

        pub fn marked(&self, at: [f64; 3]) -> bool {
            self.cells.near(self.coverage, at)
        }

        pub fn apply(&mut self, r: &mut Renderer, f: &Frame, asphalt: bool, blend: bool, slot: &crate::render::layers::paint::PaintSlot) {
            if self.coverage == [0.; 4] && f.live_edge && blend && !f.layers.raw_raster()
                && f.layers.render_mode().uses_map() && slot.measured() {
                let rows = paving::rows(slot.uniform_value.place, 1.);
                match &mut self.strokes {
                    Some((key, p)) if *key == slot.revision => p.rows = rows,
                    _ => {
                        let field = paving::strokes(&slot.lines).into();
                        self.strokes = Some((slot.revision, paving::Placement { rows, field }));
                    }
                }
            } else {
                self.strokes = None;
            }
            let Some(id) = self.model else { return };
            let plane = self.plane.map(|mut p| {
                let key = (blend && slot.visible && !slot.lines.is_empty()).then_some((slot.revision, r.street_map.revision));
                if self.uploaded != Some(key) {
                    let texture = self.texture.as_ref().expect("a decoded plane has a texture");
                    let pixels = if key.is_some() {
                        self.merged.clone_from(&self.original);
                        let [c, s, x, z] = slot.uniform_value.place;
                        let local = Mat4::from_cols_array_2d(&p.model).inverse();
                        for line in &slot.lines {
                            let ends = line.map(|[u, v]| {
                                let q = local.transform_point3(Vec3::new(u*c + v*s + x, 0., v*c - u*s + z));
                                [q.x / 0.0375 + (SURFACE[0] - 1) as f32 * 0.5, q.z / 0.0375 + (SURFACE[1] - 1) as f32 * 0.5]
                            });
                            merge(&mut self.merged, &self.original, &self.cells.stencil, ends);
                        }
                        if let Some((pixels, placement)) = r.pavement.as_ref().and_then(|p| p.laid()) {
                            if let Some(geo) = r.scenery.geo(&f.log.route, f.poses, f.pose.as_ref(), f.time) {
                                let rows = r.street_map.placement(&geo);
                                edge_fade(&mut self.merged, Mat4::from_cols_array_2d(&p.model), |q| {
                                    let measured = crate::render::layers::street_map::seen::beyond(pixels, placement, q)?;
                                    Some(measured.min(r.street_map.beyond_kerb(rows, q)?))
                                });
                            }
                        }
                        &self.merged
                    } else { &self.original };
                    texture::write_pixels(&r.gpu.queue, texture, pixels);
                    self.uploaded = Some(key);
                    r.request_redraw();
                }
                p.lamps[0] = if blend { 255 } else { 0 };
                if asphalt { p } else { p.with_tint(crate::render::layers::paint::GRAPHITE) }
            });
            set_instances(r, id, plane.as_slice());
        }
    }

    fn keyframe(frame: &Keyframe) -> Mat4 {
        Mat4::from_translation(Vec3::new(-frame.pose.y as f32, 0., -frame.pose.x as f32))
            * Mat4::from_rotation_y(frame.pose.angle as f32)
    }

    fn surface(frame: &Keyframe) -> Mat4 {
        let [x, y, z] = surface_center(&frame.surface);
        Mat4::from_translation(Vec3::new(x as f32, y as f32, z as f32))
    }

    /// Transform from one surface image to a newer one. Use both the
    /// packet's local frame and its keyframe offset inside the scan.
    fn register(f: &Frame, was: ScanKey, now: ScanKey) -> Option<Mat4> {
        let Poses::Local(poses) = f.poses else { return None };
        let pose = interpolate(poses, now.time)?;
        let (previous, placement) = was.registered_paint(f.log, now.time, f.poses, Some(&pose), CROSSING_LIFE)?;
        let current = now.frame(f.log)?;
        Some((keyframe(current) * surface(current)).inverse() * placement * keyframe(previous) * surface(previous))
    }

    /// Contour, bays and parking scans.
    #[derive(Default)]
    pub struct Parking {
        models: Option<Models>,
        #[cfg(target_arch = "wasm32")]
        pending: Rc<RefCell<Option<Scan>>>,
        #[cfg(feature = "native")]
        worker: Option<native::Worker>,
        busy: bool,
        /// The last keyframe asked for (surface tile, with voxels).
        requested: Option<(ScanKey, bool)>,
        /// The keyframe whose scan is on the GPU.
        shown: Option<ScanKey>,
        voxels: Vec<(Vec3, [f32; 3])>,
        has_mask: bool,
        cells: PaintCells,
        painted: bool,
        /// A directly measured row. Restoring a weaker scan never extends
        /// its lifetime, and never changes the raw opacity.
        bars: Option<(ScanKey, Bars)>,
        triangle: Option<(ScanKey, Triangle)>,
        /// Active, decoded paint plane, for the road estimate underneath.
        pub paint: Rc<RefCell<ParkingPaint>>,
    }

    impl SceneLayer for Parking {
        fn name(&self) -> &'static str {
            "parking"
        }

        #[cfg(feature = "capture")]
        fn status(&self, out: &mut crate::render::frame::Status) {
            out.loading_surface = self.busy;
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let models = self.models.get_or_insert_with(|| {
                let up = r.uploader();
                Models {
                    strips: r.add_model(GpuModel::from_part(&up, &unit_quad(), MaterialParams { paint: true, ..unlit(true) })),
                    cubes: r.add_model(GpuModel::from_part(&up, &unit_box(), MaterialParams { paint: true, ..unlit(false) })),
                    // Include the scan material in the discarded EGL warm-up.
                    // The first real mask still controls when the plane appears.
                    surface: cfg!(feature = "native").then(|| surface_model(r)),
                }
            });
            let mut strips: Vec<Instance> = vec![];
            // Park assist redraws the contour tinted by clearance.
            if f.layers.has(Toggle::Proximity) && !crate::render::layers::clearance::active(f) {
                f.log.with_proximity_sample(f.time, |ring, _| {
                    strips.extend(contour_strips(ring).into_iter().map(|m| Instance::new(m).with_tint(CONTOUR_COLOR)));
                });
            }
            if f.layers.has(Toggle::Autopark) {
                if let Some(i) = f.log.autopark.sample(f.time) {
                    strips.extend(bay_strips(f.log.autopark.items(i)).into_iter().map(|m| Instance::new(m).with_tint(BAY_COLOR)));
                }
            }
            set_instances(r, models.strips, &strips);

            // Scans: voxels with Parking scans, paint with Road markings.
            let (volume, lines) = (f.layers.has(Toggle::Parking), f.layers.has(Toggle::Lanes));
            let frame = if volume || lines {
                ScanKey::at(f.log, f.time, volume)
            } else {
                None
            };
            #[cfg(target_arch = "wasm32")]
            let ready = self.pending.borrow_mut().take();
            #[cfg(feature = "native")]
            let ready = self.worker.as_ref().and_then(|worker| worker.ready.try_recv().ok());
            let mut paint = self.paint.borrow_mut();
            paint.plane = None;
            paint.coverage = [0.; 4];
            if let Some(scan) = ready {
                self.busy = false;
                self.voxels = scan.voxels;
                self.has_mask = scan.mask.is_some();
                if let Some((mut mask, bars)) = scan.mask {
                    let mut symbol = None;
                    if !volume && f.live_edge && !f.layers.has(Toggle::SignalsOnly) && !f.layers.raw_raster() {
                        if let Some(bars) = bars {
                            self.bars = Some((scan.key, bars));
                        } else if let Some((was, row)) = self.bars {
                            if let Some(m) = register(f, was, scan.key) {
                                row.restore(&mut mask, m);
                            } else {
                                self.bars = None;
                            }
                        }
                        let prior = self.triangle.and_then(|(was, triangle)| {
                            if scan.key.time - was.time > 0.45 { return None; }
                            Some(triangle.registered(register(f, was, scan.key)?))
                        });
                        if let Some(triangle) = Triangle::refine(&mut mask, prior) {
                            self.triangle = Some((scan.key, triangle));
                            symbol = Some(triangle);
                        } else {
                            symbol = prior;
                            if prior.is_none() { self.triangle = None; }
                        }
                    } else {
                        self.bars = None;
                        self.triangle = None;
                    }
                    self.painted = mask.chunks_exact(4).filter(|px| px[3] > 96).take(64).count() == 64;
                    self.cells = if self.painted { PaintCells::from_mask(&mask) } else { PaintCells::default() };
                    if let Some(triangle) = symbol {
                        // A weak scan can still show two sides. Reserve the
                        // patch only while this scan sees broad paint there.
                        let area = triangle.cells();
                        let supported = area.iter().zip(self.cells.ink).map(|(a, b)| (a & b).count_ones()).sum::<u32>();
                        if supported >= 3 {
                            for (row, cut) in self.cells.stencil.iter_mut().zip(area) { *row |= cut; }
                        }
                    }
                    let (_, texture) = models.surface.get_or_insert_with(|| surface_model(r));
                    paint.texture = Some(texture.clone());
                    paint.original = mask;
                    paint.paving = None;
                    paint.uploaded = None;
                    // At a stop, new pixels can arrive on an unchanged plane.
                    r.request_redraw();
                }
                self.shown = Some(scan.key);
            }
            let mut cubes = vec![];
            paint.model = models.surface.as_ref().map(|m| m.0);
            // Surface packets stop as the car accelerates. A measured
            // crossing can still be under the wheels. Hold only an already
            // decoded scan and only while local motion can place it.
            let crossing = lines && !volume && f.live_edge && self.has_mask && self.cells.zebra[1] != 0
                && !f.layers.has(Toggle::SignalsOnly) && !f.layers.raw_raster();
            let life = if crossing { CROSSING_LIFE } else { PAINT_LIFE };
            let frame = frame.or_else(|| {
                let key = self.shown.filter(|k| crossing && f.time - k.time < life)?;
                Some((key, key.frame(f.log)?))
            });
            if let Some((key, frame)) = frame {
                // A scan decoded with voxels also serves the paint alone.
                let covered = self.requested.is_some_and(|(k, v)| (v || !volume) && k.matches(f.log, frame, v));
                if !covered && !self.busy {
                    self.requested = Some((key, volume));
                    let inline = |b: Blob| f.log.blob(b).map(<[u8]>::to_vec);
                    #[cfg(feature = "native")]
                    if let Some(jpeg) = inline(frame.surface.jpeg) {
                        let worker = self.worker.get_or_insert_with(native::Worker::new);
                        self.busy = worker.submit.try_send((key, jpeg)).is_ok();
                    }
                    #[cfg(target_arch = "wasm32")]
                    {
                        self.busy = true;
                        let dense: Vec<(Tile, Option<Vec<u8>>)> = if volume {
                            frame
                                .dense
                                .iter()
                                .flatten()
                                .filter(|t| t.z + t.step() * (f32::from(t.layers) - 1.0) >= 0.1)
                                .map(|t| (*t, inline(t.jpeg)))
                                .collect()
                        } else {
                            vec![]
                        };
                        let (file, pending, tile) = (f.file.clone(), self.pending.clone(), frame.surface);
                        let surface = inline(tile.jpeg);
                        wasm_bindgen_futures::spawn_local(async move {
                            let s = scan(file, key, tile, surface, dense).await;
                            *pending.borrow_mut() = Some(s);
                        });
                    }
                }
                let current = self.shown.is_some_and(|k| k.matches(f.log, frame, volume || !self.voxels.is_empty()));
                if current {
                    self.shown = Some(key);
                }
                // Only the raw volume pairs paint with the original voxel grid.
                // Pausing or stepping at the same time must not move the road.
                let display = if current && volume {
                    Some((frame, Mat4::IDENTITY))
                } else if lines && (current || self.busy) {
                    self.shown.and_then(|k| k.registered_paint(f.log, f.time, f.poses, f.pose.as_ref(), life))
                } else {
                    None
                };
                if let Some((frame, placement)) = display {
                    let group = placement * keyframe(frame);
                    if volume && current {
                        let cell = Mat4::from_scale(Vec3::new(0.086, 0.051, 0.086));
                        cubes = self
                            .voxels
                            .iter()
                            .map(|&(p, c)| Instance { tint: [c[0], c[1], c[2], 1.0], ..Instance::new(group * Mat4::from_translation(p) * cell) })
                            .collect();
                    }
                    if lines && self.has_mask {
                        let plane = group * surface(frame);
                        if self.painted {
                            paint.cells = self.cells;
                            paint.coverage = [plane.x_axis.x, plane.z_axis.x, plane.w_axis.x, plane.w_axis.z];
                        }
                        let mut instance = Instance::new(plane);
                        // Fade the start of a run once, never on each new packet.
                        use crate::analysis::terrain::smoothstep;
                        let time = self.shown.unwrap().time;
                        let i = f.log.parking.index_at(time).unwrap();
                        let previous = i.checked_sub(1).map(|j| time - f.log.parking.time(j));
                        let age = f.time - time;
                        let rise = if previous.is_none_or(|gap| gap >= 0.5) { smoothstep(age, 0., 0.1) } else { 1. };
                        let fade = rise * (1. - smoothstep(age, life - 0.2, life));
                        // In the live view the shader lights the enamel, including
                        // the same headlight falloff as the fitted lines.
                        if f.live_edge && !volume && !f.layers.has(Toggle::SignalsOnly) && !f.layers.raw_raster() {
                            let rules = crate::analysis::road_paint::at_time(&f.log.route, f.time);
                            instance.lamps[1] = (fade * 255.).round() as u8;
                            instance.lamps[2] = 255;
                            instance.lamps[3] = if rules.yellow_crossings { 255 } else { 0 };
                        } else {
                            let light = if r.night { 1. } else { f64::from(r.after_dark()) };
                            instance.lamps[1] = (fade * (200. - 108. * light)).round() as u8;
                        }
                        paint.plane = Some(instance);
                    }
                }
            }
            set_instances(r, models.cubes, &cubes);
        }
    }
}
