//! Parking scans, Autopark bays and the 360° contour. Geometry comes from
//! `analysis::parking`; strips are instances of one unit quad, voxels of
//! one unit cube, all unlit in their layer colours. Recordings keep JPEGs
//! in the file.
//!
//! With **Road markings** the surface scans feed the paint memory
//! (`analysis::parking::tracer`) on a worker when available. The road
//! draws its markings. The diagnostic views show
//! the latest scan as recorded.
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

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::{Parking, ParkingPaint, Yielding};

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::parking::{feed::{Feed, Shot}, marks::Mark, memory::Place, raw_mask, surface_center, tracer::{Trace, Tracer, SEEN, SEEN_STEP}, BAY_COLOR, CONTOUR_COLOR, SURFACE};
    #[cfg(target_arch = "wasm32")]
    use crate::{analysis::parking::{feed::Source, voxel_color, voxels, MAX_VOXELS}, render::frame::RecordFile};
    use crate::analysis::pose::{crosses_pose_gap, interpolate, relative, with_poses};
    use crate::analysis::route::route_index;
    use crate::analysis::signs::{is_arrow, Symbol};
    use crate::log::model::{Log, Parking as Keyframe};
    #[cfg(target_arch = "wasm32")]
    use crate::log::model::{Blob, Tile};
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::glb::Part;
    use crate::render::layers::env_gpu::Kit;
    use crate::render::layers::traffic_mesh::{set_instances, unit_box, unit_quad, unlit};
    use crate::render::material::{Alpha, MaterialParams};
    use crate::render::model::GpuModel;
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::texture;
    use crate::render::uniforms::Instance;
    use glam::Vec2;
    use std::cell::RefCell;
    #[cfg(target_arch = "wasm32")]
    use std::collections::VecDeque;
    use std::rc::Rc;
    use std::sync::Arc;
    #[cfg(target_arch = "wasm32")]
    use wasm_bindgen::JsCast;
    #[cfg(target_arch = "wasm32")]
    use wasm_bindgen_futures::JsFuture;

    /// Scans to fold at once while catching up after a seek.
    const BATCH: usize = 8;
    /// While driving, folding can be a scan or two late.
    const BEHIND: usize = 3;
    /// Raw scans show for this long.
    const RAW_LIFE: f64 = 0.5;

    // Blob offsets are local to one history window. Use the recording
    // clock and keyframe ID to find a decoded scan in the overlap.
    #[derive(Clone, Copy, PartialEq)]
    struct ScanKey {
        time: f64,
        id: u32,
        volume: bool,
    }

    impl ScanKey {
        fn at(log: &Log, now: f64, volume: bool) -> Option<Self> {
            // Only the height slices need time to join the surface packet.
            let i = log.parking.index_at(if volume { now - 0.1 } else { now })?;
            let time = log.parking.time(i);
            (now - time < RAW_LIFE).then_some(Self { time, id: log.parking.value(i).id, volume })
        }

        fn frame(self, log: &Log) -> Option<&Keyframe> {
            let i = log.parking.index_at(self.time)?;
            let frame = log.parking.value(i);
            (log.parking.time(i) == self.time && frame.id == self.id).then_some(frame)
        }

        /// The recorded plane, moved with the car since the scan.
        fn place<'a>(self, f: &'a Frame) -> Option<(&'a Keyframe, Mat4)> {
            let log = f.log;
            let frame = self.frame(log)?;
            let age = f.time - self.time;
            let origin = with_poses!(f.poses, p => {
                if !(0.0..RAW_LIFE).contains(&age) || crosses_pose_gap(p, route_index(p, self.time), route_index(p, f.time)) {
                    return None;
                }
                interpolate(p, self.time)
            });
            // Without motion, never drag a stale mask along.
            if (origin.is_none() || f.pose.is_none()) && age > 0.1 { return None; }
            // The volume keeps its own grid while stepping through a stop.
            let r = if self.volume { Default::default() } else { relative(origin.as_ref(), f.pose.as_ref()) };
            let shift = Mat4::from_translation(Vec3::new(r.dx as f32, 0., r.dz as f32)) * Mat4::from_rotation_y(r.s.atan2(r.c) as f32);
            let key = Mat4::from_translation(Vec3::new(-frame.pose.y as f32, 0., -frame.pose.x as f32)) * Mat4::from_rotation_y(frame.pose.angle as f32);
            Some((frame, shift * key))
        }
    }

    /// What the decoder is asked for.
    enum Want {
        /// The latest scan as recorded.
        Raw(ScanKey),
        /// The next scans of the memory, and whether to start over.
        Fold(bool, Vec<Shot>),
    }

    enum Done {
        Raw(Raw),
        Trace(Trace),
    }

    /// A decoded scan for the diagnostic views.
    struct Raw {
        key: ScanKey,
        mask: Option<Vec<u8>>,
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

    /// One worker owns the memory for this viewer. Older hosts only offer
    /// JPEG decoding, so keep a frame-budgeted local tracer as a fallback.
    #[cfg(target_arch = "wasm32")]
    struct PaintWorker(Option<js_sys::Function>);

    #[cfg(target_arch = "wasm32")]
    impl Default for PaintWorker {
        fn default() -> Self {
            let worker = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_PARKING__".into()).ok()
                .and_then(|factory| factory.dyn_ref::<js_sys::Function>()?.call0(&wasm_bindgen::JsValue::NULL).ok())
                .and_then(|run| run.dyn_into().ok());
            Self(worker)
        }
    }

    #[cfg(target_arch = "wasm32")]
    enum Retry {
        Expired,
        Local,
    }

    #[cfg(target_arch = "wasm32")]
    async fn trace_batch(run: js_sys::Function, file: &RecordFile, restart: bool, shots: Vec<Shot>) -> Result<Trace, Retry> {
        use crate::analysis::parking::worker::{decode, encode, Request};
        use js_sys::{Promise, Uint8Array};
        let count = shots.len();
        for (i, shot) in shots.into_iter().enumerate() {
            let read = |s: &Source| bytes(file, s.blob, s.bytes.as_ref().map(|b| b.to_vec()));
            let jpeg = read(&shot.jpeg).await.map_err(|_| Retry::Local)?;
            let kerb = match &shot.kerb {
                Some(kerb) => read(kerb).await.ok(),
                None => None,
            };
            let last = i + 1 == count;
            let reset = restart && i == 0;
            let request = Request { restart: reset, last, time: shot.time, scan: shot.scan(vec![], kerb.as_deref()) };
            let request = encode(request).map_err(|_| Retry::Local)?;
            let task = run.call5(
                &wasm_bindgen::JsValue::NULL, &wasm_bindgen::module(),
                &Uint8Array::from(request.as_slice()), &Uint8Array::from(jpeg.as_slice()),
                &(SURFACE[0] as u32).into(), &(SURFACE[1] as u32).into(),
            ).and_then(|task| task.dyn_into::<Promise>()).map_err(|_| Retry::Local)?;
            let result = JsFuture::from(task).await.and_then(|data| data.dyn_into::<Uint8Array>()).map_err(|_| Retry::Local)?;
            if result.length() == 0 && !reset { return Err(Retry::Expired); }
            let trace: Option<Trace> = decode(&result.to_vec()).map_err(|_| Retry::Local)?;
            match (last, trace) {
                (true, Some(trace)) => return Ok(trace),
                (false, None) => {}
                _ => return Err(Retry::Local),
            }
        }
        Err(Retry::Local)
    }

    #[cfg(target_arch = "wasm32")]
    #[derive(Default)]
    struct Decoder {
        busy: bool,
        pending: Rc<RefCell<VecDeque<Decoded>>>,
        worker: PaintWorker,
        /// Independent workers can repeat a revision. Keep the paint cache
        /// distinct across restarts, including a switch to local tracing.
        epoch: u64,
        /// Scans of the batch still to read.
        batch: usize,
        tracer: Tracer,
        /// What is left to do for the last scan.
        left: Left,
    }

    #[cfg(target_arch = "wasm32")]
    #[derive(Default, PartialEq)]
    enum Left {
        #[default]
        Nothing,
        Voting,
        Reading,
    }

    #[cfg(target_arch = "wasm32")]
    enum Decoded {
        Raw(Raw),
        Traced(Result<Trace, Retry>),
        Fold(bool, Box<Shot>, Vec<u8>, Option<Vec<u8>>),
    }

    #[cfg(target_arch = "wasm32")]
    impl Decoder {
        fn submit(&mut self, f: &Frame, want: Want) {
            self.busy = true;
            let (file, pending) = (f.file.clone(), self.pending.clone());
            let inline = |b: Blob| f.log.blob(b).map(<[u8]>::to_vec);
            match want {
                Want::Raw(key) => {
                    let Some(frame) = key.frame(f.log) else { self.busy = false; return };
                    let tile = frame.surface;
                    let dense: Vec<_> = frame.dense.iter().flatten()
                        .filter(|t| key.volume && t.z + t.step() * (f32::from(t.layers) - 1.0) >= 0.1)
                        .map(|t| (*t, inline(t.jpeg))).collect();
                    let surface = inline(tile.jpeg);
                    wasm_bindgen_futures::spawn_local(async move {
                        let raw = raw(file, key, tile, surface, dense).await;
                        pending.borrow_mut().push_back(Decoded::Raw(raw));
                    });
                }
                Want::Fold(restart, shots) => {
                    if restart { self.epoch += 1 << 32; }
                    if let Some(run) = self.worker.0.clone() {
                        wasm_bindgen_futures::spawn_local(async move {
                            let trace = trace_batch(run, &file, restart, shots).await;
                            pending.borrow_mut().push_back(Decoded::Traced(trace));
                        });
                        return;
                    }
                    self.batch = shots.len();
                    wasm_bindgen_futures::spawn_local(async move {
                        let read = |s: &Source| bytes(&file, s.blob, s.bytes.as_ref().map(|b| b.to_vec()));
                        for (i, shot) in shots.into_iter().enumerate() {
                            let kerb = match &shot.kerb {
                                Some(kerb) => read(kerb).await.ok(),
                                None => None,
                            };
                            let grey = match read(&shot.jpeg).await {
                                Ok(jpeg) => pixels(&jpeg, SURFACE[0] as u32, SURFACE[1] as u32).await,
                                Err(e) => Err(e),
                            };
                            // A damaged scan counts as folded, but adds nothing.
                            let grey = grey.map_err(|e| web_sys::console::warn_1(&e.into())).unwrap_or_default();
                            let grey = grey.chunks_exact(4).map(|p| p[0]).collect();
                            pending.borrow_mut().push_back(Decoded::Fold(restart && i == 0, Box::new(shot), grey, kerb));
                        }
                    });
                }
            }
        }

        /// Folding, voting and reading take a frame each, or go on `until`.
        fn step(&mut self, until: f64) -> Option<Done> {
            loop {
                let mut done = self.poll();
                if let Some(Done::Trace(trace)) = &mut done {
                    trace.revision += self.epoch;
                }
                let idle = self.left == Left::Nothing && self.pending.borrow().is_empty();
                if done.is_some() || idle || crate::render::now_ms() >= until { return done; }
            }
        }

        fn poll(&mut self) -> Option<Done> {
            match self.left {
                Left::Nothing => {}
                Left::Voting => {
                    self.tracer.vote();
                    self.left = Left::Reading;
                    return None;
                }
                Left::Reading => {
                    self.left = Left::Nothing;
                    self.batch -= 1;
                    self.busy = self.batch > 0;
                    if self.busy {
                        self.tracer.finish_scan();
                        return None;
                    }
                    return Some(Done::Trace(self.tracer.read()));
                }
            }
            let next = self.pending.borrow_mut().pop_front()?;
            match next {
                Decoded::Traced(result) => {
                    self.busy = false;
                    if matches!(result, Err(Retry::Local)) { self.worker.0 = None; }
                    // An empty result asks Feed to replay the retained shots.
                    // The previous paint stays on screen while they catch up.
                    Some(Done::Trace(result.unwrap_or_default()))
                }
                Decoded::Raw(raw) => {
                    self.busy = false;
                    Some(Done::Raw(raw))
                }
                Decoded::Fold(restart, shot, grey, kerb) => {
                    self.tracer.fold(restart, shot.time, shot.scan(grey, kerb.as_deref()));
                    self.left = Left::Voting;
                    None
                }
            }
        }
    }

    /// Surface mask, then (when wanted) every dense slice above 10 cm.
    #[cfg(target_arch = "wasm32")]
    async fn raw(file: RecordFile, key: ScanKey, tile: Tile, surface: Option<Vec<u8>>, dense: Vec<(Tile, Option<Vec<u8>>)>) -> Raw {
        let warn = |e: String| web_sys::console::warn_1(&e.into());
        let mut out = Raw { key, mask: None, voxels: vec![] };
        if let Ok(jpeg) = bytes(&file, tile.jpeg, surface).await.map_err(warn) {
            out.mask = pixels(&jpeg, SURFACE[0] as u32, SURFACE[1] as u32).await.map_err(warn).ok().map(raw_mask);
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
    use native::Decoder;

    #[cfg(feature = "native")]
    mod native {
        use super::*;
        use image::{codecs::jpeg::JpegDecoder, DynamicImage, ImageDecoder};
        use std::sync::mpsc::{sync_channel, Receiver, SyncSender};

        enum Job {
            Raw(ScanKey, Vec<u8>),
            Fold(bool, Vec<Shot>),
        }

        fn decode(jpeg: &[u8]) -> Option<DynamicImage> {
            let image = JpegDecoder::new(std::io::Cursor::new(jpeg)).ok()?;
            // Match the checked scan metadata before allocating pixels.
            if image.dimensions() != (SURFACE[0] as u32, SURFACE[1] as u32) {
                return None;
            }
            DynamicImage::from_decoder(image).ok()
        }

        fn work(tracer: &mut Tracer, job: Job) -> Done {
            match job {
                Job::Raw(key, jpeg) => {
                    let mask = decode(&jpeg).map(|i| raw_mask(i.into_rgba8().into_raw()));
                    Done::Raw(Raw { key, mask, voxels: vec![] })
                }
                Job::Fold(restart, shots) => {
                    let mut trace = Trace::default();
                    for (i, shot) in shots.iter().enumerate() {
                        // A damaged scan counts as folded, but adds nothing.
                        let grey = shot.jpeg.bytes.as_deref().and_then(decode).map(|i| i.into_luma8().into_raw());
                        let kerb = shot.kerb.as_ref().and_then(|k| k.bytes.as_deref());
                        tracer.fold(restart && i == 0, shot.time, shot.scan(grey.unwrap_or_default(), kerb));
                        if i + 1 == shots.len() {
                            trace = tracer.read();
                        } else {
                            tracer.finish_scan();
                        }
                    }
                    Done::Trace(trace)
                }
            }
        }

        // Lazily start one worker. The pane only asks for a scan when the
        // previous one has completed, so a busy GPU never queues a backlog.
        #[derive(Default)]
        pub(super) struct Decoder {
            pub busy: bool,
            worker: Option<(SyncSender<Job>, Receiver<Done>)>,
        }

        impl Decoder {
            pub fn submit(&mut self, f: &Frame, want: Want) {
                let job = match want {
                    Want::Fold(restart, shots) => Job::Fold(restart, shots),
                    Want::Raw(key) => {
                        let Some(jpeg) = key.frame(f.log).and_then(|k| f.log.blob(k.surface.jpeg)) else { return };
                        Job::Raw(key, jpeg.to_vec())
                    }
                };
                self.send(job);
            }

            fn send(&mut self, job: Job) {
                let (submit, _) = self.worker.get_or_insert_with(|| {
                    let (submit, jobs) = sync_channel::<Job>(1);
                    let (send, ready) = sync_channel(1);
                    std::thread::spawn(move || {
                        let mut tracer = Tracer::default();
                        while let Ok(job) = jobs.recv() {
                            if send.send(work(&mut tracer, job)).is_err() { break; }
                        }
                    });
                    (submit, ready)
                });
                self.busy = submit.try_send(job).is_ok();
            }

            pub fn step(&mut self, _until: f64) -> Option<Done> {
                self.poll()
            }

            fn poll(&mut self) -> Option<Done> {
                let done = self.worker.as_ref()?.1.try_recv().ok()?;
                self.busy = false;
                Some(done)
            }
        }

        #[test]
        fn worker_rejects_wrong_sizes_and_recovers_after_bad_jpeg() {
            use image::codecs::jpeg::JpegEncoder;
            let jpeg = |width, height| {
                let mut bytes = vec![];
                JpegEncoder::new(&mut bytes)
                    .encode(&vec![255; (width * height) as usize], width, height, image::ExtendedColorType::L8)
                    .unwrap();
                bytes
            };
            let mut decoder = Decoder::default();
            let mut scan = |bytes: Vec<u8>| {
                let key = ScanKey { time: 1., id: 42, volume: false };
                decoder.send(Job::Raw(key, bytes));
                assert!(decoder.busy);
                let started = std::time::Instant::now();
                loop {
                    match decoder.poll() {
                        Some(Done::Raw(raw)) => {
                            assert!(raw.key == key && raw.voxels.is_empty() && !decoder.busy);
                            return raw.mask;
                        }
                        _ => assert!(started.elapsed().as_secs() < 5),
                    }
                    std::thread::yield_now();
                }
            };
            assert!(scan(vec![0xff, 0xd8, 0xff]).is_none());
            assert!(scan(jpeg(8, 8)).is_none());
            let mask = scan(jpeg(510, 622)).unwrap();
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

    /// An outline this close to a reported symbol is that symbol, metres.
    const SYMBOL: f32 = 2.5;

    /// The revision and centre that a field under the markings is for.
    type Under = (u64, Vec2);

    /// The markings around the car, for the layers that draw or respect them.
    #[derive(Default)]
    pub struct ParkingPaint {
        trace: Trace,
        /// The memory in the scene, while its paint is near.
        place: Option<Place>,
        field: Option<(Under, Rc<[u8]>)>,
        strokes: Option<(u64, paving::Placement)>,
        /// A raw scan's plane, drawn on the ground the road decides.
        raw: Option<(ModelId, Option<Instance>)>,
        /// Where the scans have looked, as last uploaded.
        seen: Option<(wgpu::Texture, Arc<[u8]>)>,
        /// Arrows reported around the car, in the memory.
        pub arrows: Vec<Vec2>,
    }

    /// What a shader needs to yield to remembered paint (`remembered` in
    /// env_common.wgsl).
    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    pub struct Yielding {
        pub memory: [f32; 4],
        pub seen: [f32; 4],
    }

    impl ParkingPaint {
        /// The paint to draw, and which of its marks to leave out.
        pub fn remembered(&self) -> Option<(&Trace, Vec<usize>)> {
            self.place.map(|_| (&self.trace, self.named()))
        }

        /// The map of observed ground. The texture stays the same one.
        pub fn seen_map(&mut self, kit: &Kit) -> wgpu::TextureView {
            let (texture, held) = self.seen.get_or_insert_with(|| {
                (kit.field_texture(SEEN as u32, SEEN as u32, wgpu::TextureFormat::R8Unorm, None), Arc::default())
            });
            if self.trace.seen.len() == SEEN * SEEN && !Arc::ptr_eq(held, &self.trace.seen) {
                *held = self.trace.seen.clone();
                kit.write_mask(texture, held);
            }
            texture.create_view(&Default::default())
        }

        pub fn yielding(&self) -> Yielding {
            self.place.map_or_else(Yielding::default, |p| Yielding {
                memory: [p.turn.x, p.turn.y, p.at.x, p.at.y],
                seen: [self.trace.corner.x, self.trace.corner.y, 1. / (SEEN as f32 * SEEN_STEP), 1.],
            })
        }

        /// Markings are evidence of paving. Between scans, lanes traced from
        /// the current points packet support a narrower margin.
        pub fn pavement(&mut self) -> Option<paving::Placement> {
            let Some(place) = self.place.filter(|_| !self.trace.marks.is_empty()) else {
                let (_, p) = self.strokes.as_ref()?;
                return Some(paving::Placement { rows: p.rows, field: p.field.clone() });
            };
            let centre = (place.inverse().at / 3.).round() * 3.;
            let key = (self.trace.revision, centre);
            if self.field.as_ref().is_none_or(|(k, _)| *k != key) {
                let lines: Vec<_> = self.trace.marks.iter().flat_map(Mark::spine).map(|l| l.map(|p| (p - centre).to_array())).collect();
                self.field = Some((key, paving::strokes(&lines).into()));
            }
            let at = place.point(centre);
            let rows = paving::rows([place.turn.x, place.turn.y, at.x, at.y], 1.);
            self.field.as_ref().map(|(_, field)| paving::Placement { rows, field: field.clone() })
        }

        /// Both ends of the nearest crossing in the scene.
        pub fn crossing(&self) -> Option<[Vec2; 2]> {
            let place = self.place?;
            self.trace.marks.iter()
                .filter_map(|m| if let Mark::Zebra(z) = m { Some(z.ends().map(|p| place.point(p))) } else { None })
                .min_by(|a, b| (a[0] + a[1]).length().total_cmp(&(b[0] + b[1]).length()))
        }

        /// Whether the scans already show a reported symbol. Not an arrow
        /// they only have the blurred outline of: that gives way.
        pub fn shows(&mut self, s: &Symbol) -> bool {
            let Some(place) = self.place else { return false };
            let at = s.position();
            let p = place.inverse().point(Vec2::new(at[0] as f32, at[2] as f32));
            let near = |m: &&Mark| m.symbol().is_some_and(|c| c.distance(p) < SYMBOL);
            if !is_arrow(s.kind) { return self.trace.marks.iter().any(|m| near(&m)); }
            self.arrows.push(p);
            self.trace.marks.iter().filter(near).any(|m| !matches!(m, Mark::Shape(_)))
        }

        /// The marks to leave out, because an arrow is drawn there.
        fn named(&self) -> Vec<usize> {
            let arrow = |m: &Mark| matches!(m, Mark::Shape(_)) && m.symbol().is_some_and(|c| self.arrows.iter().any(|p| c.distance(*p) < SYMBOL));
            (0..self.trace.marks.len()).filter(|&i| arrow(&self.trace.marks[i])).collect()
        }

        pub fn apply(&mut self, r: &mut Renderer, f: &Frame, asphalt: bool, slot: &crate::render::layers::paint::PaintSlot) {
            if self.place.is_none() && f.live_edge && !f.layers.raw_raster()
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
            if let Some((id, plane)) = self.raw {
                let plane = plane.map(|p| if asphalt { p } else { p.with_tint(crate::render::layers::paint::GRAPHITE) });
                set_instances(r, id, plane.as_slice());
            }
        }
    }

    /// Contour, bays and parking scans.
    #[derive(Default)]
    pub struct Parking {
        models: Option<Models>,
        decoder: Decoder,
        feed: Feed,
        /// The memory after the last scan folded. The one on display stays
        /// while a seek or a long run builds the next from the start.
        latest: Trace,
        waiting: bool,
        raw: Option<Raw>,
        /// Shared with the road, which draws the markings.
        pub paint: Rc<RefCell<ParkingPaint>>,
    }

    impl Parking {
        /// Folds the next scans, and shows the memory once it is up to date.
        /// Half of the scans would show half a marking after a seek.
        fn remember(&mut self, f: &Frame, want: bool) {
            let (restart, rest) = self.feed.rest(self.latest.done);
            self.waiting = want && !rest.is_empty();
            let mut paint = self.paint.borrow_mut();
            let ready = self.feed.owns(self.latest.done) && rest.len() < BEHIND;
            if ready && paint.trace.done != self.latest.done { paint.trace = self.latest.clone(); }
            let origin = self.feed.origin(f.log).filter(|_| want && self.feed.owns(paint.trace.done));
            paint.place = origin.filter(|_| f.pose.is_some())
                .map(|o| paint.trace.place.then(relative(Some(&o), f.pose.as_ref()).into()));
            if self.waiting && !self.decoder.busy {
                let batch = rest[..rest.len().min(BATCH)].to_vec();
                self.decoder.submit(f, Want::Fold(restart, batch));
            }
        }
    }

    impl SceneLayer for Parking {
        fn name(&self) -> &'static str {
            "parking"
        }

        fn observe(&mut self, log: &Log, time: f64, live: bool) {
            self.feed.follow(log, time, live);
        }

        fn status(&self, out: &mut crate::render::frame::Status) {
            out.loading_surface = self.decoder.busy || self.waiting;
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let models = self.models.get_or_insert_with(|| {
                let up = r.uploader();
                Models {
                    strips: r.add_model(GpuModel::from_part(&up, &unit_quad(), MaterialParams { paint: true, ..unlit(true) })),
                    cubes: r.add_model(GpuModel::from_part(&up, &unit_box(), MaterialParams { paint: true, ..unlit(false) })),
                    surface: None,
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

            // Diagnostics show the latest scan, Road markings the memory.
            let (volume, lines) = (f.layers.has(Toggle::Parking), f.layers.has(Toggle::Lanes));
            let raw = volume || lines && (f.layers.has(Toggle::SignalsOnly) || f.layers.raw_raster());
            // A paused view catches up in its idle time, playback a step per
            // frame. A capture only ever waits for the result.
            let spare = if cfg!(feature = "capture") { f64::INFINITY } else if f.playing || f.live_edge { 0. } else { 24. };
            let until = crate::render::now_ms() + spare;
            while let Some(done) = self.decoder.step(until) {
                match done {
                    Done::Raw(scan) => {
                        if let Some(mask) = &scan.mask {
                            let (_, texture) = models.surface.get_or_insert_with(|| surface_model(r));
                            texture::write_pixels(&r.gpu.queue, texture, mask);
                        }
                        self.raw = Some(scan);
                        r.request_redraw();
                    }
                    Done::Trace(trace) => {
                        self.latest = trace;
                        r.request_redraw();
                    }
                }
            }
            self.observe(f.log, f.time, f.live_edge);
            self.remember(f, lines && !raw);

            let models = self.models.as_ref().expect("built above");
            let (mut cubes, mut plane) = (vec![], None);
            let key = ScanKey::at(f.log, f.time, volume).filter(|_| raw);
            if let Some(key) = key {
                if self.raw.as_ref().is_none_or(|s| s.key != key) && !self.decoder.busy {
                    self.decoder.submit(f, Want::Raw(key));
                }
            }
            if let Some(scan) = self.raw.as_ref().filter(|s| raw && s.key.volume == volume) {
                if let Some((frame, place)) = scan.key.place(f) {
                    let cell = Mat4::from_scale(Vec3::new(0.086, 0.051, 0.086));
                    cubes = scan.voxels.iter()
                        .map(|&(p, c)| Instance { tint: [c[0], c[1], c[2], 1.0], ..Instance::new(place * Mat4::from_translation(p) * cell) })
                        .collect();
                    if lines && scan.mask.is_some() {
                        let [x, y, z] = surface_center(&frame.surface);
                        plane = Some(Instance::new(place * Mat4::from_translation(Vec3::new(x as f32, y as f32, z as f32))));
                    }
                }
            }
            self.paint.borrow_mut().raw = models.surface.as_ref().map(|m| (m.0, plane));
            set_instances(r, models.cubes, &cubes);
            // A paused replay still polls the decoder every frame. Only
            // its results above can change the picture while we wait.
            if self.waiting && (f.playing || f.live_edge) { r.request_redraw(); }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::analysis::{parking::marks::Shape, signs::road_symbols};
        use crate::log::Landmark;

        #[test]
        fn a_reported_arrow_replaces_its_blurred_outline_alone() {
            let marks = [Vec2::new(0., -10.), Vec2::new(3.4, -10.)].map(|c| Mark::Shape(Shape::at(c)));
            let mut paint = ParkingPaint { trace: Trace { marks: marks.into(), ..Default::default() }, place: Some(Place::default()), ..Default::default() };
            // In the lane ahead, `x` metres away.
            let mut report = |kind, x| {
                let item = Landmark { kind, x, y: 0., dimensions: [0.; 3], height: 0., yaw: 0., value: 0, id: 0 };
                paint.arrows.clear();
                let shown = paint.shows(&road_symbols(&[item])[0]);
                (shown, paint.remembered().unwrap().1)
            };
            assert_eq!(report(49, 11.), (false, vec![0]));
            assert_eq!(report(49, 20.), (false, vec![]));
            // What the car can't name stays as the scans saw it.
            assert_eq!(report(0, 11.), (true, vec![]));
        }
    }
}
