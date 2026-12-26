use super::{Done, Raw, ScanKey, Want};
use crate::analysis::parking::{feed::{Shot, Source}, raw_mask, tracer::{Trace, Tracer}, voxel_color, voxels, MAX_VOXELS, SURFACE};
use crate::log::model::{Blob, Tile};
use crate::render::frame::{Frame, RecordFile};
use glam::Vec3;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use wasm_bindgen::{JsCast, JsValue};
use wasm_bindgen_futures::JsFuture;

async fn bytes(file: &RecordFile, blob: Blob, inline: Option<Vec<u8>>) -> Result<Vec<u8>, String> {
    if let Some(b) = inline {
        return Ok(b);
    }
    let (offset, size) = blob.record().ok_or("Blob is neither in memory nor in the file")?;
    let record = file.read(offset, size).await?;
    crate::log::decode::extract(blob, &record)
}

async fn offscreen(jpeg: &[u8], width: u32, height: u32) -> Option<Vec<u8>> {
    let hook = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_TILE__".into()).ok()?;
    let task = hook.dyn_ref::<js_sys::Function>()?.call3(
        &JsValue::NULL, &js_sys::Uint8Array::from(jpeg), &width.into(), &height.into(),
    ).ok()?;
    let bytes = JsFuture::from(task.dyn_into::<js_sys::Promise>().ok()?).await.ok()?.dyn_into::<js_sys::Uint8Array>().ok()?;
    (bytes.length() == width * height * 4).then(|| bytes.to_vec())
}

/// Read pixels on a dedicated worker with a reusable canvas when supported.
async fn pixels(jpeg: &[u8], width: u32, height: u32) -> Result<Vec<u8>, String> {
    if let Some(rgba) = offscreen(jpeg, width, height).await {
        return Ok(rgba);
    }
    let err = |e: JsValue| format!("{e:?}");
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
struct PaintWorker(Option<js_sys::Function>);

impl Default for PaintWorker {
    fn default() -> Self {
        let worker = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_PARKING__".into()).ok()
            .and_then(|factory| factory.dyn_ref::<js_sys::Function>()?.call0(&JsValue::NULL).ok())
            .and_then(|run| run.dyn_into().ok());
        Self(worker)
    }
}

enum Retry {
    Expired,
    Local,
}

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
            &JsValue::NULL, &wasm_bindgen::module(),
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

#[derive(Default)]
pub struct Decoder {
    pub busy: bool,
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

#[derive(Default, PartialEq)]
enum Left {
    #[default]
    Nothing,
    Voting,
    Reading,
}

enum Decoded {
    Raw(Raw),
    Traced(Result<Trace, Retry>),
    Fold(bool, Box<Shot>, Vec<u8>, Option<Vec<u8>>),
}

impl Decoder {
    pub fn submit(&mut self, f: &Frame, want: Want) {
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
    pub fn step(&mut self, until: f64) -> Option<Done> {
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
