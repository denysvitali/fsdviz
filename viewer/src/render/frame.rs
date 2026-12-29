//! Scene layers: the contract between the replay app and the content drawn
//! around the recording car (road, traffic, environment).
//!
//! # Contract
//!
//! The app (ui/scene.rs) owns the [`Renderer`] and, every animation
//! frame before `Renderer::tick`, builds one [`Frame`] and calls
//! [`SceneLayer::update`] on each layer from [`super::layers::all`]:
//!
//! ```ignore
//! impl SceneLayer for Traffic {
//!     fn name(&self) -> &'static str { "traffic" }
//!     fn update(&mut self, r: &mut Renderer, f: &Frame) {
//!         if f.time == self.drawn && f.records == self.records { return; } // nothing new
//!         let ids = self.models.get_or_insert_with(|| /* r.add_model(..) once */);
//!         r.model_mut(ids.sedan).set_instances(&instances);
//!     }
//! }
//! ```
//!
//! - A layer adds its `GpuModel`s once (`r.add_model`, keep the ids) and sets
//!   their instances and `visible` per frame. `r.model_mut` marks the frame
//!   dirty, so call it only when something changed: paused, unchanged frames
//!   then draw nothing.
//! - Async work (GLB fetches, texture decodes, parking JPEGs re-read with
//!   [`RecordFile`]) goes through `wasm_bindgen_futures::spawn_local` with
//!   `r.uploader()`; park the result in an `Rc<RefCell<Option<_>>>` and add it
//!   on a later `update`. Never hold the renderer across an await.
//! - Read observations only through [`Frame::time`]. A loaded file can
//!   extend beyond it. Invalidate cached evidence on backward seeks.
//! - Layer toggles: `f.layers.has(Toggle::Tracks)` (`crate::ui::layers::Layer`,
//!   the Layers panel); hide models when off.
//! - Coordinates: the scene frame of `camera.rs` (car at the origin facing
//!   −Z, +X right, +Y up, metres; a track at (x fwd, y left) sits at
//!   (−y, 0, −x)). World poses map into it with `analysis::pose::relative`
//!   from [`Frame::pose`].
//!
//! The app draws the recording car (hidden in Driver view), aims the camera
//! (presets, orbit input, Director, Roadside, track chase) before the
//! layers run, and projects the debug annotations onto its overlay canvas
//! (`layers::annotations::frame_overlay`). Layers draw everything else,
//! including the light (the environment layer sets `r.lighting` every
//! frame), and report failed assets through [`SceneLayer::status`]. A new
//! layer is one file in `render/layers/` plus a line in `layers::all`.
use crate::analysis::pose::{PoseSample, Poses};
use crate::log::model::Log;
use crate::render::camera::View;
use crate::render::quality::Quality;
pub use crate::ui::layers::{Layer as Toggle, Layers};

/// Everything a layer draws one frame from. Borrowed for the call only.
pub struct Frame<'a> {
    /// Replay time, seconds from the first record.
    pub time: f64,
    /// The decoded (possibly still growing) log.
    pub log: &'a Log,
    /// Positions shared by vehicles, labels, picking and wheel contacts.
    pub tracks: &'a [crate::log::Track],
    /// The pose track (chained local poses, else GPS) and the smoothed car
    /// pose at `time` (`analysis::pose::display_pose`), None in a pose gap.
    pub poses: Poses<'a>,
    pub pose: Option<PoseSample>,
    /// Selected car's body origin relative to the rear axle.
    pub body_z: f32,
    /// Visible car dimensions, excluding its ground-plane mesh.
    pub body_size: Option<glam::Vec3>,
    /// The selected car's outline, hidden or not (park assist).
    pub footprint: Option<crate::analysis::clearance::Footprint>,
    /// Same left, right, running and brake phases used to draw the car.
    pub body_lamps: [u8; 4],
    /// Cache revision. While loading far ahead of a paused replay this
    /// can trail the actual count in `log.records`.
    pub records: u64,
    pub layers: Layers,
    pub quality: Quality,
    pub view: View,
    /// Playback or streaming is moving the scene (Fast lowers detail).
    pub moving: bool,
    /// Advancing the playhead, independent of background decoding.
    pub playing: bool,
    /// Nothing after `time` is known: a live window ends there, and a
    /// recording is shown as in the car unless Hindsight is on.
    pub live_edge: bool,
    /// A recording, whose playhead can jump and rest, and whose blobs are
    /// still in the file.
    pub seekable: bool,
    /// Recent stationary reports, including vehicles missing from `tracks`.
    pub parked: &'a crate::analysis::parking_objects::Parking,
    /// Repeated observations at rest, shared by the ground and the buildings.
    pub standing: &'a [&'a crate::log::Track],
    pub traffic_turns: &'a crate::analysis::traffic_body::TrafficTurns,
    /// Speed bumps in the car's way, metres ahead of its rear axle.
    pub bumps: &'a [f32],
    /// What the drive knows of the edges of the road.
    pub roadside: &'a std::cell::RefCell<crate::analysis::barriers::memory::Memory>,
    /// None at the live edge, where the next reports aren't known.
    pub continuity: Option<&'a crate::analysis::continuity::Continuity>,
    /// FSD is driving at `time` (the path ribbon turns grey when not).
    pub engaged: bool,
    /// Highlighted track id.
    pub selection: Option<u32>,
    /// Forecast sample to mark on the path (expanded forecast panel).
    pub cursor: Option<usize>,
    /// The opened file, for blobs left in it (parking JPEGs).
    pub file: &'a RecordFile,
}

/// One kind of scene content. See the module docs for the contract.
pub trait SceneLayer {
    /// Short name for diagnostics.
    fn name(&self) -> &'static str;
    /// Live history was replaced. Packet indices and blob offsets now
    /// have new meanings, while the GPU assets and session clock persist.
    fn reset_history(&mut self) {}
    /// Take what is needed from the log up to `time` without drawing. Called
    /// before live history is dropped, when frames are far apart.
    fn observe(&mut self, _log: &crate::log::model::Log, _time: f64, _live: bool) {}
    /// Brings the layer's models up to date for `frame`.
    fn update(&mut self, renderer: &mut super::renderer::Renderer, frame: &Frame);
    /// Track id under a scene-frame ray (`origin`, unit `direction`), with
    /// its distance along the ray; only the traffic layer answers.
    fn pick(&self, _origin: glam::Vec3, _direction: glam::Vec3) -> Option<(u32, f32)> {
        None
    }
    /// Adds what the Layers panel should report (failed
    /// assets). Polled a few times a second.
    fn status(&self, _out: &mut Status) {}
}

/// Asset state across layers, for the Layers panel and warnings.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// The asynchronous traffic loader has started, but cannot draw yet.
    pub loading_traffic: bool,
    /// More scans to process, or waiting for the parking worker.
    pub loading_surface: bool,
    /// The map around the car is on its way (render/world.rs).
    pub loading_map: bool,
    /// And it doesn't show at all yet.
    pub awaits_map: bool,
    /// The detailed map is active around the car.
    pub mapped: bool,
    /// Source credits for the active detailed map snapshot.
    pub map_credits: Option<std::sync::Arc<str>>,
    /// Why there is no map although one could be shown.
    pub without_map: Option<&'static str>,
    /// Traffic models that failed to load ("Unavailable traffic assets").
    pub missing: Vec<&'static str>,
    /// Scenery images that failed to decode ("sunset" disables Golden hour).
    pub scenery: Vec<&'static str>,
}

/// Reads `size` bytes at `offset` from a remote recording.
pub type RemoteRead = dyn Fn(u64, usize) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<Vec<u8>, String>>>>;

/// The opened recording: records are re-read by offset (`Blob.slice`, or
/// an HTTP range for a remote recording), so the file is never held in
/// memory. Cheap to clone.
#[derive(Clone)]
pub struct RecordFile {
    source: Source,
    pub(crate) blocks: crate::log::block::Index,
    cache: std::rc::Rc<std::cell::RefCell<Option<CachedBlock>>>,
}

struct CachedBlock {
    physical: u64,
    data: std::rc::Rc<Vec<u8>>,
}

#[derive(Clone)]
enum Source {
    None,
    #[cfg(target_arch = "wasm32")]
    Blob(web_sys::Blob),
    Remote(std::rc::Rc<RemoteRead>),
}

impl std::fmt::Debug for RecordFile {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self.source {
            Source::None => "RecordFile(none)",
            #[cfg(target_arch = "wasm32")]
            Source::Blob(_) => "RecordFile(blob)",
            Source::Remote(_) => "RecordFile(remote)",
        })
    }
}

impl RecordFile {
    #[cfg(target_arch = "wasm32")]
    pub fn new(blob: web_sys::Blob) -> Self {
        RecordFile { source: Source::Blob(blob), ..Self::none() }
    }
    /// A remote recording read through `read` (ui/view/remote.rs).
    pub fn remote(read: std::rc::Rc<RemoteRead>) -> Self {
        RecordFile { source: Source::Remote(read), ..Self::none() }
    }
    /// No file (tests, demos): every read fails.
    pub fn none() -> Self {
        RecordFile { source: Source::None, blocks: Default::default(), cache: Default::default() }
    }
    /// `size` bytes at `offset` (a [`crate::log::model::Packet`]'s or
    /// [`crate::log::model::Blob::record`]'s location).
    pub async fn read(&self, offset: u64, size: usize) -> Result<Vec<u8>, String> {
        let (block, data) = self.read_block(offset).await?;
        Ok(block.record(&data, offset, size)?.to_vec())
    }

    /// Reads and expands the FSDLOG block containing logical `offset`.
    /// Uses the worker pool on WebAssembly when available so seeks don't hitch.
    pub async fn read_block(&self, offset: u64) -> Result<(crate::log::block::Block, std::rc::Rc<Vec<u8>>), String> {
        let block = crate::log::block::lookup(&self.blocks, offset).ok_or("Unknown block")?;
        // Parking and rasters read many records from the same block. Share one
        // expanded block between clones without borrowing the cache across await.
        if let Some(hit) = self.cache.borrow().as_ref().filter(|c| c.physical == block.physical) {
            return Ok((block, hit.data.clone()));
        }
        let data = self.expand_block(block).await?;
        let data = std::rc::Rc::new(data);
        self.cache.replace(Some(CachedBlock { physical: block.physical, data: data.clone() }));
        Ok((block, data))
    }

    pub(crate) async fn expand_block(&self, block: crate::log::block::Block) -> Result<Vec<u8>, String> {
        #[cfg(target_arch = "wasm32")]
        {
            use crate::log::block::HEADER;
            if block.stored >= 32768 && block.physical >= HEADER as u64 {
                let frame = self.physical(block.physical - HEADER as u64, HEADER + block.stored).await?;
                if let Some(expanded) = expand_block_in_worker(&frame).await {
                    return Ok(expanded);
                }
                return block.expand(&frame[HEADER..]).map_err(String::from);
            }
        }
        let bytes = self.physical(block.physical, block.stored).await?;
        Ok(block.expand(&bytes)?)
    }

    pub(crate) async fn physical(&self, offset: u64, size: usize) -> Result<Vec<u8>, String> {
        #[cfg(target_arch = "wasm32")]
        use wasm_bindgen::JsCast;
        let bytes = match &self.source {
            Source::None => return Err("No file".into()),
            Source::Remote(read) => read(offset, size).await?,
            #[cfg(target_arch = "wasm32")]
            Source::Blob(blob) => {
                let part = blob
                    .slice_with_f64_and_f64(offset as f64, (offset + size as u64) as f64)
                    .map_err(|e| format!("{e:?}"))?;
                let buffer = race_timeout(part.array_buffer(), 15_000, "File read timed out").await?;
                let view = js_sys::Uint8Array::new(buffer.unchecked_ref());
                let mut out = Vec::new();
                out.try_reserve_exact(view.length() as usize).map_err(|_| "Browser memory limit reached".to_string())?;
                out.resize(view.length() as usize, 0);
                view.copy_to(&mut out);
                release_buffer(view);
                out
            }
        };
        if bytes.len() != size {
            return Err("The file changed since it was opened".into());
        }
        Ok(bytes)
    }
}

#[cfg(target_arch = "wasm32")]
pub(crate) async fn race_timeout(promise: js_sys::Promise, ms: i32, msg: &'static str) -> Result<wasm_bindgen::JsValue, String> {
    use wasm_bindgen::JsCast;
    let mut handle = 0i32;
    let mut callback: Option<wasm_bindgen::closure::Closure<dyn FnMut()>> = None;
    let timeout = js_sys::Promise::new(&mut |_, reject| {
        if let Some(w) = web_sys::window() {
            let cb = wasm_bindgen::closure::Closure::once(move || {
                let err = js_sys::Error::new(msg);
                let _ = reject.call1(&wasm_bindgen::JsValue::NULL, &err);
            });
            if let Ok(id) = w.set_timeout_with_callback_and_timeout_and_arguments_0(cb.as_ref().unchecked_ref(), ms) {
                handle = id;
                callback = Some(cb);
            }
        }
    });
    let pair = js_sys::Array::of2(&promise, &timeout);
    let res = wasm_bindgen_futures::JsFuture::from(js_sys::Promise::race(&pair))
        .await
        .map_err(|e| {
            e.as_string()
                .or_else(|| e.dyn_ref::<js_sys::Error>().map(|e| String::from(e.message())))
                .unwrap_or_else(|| format!("{e:?}"))
        });
    if handle != 0 {
        if let Some(w) = web_sys::window() {
            w.clear_timeout_with_handle(handle);
        }
    }
    drop(callback);
    res
}

/// A short-lived copy from a Blob or a worker can otherwise stay resident
/// until the next GC, hundreds of blocks later. Only for buffers we own.
#[cfg(target_arch = "wasm32")]
pub(crate) fn release_buffer(bytes: js_sys::Uint8Array) {
    let len = bytes.byte_length();
    if len < 32768 { return; }
    let buffer = bytes.buffer();
    if buffer.byte_length() == len {
        // Older browsers without transfer() leave collection to the GC.
        let _ = buffer.transfer_with_length(0);
    }
}

/// Both a streaming open and a random seek can ask the worker pool
/// for a block. Capture the ownership policy of the hook that took it.
#[cfg(target_arch = "wasm32")]
pub(crate) struct Expansion {
    reply: wasm_bindgen_futures::JsFuture,
    transferred: bool,
}

#[cfg(target_arch = "wasm32")]
impl Expansion {
    pub(crate) fn start(frame: &[u8]) -> Option<Self> {
        use wasm_bindgen::{JsCast, JsValue};
        if frame.len() < 32768 { return None; }
        let hook = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_EXPAND__".into()).ok()?;
        let result = hook
            .dyn_ref::<js_sys::Function>()?
            .call2(&JsValue::NULL, &wasm_bindgen::module(), &js_sys::Uint8Array::from(frame))
            .ok()?;
        let reply = wasm_bindgen_futures::JsFuture::from(result.dyn_into::<js_sys::Promise>().ok()?);
        let transferred = js_sys::Reflect::get(&hook, &"transfersOutput".into()).is_ok_and(|v| v.as_bool() == Some(true));
        Some(Self { reply, transferred })
    }

    pub(crate) async fn receive(self) -> Option<(js_sys::Uint8Array, bool)> {
        use wasm_bindgen::JsCast;
        Some((self.reply.await.ok()?.dyn_into().ok()?, self.transferred))
    }
}

#[cfg(target_arch = "wasm32")]
async fn expand_block_in_worker(frame: &[u8]) -> Option<Vec<u8>> {
    let (view, transferred) = Expansion::start(frame)?.receive().await?;
    let mut out = Vec::new();
    out.try_reserve_exact(view.length() as usize).ok()?;
    out.resize(view.length() as usize, 0);
    view.copy_to(&mut out);
    if transferred { release_buffer(view); }
    Some(out)
}
