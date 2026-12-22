//! Streaming a recording into the drive chunk by chunk (never the whole
//! file in memory), publishing the growing log to the player. Sources: a
//! local file ([`read_file`]) or the network (`remote.rs`).
use leptos::prelude::*;
use wasm_bindgen::{JsCast, JsValue};
use wasm_bindgen_futures::JsFuture;

use super::{cache::Cache, Shared};

/// How often a load publishes the growing log to the UI.
const PUBLISH_MS: f64 = 250.0;
/// Longest decoding stretch before yielding to the browser: file chunks
/// arrive as already-resolved promises, so without yielding a whole file
/// decodes before the page can paint or play.
const SLICE_MS: f64 = 30.0;
/// Bytes per read into the reused buffer.
const CHUNK: u32 = 1 << 20;

pub fn js(e: JsValue) -> String {
    e.as_string()
        .or_else(|| e.dyn_ref::<js_sys::Error>().map(|e| String::from(e.message())))
        .unwrap_or_else(|| format!("{e:?}"))
}

fn now() -> f64 {
    window().performance().map_or(0.0, |p| p.now())
}

/// Resolves after `ms` (0: lets the browser run tasks, paint and frames).
pub async fn sleep(ms: i32) {
    let promise = js_sys::Promise::new(&mut |resolve, _| {
        let _ = window().set_timeout_with_callback_and_timeout_and_arguments_0(&resolve, ms);
    });
    let _ = JsFuture::from(promise).await;
}

/// A byte stream: a BYOB reader refilling one 1 MiB buffer (no JavaScript
/// garbage per chunk) where supported, else the default reader.
pub enum Chunks {
    Byob(web_sys::ReadableStreamByobReader, Option<js_sys::Uint8Array>),
    Default(web_sys::ReadableStreamDefaultReader),
}

impl Chunks {
    pub fn new(stream: &web_sys::ReadableStream) -> Chunks {
        match web_sys::ReadableStreamByobReader::new(stream) {
            Ok(r) => Chunks::Byob(r, Some(js_sys::Uint8Array::new_with_length(CHUNK))),
            Err(_) => Chunks::Default(stream.get_reader().unchecked_into()),
        }
    }

    /// The next bytes (a view valid until the next call), None at the end.
    async fn next(&mut self) -> Result<Option<js_sys::Uint8Array>, String> {
        let result = match self {
            Chunks::Byob(r, buffer) => {
                let view = buffer.take().ok_or("Read after the end")?;
                JsFuture::from(r.read_with_array_buffer_view(&view)).await.map_err(js)?
            }
            Chunks::Default(r) => JsFuture::from(r.read()).await.map_err(js)?,
        };
        let field = |k: &str| js_sys::Reflect::get(&result, &k.into()).map_err(js);
        if field("done")?.as_bool() == Some(true) {
            return Ok(None);
        }
        let bytes: js_sys::Uint8Array = field("value")?.unchecked_into();
        if let Chunks::Byob(_, buffer) = self {
            // The filled view's buffer was transferred to us: reuse it whole.
            *buffer = Some(js_sys::Uint8Array::new_with_byte_offset_and_length(&bytes.buffer(), 0, CHUNK));
        }
        Ok(Some(bytes))
    }

    pub fn cancel(&self) {
        let _ = match self {
            Chunks::Byob(r, _) => r.cancel(),
            Chunks::Default(r) => r.cancel(),
        };
    }
}

/// How a stream ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fed {
    /// The stream ended.
    End,
    /// Stop, another file, or damage that ends decoding.
    Stopped,
}

/// Decodes streams into one drive and publishes it to the player.
pub struct Loader<C: Fn() -> bool> {
    pub drive: Shared,
    shown: RwSignal<Option<Shared>, LocalStorage>,
    opened: RwSignal<u32>,
    status: RwSignal<String>,
    following: RwSignal<bool>,
    current: C,
    published: f64,
    slice: f64,
    progress: String,
    buffer: Vec<u8>,
    cache_enabled: bool,
    cache: Option<Cache>,
}

impl<C: Fn() -> bool> Loader<C> {
    pub fn new(
        drive: Shared,
        shown: RwSignal<Option<Shared>, LocalStorage>,
        opened: RwSignal<u32>,
        status: RwSignal<String>,
        following: RwSignal<bool>,
        current: C,
        cache_enabled: bool,
    ) -> Self {
        Loader { drive, shown, opened, status, following, current, cache_enabled, cache: None, published: f64::NEG_INFINITY, slice: now(), progress: String::new(), buffer: Vec::new() }
    }

    pub fn current(&self) -> bool {
        (self.current)()
    }

    pub async fn cached(
        &mut self,
        identity: &str,
        size: u64,
        read: impl AsyncFnMut(u64, usize) -> Option<Vec<u8>>,
    ) -> bool {
        if self.cache_enabled && self.current() {
            self.cache = Cache::open(identity, size, read).await;
            if let Some(cache) = &mut self.cache {
                if let Some(log) = cache.restore(&self.current).await {
                    self.drive.restore_cache(log);
                    return true;
                }
            }
        }
        false
    }

    pub async fn save(&self) -> String {
        match &self.cache {
            Some(cache) => cache.save(&self.drive, &self.current).await
                .unwrap_or_else(|| "Cache unavailable".into()),
            None => String::new(),
        }
    }

    /// Feeds `chunks` until it ends. `total` is the expected size of
    /// everything pushed so far plus this stream; `follow` marks a growing
    /// recording ("Following recorder" once caught up).
    pub async fn feed(&mut self, chunks: &mut Chunks, total: f64, follow: bool) -> Result<Fed, String> {
        loop {
            if now() - self.slice >= SLICE_MS {
                sleep(0).await;
                self.slice = now();
            }
            let next = chunks.next().await;
            if !self.current() {
                chunks.cancel();
                return Ok(Fed::Stopped);
            }
            let Some(bytes) = next? else {
                self.publish(follow, true);
                return Ok(Fed::End);
            };
            // One reused buffer: copy, decode, forget.
            self.buffer.resize(bytes.length() as usize, 0);
            bytes.copy_to(&mut self.buffer);
            self.drive.reading(|b| b.queue(&self.buffer));
            loop {
                let next = self.drive.reading(|b| b.next_block().map(|(block, bytes)| {
                    (block, expand_in_worker(bytes))
                }));
                let Some((block, task)) = next else { break };
                let expanded = match task {
                    Some(task) => task.await.ok().and_then(|v| v.dyn_into::<js_sys::Uint8Array>().ok()).map(|bytes| bytes.to_vec()),
                    None => None,
                };
                if !self.current() {
                    chunks.cancel();
                    return Ok(Fed::Stopped);
                }
                self.drive.reading(|b| b.consume(block, expanded));
            }
            if !self.drive.log().warning.is_empty() {
                chunks.cancel();
                self.publish(false, true);
                return Ok(Fed::Stopped);
            }
            let fraction = self.drive.received() as f64 / total.max(1.0);
            let tail = follow && fraction >= 1.0;
            let text = if tail { "Following recorder".to_string() } else { format!("Loading {}%", (fraction * 100.0).floor().min(99.0)) };
            if text != self.progress {
                self.status.set(text.clone());
                self.progress = text;
            }
            if tail && !self.following.get_untracked() {
                self.following.set(true);
            }
            self.publish(tail, false);
        }
    }

    /// Shows the growing log: every [`PUBLISH_MS`] once it holds 0.1 s
    /// (any length when following), or now with `force`.
    pub fn publish(&mut self, tail: bool, force: bool) {
        let t = now();
        let d = &self.drive;
        if !(force || t - self.published >= PUBLISH_MS) || !(d.duration() >= 0.1 || (tail && d.records() > 0)) {
            return;
        }
        self.published = t;
        if self.shown.with_untracked(Option::is_none) {
            self.opened.update(|o| *o += 1);
            self.shown.set(Some(d.clone()));
        } else {
            self.shown.update(|_| ());
        }
    }
}

/// Streams a local file (a snapshot: no following).
pub async fn read_file<C: Fn() -> bool>(file: &web_sys::File, loader: &mut Loader<C>) -> Result<Fed, String> {
    let identity = format!("local:{}:{}", file.last_modified(), file.name());
    let read = async |start, len| {
        let part = file.slice_with_f64_and_f64(start as f64, (start + len as u64) as f64).ok()?;
        let buf = JsFuture::from(part.array_buffer()).await.ok()?;
        Some(js_sys::Uint8Array::new(&buf).to_vec())
    };
    if loader.cached(&identity, file.size() as u64, read).await {
        return Ok(Fed::End);
    }
    if !loader.current() {
        return Ok(Fed::Stopped);
    }
    loader.feed(&mut Chunks::new(&file.stream()), file.size(), false).await
}

/// Transfer one block at a time. The worker runs the same bounded Rust
/// decoder (including block CRC); no extra fetch or compilation. The
/// main thread keeps the incremental record index for immediate seeks.
fn expand_in_worker(bytes: &[u8]) -> Option<JsFuture> {
    if bytes.len() < 32768 {
        return None;
    }
    let hook = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_EXPAND__".into()).ok()?;
    let result = hook.dyn_ref::<js_sys::Function>()?.call2(
        &JsValue::NULL, &wasm_bindgen::module(), &js_sys::Uint8Array::from(bytes)
    ).ok()?;
    Some(JsFuture::from(result.dyn_into::<js_sys::Promise>().ok()?))
}
