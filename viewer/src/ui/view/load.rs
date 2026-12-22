//! Streaming a recording into the drive chunk by chunk (never the whole
//! file in memory), publishing the growing log to the player. Sources: a
//! local file ([`read_file`], prefetched random-access slices with timeout
//! and retry) or the network (`remote.rs`).
use std::collections::VecDeque;

use leptos::prelude::*;
use wasm_bindgen::{JsCast, JsValue};
use wasm_bindgen_futures::JsFuture;

use super::{cache::Cache, Shared};
use crate::log::block::Block;
use crate::render::frame::race_timeout;

/// How often a load publishes the growing log to the UI.
const PUBLISH_MS: f64 = 250.0;
/// Longest uninterrupted main-thread work before yielding to the browser:
/// keeps playback responsive without stalling behind 4 ms timer clamps.
const SLICE_MS: f64 = 16.0;
/// Bytes per remote BYOB read into the reused buffer.
const CHUNK: u32 = 1 << 20;
/// Bytes per prefetched local file slice (2 MiB ≈ 3–4 compressed blocks).
const FILE_CHUNK: u64 = 2 << 20;
const FILE_TIMEOUT_MS: i32 = 15_000;
const STREAM_TIMEOUT_MS: i32 = 30_000;
const FILE_RETRIES: u32 = 2;
const MAX_EMPTY_READS: u32 = 16;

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

/// Yields one macrotask without HTML5's 4 ms nested `setTimeout` clamp,
/// letting paint, rAF and input handlers run between decode slices.
async fn yield_now() {
    let Ok(channel) = web_sys::MessageChannel::new() else {
        sleep(0).await;
        return;
    };
    let (p1, p2) = (channel.port1(), channel.port2());
    let promise = js_sys::Promise::new(&mut |resolve, _| {
        p1.set_onmessage(Some(&resolve));
        let _ = p2.post_message(&JsValue::UNDEFINED);
    });
    let _ = JsFuture::from(promise).await;
    p1.set_onmessage(None);
    p1.close();
    p2.close();
}

/// A byte stream: prefetched random-access slices for local files (immune to
/// ReadableStream BYOB stalls on mobile/SAF and retryable on hiccups), or a
/// timeout-protected ReadableStream reader for network responses.
pub enum Chunks {
    Slice {
        file: web_sys::File,
        size: u64,
        offset: u64,
        pending: Option<(u64, js_sys::Promise)>,
    },
    Byob {
        reader: web_sys::ReadableStreamByobReader,
        buffer: Option<js_sys::Uint8Array>,
        empty: u32,
    },
    Default {
        reader: web_sys::ReadableStreamDefaultReader,
        empty: u32,
    },
}

impl Chunks {
    pub fn file(file: web_sys::File) -> Chunks {
        let size = file.size().max(0.0) as u64;
        Chunks::Slice { file, size, offset: 0, pending: None }
    }

    pub fn new(stream: &web_sys::ReadableStream) -> Chunks {
        match web_sys::ReadableStreamByobReader::new(stream) {
            Ok(reader) => Chunks::Byob {
                reader,
                buffer: Some(js_sys::Uint8Array::new_with_length(CHUNK)),
                empty: 0,
            },
            Err(_) => Chunks::Default {
                reader: stream.get_reader().unchecked_into(),
                empty: 0,
            },
        }
    }

    fn slice_promise(file: &web_sys::File, start: u64, size: u64) -> Result<js_sys::Promise, String> {
        let end = (start + FILE_CHUNK).min(size);
        let part = file.slice_with_f64_and_f64(start as f64, end as f64).map_err(js)?;
        Ok(part.array_buffer())
    }

    /// The next bytes (a view valid until the next call), None at the end.
    async fn next(&mut self) -> Result<Option<js_sys::Uint8Array>, String> {
        match self {
            Chunks::Slice { file, size, offset, pending } => {
                if *offset >= *size {
                    *pending = None;
                    return Ok(None);
                }
                let start = *offset;
                let mut attempt = 0;
                loop {
                    let promise = match pending.take().filter(|(at, _)| *at == start) {
                        Some((_, p)) => p,
                        None => Self::slice_promise(file, start, *size)?,
                    };
                    match race_timeout(promise, FILE_TIMEOUT_MS, "File read timed out").await {
                        Ok(buf) => {
                            let bytes = js_sys::Uint8Array::new(buf.unchecked_ref());
                            let len = bytes.length() as u64;
                            if len == 0 {
                                return Err("File read ended early".into());
                            }
                            *offset = start + len;
                            if *offset < *size {
                                if let Ok(next_p) = Self::slice_promise(file, *offset, *size) {
                                    // Mark prefetched promise handled so a transient rejection before
                                    // the next iteration never triggers an unhandledrejection event.
                                    thread_local! {
                                        static NOOP: wasm_bindgen::closure::Closure<dyn FnMut(JsValue)> =
                                            wasm_bindgen::closure::Closure::new(|_| {});
                                    }
                                    NOOP.with(|cb| {
                                        let _ = next_p.catch(cb);
                                    });
                                    *pending = Some((*offset, next_p));
                                }
                            }
                            return Ok(Some(bytes));
                        }
                        Err(_) if attempt < FILE_RETRIES => {
                            attempt += 1;
                            sleep(100 * attempt as i32).await;
                        }
                        Err(err) => return Err(err),
                    }
                }
            }
            Chunks::Byob { reader, buffer, empty } => loop {
                let view = buffer.take().ok_or("Read after the end")?;
                let result = match race_timeout(
                    reader.read_with_array_buffer_view(&view),
                    STREAM_TIMEOUT_MS,
                    "Stream timed out",
                )
                .await
                {
                    Ok(v) => v,
                    Err(e) => {
                        let _ = reader.cancel();
                        return Err(e);
                    }
                };
                let field = |k: &str| js_sys::Reflect::get(&result, &k.into()).map_err(js);
                if field("done")?.as_bool() == Some(true) {
                    return Ok(None);
                }
                let bytes: js_sys::Uint8Array = field("value")?.unchecked_into();
                let backing = bytes.buffer();
                let cap = backing.byte_length();
                *buffer = Some(if cap > 0 {
                    js_sys::Uint8Array::new_with_byte_offset_and_length(&backing, 0, cap.min(CHUNK))
                } else {
                    js_sys::Uint8Array::new_with_length(CHUNK)
                });
                if bytes.length() == 0 {
                    *empty += 1;
                    if *empty > MAX_EMPTY_READS {
                        let _ = reader.cancel();
                        return Err("Stream stalled".into());
                    }
                    continue;
                }
                *empty = 0;
                return Ok(Some(bytes));
            },
            Chunks::Default { reader, empty } => loop {
                let result = match race_timeout(reader.read(), STREAM_TIMEOUT_MS, "Stream timed out").await {
                    Ok(v) => v,
                    Err(e) => {
                        let _ = reader.cancel();
                        return Err(e);
                    }
                };
                let field = |k: &str| js_sys::Reflect::get(&result, &k.into()).map_err(js);
                if field("done")?.as_bool() == Some(true) {
                    return Ok(None);
                }
                let bytes: js_sys::Uint8Array = field("value")?.unchecked_into();
                if bytes.length() == 0 {
                    *empty += 1;
                    if *empty > MAX_EMPTY_READS {
                        let _ = reader.cancel();
                        return Err("Stream stalled".into());
                    }
                    continue;
                }
                *empty = 0;
                return Ok(Some(bytes));
            },
        }
    }

    pub fn cancel(&mut self) {
        match self {
            Chunks::Slice { pending, .. } => *pending = None,
            Chunks::Byob { reader, .. } => {
                let _ = reader.cancel();
            }
            Chunks::Default { reader, .. } => {
                let _ = reader.cancel();
            }
        }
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

struct InFlight {
    block: Block,
    raw: Vec<u8>,
    task: Option<JsFuture>,
}

/// Decodes streams into one drive and publishes it to the player.
pub struct Loader<C: Fn() -> bool> {
    pub drive: Shared,
    shown: RwSignal<Option<Shared>, LocalStorage>,
    opened: RwSignal<u32>,
    status: RwSignal<String>,
    following: RwSignal<bool>,
    heartbeat: StoredValue<f64>,
    current: C,
    published: f64,
    work_ms: f64,
    progress: String,
    expanded: Vec<u8>,
    raw_pool: Vec<Vec<u8>>,
    cache_enabled: bool,
    cache: Option<Cache>,
}

impl<C: Fn() -> bool> Loader<C> {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        drive: Shared,
        shown: RwSignal<Option<Shared>, LocalStorage>,
        opened: RwSignal<u32>,
        status: RwSignal<String>,
        following: RwSignal<bool>,
        heartbeat: StoredValue<f64>,
        current: C,
        cache_enabled: bool,
    ) -> Self {
        Loader {
            drive,
            shown,
            opened,
            status,
            following,
            heartbeat,
            current,
            cache_enabled,
            cache: None,
            published: f64::NEG_INFINITY,
            work_ms: 0.0,
            progress: String::new(),
            expanded: Vec::new(),
            raw_pool: Vec::new(),
        }
    }

    pub fn current(&self) -> bool {
        (self.current)()
    }

    pub fn touch(&self) {
        self.heartbeat.set_value(now());
    }

    pub async fn cached(
        &mut self,
        identity: &str,
        size: u64,
        read: impl AsyncFnMut(u64, usize) -> Option<Vec<u8>>,
    ) -> bool {
        self.touch();
        if self.cache_enabled && self.current() {
            self.cache = Cache::open(identity, size, read).await;
            self.touch();
            if let Some(cache) = &mut self.cache {
                if let Some(log) = cache.restore(&self.current).await {
                    self.touch();
                    self.drive.restore_cache(log);
                    return true;
                }
            }
        }
        false
    }

    pub async fn save(&self) -> String {
        self.touch();
        match &self.cache {
            Some(cache) => cache
                .save(&self.drive, &self.current)
                .await
                .unwrap_or_else(|| "Cache unavailable".into()),
            None => String::new(),
        }
    }

    fn dispatch(&mut self, queue: &mut VecDeque<InFlight>, limit: usize) -> bool {
        while queue.len() < limit {
            let mut raw_buf = self.raw_pool.pop().unwrap_or_default();
            let next = self.drive.reading(|b| {
                b.take_block_with(|block, frame| {
                    raw_buf.clear();
                    if raw_buf.try_reserve_exact(frame.len()).is_err() {
                        return None;
                    }
                    raw_buf.extend_from_slice(frame);
                    let task = expand_in_worker(frame);
                    Some((block, task))
                })
            });
            match next {
                Some(Some((block, task))) => {
                    queue.push_back(InFlight { block, raw: raw_buf, task });
                }
                Some(None) => {
                    self.drive.reading(|b| b.stop_with("Browser memory limit reached"));
                    return false;
                }
                None => {
                    self.raw_pool.push(raw_buf);
                    break;
                }
            }
        }
        true
    }

    async fn yield_if_busy(&mut self) {
        if self.work_ms >= SLICE_MS {
            yield_now().await;
            self.work_ms = 0.0;
        }
    }

    async fn consume_one(&mut self, mut item: InFlight) -> bool {
        let mut expanded_len: Option<usize> = None;
        if let Some(task) = item.task.take() {
            let wait_start = now();
            let res = task.await;
            // A real worker turnaround ran through the event loop (letting paint/rAF run).
            if now() - wait_start >= 0.5 {
                self.work_ms = 0.0;
            }
            if let Ok(v) = res {
                if let Ok(bytes) = v.dyn_into::<js_sys::Uint8Array>() {
                    let work_start = now();
                    let len = bytes.length() as usize;
                    if self.expanded.len() < len {
                        let extra = len - self.expanded.len();
                        if self.expanded.try_reserve_exact(extra).is_err() {
                            self.raw_pool.push(item.raw);
                            self.drive.reading(|b| b.stop_with("Browser memory limit reached"));
                            return true;
                        }
                        self.expanded.resize(len, 0);
                    }
                    bytes.copy_to(&mut self.expanded[..len]);
                    expanded_len = Some(len);
                    self.work_ms += now() - work_start;
                }
            }
        }
        self.touch();
        if !self.current() {
            self.raw_pool.push(item.raw);
            return false;
        }
        let work_start = now();
        let slice = expanded_len.map(|n| &self.expanded[..n]);
        self.drive.reading(|b| b.consume_block(item.block, &item.raw, slice));
        self.raw_pool.push(item.raw);
        self.work_ms += now() - work_start;
        self.yield_if_busy().await;
        true
    }

    fn update_progress(&mut self, total: f64, follow: bool) {
        let fraction = self.drive.received() as f64 / total.max(1.0);
        let tail = follow && fraction >= 1.0;
        let text = if tail {
            "Following recorder".to_string()
        } else {
            format!("Loading {}%", (fraction * 100.0).floor().min(99.0))
        };
        if text != self.progress {
            self.status.set(text.clone());
            self.progress = text;
        }
        if tail && !self.following.get_untracked() {
            self.following.set(true);
        }
        self.publish(tail, false);
    }

    /// Feeds `chunks` until it ends. `total` is the expected size of
    /// everything pushed so far plus this stream; `follow` marks a growing
    /// recording ("Following recorder" once caught up).
    pub async fn feed(&mut self, chunks: &mut Chunks, total: f64, follow: bool) -> Result<Fed, String> {
        let res = self.feed_inner(chunks, total, follow).await;
        self.expanded = Vec::new();
        self.raw_pool.clear();
        res
    }

    async fn feed_inner(&mut self, chunks: &mut Chunks, total: f64, follow: bool) -> Result<Fed, String> {
        let limit = expand_limit();
        let mut queue: VecDeque<InFlight> = VecDeque::with_capacity(limit);
        loop {
            self.yield_if_busy().await;
            self.touch();
            let wait_start = now();
            let next = chunks.next().await;
            if now() - wait_start >= 0.5 {
                self.work_ms = 0.0;
            }
            self.touch();
            if !self.current() {
                chunks.cancel();
                return Ok(Fed::Stopped);
            }
            let Some(bytes) = next? else {
                // Drain remaining complete blocks while keeping workers busy.
                loop {
                    if !self.dispatch(&mut queue, limit) {
                        self.publish(false, true);
                        return Ok(Fed::Stopped);
                    }
                    let Some(item) = queue.pop_front() else { break };
                    if !self.consume_one(item).await {
                        return Ok(Fed::Stopped);
                    }
                    if !self.drive.log().warning.is_empty() {
                        self.publish(false, true);
                        return Ok(Fed::Stopped);
                    }
                    self.update_progress(total, follow);
                }
                self.publish(follow, true);
                return Ok(Fed::End);
            };
            let work_start = now();
            let len = bytes.length() as usize;
            let ok = self.drive.reading(|b| b.try_queue_into(len, |dst| bytes.copy_to(dst)));
            self.work_ms += now() - work_start;
            if !ok {
                chunks.cancel();
                self.publish(false, true);
                return Ok(Fed::Stopped);
            }
            let work_start = now();
            let dispatched = self.dispatch(&mut queue, limit);
            self.work_ms += now() - work_start;
            if !dispatched {
                chunks.cancel();
                self.publish(false, true);
                return Ok(Fed::Stopped);
            }
            // Keep the worker pipeline saturated: only drain once full (or on
            // single-worker hosts), dispatching each replacement immediately.
            while queue.len() >= limit {
                let Some(item) = queue.pop_front() else { break };
                if !self.consume_one(item).await {
                    chunks.cancel();
                    return Ok(Fed::Stopped);
                }
                if !self.drive.log().warning.is_empty() {
                    chunks.cancel();
                    self.publish(false, true);
                    return Ok(Fed::Stopped);
                }
                let work_start = now();
                let dispatched = self.dispatch(&mut queue, limit);
                self.work_ms += now() - work_start;
                if !dispatched {
                    chunks.cancel();
                    self.publish(false, true);
                    return Ok(Fed::Stopped);
                }
                self.update_progress(total, follow);
            }
            if !self.drive.log().warning.is_empty() {
                chunks.cancel();
                self.publish(false, true);
                return Ok(Fed::Stopped);
            }
            self.update_progress(total, follow);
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
        let buf = race_timeout(part.array_buffer(), FILE_TIMEOUT_MS, "File read timed out").await.ok()?;
        Some(js_sys::Uint8Array::new(&buf).to_vec())
    };
    if loader.cached(&identity, file.size() as u64, read).await {
        return Ok(Fed::End);
    }
    if !loader.current() {
        return Ok(Fed::Stopped);
    }
    loader.feed(&mut Chunks::file(file.clone()), file.size(), false).await
}

fn expand_limit() -> usize {
    js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_EXPAND_LIMIT__".into())
        .ok()
        .and_then(|v| v.as_f64())
        .map_or(1, |n| (n as usize).clamp(1, 4))
}

/// Transfer one block at a time to the worker pool. Workers run the same
/// bounded Rust decoder (including block CRC); no extra fetch or compilation.
/// The main thread keeps the incremental record index for immediate seeks.
fn expand_in_worker(bytes: &[u8]) -> Option<JsFuture> {
    if bytes.len() < 32768 {
        return None;
    }
    let hook = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_EXPAND__".into()).ok()?;
    let result = hook
        .dyn_ref::<js_sys::Function>()?
        .call2(&JsValue::NULL, &wasm_bindgen::module(), &js_sys::Uint8Array::from(bytes))
        .ok()?;
    Some(JsFuture::from(result.dyn_into::<js_sys::Promise>().ok()?))
}
