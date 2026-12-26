//! Streaming a recording into the drive chunk by chunk (never the whole
//! file in memory), publishing the growing log to the player. Sources: a
//! local file ([`read_file`], prefetched random-access slices with timeout
//! and retry) or the network (`remote.rs`).
use std::collections::VecDeque;

use leptos::prelude::*;
use wasm_bindgen::{JsCast, JsValue};
use wasm_bindgen_futures::JsFuture;

use super::{cache::Cache, Shared, Shown};
use crate::log::block::Block;
use crate::render::frame::{race_timeout, release_buffer, Expansion};
use crate::render::now_ms;

mod chunks;
pub use chunks::Chunks;

/// How often a load publishes the growing log to the UI.
const PUBLISH_MS: f64 = 250.0;
/// Longest uninterrupted main-thread work before yielding to the browser:
/// keeps playback responsive without stalling behind 4 ms timer clamps.
const SLICE_MS: f64 = 16.0;
const FILE_TIMEOUT_MS: i32 = 15_000;

pub fn js(e: JsValue) -> String {
    e.as_string()
        .or_else(|| e.dyn_ref::<js_sys::Error>().map(|e| String::from(e.message())))
        .unwrap_or_else(|| format!("{e:?}"))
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

/// How a stream ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fed {
    /// The stream ended.
    End,
    /// Stop, another file, or damage that ends decoding.
    Stopped,
}

/// Why decoding ends before the stream does.
enum Halt {
    Unreadable(String),
    /// Stop, or another file.
    Replaced,
    /// Damage or a lack of memory. The decoded prefix stays.
    Damaged,
}

struct InFlight {
    block: Block,
    raw: Vec<u8>,
    task: Option<Expansion>,
}

/// Decodes streams into one drive and publishes it to the player.
pub struct Loader<C: Fn() -> bool> {
    pub drive: Shared,
    shown: Shown,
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
    pub fn new(
        drive: Shared,
        shown: Shown,
        status: RwSignal<String>,
        following: RwSignal<bool>,
        heartbeat: StoredValue<f64>,
        current: C,
        cache_enabled: bool,
    ) -> Self {
        Loader {
            drive,
            shown,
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
        self.heartbeat.set_value(now_ms());
    }

    // A long cache operation is making progress as long as pages complete.
    // Only the active reader may reset the shared stall timer.
    fn cache_progress(&self) -> bool {
        if !self.current() {
            return false;
        }
        self.touch();
        true
    }

    pub async fn cached(
        &mut self,
        identity: &str,
        size: u64,
        read: impl AsyncFnMut(u64, usize) -> Option<Vec<u8>>,
    ) -> bool {
        if !self.cache_enabled || !self.cache_progress() {
            return false;
        }
        let Some(mut cache) = Cache::open(identity, size, read).await else { return false };
        let log = cache.restore(|| self.cache_progress()).await;
        self.cache = Some(cache);
        let Some(log) = log else { return false };
        if !self.cache_progress() {
            return false;
        }
        self.drive.restore_cache(log);
        true
    }

    pub async fn save(&self) -> String {
        self.touch();
        match &self.cache {
            Some(cache) => cache
                .save(&self.drive, || self.cache_progress())
                .await
                .unwrap_or_else(|| "Cache unavailable".into()),
            None => String::new(),
        }
    }

    /// Forgets the work so far if waiting since `start` ran through the
    /// event loop (letting paint/rAF run).
    fn waited(&mut self, start: f64) {
        if now_ms() - start >= 0.5 {
            self.work_ms = 0.0;
        }
    }

    fn undamaged(&self) -> Result<(), Halt> {
        if self.drive.log().warning.is_empty() { Ok(()) } else { Err(Halt::Damaged) }
    }

    /// Hands queued blocks to the workers, up to `limit` at a time.
    fn dispatch(&mut self, queue: &mut VecDeque<InFlight>, limit: usize) -> Result<(), Halt> {
        let work_start = now_ms();
        while queue.len() < limit {
            let mut raw_buf = self.raw_pool.pop().unwrap_or_default();
            let next = self.drive.reading(|b| {
                b.take_block_with(|block, frame| {
                    raw_buf.clear();
                    if raw_buf.try_reserve_exact(frame.len()).is_err() {
                        return None;
                    }
                    raw_buf.extend_from_slice(frame);
                    let task = Expansion::start(frame);
                    Some((block, task))
                })
            });
            match next {
                Some(Some((block, task))) => {
                    queue.push_back(InFlight { block, raw: raw_buf, task });
                }
                Some(None) => {
                    self.drive.reading(|b| b.stop_with("Browser memory limit reached"));
                    return Err(Halt::Damaged);
                }
                None => {
                    self.raw_pool.push(raw_buf);
                    break;
                }
            }
        }
        self.work_ms += now_ms() - work_start;
        Ok(())
    }

    async fn yield_if_busy(&mut self) {
        if self.work_ms >= SLICE_MS {
            yield_now().await;
            self.work_ms = 0.0;
        }
    }

    async fn consume_one(&mut self, mut item: InFlight) -> Result<(), Halt> {
        let mut expanded_len: Option<usize> = None;
        if let Some(task) = item.task.take() {
            let wait_start = now_ms();
            let res = task.receive().await;
            self.waited(wait_start);
            if let Some((bytes, transferred)) = res {
                let work_start = now_ms();
                let len = bytes.length() as usize;
                if self.expanded.len() < len {
                    let extra = len - self.expanded.len();
                    if self.expanded.try_reserve_exact(extra).is_err() {
                        self.raw_pool.push(item.raw);
                        self.drive.reading(|b| b.stop_with("Browser memory limit reached"));
                        return Err(Halt::Damaged);
                    }
                    self.expanded.resize(len, 0);
                }
                bytes.copy_to(&mut self.expanded[..len]);
                if transferred { release_buffer(bytes); }
                expanded_len = Some(len);
                self.work_ms += now_ms() - work_start;
            }
        }
        self.touch();
        if !self.current() {
            self.raw_pool.push(item.raw);
            return Err(Halt::Replaced);
        }
        let work_start = now_ms();
        let slice = expanded_len.map(|n| &self.expanded[..n]);
        self.drive.reading(|b| b.consume_block(item.block, &item.raw, slice));
        self.raw_pool.push(item.raw);
        self.work_ms += now_ms() - work_start;
        self.yield_if_busy().await;
        self.undamaged()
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
        let res = self.decode(chunks, total, follow).await;
        self.expanded = Vec::new();
        self.raw_pool.clear();
        if let Err(halt) = res {
            if let Halt::Unreadable(e) = halt {
                return Err(e);
            }
            chunks.cancel();
            if matches!(halt, Halt::Damaged) {
                self.publish(false, true);
            }
            return Ok(Fed::Stopped);
        }
        self.publish(follow, true);
        Ok(Fed::End)
    }

    async fn decode(&mut self, chunks: &mut Chunks, total: f64, follow: bool) -> Result<(), Halt> {
        let limit = expand_limit();
        let mut queue: VecDeque<InFlight> = VecDeque::with_capacity(limit);
        loop {
            self.yield_if_busy().await;
            self.touch();
            let wait_start = now_ms();
            let next = chunks.next().await;
            self.waited(wait_start);
            self.touch();
            if !self.current() {
                return Err(Halt::Replaced);
            }
            let Some(bytes) = next.map_err(Halt::Unreadable)? else { break };
            let work_start = now_ms();
            let len = bytes.length() as usize;
            let ok = self.drive.reading(|b| b.try_queue_into(len, |dst| bytes.copy_to(dst)));
            // File slices are ours. A stream can reuse the same backing
            // buffer for its next read (especially BYOB).
            if matches!(chunks, Chunks::Slice { .. }) {
                release_buffer(bytes);
            }
            self.work_ms += now_ms() - work_start;
            if !ok {
                return Err(Halt::Damaged);
            }
            self.dispatch(&mut queue, limit)?;
            // Keep the worker pipeline saturated: only drain once full (or on
            // single-worker hosts), dispatching each replacement immediately.
            while queue.len() >= limit {
                let Some(item) = queue.pop_front() else { break };
                self.consume_one(item).await?;
                self.dispatch(&mut queue, limit)?;
                self.update_progress(total, follow);
            }
            self.undamaged()?;
            self.update_progress(total, follow);
        }
        // Drain remaining complete blocks while keeping workers busy.
        loop {
            self.dispatch(&mut queue, limit)?;
            let Some(item) = queue.pop_front() else { return Ok(()) };
            self.consume_one(item).await?;
            self.update_progress(total, follow);
        }
    }

    /// Shows the growing log: every [`PUBLISH_MS`] once it holds 0.1 s
    /// (any length when following), or now with `force`.
    pub fn publish(&mut self, tail: bool, force: bool) {
        let t = now_ms();
        let d = &self.drive;
        if !(force || t - self.published >= PUBLISH_MS) || !(d.duration() >= 0.1 || (tail && d.records() > 0)) {
            return;
        }
        self.published = t;
        self.shown.show(d);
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
