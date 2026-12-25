//! Browser-local cache. Always require the original file, or a current
//! authenticated listing plus a signed URL. Never store credentials or URLs.
use js_sys::{Reflect, Uint8Array};
use wasm_bindgen::prelude::*;
use xxhash_rust::xxh3::Xxh3;

use crate::log::{archive, Log, Packet};
use crate::render::frame::release_buffer;
use crate::ui::model::Drive;

#[wasm_bindgen(module = "/src/ui/view/cache.js")]
extern "C" {
    #[wasm_bindgen(catch, js_name = inspectCache)]
    async fn inspect_cache(key: &str) -> Result<JsValue, JsValue>;
    type PageReader;
    #[wasm_bindgen(constructor)]
    fn new(key: &str, generation: f64) -> PageReader;
    #[wasm_bindgen(method, catch)]
    async fn read(this: &PageReader, index: usize, next: Option<usize>) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = writePage)]
    async fn write_page(key: &str, generation: f64, index: usize, bytes: &Uint8Array, last: bool) -> Result<f64, JsValue>;
    #[wasm_bindgen(catch, js_name = clearCache)]
    async fn clear_cache() -> Result<(), JsValue>;
}

pub async fn clear() -> Result<(), String> {
    clear_cache().await.map_err(|_| "Could not clear replay cache".into())
}

const MAX_CACHE: usize = 512 << 20;

pub struct Cache {
    key: String,
    hash: u64,
    generation: f64,
    hit: bool,
}

impl Cache {
    // Include actual source samples in addition to name, modification time
    // and length. Range reads are small even over the car's connection.
    pub async fn open(
        identity: &str,
        size: u64,
        mut read: impl AsyncFnMut(u64, usize) -> Option<Vec<u8>>,
    ) -> Option<Self> {
        let mut h = Xxh3::new();
        h.update(&archive::VERSION.to_le_bytes());
        h.update(&size.to_le_bytes());
        h.update(identity.as_bytes());
        let n = size.min(16 << 10);
        for start in [0, (size - n) / 2, size - n] {
            let bytes = read(start, n as usize).await?;
            if bytes.len() != n as usize {
                return None;
            }
            h.update(&bytes);
            if size == n {
                break;
            }
        }
        let key = format!("{:032x}", h.digest128());
        let meta = inspect_cache(&key).await.ok()?;
        let generation = Reflect::get(&meta, &"generation".into()).ok()?.as_f64()?;
        let hit = Reflect::get(&meta, &"hit".into()).ok()?.as_bool()?;
        Some(Self { key, hash: h.digest(), generation, hit })
    }

    pub async fn restore(&mut self, current: impl Fn() -> bool) -> Option<Log> {
        if !self.hit {
            return None;
        }
        // Fail closed: never publish a partially restored cache.
        self.hit = false;
        let reader = PageReader::new(&self.key, self.generation);
        let mut log = Log::default();
        let mut total = 0;
        let mut page = vec![];
        let fixed = archive::restore_order();
        let index = |i: usize| fixed.get(i).copied().unwrap_or(i);
        let mut i = 0;
        while i < archive::pages(&log) {
            if !current() {
                return None;
            }
            let next = (i + 1 < archive::pages(&log)).then(|| index(i + 1));
            let bytes = reader.read(index(i), next).await.ok()?.dyn_into::<Uint8Array>().ok()?;
            let n = bytes.length() as usize;
            total += n;
            if n > archive::MAX_PAGE || total > MAX_CACHE {
                return None;
            }
            if page.len() < n {
                page.try_reserve_exact(n - page.len()).ok()?;
                page.resize(n, 0);
            }
            bytes.copy_to(&mut page[..n]);
            archive::restore(&mut log, self.hash, index(i), &page[..n])?;
            i += 1;
        }
        self.hit = true;
        Some(log)
    }

    pub async fn save(&self, drive: &Drive, current: impl Fn() -> bool) -> Option<String> {
        if self.hit {
            return Some("Restored cached replay".into());
        }
        if !drive.log().warning.is_empty() || drive.records() == 0 {
            return Some(String::new());
        }
        let mut total = 0;
        let mut page = vec![];
        // The packet index is usually the largest page. Growing the scratch
        // buffer one field at a time can leave several old allocations in
        // Wasm memory, which can never shrink. Leave room for page headers.
        let packets = drive.records().min((archive::MAX_PAGE / size_of::<Packet>()) as u64);
        let capacity = (packets as usize * size_of::<Packet>()).next_power_of_two();
        page.try_reserve_exact(capacity).ok()?;
        let mut generation = self.generation;
        let mut stored = 0.0;
        let pages = archive::pages(&drive.log());
        for i in 0..pages {
            if !current() {
                return None;
            }
            archive::pack(&drive.log(), self.hash, i, &mut page)?;
            total += page.len();
            if total > MAX_CACHE {
                return Some("Too large to cache".into());
            }
            let bytes = Uint8Array::from(page.as_slice());
            let result = write_page(&self.key, generation, i, &bytes, i + 1 == pages).await;
            release_buffer(bytes);
            stored += result.ok()?;
            if i == 0 {
                generation += 1.0;
            }
        }
        Some(format!("Saved replay cache · {:.1} MiB", stored / 1048576.0))
    }
}
