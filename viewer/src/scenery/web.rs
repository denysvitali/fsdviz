//! Browser tile fetcher: CORS `fetch` without credentials or referrer,
//! OpenFreeMap's TileJSON resolved once (again after its build expires),
//! and a persistent Cache API copy for providers that allow it, capped
//! at [`PERSIST_BYTES`] (oldest out first; secure contexts only).
//! Google tiles (the user's own key, [`super::google`]) stay in memory
//! and the HTTP cache only; the key goes to tile.googleapis.com only.
use super::cache::{Fetched, TileKey, TileSource, MAX_TILE_BYTES};
use super::google::{self, Admit, Client};
use super::tile::{google_session_url, google_tile_url, openfreemap_template, Google, Source, TileId, MAX_TILEJSON, OPENFREEMAP_TILEJSON};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use wasm_bindgen::{JsCast, JsValue};
use wasm_bindgen_futures::{spawn_local, JsFuture};

#[wasm_bindgen::prelude::wasm_bindgen(module = "/src/scenery/overture.js")]
extern "C" {
    #[wasm_bindgen(catch, js_name = overtureTile)]
    async fn overture_tile(theme: &str, z: u8, x: u32, y: u32) -> Result<JsValue, JsValue>;
}

#[wasm_bindgen::prelude::wasm_bindgen(module = "/src/scenery/canopy.js")]
extern "C" {
    #[wasm_bindgen(catch, js_name = canopyTile)]
    async fn canopy_tile(x: u32, y: u32) -> Result<JsValue, JsValue>;
}

pub const PERSIST_BYTES: usize = 64 << 20;
const PERSIST_ENTRIES: usize = 1024;
const CACHE: &str = "fsd-scenery-v1";
const INDEX: &str = "fsd-scenery-index";
/// Wait before asking for the TileJSON again after a failure.
const RETRY_MS: f64 = 60_000.0;

/// A map store that takes longer counts as missing.
const FILE_MS: u32 = 10_000;

enum Template {
    Unknown,
    Resolving,
    Ready(String),
    Failed { until: f64 },
}

struct Shared {
    done: Vec<(TileKey, Fetched)>,
    template: Template,
    /// OpenFreeMap tiles waiting for the TileJSON.
    waiting: Vec<TileKey>,
    persist: bool,
    google: Client,
    /// Google tiles waiting for a session.
    google_waiting: Vec<TileKey>,
}

/// Largest Google error or session body read.
const GOOGLE_SMALL: usize = 64 << 10;

pub struct WebSource(Rc<RefCell<Shared>>);

impl WebSource {
    /// `persist` keeps OpenFreeMap and SWISSIMAGE tiles across visits.
    pub fn new(persist: bool) -> Self {
        let google = Client::with_usage(google::storage::usage());
        WebSource(Rc::new(RefCell::new(Shared {
            done: Vec::new(),
            template: Template::Unknown,
            waiting: Vec::new(),
            persist,
            google,
            google_waiting: Vec::new(),
        })))
    }
}

impl TileSource for WebSource {
    fn google(&self) -> Google {
        let now = js_sys::Date::now();
        let mut s = self.0.borrow_mut();
        let (mode, reason) = s.google.mode(&google::settings(), now);
        let today = s.google.usage.today(google::utc_day(now));
        google::update_status(|st| (st.mode, st.reason, st.today) = (mode, reason, today));
        mode
    }

    fn fetch(&mut self, key: TileKey) {
        let shared = self.0.clone();
        if key.source == Source::Google {
            return admit(&shared, key);
        }
        let theme = match key.source {
            Source::Overture => Some("buildings"),
            Source::OvertureBase => Some("base"),
            Source::OvertureRoads => Some("transportation"),
            _ => None,
        };
        if theme.is_some() || key.source == Source::Canopy {
            spawn_local(async move {
                let TileId { z, x, y } = key.tile;
                let answer = match theme {
                    Some(theme) => overture_tile(theme, z, x, y).await,
                    None => canopy_tile(x, y).await,
                };
                let result = match answer {
                    Ok(value) if value.is_undefined() => Fetched::Missing,
                    // Both loaders return a Uint8Array. Constructing another would copy it.
                    Ok(value) => value.dyn_into().map(take_bytes).map_or(Fetched::Failed, Fetched::Ok),
                    Err(_) => Fetched::Failed,
                };
                shared.borrow_mut().done.push((key, result));
            });
            return;
        }
        if key.source != Source::OpenFreeMap {
            let persist = shared.borrow().persist && key.source.persistable();
            if let Some(url) = key.source.url(key.tile, None) {
                spawn_local(tile(shared, key, url, persist));
            }
            return;
        }
        let mut s = shared.borrow_mut();
        match &s.template {
            Template::Ready(t) => {
                let url = key.source.url(key.tile, Some(t));
                let persist = s.persist;
                drop(s);
                if let Some(url) = url {
                    spawn_local(tile(shared.clone(), key, url, persist));
                }
            }
            Template::Resolving => s.waiting.push(key),
            Template::Failed { until } if js_sys::Date::now() < *until => s.done.push((key, Fetched::Failed)),
            Template::Unknown | Template::Failed { .. } => {
                s.template = Template::Resolving;
                s.waiting.push(key);
                drop(s);
                spawn_local(resolve(shared.clone()));
            }
        }
    }

    fn poll(&mut self, done: &mut Vec<(TileKey, Fetched)>) {
        done.append(&mut self.0.borrow_mut().done);
    }
}

fn window() -> Option<web_sys::Window> {
    web_sys::window()
}

/// Starts, queues or refuses a Google tile ([`Client::admit`]).
fn admit(shared: &Rc<RefCell<Shared>>, key: TileKey) {
    let settings = google::settings();
    let key_in_use = settings.active().map_or(String::new(), |a| a.0.to_string());
    let mut s = shared.borrow_mut();
    let admit = s.google.admit(&settings, js_sys::Date::now());
    if matches!(admit, Admit::Go(_)) {
        google::storage::save_usage(s.google.usage);
    }
    match admit {
        Admit::Go(token) => {
            drop(s);
            spawn_local(google_tile(shared.clone(), key, google_tile_url(key.tile, &token, &key_in_use)));
        }
        Admit::Create => {
            s.google_waiting.push(key);
            drop(s);
            spawn_local(create_session(shared.clone(), key_in_use));
        }
        Admit::Wait => s.google_waiting.push(key),
        Admit::Refuse => s.done.push((key, Fetched::Refused)),
    }
}

async fn create_session(shared: Rc<RefCell<Shared>>, key: String) {
    let tag = window().and_then(|w| w.navigator().language()).unwrap_or_default();
    let (language, region) = google::locale(&tag);
    let body = google::session_request(&language, &region);
    let (status, reply) = request(&google_session_url(&key), Some(&body), GOOGLE_SMALL).await.unwrap_or((0, Vec::new()));
    let waiting = {
        let mut s = shared.borrow_mut();
        s.google.session_created(js_sys::Date::now(), status, &reply);
        std::mem::take(&mut s.google_waiting)
    };
    for key in waiting {
        admit(&shared, key);
    }
}

async fn google_tile(shared: Rc<RefCell<Shared>>, key: TileKey, url: String) {
    let (status, body) = request(&url, None, MAX_TILE_BYTES).await.unwrap_or((0, Vec::new()));
    let mut s = shared.borrow_mut();
    let fetched = s.google.tile_answered(js_sys::Date::now(), status, &body);
    s.done.push((key, fetched));
}

/// A CORS request without cookies, JSON when posting.
async fn send(url: &str, referrer: web_sys::ReferrerPolicy, post: Option<&str>) -> Result<web_sys::Response, JsValue> {
    let init = web_sys::RequestInit::new();
    init.set_mode(web_sys::RequestMode::Cors);
    init.set_credentials(web_sys::RequestCredentials::Omit);
    init.set_referrer_policy(referrer);
    if let Some(body) = post {
        init.set_method("POST");
        init.set_body(&JsValue::from_str(body));
        let headers = web_sys::Headers::new()?;
        headers.set("Content-Type", "application/json")?;
        init.set_headers(&headers);
    }
    let window = window().ok_or("no window")?;
    Ok(JsFuture::from(window.fetch_with_str_and_init(url, &init)).await?.unchecked_into())
}

/// A Google request, with the page's origin as referrer (keys restricted by
/// HTTP referrer need it). Error bodies are read too (Google's error status).
async fn request(url: &str, post: Option<&str>, max: usize) -> Result<(u16, Vec<u8>), JsValue> {
    let response = send(url, web_sys::ReferrerPolicy::StrictOrigin, post).await?;
    let status = response.status();
    let max = if status == 200 { max } else { GOOGLE_SMALL };
    Ok(body(&response, max).await?.map_or((413, Vec::new()), |b| (status, b)))
}

/// GET without a referrer: (status, body), body capped at `max`.
pub(super) async fn get(url: &str, max: usize) -> Result<(u16, Vec<u8>), JsValue> {
    let response = send(url, web_sys::ReferrerPolicy::NoReferrer, None).await?;
    let status = response.status();
    if status != 200 {
        return Ok((status, Vec::new()));
    }
    Ok(body(&response, max).await?.map_or((413, Vec::new()), |b| (200, b)))
}

/// Part of a map store. `changes` asks the server whether it did.
pub async fn file(url: &str, max: usize, changes: bool) -> Option<Vec<u8>> {
    let init = web_sys::RequestInit::new();
    init.set_credentials(web_sys::RequestCredentials::Omit);
    init.set_referrer_policy(web_sys::ReferrerPolicy::NoReferrer);
    init.set_cache(if changes { web_sys::RequestCache::NoCache } else { web_sys::RequestCache::ForceCache });
    init.set_signal(Some(&web_sys::AbortSignal::timeout_with_u32(FILE_MS)));
    let fetched = JsFuture::from(window()?.fetch_with_str_and_init(url, &init)).await.ok()?;
    let response: web_sys::Response = fetched.dyn_into().ok()?;
    if response.status() != 200 { return None; }
    body(&response, max).await.ok()?
}

async fn body(response: &web_sys::Response, max: usize) -> Result<Option<Vec<u8>>, JsValue> {
    let buffer = JsFuture::from(response.array_buffer()?).await?;
    let bytes = js_sys::Uint8Array::new(&buffer);
    Ok((bytes.length() as usize <= max).then(|| take_bytes(bytes)))
}

/// The tile loaders and Response.arrayBuffer() give us fresh buffers.
fn take_bytes(bytes: js_sys::Uint8Array) -> Vec<u8> {
    let data = bytes.to_vec();
    crate::render::frame::release_buffer(bytes);
    data
}

async fn resolve(shared: Rc<RefCell<Shared>>) {
    let template = match get(OPENFREEMAP_TILEJSON, MAX_TILEJSON).await {
        Ok((200, json)) => openfreemap_template(&json).ok(),
        _ => None,
    };
    let (waiting, persist) = {
        let mut s = shared.borrow_mut();
        s.template = match &template {
            Some(t) => Template::Ready(t.clone()),
            None => Template::Failed { until: js_sys::Date::now() + RETRY_MS },
        };
        (std::mem::take(&mut s.waiting), s.persist)
    };
    for key in waiting {
        match template.as_deref().and_then(|t| key.source.url(key.tile, Some(t))) {
            Some(url) => spawn_local(tile(shared.clone(), key, url, persist)),
            None => shared.borrow_mut().done.push((key, Fetched::Failed)),
        }
    }
}

async fn tile(shared: Rc<RefCell<Shared>>, key: TileKey, url: String, persist: bool) {
    let store = if persist { open().await } else { None };
    if let Some(bytes) = match &store {
        Some(cache) => cached(cache, &url).await,
        None => None,
    } {
        shared.borrow_mut().done.push((key, Fetched::Ok(bytes)));
        return;
    }
    let fetched = match get(&url, MAX_TILE_BYTES).await {
        Ok((200, bytes)) => {
            if let (Some(cache), false) = (&store, bytes.is_empty()) {
                keep(cache, &url, &bytes);
            }
            Fetched::Ok(bytes)
        }
        // A retired OpenFreeMap build: resolve the TileJSON again.
        Ok((404, _)) if key.source == Source::OpenFreeMap => {
            let mut s = shared.borrow_mut();
            if matches!(&s.template, Template::Ready(t) if url.starts_with(t.split("{z}").next().unwrap_or_default())) {
                s.template = Template::Unknown;
            }
            Fetched::Failed
        }
        Ok((204 | 400 | 404 | 410 | 413, _)) => Fetched::Missing,
        _ => Fetched::Failed,
    };
    shared.borrow_mut().done.push((key, fetched));
}

async fn open() -> Option<web_sys::Cache> {
    let caches = window()?.caches().ok()?;
    JsFuture::from(caches.open(CACHE)).await.ok().map(JsCast::unchecked_into)
}

async fn cached(cache: &web_sys::Cache, url: &str) -> Option<Vec<u8>> {
    let hit = JsFuture::from(cache.match_with_str(url)).await.ok()?;
    let response: web_sys::Response = hit.dyn_into().ok()?;
    body(&response, MAX_TILE_BYTES).await.ok().flatten().filter(|b| !b.is_empty())
}

/// Stored URLs and sizes, oldest first, and their total.
type Stored = (VecDeque<(String, usize)>, usize);

thread_local! {
    /// Mirrored in localStorage.
    static STORED: RefCell<Option<Stored>> = const { RefCell::new(None) };
}

fn storage() -> Option<web_sys::Storage> {
    window()?.local_storage().ok().flatten()
}

/// Stores a copy and evicts the oldest beyond the caps.
fn keep(cache: &web_sys::Cache, url: &str, bytes: &[u8]) {
    let mut copy = bytes.to_vec();
    let Ok(response) = web_sys::Response::new_with_opt_u8_array(Some(&mut copy)) else { return };
    let _ = cache.put_with_str(url, &response);
    STORED.with(|stored| {
        let mut stored = stored.borrow_mut();
        let (entries, total) = stored.get_or_insert_with(|| {
            let list: Vec<(String, usize)> = storage()
                .and_then(|s| s.get_item(INDEX).ok().flatten())
                .and_then(|j| serde_json::from_str(&j).ok())
                .unwrap_or_default();
            let total = list.iter().map(|e| e.1).sum();
            (list.into(), total)
        });
        if entries.iter().any(|e| e.0 == url) {
            return;
        }
        entries.push_back((url.to_owned(), bytes.len()));
        *total += bytes.len();
        while *total > PERSIST_BYTES || entries.len() > PERSIST_ENTRIES {
            let Some((old, size)) = entries.pop_front() else { break };
            *total -= size;
            let _ = cache.delete_with_str(&old);
        }
        if let (Some(s), Ok(json)) = (storage(), serde_json::to_string(entries)) {
            let _ = s.set_item(INDEX, &json);
        }
    });
}
