//! The map on a page: a store on the web, and a worker that unpacks its tiles
//! and pictures. The host lends both, or there is no map:
//!
//! - `__FSDVIZ_MAPS__`: the address of the store.
//! - `__FSDVIZ_MAP__`: `{ worker(module): Worker, picture(module, name): Promise<Uint8Array> }`.
//!   The worker answers each message with `decodeMap`, a picture went through
//!   `decodePicture` (src/map.worker.ts).
use super::{Budget, Decoder, Map, Piece, Ready, Renderer, Select, State, World, CHANNEL};
use map_format::TileId;
use js_sys::{Function, Promise, Reflect, Uint8Array};
use map_render::PICTURES;
use std::cell::RefCell;
use std::future::Future;
use std::rc::Rc;
use wasm_bindgen::prelude::*;
use wasm_bindgen_futures::{spawn_local, JsFuture};

type Slot<T> = Rc<RefCell<Option<T>>>;

/// Memory for a map only where there is one: pictures, tiles and shaders wait
/// until the store turns out to cover the car.
#[derive(Default)]
pub struct Opening {
    /// Until it covers the car it only asks for the snapshot.
    map: Option<Map<Piece>>,
    pictures: Option<Slot<Vec<Uint8Array>>>,
    /// Something is on its way.
    pending: bool,
}

fn address() -> Option<Rc<str>> {
    thread_local! {
        static BASE: Option<Rc<str>> = Reflect::get(&js_sys::global(), &"__FSDVIZ_MAPS__".into()).ok()
            .and_then(|v| v.as_string()).filter(|s| !s.is_empty()).map(|s| format!("{}/", s.trim_end_matches('/')).into());
    }
    BASE.with(Clone::clone)
}

fn ask<T: 'static>(slot: &mut Option<Slot<T>>, reply: impl Future<Output = Option<T>> + 'static) -> Slot<T> {
    slot.get_or_insert_with(|| {
        let slot = Slot::default();
        let to = slot.clone();
        spawn_local(async move {
            let found = reply.await;
            *to.borrow_mut() = found;
        });
        slot
    }).clone()
}

fn hook(name: &str) -> Option<(JsValue, Function)> {
    let host = Reflect::get(&js_sys::global(), &"__FSDVIZ_MAP__".into()).ok().filter(|h| h.is_object())?;
    let call = Reflect::get(&host, &name.into()).ok()?.dyn_into().ok()?;
    Some((host, call))
}

async fn pictures() -> Option<Vec<Uint8Array>> {
    let (host, picture) = hook("picture")?;
    let asked: Vec<_> = PICTURES.iter().map(|name| Some(JsFuture::from(Promise::resolve(&picture.call2(&host, &wasm_bindgen::module(), &(*name).into()).ok()?)))).collect::<Option<_>>()?;
    let mut out = vec![];
    // One that broke is grey.
    for reply in asked { out.push(reply.await.ok().and_then(|p| p.dyn_into().ok()).unwrap_or_default()); }
    Some(out)
}

/// One of them, only when its turn comes: this memory never shrinks.
fn unfold(bytes: Uint8Array) -> Ready {
    let picture = Ready::read(&bytes.to_vec());
    // Else tens of megabytes wait for the garbage collector.
    let _ = bytes.buffer().transfer_with_length(0);
    picture.unwrap_or_else(|| Ready::new(1, &map_render::Picture { size: [4, 4], rgba: vec![128; 64] }))
}

impl Opening {
    /// Whether the page brings what it takes. Not whether there is a map here.
    pub fn possible() -> bool {
        address().is_some() && hook("worker").is_some()
    }

    pub fn pending(&self) -> bool {
        self.pending
    }

    /// Call each frame until there is a world. `car` is in radians.
    pub fn poll(&mut self, r: &Renderer, car: Option<(f64, f64)>) -> Option<World> {
        let base = address()?;
        if self.map.is_none() {
            let (host, worker) = hook("worker")?;
            // It opens with the first tile.
            let worker = worker.call1(&host, &wasm_bindgen::module()).ok()?.unchecked_into();
            // Phones say how little they have. Unpacking may take eight times a
            // tile's size, and what the streets are a quarter of all: with less, a
            // dense town never tells.
            let memory = Reflect::get(&js_sys::global(), &"navigator".into()).and_then(|n| Reflect::get(&n, &"deviceMemory".into())).ok().and_then(|v| v.as_f64());
            let small = memory.is_some_and(|gb| gb <= 4.) || r.budget().max_texture < 2048;
            let budget = Budget { gpu: if small { 96 } else { 192 } << 20, cpu: 96 << 20, requests: 3 };
            self.map = Some(Map::new(Box::new(map_runtime::Http::new(&base)), Select::Channel(CHANNEL.into()), budget, Decoder::worker(worker, true)));
        }
        let map = self.map.as_mut()?;
        self.pending = true;
        let (lat, lon) = car?;
        if map.snapshot().is_none() {
            let eye = map_format::geo::ecef(lat, lon, 0.);
            map.update(&map_runtime::View::new(eye, eye.normalize()), crate::render::now_ms());
            self.pending = map.state() == State::Loading;
        }
        let here = TileId::containing(lat, lon, map_format::SHARD);
        let covered = map.snapshot()?.shards.iter().any(|s| (s.x, s.y) == (here.x, here.y));
        self.pending = covered;
        if !covered { return None; }
        ask(&mut self.pictures, pictures());
        self.pending = false;
        Some(World::new(r, self.map.take()?).fetching(Source(base)))
    }

    /// Hands over the pictures once they are there.
    pub fn dress(&mut self, world: &mut World) {
        if world.dressed { return; }
        let come = self.pictures.as_ref().and_then(|p| p.borrow_mut().take());
        if let Some(pictures) = come { world.dress(pictures.into_iter().map(unfold)); }
    }
}

/// Where the look-ahead gets its tiles: the browser's cache keeps them.
pub struct Source(Rc<str>);

impl Source {
    pub fn ahead(&self, snapshot: &map_format::proto::Snapshot) -> super::Ahead {
        super::Ahead::new(Box::new(map_runtime::Http::new(&self.0)), Decoder::inline(1.), snapshot, Default::default())
    }

    pub fn refresh(&self, _place: (f64, f64)) {}
}

/// Unpacks a tile in the worker of `__FSDVIZ_MAP__`.
#[wasm_bindgen(js_name = decodeMap)]
pub fn decode_map(request: &[u8]) -> Vec<u8> {
    map_runtime::answer::<Piece>(request)
}

/// A picture for the map from its file, by its name in PICTURES of map-render.
/// Empty if it is none.
#[wasm_bindgen(js_name = decodePicture)]
pub fn decode_picture(name: &str, file: &[u8]) -> Vec<u8> {
    PICTURES.iter().position(|p| *p == name).and_then(|i| super::ready(i, file)).map(|p| p.write()).unwrap_or_default()
}
