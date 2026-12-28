//! The map on a page: a store on the web, and a worker that unpacks its tiles
//! and pictures. The host lends both, or there is no map:
//!
//! - `__FSDVIZ_MAPS__`: the address of the store.
//! - `__FSDVIZ_MAP__`: `{ worker(module): Worker, picture(module, name): Promise<Uint8Array> }`.
//!   The worker answers each message with `decodeMap`, a picture went through
//!   `decodePicture` (src/map.worker.ts).
use super::{Budget, Decoder, Map, Piece, Pictures, Renderer, Select, World};
use js_sys::{Function, Promise, Reflect, Uint8Array};
use map_render::{Picture, PICTURES};
use std::cell::RefCell;
use std::rc::Rc;
use wasm_bindgen::prelude::*;
use wasm_bindgen_futures::{spawn_local, JsFuture};

type Slot = Rc<RefCell<Option<Pictures>>>;

#[derive(Default)]
pub struct Opening(Option<Slot>);

fn hook(name: &str) -> Option<(JsValue, Function)> {
    let host = Reflect::get(&js_sys::global(), &"__FSDVIZ_MAP__".into()).ok().filter(|h| h.is_object())?;
    let call = Reflect::get(&host, &name.into()).ok()?.dyn_into().ok()?;
    Some((host, call))
}

async fn pictures() -> Option<Pictures> {
    let (host, ask) = hook("picture")?;
    let asked: Vec<_> = PICTURES.iter().map(|name| Some(JsFuture::from(Promise::resolve(&ask.call2(&host, &wasm_bindgen::module(), &(*name).into()).ok()?)))).collect::<Option<_>>()?;
    let mut out = vec![];
    for reply in asked {
        let bytes: Uint8Array = reply.await.ok()?.dyn_into().ok()?;
        let mut size = [0; 8];
        bytes.subarray(0, 8).copy_to(&mut size);
        out.push(Picture { size: bytemuck::cast(size), rgba: bytes.subarray(8, bytes.length()).to_vec() });
    }
    out.try_into().ok()
}

impl Opening {
    /// Call each frame until there is a world.
    pub fn poll(&mut self, r: &Renderer) -> Option<World> {
        let base = crate::scenery::regional::maps_address()?;
        let slot = self.0.get_or_insert_with(|| {
            let slot = Slot::default();
            let to = slot.clone();
            spawn_local(async move {
                let found = pictures().await;
                *to.borrow_mut() = found;
            });
            slot
        });
        let pictures = slot.borrow_mut().take()?;
        let (host, worker) = hook("worker")?;
        let worker = worker.call1(&host, &wasm_bindgen::module()).ok()?.dyn_into().ok()?;
        let budget = Budget { gpu: 224 << 20, cpu: 96 << 20, requests: 6 };
        let map = Map::new(Box::new(map_runtime::Http::new(&base)), Select::Channel("rolling".into()), budget, Decoder::worker(worker, true));
        Some(World::new(r, map, &pictures))
    }
}

/// Unpacks a tile in the worker of `__FSDVIZ_MAP__`.
#[wasm_bindgen(js_name = decodeMap)]
pub fn decode_map(request: &[u8]) -> Vec<u8> {
    map_runtime::answer::<Piece>(request)
}

/// Width, height and pixels of a WebP. Empty for another file.
#[wasm_bindgen(js_name = decodePicture)]
pub fn decode_picture(file: &[u8]) -> Vec<u8> {
    super::decoded(file).map(|words| bytemuck::cast_slice(&words).to_vec()).unwrap_or_default()
}
