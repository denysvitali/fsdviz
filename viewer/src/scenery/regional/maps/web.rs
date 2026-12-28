//! `globalThis.__FSDVIZ_MAPS__`: the address of a store, set before the
//! viewer starts.
use super::{details, Files, SemanticTile, Store};
use crate::scenery::{details::Details, web, TileId};
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;
use std::task::Poll;
use wasm_bindgen_futures::spawn_local;

const LOADING: usize = 2;
/// Tiles to remember, most of them missing.
const TILES: usize = 64;

pub fn base() -> Option<Rc<str>> {
    thread_local! {
        static BASE: Option<Rc<str>> = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_MAPS__".into()).ok()
            .and_then(|v| v.as_string()).filter(|s| !s.is_empty()).map(|s| format!("{}/", s.trim_end_matches('/')).into());
    }
    BASE.with(Clone::clone)
}

pub fn configured() -> bool {
    base().is_some()
}

/// Asks the store what it covers: the shards that have anything.
pub async fn covered() -> Vec<(u32, u32)> {
    let Some(base) = base() else { return vec![] };
    Store::open(Server(base)).await.map_or(vec![], |s| s.shards.into_keys().collect())
}

struct Server(Rc<str>);

impl Files for Server {
    async fn get(&self, path: &str, max: usize) -> Option<Vec<u8>> {
        // Only a channel ever changes.
        web::file(&format!("{}{path}", self.0), max, path.starts_with("channels/")).await
    }
}

enum Entry {
    Loading,
    Read(Box<SemanticTile>),
    Missing,
}

#[derive(Default)]
enum Opened {
    #[default]
    No,
    Opening,
    Yes(Option<Rc<Store<Server>>>),
}

#[derive(Default)]
struct Shared {
    store: Opened,
    tiles: HashMap<TileId, Entry>,
}

#[derive(Default)]
pub struct Maps(Rc<RefCell<Shared>>);

impl Maps {
    /// Draw again soon: a request runs.
    pub fn loading(&self) -> bool {
        let s = self.0.borrow();
        matches!(s.store, Opened::Opening) || s.tiles.values().any(|t| matches!(t, Entry::Loading))
    }

    pub fn poll(&mut self, id: TileId) -> Poll<Option<Details>> {
        let Some(base) = base() else { return Poll::Ready(None) };
        let mut s = self.0.borrow_mut();
        let store = match &s.store {
            Opened::No => {
                s.store = Opened::Opening;
                let shared = self.0.clone();
                spawn_local(async move {
                    let store = Store::open(Server(base)).await.map(Rc::new);
                    shared.borrow_mut().store = Opened::Yes(store);
                });
                return Poll::Pending;
            }
            Opened::Opening => return Poll::Pending,
            Opened::Yes(None) => return Poll::Ready(None),
            Opened::Yes(Some(store)) => store.clone(),
        };
        if !store.shards.contains_key(&super::shard(id)) { return Poll::Ready(None); }
        match s.tiles.get(&id) {
            Some(Entry::Loading) => return Poll::Pending,
            Some(Entry::Missing) => return Poll::Ready(None),
            Some(Entry::Read(_)) => {
                let Some(Entry::Read(tile)) = s.tiles.remove(&id) else { return Poll::Pending };
                let found = details(&tile);
                if found.is_none() { s.tiles.insert(id, Entry::Missing); }
                return Poll::Ready(found);
            }
            None => {}
        }
        if s.tiles.values().filter(|t| matches!(t, Entry::Loading)).count() < LOADING {
            // A jump leaves some behind that nobody asks for again.
            let unread = s.tiles.values().filter(|t| matches!(t, Entry::Read(_))).count();
            if unread > 4 || s.tiles.len() >= TILES { s.tiles.retain(|_, t| matches!(t, Entry::Loading)); }
            s.tiles.insert(id, Entry::Loading);
            let shared = self.0.clone();
            spawn_local(async move {
                let tile = store.read(id).await.map_or(Entry::Missing, |t| Entry::Read(Box::new(t)));
                shared.borrow_mut().tiles.insert(id, tile);
            });
        }
        Poll::Pending
    }
}
