//! Where the bytes of a map store come from.
use std::collections::HashMap;

#[cfg(not(target_arch = "wasm32"))]
mod folder;
#[cfg(target_arch = "wasm32")]
mod http;
#[cfg(not(target_arch = "wasm32"))]
pub use folder::Folder;
#[cfg(target_arch = "wasm32")]
pub use http::Http;

pub type RequestId = u64;

#[derive(Clone, Debug, PartialEq)]
pub enum Fetched {
    Bytes(Vec<u8>),
    /// The store works but doesn't have it.
    Missing,
    /// Worth another try.
    Failed,
}

/// Never blocks: start a request, then poll for it.
pub trait MapSource {
    /// `path` is relative to the store's root. More than `max` bytes fail.
    fn start(&mut self, request: RequestId, path: &str, max: u32);
    /// Its result may still arrive.
    fn cancel(&mut self, request: RequestId);
    fn poll(&mut self, done: &mut Vec<(RequestId, Fetched)>);
    /// What came for `path` was damaged: bypass caches the next time.
    fn distrust(&mut self, _path: &str) {}
}

/// Files in memory, for fixtures.
#[derive(Clone, Default)]
pub struct Memory {
    pub files: HashMap<String, Vec<u8>>,
    done: Vec<(RequestId, Fetched)>,
}

impl MapSource for Memory {
    fn start(&mut self, request: RequestId, path: &str, max: u32) {
        let fetched = match self.files.get(path) {
            Some(bytes) if bytes.len() <= max as usize => Fetched::Bytes(bytes.clone()),
            Some(_) => Fetched::Failed,
            None => Fetched::Missing,
        };
        self.done.push((request, fetched));
    }

    fn cancel(&mut self, request: RequestId) {
        self.done.retain(|(id, _)| *id != request);
    }

    fn poll(&mut self, done: &mut Vec<(RequestId, Fetched)>) {
        done.append(&mut self.done);
    }
}
