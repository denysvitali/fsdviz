//! Resolve the same object paths as a loose store. Learn from verified
//! snapshots and indices on disk too: a warm start may need only one tile.
use map_format::pack::{layout, Position};
use map_format::proto::{Object, Snapshot, TileIndex};
use map_format::{Message, FORMAT};
use std::collections::{HashMap, HashSet};
use std::ops::Range;
use std::sync::{Arc, Mutex, PoisonError};

#[derive(Clone, Debug)]
pub struct Span {
    pub asset: Arc<str>,
    pub bytes: Range<u32>,
}

#[derive(Default)]
struct Book {
    indices: HashMap<String, Object>,
    read: HashSet<String>,
    frames: HashMap<[u8; 32], Span>,
}

pub struct Packs {
    channel: String,
    book: Mutex<Book>,
}

impl Packs {
    pub fn new(channel: &str) -> Self {
        Self { channel: channel.into(), book: Mutex::default() }
    }

    fn book(&self) -> std::sync::MutexGuard<'_, Book> {
        self.book.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub fn metadata(&self, path: &str) -> Option<String> {
        if let Some(id) = path.strip_prefix("snapshots/") {
            return super::is_id(id.strip_suffix(".pb")?).then(|| format!("snapshot-{id}"));
        }
        if path.strip_prefix("channels/")?.strip_suffix(".pb")? == self.channel {
            Some(format!("{}.fsdmap", self.channel))
        } else {
            None
        }
    }

    pub fn observe(&self, path: &str, bytes: &[u8]) {
        if path.starts_with("snapshots/") {
            let Ok(snapshot) = Snapshot::decode(bytes) else { return };
            if snapshot.format != FORMAT { return; }
            let mut book = self.book();
            for index in snapshot.shards.into_iter().filter_map(|s| s.index.filter(Object::valid)) {
                book.indices.insert(index.path(), index);
            }
            return;
        }
        let index = {
            let book = self.book();
            let Some(index) = book.indices.get(path).filter(|_| !book.read.contains(path)) else { return };
            index.clone()
        };
        // All of this runs on a worker, outside the queue and book locks.
        let Ok(tiles) = index.open::<TileIndex>(bytes) else { return };
        let Ok(entries) = layout(&index, &tiles) else { return };
        let mut asset = Arc::<str>::from("");
        let mut frames: Vec<([u8; 32], Span)> = Vec::with_capacity(entries.len());
        for (at, object) in entries {
            if at.offset == 0 {
                asset = at.file(&index).into();
            }
            let Ok(key) = object.sha256.as_slice().try_into() else { return };
            frames.push((key, Span { asset: asset.clone(), bytes: at.offset..at.offset + object.size }));
        }
        let mut book = self.book();
        book.frames.extend(frames);
        book.read.insert(path.into());
    }

    pub fn span(&self, path: &str) -> Option<Span> {
        let name = path.strip_prefix("objects/")?.get(3..)?;
        if name.len() != 64 || !name.is_ascii() { return None; }
        let mut key = [0; 32];
        for (i, byte) in key.iter_mut().enumerate() {
            *byte = u8::from_str_radix(&name[2*i..2*i+2], 16).ok()?;
        }
        let book = self.book();
        if let Some(index) = book.indices.get(path) {
            return Some(Span { asset: Position::default().file(index).into(), bytes: 0..index.size });
        }
        book.frames.get(&key).cloned()
    }
}
