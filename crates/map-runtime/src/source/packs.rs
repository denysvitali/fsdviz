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

/// Split a store address into its directory prefix (ending with `/`, or empty
/// for a bare relative filename) and an optional channel name when pointing at
/// `<channel>.fsdmap` (with or without a trailing `/`).
#[cfg(any(target_arch = "wasm32", test))]
pub(crate) fn parse_url(base: &str) -> (String, Option<&str>) {
    let trimmed = base.trim_end_matches('/');
    if let Some(stem) = trimmed.strip_suffix(".fsdmap") {
        let (dir, channel) = match stem.rsplit_once('/') {
            Some((dir, channel)) => (format!("{dir}/"), channel),
            None => (String::new(), stem),
        };
        if !channel.is_empty() && channel.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-') {
            return (dir, Some(channel));
        }
    }
    (format!("{trimmed}/"), None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::object::{hex, seal};
    use map_format::proto::{RenderTile, Shard, TileEntry};

    #[test]
    fn parses_fsdmap_and_loose_urls() {
        assert_eq!(parse_url("https://maps.example/dir/rolling.fsdmap"), ("https://maps.example/dir/".into(), Some("rolling")));
        assert_eq!(parse_url("https://maps.example/dir/rolling.fsdmap/"), ("https://maps.example/dir/".into(), Some("rolling")));
        assert_eq!(parse_url("https://maps.example/ch-1.fsdmap"), ("https://maps.example/".into(), Some("ch-1")));
        assert_eq!(parse_url("rolling.fsdmap"), (String::new(), Some("rolling")));
        assert_eq!(parse_url("https://maps.example/dir/"), ("https://maps.example/dir/".into(), None));
        assert_eq!(parse_url("./maps"), ("./maps/".into(), None));
        assert_eq!(parse_url("https://maps.example/.fsdmap"), ("https://maps.example/.fsdmap/".into(), None));
        assert_eq!(parse_url("https://maps.example/bad_name.fsdmap"), ("https://maps.example/bad_name.fsdmap/".into(), None));
    }

    #[test]
    fn observes_snapshot_and_index_to_resolve_spans() {
        let packs = Packs::new("rolling");
        assert_eq!(packs.metadata("channels/rolling.pb").as_deref(), Some("rolling.fsdmap"));
        assert_eq!(packs.metadata("channels/other.pb"), None);
        assert_eq!(packs.metadata("snapshots/0123456789abcdef0123.pb").as_deref(), Some("snapshot-0123456789abcdef0123.pb"));
        assert_eq!(packs.metadata("snapshots/not-a-valid-id.pb"), None);

        let (render, _) = seal(&RenderTile { z: 16, x: 1, y: 2, ..Default::default() });
        let tiles = TileIndex {
            tiles: vec![TileEntry { z: 16, x: 1, y: 2, render: Some(render.clone()), ..Default::default() }],
        };
        let (index, index_bytes) = seal(&tiles);
        let snapshot = Snapshot {
            format: FORMAT,
            shards: vec![Shard { x: 0, y: 0, index: Some(index.clone()) }],
            ..Default::default()
        };

        assert!(packs.span(&index.path()).is_none());
        packs.observe("snapshots/0123456789abcdef0123.pb", &snapshot.encode_to_vec());
        let expected_asset = format!("tiles-v1-{}-0.zst", hex(&index.sha256));
        let index_span = packs.span(&index.path()).expect("index span");
        assert_eq!(&*index_span.asset, expected_asset);
        assert_eq!(index_span.bytes, 0..index.size);

        assert!(packs.span(&render.path()).is_none());
        packs.observe(&index.path(), &index_bytes);
        let render_span = packs.span(&render.path()).expect("render span");
        assert_eq!(&*render_span.asset, expected_asset);
        assert_eq!(render_span.bytes, index.size..index.size + render.size);
    }
}
