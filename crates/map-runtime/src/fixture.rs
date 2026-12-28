//! Stores for tests and demos.
use crate::Memory;
use map_format::object::{seal, snapshot_id};
use map_format::proto::{Channel, Object, RenderTile, SemanticTile, Shard, Snapshot, TileEntry, TileIndex};
use map_format::{Message, TileId, FORMAT, SHARD, UNIT};
use std::collections::BTreeMap;

#[cfg(not(target_arch = "wasm32"))]
pub mod server;

/// A directory for one test, gone afterwards.
#[cfg(not(target_arch = "wasm32"))]
pub struct Temp(pub std::path::PathBuf);

#[cfg(not(target_arch = "wasm32"))]
impl Temp {
    pub fn new(name: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("map-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("a temporary directory");
        Self(dir)
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Packs tiles into a store whose channels `stable` and `rolling` name it.
pub fn store(render: impl IntoIterator<Item = RenderTile>, semantic: impl IntoIterator<Item = SemanticTile>) -> Memory {
    let mut out = Memory::default();
    let mut entries = BTreeMap::<TileId, TileEntry>::new();
    let put = |out: &mut Memory, (object, bytes): (Object, Vec<u8>)| {
        out.files.insert(object.path(), bytes);
        object
    };
    let entry = |id: TileId| TileEntry { z: id.z.into(), x: id.x, y: id.y, max_cm: 100_000, ..Default::default() };
    for tile in render {
        let id = TileId::new(tile.z as u8, tile.x, tile.y).expect("tile address");
        entries.entry(id).or_insert_with(|| entry(id)).render = Some(put(&mut out, seal(&tile)));
    }
    for tile in semantic {
        let id = TileId::new(UNIT, tile.x, tile.y).expect("tile address");
        entries.entry(id).or_insert_with(|| entry(id)).semantic = Some(put(&mut out, seal(&tile)));
    }
    let mut indices = BTreeMap::<TileId, TileIndex>::new();
    for (id, entry) in entries {
        indices.entry(id.ancestor(SHARD)).or_default().tiles.push(entry);
    }
    let shards = indices.into_iter().map(|(id, index)| Shard { x: id.x, y: id.y, index: Some(put(&mut out, seal(&index))) }).collect();
    publish(&mut out, &Snapshot { format: FORMAT, shards, ..Default::default() });
    out
}

/// Points both channels at a snapshot.
pub fn publish(store: &mut Memory, snapshot: &Snapshot) -> String {
    let bytes = snapshot.encode_to_vec();
    let id = snapshot_id(&bytes);
    store.files.insert(format!("snapshots/{id}.pb"), bytes);
    let channel = Channel { snapshot: id.clone(), previous: vec![] }.encode_to_vec();
    for name in ["stable", "rolling"] {
        store.files.insert(format!("channels/{name}.pb"), channel.clone());
    }
    id
}

/// The seekable form of a fixture, without the builder's region data.
pub fn packed(files: &Memory, channel: &str) -> Memory {
    let mut out = Memory::default();
    let bytes = &files.files[&format!("channels/{channel}.pb")];
    out.files.insert(format!("{channel}.fsdmap"), bytes.clone());
    let id = Channel::decode(&bytes[..]).unwrap().snapshot;
    let bytes = &files.files[&format!("snapshots/{id}.pb")];
    out.files.insert(format!("snapshot-{id}.pb"), bytes.clone());
    for shard in Snapshot::decode(&bytes[..]).unwrap().shards {
        let index = shard.index.unwrap();
        let tiles = index.open(&files.files[&index.path()]).unwrap();
        for (at, object) in map_format::pack::layout(&index, &tiles).unwrap() {
            let asset = out.files.entry(at.file(&index)).or_default();
            assert_eq!(asset.len(), at.offset as usize);
            asset.extend(&files.files[&object.path()]);
        }
    }
    out
}
