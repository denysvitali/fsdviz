//! A flat set of release assets. Packing and restoring follow exactly the
//! same references, without a second, country-sized table of offsets.
use crate::store::{named, objects, write, Result, Store};
use map_format::object::{hash, snapshot_id};
use map_format::pack::{layout, Position};
use map_format::proto::{Channel, Object, Snapshot, TileIndex};
use map_format::{Message, FORMAT};
use std::collections::BTreeSet;
use std::fs::{self, File};
use std::io::{Read, Write};
use std::path::Path;

pub enum Direction {
    Pack,
    Unpack,
}

use Direction::*;

struct Archive<'a> {
    store: &'a Store,
    dir: &'a Path,
    direction: Direction,
    file: Option<File>,
}

impl Archive<'_> {
    /// Objects arrive in file order. Only one frame in memory at a time.
    fn copy(&mut self, name: impl FnOnce() -> String, at: Position, object: &Object) -> Result<()> {
        if !object.valid() { return Err("invalid pack object".into()); }
        if at.offset == 0 {
            let path = self.dir.join(name());
            self.file = Some(match self.direction {
                Pack => File::create_new(&path),
                Unpack => File::open(&path),
            }.map_err(|e| format!("{}: {e}", path.display()))?);
        }
        let file = self.file.as_mut().ok_or("missing first frame")?;
        let path = self.store.root.join(object.path());
        let bytes = match self.direction {
            Pack => fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?,
            Unpack => {
                let mut bytes = vec![0; object.size as usize];
                file.read_exact(&mut bytes)?;
                bytes
            }
        };
        if bytes.len() != object.size as usize || hash(&bytes)[..] != object.sha256[..] {
            return Err(format!("damaged frame {}", object.path()).into());
        }
        match self.direction {
            Pack => file.write_all(&bytes)?,
            Unpack => write(&path, &bytes)?,
        }
        Ok(())
    }

    fn snapshot(&mut self, id: &str, done: &mut BTreeSet<Object>) -> Result<()> {
        let flat = self.dir.join(format!("snapshot-{}.pb", named(id)?));
        let loose = self.store.root.join(format!("snapshots/{id}.pb"));
        let (from, to) = match self.direction { Pack => (loose, flat), Unpack => (flat, loose) };
        let bytes = fs::read(&from).map_err(|e| format!("{}: {e}", from.display()))?;
        let snapshot = Snapshot::decode(&bytes[..])?;
        if snapshot_id(&bytes) != id || snapshot.format != FORMAT { return Err(format!("invalid snapshot {id}").into()); }
        let mut covered = BTreeSet::new();
        for shard in &snapshot.shards {
            let index = shard.index.as_ref().ok_or("missing shard index")?;
            // Unchanged shards of earlier snapshots share the same files.
            let fresh = done.insert(index.clone());
            if fresh {
                self.copy(|| Position::default().file(index), Position::default(), index)?;
            }
            let tiles: TileIndex = self.store.get(index)?;
            for (at, object) in layout(index, &tiles)? {
                covered.insert(object.clone());
                if fresh && object != index {
                    self.copy(|| at.file(index), at, object)?;
                }
            }
        }
        // Region indices and tiles hidden by overlapping regions are needed
        // for the next merge, never by a car. Keep them in their own stream.
        let mut next = Position::default();
        for index in snapshot.regions.iter().filter_map(|r| r.index.as_ref()) {
            if covered.insert(index.clone()) {
                let at = next.take(index)?;
                self.copy(|| format!("regions-v1-{id}-{}.zst", at.part), at, index)?;
            }
        }
        for index in snapshot.regions.iter().filter_map(|r| r.index.as_ref()) {
            let tiles: TileIndex = self.store.get(index)?;
            for object in tiles.tiles.iter().flat_map(objects) {
                if covered.insert(object.clone()) {
                    let at = next.take(object)?;
                    self.copy(|| format!("regions-v1-{id}-{}.zst", at.part), at, object)?;
                }
            }
        }
        write(&to, &bytes)?;
        Ok(())
    }
}

/// Publish the channel last, after all the snapshots it promises.
pub fn transfer(direction: Direction, store: &Store, dir: &Path, channel: &str) -> Result<()> {
    let flat = dir.join(format!("{}.fsdmap", named(channel)?));
    let loose = store.root.join(format!("channels/{channel}.pb"));
    let (from, to) = match direction {
        Pack => {
            fs::create_dir_all(dir)?;
            if fs::read_dir(dir)?.next().is_some() { return Err(format!("{} must be empty", dir.display()).into()); }
            (loose, flat)
        }
        Unpack => (flat, loose),
    };
    let bytes = fs::read(&from).map_err(|e| format!("{}: {e}", from.display()))?;
    let channel = Channel::decode(&bytes[..])?;
    let mut archive = Archive { store, dir, direction, file: None };
    let mut done = BTreeSet::new();
    for id in std::iter::once(&channel.snapshot).chain(&channel.previous) {
        archive.snapshot(id, &mut done)?;
        println!("{id}: {} distinct shards so far", done.len());
    }
    write(&to, &bytes)?;
    Ok(())
}
