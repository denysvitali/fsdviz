//! Snapshots on disk. Files appear whole or not at all, objects never change,
//! and a channel moves last: whoever reads along sees one snapshot or the
//! other.
use map_format::object::{seal, snapshot_id, Error as Broken};
use map_format::proto::{Channel, Object, Region, Shard, Snapshot, TileEntry, TileIndex};
use map_format::{Message, TileId, FORMAT, SHARD};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::{fs, io};

pub type Error = Box<dyn std::error::Error + Send + Sync>;
pub type Result<T> = std::result::Result<T, Error>;

pub struct Store {
    pub root: PathBuf,
}

/// By rename, so that a reader or a crash never meets half a file.
pub fn write(path: &Path, bytes: &[u8]) -> io::Result<()> {
    fs::create_dir_all(path.parent().expect("a file in a directory"))?;
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let stage = path.with_file_name(format!(".{name}.{}-{:?}", std::process::id(), std::thread::current().id()));
    fs::write(&stage, bytes)?;
    fs::rename(&stage, path)
}

/// Channel names and snapshot ids end up in paths.
pub fn named(name: &str) -> Result<&str> {
    let ok = (1..=64).contains(&name.len()) && name.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-');
    ok.then_some(name).ok_or_else(|| format!("bad name {name:?}").into())
}

pub fn tile(entry: &TileEntry) -> Option<TileId> {
    TileId::new(u8::try_from(entry.z).ok()?, entry.x, entry.y)
}

pub fn objects(entry: &TileEntry) -> impl Iterator<Item = &Object> {
    [&entry.render, &entry.semantic, &entry.debug].into_iter().flatten()
}

impl Store {
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    pub fn put(&self, message: &impl Message) -> Result<Object> {
        let (object, bytes) = seal(message);
        let path = self.root.join(object.path());
        if !path.is_file() { write(&path, &bytes)?; }
        Ok(object)
    }

    pub fn has(&self, object: &Object) -> bool {
        fs::metadata(self.root.join(object.path())).is_ok_and(|m| m.len() == u64::from(object.size))
    }

    pub fn get<M: Message + Default>(&self, object: &Object) -> Result<M> {
        let path = self.root.join(object.path());
        let bytes = fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        object.open(&bytes).map_err(|e: Broken| format!("{}: {e}", path.display()).into())
    }

    pub fn snapshot(&self, id: &str) -> Result<Snapshot> {
        let path = self.root.join(format!("snapshots/{}.pb", named(id)?));
        let bytes = fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        if snapshot_id(&bytes) != id { return Err(format!("snapshot {id} is damaged").into()); }
        let snapshot = Snapshot::decode(&bytes[..])?;
        if snapshot.format != FORMAT { return Err(format!("snapshot {id} has format {}, not {FORMAT}", snapshot.format).into()); }
        Ok(snapshot)
    }

    pub fn put_snapshot(&self, snapshot: &Snapshot) -> Result<String> {
        let bytes = snapshot.encode_to_vec();
        let id = snapshot_id(&bytes);
        write(&self.root.join(format!("snapshots/{id}.pb")), &bytes)?;
        Ok(id)
    }

    /// None if there is no such channel yet.
    pub fn channel(&self, name: &str) -> Result<Option<Channel>> {
        match fs::read(self.root.join(format!("channels/{}.pb", named(name)?))) {
            Ok(bytes) => Ok(Some(Channel::decode(&bytes[..])?)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(e.into()),
        }
    }

    /// Points a channel at a snapshot in this store, also an earlier one.
    pub fn point(&self, name: &str, id: &str) -> Result<()> {
        for object in self.reachable(&self.snapshot(id)?)? {
            if !self.has(&object) { return Err(format!("snapshot {id} lacks {}", object.path()).into()); }
        }
        let old = self.channel(name)?.unwrap_or_default();
        let mut previous = old.previous;
        previous.insert(0, old.snapshot);
        previous.retain(|p| p != id && !p.is_empty());
        let mut seen = BTreeSet::new();
        previous.retain(|p| seen.insert(p.clone()));
        let channel = Channel { snapshot: id.into(), previous };
        Ok(write(&self.root.join(format!("channels/{}.pb", named(name)?)), &channel.encode_to_vec())?)
    }

    /// Every object a snapshot needs, the indices included.
    pub fn reachable(&self, snapshot: &Snapshot) -> Result<BTreeSet<Object>> {
        let mut all = BTreeSet::new();
        let indices = snapshot.shards.iter().filter_map(|s| s.index.as_ref()).chain(snapshot.regions.iter().filter_map(|r| r.index.as_ref()));
        for index in indices {
            all.insert(index.clone());
            for entry in self.get::<TileIndex>(index)?.tiles { all.extend(objects(&entry).cloned()); }
        }
        Ok(all)
    }

    pub fn tiles(&self, snapshot: &Snapshot) -> Result<BTreeMap<TileId, TileEntry>> {
        let mut tiles = BTreeMap::new();
        for shard in &snapshot.shards {
            for entry in self.get::<TileIndex>(shard.index.as_ref().ok_or("shard without index")?)?.tiles {
                let id = tile(&entry).filter(|t| t.z >= SHARD && [t.ancestor(SHARD).x, t.ancestor(SHARD).y] == [shard.x, shard.y])
                    .ok_or("tile in the wrong shard")?;
                if tiles.insert(id, entry).is_some() { return Err(format!("tile {id} appears twice").into()); }
            }
        }
        Ok(tiles)
    }

    /// Combines regions, each with its own tiles, into a snapshot. Where they
    /// overlap, a tile with streets wins over bare terrain, then the region
    /// that comes first by name.
    pub fn assemble(&self, mut regions: Vec<(Region, Vec<String>)>, sources: &BTreeMap<String, map_format::proto::Source>) -> Result<Snapshot> {
        regions.sort_by(|a, b| a.0.id.cmp(&b.0.id));
        let used: BTreeSet<&String> = regions.iter().flat_map(|r| &r.1).collect();
        let ids: Vec<&String> = used.into_iter().collect();
        let mut tiles: BTreeMap<TileId, TileEntry> = BTreeMap::new();
        let mut units: BTreeMap<&str, Vec<u32>> = BTreeMap::new();
        for (region, _) in &regions {
            for entry in self.get::<TileIndex>(region.index.as_ref().ok_or("region without index")?)?.tiles {
                let id = tile(&entry).ok_or("bad tile")?;
                if entry.semantic.is_some() { units.entry(&region.id).or_default().extend([id.x, id.y]); }
                let old = tiles.get(&id);
                if old.is_none_or(|old| old.semantic.is_none() && entry.semantic.is_some()) { tiles.insert(id, entry); }
            }
        }
        let mut shards: BTreeMap<(u32, u32), Vec<TileEntry>> = BTreeMap::new();
        for (id, entry) in tiles {
            let s = id.ancestor(SHARD);
            shards.entry((s.x, s.y)).or_default().push(entry);
        }
        let shards = shards.into_iter().map(|((x, y), tiles)| Ok(Shard { x, y, index: Some(self.put(&TileIndex { tiles })?) })).collect::<Result<_>>()?;
        let sources_out = ids.iter().map(|id| sources.get(*id).cloned().ok_or_else(|| format!("unknown source {id}").into())).collect::<Result<_>>()?;
        let regions = regions.iter().map(|(r, s)| Region {
            sources: ids.iter().enumerate().filter(|(_, id)| s.contains(id)).map(|(i, _)| i as u32).collect(),
            units: units.remove(r.id.as_str()).unwrap_or_default(), ..r.clone()
        }).collect();
        Ok(Snapshot { format: FORMAT, regions, shards, sources: sources_out })
    }

    /// Takes over the regions of other stores. Those here that they don't
    /// replace stay, but for `drop`. Parts of one region join. Returns the new snapshot's id, without pointing at it.
    pub fn merge(&self, channel: &str, others: &[Store], drop: &[String]) -> Result<String> {
        let mut regions: BTreeMap<String, Vec<(Region, Vec<String>)>> = BTreeMap::new();
        let mut fresh = BTreeSet::new();
        let mut sources = BTreeMap::new();
        let current = self.channel(channel)?.map(|c| c.snapshot);
        let mut take = |snapshot: &Snapshot, new: bool| -> Result<()> {
            for region in &snapshot.regions {
                let used: Vec<_> = region.sources.iter().map(|&i| snapshot.sources.get(i as usize).ok_or("bad source")).collect::<std::result::Result<_, _>>()?;
                // Two versions of one source may meet until both regions are rebuilt.
                let ids = used.iter().map(|s| format!("{} {}", s.id, s.version)).collect::<Vec<_>>();
                sources.extend(ids.iter().cloned().zip(used.into_iter().cloned()));
                let parts = regions.entry(region.id.clone()).or_default();
                if new && fresh.insert(region.id.clone()) { parts.clear(); }
                parts.push((region.clone(), ids));
            }
            Ok(())
        };
        if let Some(id) = &current { take(&self.snapshot(id)?, false)?; }
        for other in others {
            let id = other.channel(channel)?.ok_or_else(|| format!("{}: no channel {channel}", other.root.display()))?.snapshot;
            let snapshot = other.snapshot(&id)?;
            for object in other.reachable(&snapshot)? {
                if self.has(&object) { continue; }
                let bytes = fs::read(other.root.join(object.path()))?;
                if map_format::object::hash(&bytes)[..] != object.sha256[..] { return Err(format!("{} is damaged", object.path()).into()); }
                write(&self.root.join(object.path()), &bytes)?;
            }
            take(&snapshot, true)?;
        }
        regions.retain(|id, _| !drop.contains(id));
        let whole = regions.into_values().map(|parts| self.join(parts)).collect::<Result<_>>()?;
        self.put_snapshot(&self.assemble(whole, &sources)?)
    }

    /// One region from its parts, which overlap in bare terrain only.
    fn join(&self, mut parts: Vec<(Region, Vec<String>)>) -> Result<(Region, Vec<String>)> {
        if parts.len() == 1 { return Ok(parts.remove(0)); }
        let mut tiles: BTreeMap<TileId, TileEntry> = BTreeMap::new();
        let mut ids = BTreeSet::new();
        for (region, sources) in &parts {
            ids.extend(sources.iter().cloned());
            for entry in self.get::<TileIndex>(region.index.as_ref().ok_or("region without index")?)?.tiles {
                let id = tile(&entry).ok_or("bad tile")?;
                if tiles.get(&id).is_none_or(|old| old.semantic.is_none() && entry.semantic.is_some()) { tiles.insert(id, entry); }
            }
        }
        let mut tiles: Vec<TileEntry> = tiles.into_values().collect();
        tiles.sort_by_key(|t| (t.z, t.x, t.y));
        let index = Some(self.put(&TileIndex { tiles })?);
        Ok((Region { index, ..parts.swap_remove(0).0 }, ids.into_iter().collect()))
    }

    /// Deletes snapshots that no channel lists among its latest `keep`, and
    /// the objects nothing refers to any more. Returns the bytes freed.
    pub fn prune(&self, keep: usize) -> Result<u64> {
        let mut snapshots = BTreeSet::new();
        for file in list(&self.root.join("channels"))? {
            let name = file.file_stem().unwrap_or_default().to_string_lossy().into_owned();
            let Some(mut channel) = self.channel(&name)? else { continue };
            channel.previous.truncate(keep.saturating_sub(1));
            write(&file, &channel.encode_to_vec())?;
            snapshots.insert(channel.snapshot);
            snapshots.extend(channel.previous);
        }
        if snapshots.is_empty() { return Err("no channel: pruning would delete everything".into()); }
        let mut live = BTreeSet::new();
        for id in &snapshots { live.extend(self.reachable(&self.snapshot(id)?)?.iter().map(|o| self.root.join(o.path()))); }
        live.extend(snapshots.iter().map(|id| self.root.join(format!("snapshots/{id}.pb"))));
        let mut freed = 0;
        let mut dirs = list(&self.root.join("objects"))?;
        dirs.push(self.root.join("snapshots"));
        for file in dirs.iter().map(|d| list(d)).collect::<Result<Vec<_>>>()?.into_iter().flatten() {
            if live.contains(&file) { continue; }
            freed += fs::metadata(&file)?.len();
            fs::remove_file(&file)?;
        }
        Ok(freed)
    }
}

fn list(dir: &Path) -> Result<Vec<PathBuf>> {
    let mut files = fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?.map(|e| Ok(e?.path())).collect::<io::Result<Vec<_>>>()?;
    files.sort();
    Ok(files)
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::proto::{RenderTile, SemanticTile, Source};

    fn temp(name: &str) -> Store {
        let root = std::env::temp_dir().join(format!("map-store-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        Store::new(root)
    }

    /// A region of one z14 tile, and its neighbour as terrain.
    fn region(store: &Store, id: &str, x: u32, base_cm: i32) {
        let entry = |x: u32, streets: bool| TileEntry {
            z: 14, x, y: 5828, render: Some(store.put(&RenderTile { z: 14, x, y: 5828, base_cm, ..Default::default() }).unwrap()),
            semantic: streets.then(|| store.put(&SemanticTile { x, y: 5828, ..Default::default() }).unwrap()), ..Default::default()
        };
        let index = store.put(&TileIndex { tiles: vec![entry(x, true), entry(x + 1, false)] }).unwrap();
        let sources = BTreeMap::from([("osm".to_string(), Source { id: "osm".into(), version: "1".into(), ..Default::default() })]);
        let snapshot = store.assemble(vec![(Region { id: id.into(), index: Some(index), ..Default::default() }, vec!["osm".into()])], &sources).unwrap();
        let id = store.put_snapshot(&snapshot).unwrap();
        store.point("rolling", &id).unwrap();
    }

    #[test]
    fn regions_merge_roll_back_and_get_pruned() {
        let (main, a, b) = (temp("main"), temp("a"), temp("b"));
        region(&a, "ch-lugano", 8599, 1);
        region(&b, "it-como", 8600, 2);
        let first = main.merge("rolling", &[Store::new(&a.root)], &[]).unwrap();
        main.point("rolling", &first).unwrap();
        let both = main.merge("rolling", &[Store::new(&b.root)], &[]).unwrap();
        assert_eq!(main.channel("rolling").unwrap().unwrap().snapshot, first, "merging alone changes nothing");
        main.point("rolling", &both).unwrap();
        let snapshot = main.snapshot(&both).unwrap();
        assert_eq!(snapshot.regions.len(), 2);
        assert_eq!(snapshot.sources.len(), 1);
        assert_eq!(snapshot.regions.iter().map(|r| r.units.clone()).collect::<Vec<_>>(), [[8599, 5828], [8600, 5828]]);
        let tiles = main.tiles(&snapshot).unwrap();
        assert_eq!(tiles.len(), 3);
        // Como's streets win over Lugano's bare terrain there.
        assert!(tiles[&TileId { z: 14, x: 8600, y: 5828 }].semantic.is_some());
        // The same regions again give the same snapshot.
        assert_eq!(main.merge("rolling", &[Store::new(&a.root), Store::new(&b.root)], &[]).unwrap(), both);

        // Parts of a region join, and an old region can go.
        let part = temp("part");
        region(&part, "ch-lugano", 8601, 3);
        let joined = main.merge("rolling", &[Store::new(&a.root), Store::new(&part.root)], &["it-como".into()]).unwrap();
        let joined = main.snapshot(&joined).unwrap();
        assert_eq!(joined.regions.iter().map(|r| r.id.as_str()).collect::<Vec<_>>(), ["ch-lugano"]);
        assert_eq!(main.tiles(&joined).unwrap().keys().map(|t| t.x).collect::<Vec<_>>(), [8599, 8600, 8601, 8602]);
        fs::remove_dir_all(part.root).unwrap();

        main.point("rolling", &first).unwrap();
        let channel = main.channel("rolling").unwrap().unwrap();
        assert_eq!((channel.snapshot.as_str(), &channel.previous[..]), (first.as_str(), &[both.clone()][..]));
        assert!(main.prune(1).unwrap() > 0);
        assert!(main.snapshot(&both).is_err());
        assert_eq!(main.tiles(&main.snapshot(&first).unwrap()).unwrap().len(), 2);
        assert!(main.point("rolling", &both).is_err() && main.point("../x", &first).is_err());
        for s in [main, a, b] { fs::remove_dir_all(s.root).unwrap(); }
    }
}
