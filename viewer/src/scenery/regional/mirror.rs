//! Optional local output of publish_streets.py --vectors-only. The worker
//! pins one release for the process lifetime, including its root directory.
use super::TileId;
use crate::scenery::cache::MAX_TILE_BYTES;
use rustix::fs::{openat, Mode, OFlags, CWD};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    fs::File,
    io::Read,
    path::{Path, PathBuf},
    sync::{Arc, OnceLock},
};

const MAX_INDEX: usize = 8 << 20;
const FLAGS: OFlags = OFlags::RDONLY.union(OFlags::CLOEXEC).union(OFlags::NOFOLLOW);
static INSTALLED: OnceLock<Option<Mirror>> = OnceLock::new();

fn directory() -> Option<&'static Path> {
    static ROOT: OnceLock<Option<PathBuf>> = OnceLock::new();
    ROOT.get_or_init(|| std::env::var_os("FSDVIZ_STREETS").filter(|s| !s.is_empty()).map(PathBuf::from)).as_deref()
}

/// While the worker starts, admit nearby candidates so it can service the
/// first query. This lookup never waits for the index or reads a file.
pub(super) fn known(id: TileId) -> bool {
    if id.z != 14 || TileId::new(id.z, id.x, id.y).is_none() { return false; }
    match INSTALLED.get() {
        Some(result) => result.as_ref().is_some_and(|m| m.tiles.contains_key(&id)),
        None => directory().is_some(),
    }
}

pub(super) fn installed() -> Option<&'static Mirror> {
    INSTALLED.get_or_init(|| directory().and_then(Mirror::open)).as_ref()
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Catalog {
    version: u8,
    cities: BTreeMap<String, City>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct City {
    id: String,
    live: Vec<(u32, u32, String)>,
}

pub(super) struct Mirror {
    root: File,
    tiles: BTreeMap<TileId, (Arc<str>, String)>,
}

// All catalog-derived components are validated and opened separately
// relative to a directory descriptor. Never follow links or wait on a FIFO.
fn bounded(dir: &File, name: &str, max: usize) -> Option<Vec<u8>> {
    let file = File::from(openat(dir, name, FLAGS | OFlags::NONBLOCK, Mode::empty()).ok()?);
    let meta = file.metadata().ok()?;
    if !meta.is_file() || !(1..=max as u64).contains(&meta.len()) { return None; }
    let mut bytes = Vec::with_capacity(meta.len() as usize + 1);
    file.take(meta.len() + 1).read_to_end(&mut bytes).ok()?;
    (bytes.len() == meta.len() as usize).then_some(bytes)
}

impl Mirror {
    fn open(dir: &Path) -> Option<Self> {
        let root = File::from(openat(CWD, dir, FLAGS | OFlags::DIRECTORY, Mode::empty()).ok()?);
        let index: Catalog = serde_json::from_slice(&bounded(&root, "index.json", MAX_INDEX)?).ok()?;
        if index.version != 1 || index.cities.is_empty() { return None; }
        let mut tiles = BTreeMap::new();
        for (name, city) in index.cities {
            if name != city.id || name.len() > 255 || city.live.is_empty()
                || !name.starts_with(|c: char| c.is_ascii_lowercase())
                || !name.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
            {
                return None;
            }
            let name: Arc<str> = name.into();
            for (x, y, key) in city.live {
                let id = TileId::new(14, x, y)?;
                if key.len() != 20 || !key.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
                    || tiles.insert(id, (name.clone(), key)).is_some()
                {
                    return None;
                }
            }
        }
        Some(Self { root, tiles })
    }

    pub(super) fn read(&self, id: TileId) -> Option<Vec<u8>> {
        let (name, key) = self.tiles.get(&id)?;
        let dir = File::from(openat(&self.root, name.as_ref(), FLAGS | OFlags::DIRECTORY, Mode::empty()).ok()?);
        let bytes = bounded(&dir, &format!("{key}.zst"), MAX_TILE_BYTES)?;
        format!("{:x}", Sha256::digest(&bytes)).starts_with(key.as_str()).then_some(bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::{worker, TILES};
    use serde_json::{json, Value};
    use std::{fs, os::unix::fs::symlink, sync::atomic::{AtomicUsize, Ordering}};

    // live.encode of a synthetic coverage rectangle with one yellow stripe.
    const DATA: &[u8] = &[
        40, 181, 47, 253, 36, 86, 177, 2, 0, 26, 41, 10, 8, 99, 111, 118, 101, 114, 97, 103,
        101, 18, 23, 24, 3, 34, 19, 9, 128, 128, 16, 0, 26, 0, 128, 128, 16, 255, 255, 15,
        0, 0, 255, 255, 15, 15, 40, 128, 128, 8, 120, 2, 26, 41, 10, 6, 121, 101, 108, 108,
        111, 119, 18, 25, 24, 3, 34, 21, 9, 128, 128, 8, 154, 179, 6, 26, 0, 178, 230, 4,
        229, 204, 1, 0, 0, 177, 230, 4, 15, 40, 128, 128, 8, 120, 2, 155, 163, 119, 221,
    ];
    const KEY: &str = "f0c58dbdaca11a5e6d21";
    const SLUG: &str = "zurich-8580-5736";
    const ID: TileId = TileId { x: 8580, y: 5736, z: 14 };

    struct Fixture(PathBuf);

    impl Fixture {
        fn new() -> Self {
            static NEXT: AtomicUsize = AtomicUsize::new(0);
            let unique = format!("fsdviz-mirror-{}-{}", std::process::id(), NEXT.fetch_add(1, Ordering::Relaxed));
            let root = std::env::temp_dir().join(unique);
            fs::create_dir(&root).unwrap();
            let f = Self(root);
            fs::create_dir(f.0.join(SLUG)).unwrap();
            fs::write(f.file(), DATA).unwrap();
            f
        }

        fn file(&self) -> PathBuf { self.0.join(SLUG).join(format!("{KEY}.zst")) }

        fn open(&self, rows: Value) -> Option<Mirror> {
            let index = json!({"version":1, "cities":{(SLUG): {"id":SLUG, "live":rows}}});
            fs::write(self.0.join("index.json"), index.to_string()).unwrap();
            Mirror::open(&self.0)
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) { let _ = fs::remove_dir_all(&self.0); }
    }

    #[test]
    fn decodes_installed_vectors_and_falls_back_to_embedded_on_mismatch() {
        let f = Fixture::new();
        let ((x, y), _, _) = TILES[0];
        let id = TileId { z: 14, x, y };
        let mirror = f.open(json!([[x, y, KEY]])).unwrap();
        let installed = worker::read(id, Some(&mirror)).unwrap().regional.unwrap();
        assert_eq!(installed.paint.len(), 1);
        assert_eq!(installed.paint[0].colour, crate::scenery::region::Colour::Yellow);
        let mut changed = DATA.to_vec();
        changed[0] ^= 1;
        fs::write(f.file(), changed).unwrap();
        assert!(mirror.read(id).is_none());
        let fallback = worker::read(id, Some(&mirror)).unwrap().regional.unwrap();
        let embedded = worker::read(id, None).unwrap().regional.unwrap();
        assert_eq!(fallback.paint.len(), embedded.paint.len());
        assert_eq!(fallback.bounds, embedded.bounds);
    }

    #[test]
    fn rejects_invalid_ids_ambiguous_ownership_and_oversized_files() {
        let f = Fixture::new();
        for rows in [json!([[16384, 0, KEY]]), json!([[1, 2, KEY], [1, 2, KEY]]), json!([[1, 2, "../no"]])] {
            assert!(f.open(rows).is_none());
        }
        let mirror = f.open(json!([[ID.x, ID.y, KEY]])).unwrap();
        assert_eq!(mirror.read(ID).unwrap(), DATA);
        assert!(mirror.read(TileId { z: 13, ..ID }).is_none());
        File::create(f.file()).unwrap().set_len(MAX_TILE_BYTES as u64 + 1).unwrap();
        assert!(mirror.read(ID).is_none());
        let index = f.0.join("index.json");
        File::create(&index).unwrap().set_len(MAX_INDEX as u64 + 1).unwrap();
        assert!(Mirror::open(&f.0).is_none());
        for name in ["../escape", "a/b", "a.b", "123"] {
            let invalid = json!({"version":1,"cities":{(name):{"id":name,"live":[[1, 2, KEY]]}}});
            fs::write(&index, invalid.to_string()).unwrap();
            assert!(Mirror::open(&f.0).is_none());
        }
    }

    #[test]
    fn never_follows_links_even_after_the_index_is_open() {
        let f = Fixture::new();
        let mirror = f.open(json!([[ID.x, ID.y, KEY]])).unwrap();
        let other = Fixture::new();
        fs::remove_file(f.file()).unwrap();
        symlink(other.file(), f.file()).unwrap();
        assert!(mirror.read(ID).is_none());
        let city = f.0.join(SLUG);
        fs::remove_dir_all(&city).unwrap();
        symlink(other.0.join(SLUG), &city).unwrap();
        assert!(mirror.read(ID).is_none());
        let index = f.0.join("index.json");
        fs::rename(&index, other.0.join("index.json")).unwrap();
        symlink(other.0.join("index.json"), index).unwrap();
        assert!(Mirror::open(&f.0).is_none());
    }
}
