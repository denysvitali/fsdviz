//! `FSDVIZ_MAPS`, read on the worker thread that also decodes.
use super::{details, Files, Store};
use crate::scenery::{details::Details, regional::folder::{bounded, open, subdirectory}, TileId};
use std::{fs::File, path::{Path, PathBuf}, sync::OnceLock};
use std::{future::Future, pin::pin, task::{Context, Poll, Waker}};

pub struct Folder(File);

impl Files for Folder {
    async fn get(&self, path: &str, max: usize) -> Option<Vec<u8>> {
        let (dirs, name) = path.rsplit_once('/')?;
        let mut parts = dirs.split('/');
        let first = subdirectory(&self.0, parts.next()?)?;
        bounded(&parts.try_fold(first, |dir, name| subdirectory(&dir, name))?, name, max)
    }
}

/// Files never keep anyone waiting.
fn now<T>(future: impl Future<Output = T>) -> Option<T> {
    match pin!(future).poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(value) => Some(value),
        Poll::Pending => None,
    }
}

pub struct Maps(Store<Folder>);

impl Maps {
    pub fn open(root: &Path) -> Option<Self> {
        now(Store::open(Folder(open(root)?)))?.map(Self)
    }

    pub fn read(&self, id: TileId) -> Option<Details> {
        details(&now(self.0.read(id))??)
    }
}

/// Which shards the open store has, for the drawing thread.
static SHARDS: OnceLock<Vec<(u32, u32)>> = OnceLock::new();

pub fn directory() -> Option<&'static Path> {
    static ROOT: OnceLock<Option<PathBuf>> = OnceLock::new();
    ROOT.get_or_init(|| std::env::var_os("FSDVIZ_MAPS").filter(|s| !s.is_empty()).map(PathBuf::from)).as_deref()
}

/// Never waits for the store. Until it is open, everything may be in it.
pub fn known(id: TileId) -> bool {
    id.z == map_format::UNIT && match SHARDS.get() {
        Some(shards) => shards.contains(&super::shard(id)),
        None => directory().is_some(),
    }
}

pub fn installed() -> Option<Maps> {
    let maps = directory().and_then(Maps::open);
    SHARDS.get_or_init(|| maps.iter().flat_map(|m| m.0.shards.keys().copied()).collect());
    maps
}
