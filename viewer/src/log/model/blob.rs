//! Raw bytes of the log: in memory, or left in the file behind a cache.
use super::column::cap;
use std::cell::RefCell;
use std::collections::HashMap;
use std::mem::size_of;

/// A handle to raw bytes: kept in [`Blobs`] (rasters, read synchronously by
/// the analysis) or left in the file (parking JPEGs, decoded asynchronously
/// by the browser anyway): read the record at [`Blob::record`] and pass it
/// to [`extract`](crate::log::decode::extract).
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Blob {
    Memory { chunk: u32, start: u32, len: u32 },
    /// `len` bytes at `start` in the expanded payload of the record at
    /// file `offset` (`size` bytes including its header).
    Record { offset: u64, size: u32, start: u32, len: u32 },
}

impl Blob {
    pub fn len(&self) -> usize {
        match *self {
            Blob::Memory { len, .. } | Blob::Record { len, .. } => len as usize,
        }
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// File offset and size of the record to read, for blobs left in the file.
    pub fn record(&self) -> Option<(u64, usize)> {
        match *self {
            Blob::Record { offset, size, .. } => Some((offset, size as usize)),
            Blob::Memory { .. } => None,
        }
    }
}

/// Append-only byte arena in fixed chunks: adding never moves earlier blobs
/// and wastes at most one blob's size per chunk.
#[derive(Clone, Debug, Default)]
pub struct Blobs {
    pub(in crate::log) chunks: Vec<Vec<u8>>,
}

const FIRST_CHUNK: usize = 256 << 10;
const MAX_CHUNK: usize = 8 << 20;

impl Blobs {
    pub fn add(&mut self, bytes: &[u8]) -> Blob {
        let fits = self.chunks.last().is_some_and(|c| c.capacity() - c.len() >= bytes.len());
        if !fits {
            let size = (FIRST_CHUNK << self.chunks.len().min(5)).min(MAX_CHUNK).max(bytes.len());
            self.chunks.push(Vec::with_capacity(size));
        }
        let chunk = self.chunks.len() - 1;
        let c = &mut self.chunks[chunk];
        let start = c.len();
        c.extend_from_slice(bytes);
        Blob::Memory { chunk: chunk as u32, start: start as u32, len: bytes.len() as u32 }
    }
    /// The bytes of a blob kept in memory.
    pub fn get(&self, b: Blob) -> Option<&[u8]> {
        match b {
            Blob::Memory { chunk, start, len } => Some(&self.chunks[chunk as usize][start as usize..][..len as usize]),
            Blob::Record { .. } => None,
        }
    }
    pub(super) fn heap(&self) -> usize {
        self.chunks.iter().map(|c| c.capacity()).sum::<usize>() + cap(&self.chunks)
    }
}

/// Bytes of LZ4 Type 21 rasters a [`RasterCache`] keeps.
pub const RASTER_CACHE_BYTES: usize = 12 << 20;

pub(crate) type ContourData = ([i16; 720], [i16; 360]);

/// Contours a [`ContourCache`] keeps: 4 MiB, about 68 s of driving.
const CONTOURS: usize = (4 << 20) / size_of::<ContourData>();

pub(crate) type RasterCache = FileCache<Vec<u8>, RASTER_CACHE_BYTES>;
pub(crate) type ContourCache = FileCache<Box<ContourData>, CONTOURS>;

/// An LRU cache of what is read on demand from the source file, by record
/// offset. Its `LIMIT` keeps long drives bounded in WebAssembly memory.
#[derive(Debug)]
pub(crate) struct FileCache<T, const LIMIT: usize>(RefCell<Store<T>>);

#[derive(Debug)]
struct Store<T> {
    /// When last used, the cost and the data.
    entries: HashMap<u64, (u64, usize, T)>,
    tick: u64,
    /// What the entries cost, of `LIMIT`.
    held: usize,
    wanted: Vec<u64>,
}

impl<T> Store<T> {
    fn add(&mut self, offset: u64, cost: usize, data: T) {
        self.held += cost;
        self.entries.insert(offset, (self.tick, cost, data));
    }
}

impl<T, const LIMIT: usize> Default for FileCache<T, LIMIT> {
    fn default() -> Self {
        Self(RefCell::new(Store { entries: HashMap::new(), tick: 0, held: 0, wanted: vec![] }))
    }
}

/// A copied log starts with a cold cache.
impl<T, const LIMIT: usize> Clone for FileCache<T, LIMIT> {
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl<T, const LIMIT: usize> FileCache<T, LIMIT> {
    /// Keeps what streams past while there is room, so short drives and the
    /// start of long ones need no re-reads.
    fn warm_with(&self, offset: u64, cost: usize, make: impl FnOnce() -> Option<T>) {
        let mut s = self.0.borrow_mut();
        if s.held + cost > LIMIT || s.entries.contains_key(&offset) {
            return;
        }
        let Some(data) = make() else { return };
        s.tick += 1;
        s.add(offset, cost, data);
    }

    /// Adds what was read on demand, evicting the oldest entries when full.
    #[cfg(any(test, target_arch = "wasm32"))]
    fn insert_with(&self, offset: u64, cost: usize, make: impl FnOnce() -> Option<T>) {
        let mut s = self.0.borrow_mut();
        s.tick += 1;
        let tick = s.tick;
        if let Some(entry) = s.entries.get_mut(&offset) {
            entry.0 = tick;
            return;
        }
        if cost > LIMIT {
            return;
        }
        if s.held + cost > LIMIT {
            let target = (LIMIT * 3 / 4).min(LIMIT - cost);
            let mut order: Vec<(u64, u64)> = s.entries.iter().map(|(&k, e)| (e.0, k)).collect();
            order.sort_unstable();
            for (_, k) in order {
                if s.held <= target {
                    break;
                }
                if let Some((_, cost, _)) = s.entries.remove(&k) {
                    s.held -= cost;
                }
            }
        }
        if let Some(data) = make() {
            s.add(offset, cost, data);
        }
    }

    /// Passes the entry to `f`. A miss is noted for [`Self::take_wanted`].
    pub(crate) fn get_or_want<R>(&self, offset: u64, f: impl FnOnce(&T) -> R) -> Option<R> {
        let mut s = self.0.borrow_mut();
        s.tick += 1;
        let tick = s.tick;
        if let Some(entry) = s.entries.get_mut(&offset) {
            entry.0 = tick;
            return Some(f(&entry.2));
        }
        if s.wanted.len() < 32 && !s.wanted.contains(&offset) {
            s.wanted.push(offset);
        }
        None
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn contains(&self, offset: u64) -> bool {
        self.0.borrow().entries.contains_key(&offset)
    }

    #[cfg(any(test, target_arch = "wasm32"))]
    pub(crate) fn take_wanted(&self) -> Vec<u64> {
        std::mem::take(&mut self.0.borrow_mut().wanted)
    }
}

/// A copy, unless memory ran out.
fn copy(data: &[u8]) -> Option<Vec<u8>> {
    let mut buf = Vec::new();
    buf.try_reserve_exact(data.len()).ok()?;
    buf.extend_from_slice(data);
    Some(buf)
}

impl RasterCache {
    pub(crate) fn warm(&self, offset: u64, data: &[u8]) {
        self.warm_with(offset, data.len(), || copy(data));
    }

    #[cfg(any(test, target_arch = "wasm32"))]
    pub(crate) fn insert(&self, offset: u64, data: &[u8]) {
        self.insert_with(offset, data.len(), || copy(data));
    }
}

impl ContourCache {
    pub(crate) fn warm(&self, offset: u64, parse: impl FnOnce() -> Option<ContourData>) {
        self.warm_with(offset, 1, || parse().map(Box::new));
    }

    #[cfg(any(test, target_arch = "wasm32"))]
    pub(crate) fn insert(&self, offset: u64, data: ContourData) {
        self.insert_with(offset, 1, || Some(Box::new(data)));
    }
}
