//! The decoded log: compact per-type columns.
//!
//! # API
//!
//! Reading: feed bytes as they arrive and read the partial log in between.
//!
//! ```ignore
//! let mut b = LogBuilder::new();
//! for chunk in chunks { b.push(chunk); draw(b.log()); }  // publishable partial state
//! let log: Log = b.finish()?;  // Err only when nothing decodable arrived
//! ```
//!
//! [`LogBuilder::push`] frames, checks and decodes every complete record and
//! keeps at most one incomplete record. A damaged record or non-UISV payload
//! stops decoding: the prefix stays playable and [`Log::warning`] says where.
//! [`Log::records`] grows with every record, so a UI can redraw when it
//! changes.
//!
//! Time is `f64` seconds from the first record, monotonic (a record never
//! goes back in time). Values that the payload carries as float32 stay `f32`.
//!
//! Containers, all append-only and growing in 1 MiB chunks ([`Column`]),
//! so a long drive never leaves a doubled reallocation behind in
//! WebAssembly memory:
//! - [`Stream<T>`]: one value per packet: `time(i)`, `value(i)`, `iter()`.
//! - [`Held<T>`]: a refreshed state; `sample(t)` holds it for 2.5 s.
//! - [`Series<H, T>`]: a header and a variable-length list per packet:
//!   `head(i)`, `items(i)` (a contiguous slice); no allocation per packet.
//! - [`Lanes`], [`BevPoints`]: a series of lanes / point groups whose
//!   points live in one more column (`lines(lane)`, `points(group)`).
//! - Small per-record tables ([`Log::route`], [`Log::poses`]) are `Vec`s.
//! - [`Blob`]: raw bytes, still compressed. Raster LZ4 blobs live in the
//!   [`Blobs`] arena ([`Log::blob`]); parking JPEGs stay in the file, where
//!   [`Blob::record`] says which record to re-read for
//!   [`extract`](super::decode::extract) (the browser decodes JPEGs
//!   asynchronously anyway, and they are most of a garage drive's bytes).
//!
//! Lookup by time on any container: `index_at(t)` (last packet at or before
//! `t`, the TypeScript `routeIndex`) and `sample(t)` (the same, unless it is
//! 0.5 s or more old, the TypeScript `sample`).
//!
//! APE inspector: [`Log::channels`] lists every packet per message type with
//! its time, status and location in the file, not its contents.
//! [`Log::inspect`] decodes one packet's `Details` (plus envelope sequence
//! and ticks) from the record bytes. Offsets refer to expanded records.
//! Use the block index for physical reads, or [`Log::inspect_file`] for a file in memory.
//!
//! Names, enums and landmark labels: `super::ape`. GPS/pose helpers
//! (`route_index`, `ahead`, `gpx`): `crate::analysis::route`.
//!
//! Memory: [`Log::heap`] reports the bytes held per column.
use std::mem::size_of;

pub use crate::analysis::route::{Fix, LocalPose, Timed};

/// Bytes per [`Column`] chunk once a column outgrows its first chunk.
const CHUNK_BYTES: usize = 1 << 20;

/// An append-only vector in fixed-size chunks. Growing never copies more
/// than one chunk, so loading a long drive doesn't leave a doubled
/// reallocation behind in WebAssembly memory (which never shrinks).
/// Indices are virtual (`chunk << shift | offset`); a group of items kept
/// contiguous by [`Column::push_group`] may leave a gap at a chunk's end.
#[derive(bincode::Encode, bincode::Decode, Clone, Debug)]
pub struct Column<T> {
    pub(super) chunks: Vec<Vec<T>>,
}

impl<T> Default for Column<T> {
    fn default() -> Self {
        Self { chunks: vec![] }
    }
}

impl<T> Column<T> {
    // Items above CHUNK_BYTES fail to compile (ilog2 of 0).
    const SHIFT: u32 = (CHUNK_BYTES / if size_of::<T>() == 0 { 1 } else { size_of::<T>() }).ilog2();
    pub(super) const CAP: usize = 1 << Self::SHIFT;

    /// One past the last index (the item count when there are no gaps).
    pub fn len(&self) -> usize {
        match self.chunks.last() {
            Some(c) => ((self.chunks.len() - 1) << Self::SHIFT) + c.len(),
            None => 0,
        }
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn get(&self, i: usize) -> Option<&T> {
        self.chunks.get(i >> Self::SHIFT)?.get(i & (Self::CAP - 1))
    }
    pub fn get_mut(&mut self, i: usize) -> Option<&mut T> {
        self.chunks.get_mut(i >> Self::SHIFT)?.get_mut(i & (Self::CAP - 1))
    }
    pub fn last(&self) -> Option<&T> {
        self.chunks.last()?.last()
    }
    /// `len` items from `start` (within one chunk).
    pub fn slice(&self, start: usize, len: usize) -> &[T] {
        if len == 0 {
            return &[];
        }
        &self.chunks[start >> Self::SHIFT][start & (Self::CAP - 1)..][..len]
    }
    /// All items in order, skipping gaps.
    pub fn iter(&self) -> impl DoubleEndedIterator<Item = &T> + '_ {
        self.chunks.iter().flatten()
    }
    /// First index whose item fails `pred` (items partitioned, no gaps).
    pub fn partition_point(&self, pred: impl Fn(&T) -> bool) -> usize {
        let k = self.chunks.partition_point(|c| c.last().is_some_and(&pred));
        match self.chunks.get(k) {
            Some(c) => (k << Self::SHIFT) + c.partition_point(pred),
            None => self.len(),
        }
    }
    fn room(&mut self) {
        match self.chunks.last_mut() {
            Some(c) if c.len() < Self::CAP => {
                if c.len() == c.capacity() {
                    c.reserve_exact((c.len() * 2).clamp(4, Self::CAP) - c.len());
                }
            }
            _ => {
                // Later chunks are allocated whole; the first grows.
                let size = if self.chunks.is_empty() { 4 } else { Self::CAP };
                self.chunks.push(Vec::with_capacity(size));
            }
        }
    }
    pub fn push(&mut self, v: T) -> usize {
        self.room();
        let i = self.len();
        self.chunks.last_mut().unwrap().push(v);
        i
    }
    /// Appends to the group starting at `start`, moving the group to a new
    /// chunk when the current one is full. `None` when a group would exceed
    /// a chunk (decoders cap groups well below that).
    pub fn push_group(&mut self, start: &mut usize, v: T) -> Option<()> {
        let n = self.len() - *start;
        if self.chunks.last().is_some_and(|c| c.len() == Self::CAP) && n > 0 {
            if n >= Self::CAP {
                return None;
            }
            let last = self.chunks.last_mut().unwrap();
            let moved: Vec<T> = last.drain(Self::CAP - n..).collect();
            let mut c = Vec::with_capacity(Self::CAP);
            c.extend(moved);
            self.chunks.push(c);
            *start = (self.chunks.len() - 1) << Self::SHIFT;
        }
        self.push(v);
        Some(())
    }
    /// Drops items from index `len` on.
    pub fn truncate(&mut self, len: usize) {
        while self.len() > len {
            let first = (self.chunks.len() - 1) << Self::SHIFT;
            if len <= first {
                self.chunks.pop();
            } else {
                self.chunks.last_mut().unwrap().truncate(len - first);
            }
        }
    }
    fn heap(&self) -> usize {
        self.chunks.iter().map(|c| c.capacity() * size_of::<T>()).sum::<usize>() + cap(&self.chunks)
    }
    fn shrink(&mut self) {
        if let Some(c) = self.chunks.last_mut() {
            c.shrink_to_fit();
        }
    }
}

impl<T> std::ops::Index<usize> for Column<T> {
    type Output = T;
    fn index(&self, i: usize) -> &T {
        self.get(i).expect("column index out of range")
    }
}

/// One value per packet.
#[derive(bincode::Encode, bincode::Decode, Clone, Debug)]
pub struct Stream<T> {
    pub(super) time: Column<f64>,
    pub(super) value: Column<T>,
}

impl<T> Default for Stream<T> {
    fn default() -> Self {
        Self { time: Column::default(), value: Column::default() }
    }
}

fn index_at(times: &Column<f64>, t: f64) -> Option<usize> {
    times.partition_point(|&x| x <= t).checked_sub(1)
}

fn sample_at(times: &Column<f64>, t: f64) -> Option<usize> {
    index_at(times, t).filter(|&i| t - times[i] < 0.5)
}

impl<T> Stream<T> {
    pub fn len(&self) -> usize {
        self.time.len()
    }
    pub fn is_empty(&self) -> bool {
        self.time.is_empty()
    }
    pub fn time(&self, i: usize) -> f64 {
        self.time[i]
    }
    pub fn value(&self, i: usize) -> &T {
        &self.value[i]
    }
    pub fn push(&mut self, time: f64, value: T) {
        self.time.push(time);
        self.value.push(value);
    }
    pub fn last(&self) -> Option<(f64, &T)> {
        Some((*self.time.last()?, self.value.last()?))
    }
    pub fn last_mut(&mut self) -> Option<(f64, &mut T)> {
        let i = self.len().checked_sub(1)?;
        Some((self.time[i], self.value.get_mut(i)?))
    }
    pub fn index_at(&self, t: f64) -> Option<usize> {
        index_at(&self.time, t)
    }
    /// The value at or before `t`, unless 0.5 s or more old.
    pub fn sample(&self, t: f64) -> Option<&T> {
        sample_at(&self.time, t).map(|i| &self.value[i])
    }
    pub fn iter(&self) -> impl Iterator<Item = (f64, &T)> + '_ {
        self.time.iter().copied().zip(self.value.iter())
    }
    /// Appends `value` unless it equals the last one (change-only streams).
    pub(crate) fn change(&mut self, time: f64, value: T)
    where
        T: PartialEq,
    {
        if self.value.last() != Some(&value) {
            self.push(time, value);
        }
    }
    fn heap(&self) -> usize {
        self.time.heap() + self.value.heap()
    }
    fn shrink(&mut self) {
        self.time.shrink();
        self.value.shrink();
    }
}

/// A [`Stream`] of a state the recorder refreshes every second: `sample(t)`
/// holds a value for [`Held::HOLD`] (instead of 0.5 s), so a seek between
/// refreshes still finds it and a source that stops reporting goes `None`.
#[derive(bincode::Encode, bincode::Decode, Clone, Debug)]
pub struct Held<T>(Stream<T>);

impl<T> Default for Held<T> {
    fn default() -> Self {
        Self(Stream::default())
    }
}

impl<T> Held<T> {
    /// Recorder refresh (1 s) plus its 2 s staleness cutoff, minus jitter.
    pub const HOLD: f64 = 2.5;

    pub fn len(&self) -> usize {
        self.0.len()
    }
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
    /// The value reported at or before `t`, unless [`Self::HOLD`] or more old.
    pub fn sample(&self, t: f64) -> Option<&T> {
        self.0.index_at(t).filter(|&i| t - self.0.time(i) < Self::HOLD).map(|i| self.0.value(i))
    }
    pub fn last(&self) -> Option<(f64, &T)> {
        self.0.last()
    }
    pub fn iter(&self) -> impl Iterator<Item = (f64, &T)> + '_ {
        self.0.iter()
    }
    /// The values reported from `from` to `to`.
    pub(super) fn within(&self, from: f64, to: f64) -> impl Iterator<Item = (f64, &T)> + '_ {
        let end = self.0.index_at(to).map_or(0, |i| i + 1);
        let start = (0..end).rev().take_while(|&i| self.0.time(i) >= from).last().unwrap_or(end);
        (start..end).map(|i| (self.0.time(i), self.0.value(i)))
    }
    pub(crate) fn push(&mut self, time: f64, value: T) {
        self.0.push(time, value);
    }
    fn heap(&self) -> usize {
        self.0.heap()
    }
    fn shrink(&mut self) {
        self.0.shrink();
    }
}

/// A header `H` and a list of `T` per packet. Items of all packets share one
/// [`Column`]: no allocation per packet.
#[derive(bincode::Encode, bincode::Decode, Clone, Debug)]
pub struct Series<H, T> {
    time: Column<f64>,
    head: Column<H>,
    /// Item range per packet.
    range: Column<(u32, u32)>,
    items: Column<T>,
    /// Start of the packet being decoded.
    open: usize,
}

/// A [`Series`] without a header.
pub type Lists<T> = Series<(), T>;

impl<H, T> Default for Series<H, T> {
    fn default() -> Self {
        Self { time: Column::default(), head: Column::default(), range: Column::default(), items: Column::default(), open: 0 }
    }
}

impl<H, T> Series<H, T> {
    pub fn len(&self) -> usize {
        self.time.len()
    }
    pub fn is_empty(&self) -> bool {
        self.time.is_empty()
    }
    pub fn time(&self, i: usize) -> f64 {
        self.time[i]
    }
    pub fn head(&self, i: usize) -> &H {
        &self.head[i]
    }
    pub fn items(&self, i: usize) -> &[T] {
        let (start, len) = self.range[i];
        self.items.slice(start as usize, len as usize)
    }
    /// Items of every packet, in order.
    pub fn all_items(&self) -> impl Iterator<Item = &T> + '_ {
        (0..self.len()).flat_map(|i| self.items(i))
    }
    pub fn last(&self) -> Option<usize> {
        self.len().checked_sub(1)
    }
    pub fn index_at(&self, t: f64) -> Option<usize> {
        index_at(&self.time, t)
    }
    /// The packet at or before `t`, unless 0.5 s or more old.
    pub fn sample(&self, t: f64) -> Option<usize> {
        sample_at(&self.time, t)
    }
    /// Adds an item to the packet being decoded (see `commit`).
    pub(crate) fn stage(&mut self, item: T) -> Option<()> {
        self.items.push_group(&mut self.open, item)
    }
    pub(crate) fn staged(&self) -> &[T] {
        self.items.slice(self.open, self.items.len() - self.open)
    }
    /// Closes the packet being decoded with the staged items.
    pub(crate) fn commit(&mut self, time: f64, head: H) {
        let end = self.items.len();
        self.time.push(time);
        self.head.push(head);
        self.range.push((self.open as u32, (end - self.open) as u32));
        self.open = end;
    }
    /// Drops staged items of a packet that failed to decode.
    pub(crate) fn rollback(&mut self) {
        self.items.truncate(self.open);
        self.open = self.items.len();
    }
    fn heap(&self) -> usize {
        self.time.heap() + self.head.heap() + self.range.heap() + self.items.heap()
    }
    fn shrink(&mut self) {
        self.time.shrink();
        self.head.shrink();
        self.range.shrink();
        self.items.shrink();
    }
}

/// A handle to raw bytes: kept in [`Blobs`] (rasters, read synchronously by
/// the analysis) or left in the file (parking JPEGs, decoded asynchronously
/// by the browser anyway): read the record at [`Blob::record`] and pass it
/// to [`extract`](super::decode::extract).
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

/// Bounded LRU cache of compressed LZ4 Type 21 raster blobs read on demand
/// from the source file, keeping long drives bounded in WebAssembly memory.
pub const RASTER_CACHE_BYTES: usize = 12 << 20;

/// Bounded LRU cache of decoded Type 15 proximity contours read on demand
/// from the source file (~1,900 samples ≈ 68 s of driving).
pub const CONTOUR_CACHE_BYTES: usize = 4 << 20;

pub(crate) type ContourData = ([i16; 720], [i16; 360]);

const CONTOUR_CACHE_MAX: usize = CONTOUR_CACHE_BYTES / size_of::<ContourData>();

#[derive(Debug, Default)]
struct ContourStore {
    entries: std::collections::HashMap<u64, (u64, Box<ContourData>)>,
    tick: u64,
    wanted: Vec<u64>,
}

#[derive(Debug, Default)]
pub(crate) struct ContourCache(std::cell::RefCell<ContourStore>);

impl Clone for ContourCache {
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl ContourCache {
    pub(crate) fn has_room(&self) -> bool {
        self.0.borrow().entries.len() < CONTOUR_CACHE_MAX
    }

    pub(crate) fn warm(&self, offset: u64, data: ContourData) {
        let mut s = self.0.borrow_mut();
        if s.entries.len() >= CONTOUR_CACHE_MAX || s.entries.contains_key(&offset) {
            return;
        }
        s.tick += 1;
        let tick = s.tick;
        s.entries.insert(offset, (tick, Box::new(data)));
    }

    #[cfg(any(test, target_arch = "wasm32"))]
    pub(crate) fn insert(&self, offset: u64, data: ContourData) {
        let mut s = self.0.borrow_mut();
        s.tick += 1;
        let tick = s.tick;
        if let Some(entry) = s.entries.get_mut(&offset) {
            entry.0 = tick;
            return;
        }
        if s.entries.len() >= CONTOUR_CACHE_MAX {
            let target = CONTOUR_CACHE_MAX * 3 / 4;
            let mut order: Vec<(u64, u64)> = s.entries.iter().map(|(&k, (t, _))| (*t, k)).collect();
            order.sort_unstable_by_key(|&(t, _)| t);
            for (_, k) in order {
                if s.entries.len() <= target {
                    break;
                }
                s.entries.remove(&k);
            }
        }
        s.entries.insert(offset, (tick, Box::new(data)));
    }

    pub(crate) fn get_or_want<R>(&self, offset: u64, f: impl FnOnce(&[i16; 720], &[i16; 360]) -> R) -> Option<R> {
        let mut s = self.0.borrow_mut();
        s.tick += 1;
        let tick = s.tick;
        if let Some((used, data)) = s.entries.get_mut(&offset) {
            *used = tick;
            let (ring, cm) = &**data;
            return Some(f(ring, cm));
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

#[derive(Debug, Default)]
struct RasterStore {
    entries: std::collections::HashMap<u64, (u64, Vec<u8>)>,
    tick: u64,
    bytes: usize,
    wanted: Vec<u64>,
}

#[derive(Debug, Default)]
pub(crate) struct RasterCache(std::cell::RefCell<RasterStore>);

impl Clone for RasterCache {
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl RasterCache {
    /// Caches a raster during streaming while within budget (so short drives
    /// and the start of long drives need zero re-reads).
    pub(crate) fn warm(&self, offset: u64, data: &[u8]) {
        let mut s = self.0.borrow_mut();
        if s.bytes + data.len() > RASTER_CACHE_BYTES || s.entries.contains_key(&offset) {
            return;
        }
        let mut buf = Vec::new();
        if buf.try_reserve_exact(data.len()).is_err() {
            return;
        }
        buf.extend_from_slice(data);
        s.tick += 1;
        let tick = s.tick;
        s.bytes += buf.len();
        s.entries.insert(offset, (tick, buf));
    }

    /// Inserts an on-demand raster, evicting the oldest entries when over budget.
    #[cfg(any(test, target_arch = "wasm32"))]
    pub(crate) fn insert(&self, offset: u64, data: &[u8]) {
        let mut s = self.0.borrow_mut();
        s.tick += 1;
        let tick = s.tick;
        if let Some(entry) = s.entries.get_mut(&offset) {
            entry.0 = tick;
            return;
        }
        if data.len() > RASTER_CACHE_BYTES {
            return;
        }
        if s.bytes + data.len() > RASTER_CACHE_BYTES {
            let target = (RASTER_CACHE_BYTES * 3 / 4).min(RASTER_CACHE_BYTES - data.len());
            let mut order: Vec<(u64, u64, usize)> = s.entries.iter().map(|(&k, (t, v))| (*t, k, v.len())).collect();
            order.sort_unstable_by_key(|&(t, _, _)| t);
            for (_, k, len) in order {
                if s.bytes <= target {
                    break;
                }
                if s.entries.remove(&k).is_some() {
                    s.bytes = s.bytes.saturating_sub(len);
                }
            }
        }
        let mut buf = Vec::new();
        if buf.try_reserve_exact(data.len()).is_err() {
            return;
        }
        buf.extend_from_slice(data);
        s.bytes += buf.len();
        s.entries.insert(offset, (tick, buf));
    }

    pub(crate) fn get_or_want<R>(&self, offset: u64, f: impl FnOnce(&[u8]) -> R) -> Option<R> {
        let mut s = self.0.borrow_mut();
        s.tick += 1;
        let tick = s.tick;
        if let Some((used, data)) = s.entries.get_mut(&offset) {
            *used = tick;
            return Some(f(data));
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

    pub(crate) fn has_wanted(&self) -> bool {
        !self.0.borrow().wanted.is_empty()
    }

    #[cfg(any(test, target_arch = "wasm32"))]
    pub(crate) fn take_wanted(&self) -> Vec<u64> {
        std::mem::take(&mut self.0.borrow_mut().wanted)
    }
}

/// Append-only byte arena in fixed chunks: adding never moves earlier blobs
/// and wastes at most one blob's size per chunk.
#[derive(Clone, Debug, Default)]
pub struct Blobs {
    pub(super) chunks: Vec<Vec<u8>>,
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
    fn heap(&self) -> usize {
        self.chunks.iter().map(|c| c.capacity()).sum::<usize>() + cap(&self.chunks)
    }
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Indicator {
    Left = 1,
    Right = 2,
    Both = 3,
}

impl Indicator {
    pub fn as_str(self) -> &'static str {
        match self {
            Indicator::Left => "left",
            Indicator::Right => "right",
            Indicator::Both => "both",
        }
    }
}

/// Type 1 motion. Acceleration describes the observed motion, not pedals.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct Motion {
    /// Steering wheel degrees, positive right.
    pub steering: f32,
    /// m/s², positive forward.
    pub longitudinal: f32,
    /// m/s², positive left.
    pub lateral: f32,
    /// rad/s, positive left.
    pub yaw_rate: f32,
    pub indicator: Option<Indicator>,
}

/// Type 9 control state is independent of GPS availability.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NavState {
    pub behavior: u8,
    pub status: u8,
    pub lane_change: u8,
    pub reason: u8,
    pub counter: u32,
}

/// Object state and normalized closest-in-path tint from the same type 2 packet.
/// Resolve the vector index before any track filtering, joining or smoothing.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObjectAlert {
    pub state: u8,
    pub headway: u8,
    pub lead: bool,
    pub lamp_flags: u8,
}

/// Type 2 dynamic object in the car frame (x forward, y left, metres).
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Track {
    pub x: f32,
    pub y: f32,
    pub yaw: f32,
    pub width: f32,
    pub height: f32,
    pub length: f32,
    /// Forward/left displacement rates; `vx` is NaN when absent (see `rates`).
    pub vx: f32,
    pub vy: f32,
    pub id: u16,
    pub alert: ObjectAlert,
    /// Object class (`ape::OBJECTS`).
    pub kind: u8,
    pub indicator: Option<Indicator>,
}

impl Track {
    pub fn rates(&self) -> Option<(f32, f32)> {
        (!self.vx.is_nan()).then_some((self.vx, self.vy))
    }
}

/// Type 2 static object (field 1): lights, signs, arrows.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Landmark {
    pub dimensions: [f32; 3],
    pub x: f32,
    pub y: f32,
    pub height: f32,
    pub yaw: f32,
    /// Field 6, e.g. a speed sign's limit.
    pub value: u32,
    /// Field 4: cones, posts, bins and the like keep it while they are in
    /// view, whatever their class. 0 is none.
    pub id: u16,
    pub kind: u8,
}

/// Type 3 class 1 object (field 11 position).
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Object {
    pub x: f32,
    pub y: f32,
    pub height: f32,
}

/// Type 3 class 3 traffic light.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Signal {
    pub x: f32,
    pub y: f32,
    pub height: f32,
    pub state: u8,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct LanePoint {
    pub x: f32,
    pub dx: f32,
    pub y: f32,
    pub dy: f32,
}

/// Type 4 lane: three polylines (fields 3, 4, 5) in [`Lanes::points`].
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Lane {
    pub ego: bool,
    pub styles: [u8; 2],
    pub start: u32,
    pub len: [u8; 3],
}

impl Lane {
    /// Whether an edge of this style is paint and solid. A 5 divides the
    /// directions: the car traces a solid line there, and lanes on both
    /// sides report it. None is a kerb or not known.
    pub fn paint(style: u8) -> Option<bool> {
        match style { 4 | 5 => Some(true), 6 => Some(false), _ => None }
    }
}

#[derive(bincode::Encode, bincode::Decode, Clone, Debug, Default)]
pub struct Lanes {
    pub packets: Lists<Lane>,
    /// Type 8.3 direction and intervention. Repeated active samples refresh expiry.
    pub support: Stream<[u8; 2]>,
    pub points: Column<LanePoint>,
}

impl Lanes {
    pub(crate) fn set_support(&mut self, time: f64, value: [u8; 2]) {
        if value[1] != 0 || self.support.last().is_some_and(|(_, v)| v[1] != 0) {
            self.support.push(time, value);
        }
    }

    /// The three polylines of a lane.
    pub fn lines(&self, lane: &Lane) -> [&[LanePoint]; 3] {
        let all = self.points.slice(lane.start as usize, lane.len.iter().map(|&n| n as usize).sum());
        let (a, rest) = all.split_at(lane.len[0] as usize);
        let (b, c) = rest.split_at(lane.len[1] as usize);
        [a, b, c]
    }
}

/// Type 23 detection point in cm (car frame).
#[repr(C)]
#[derive(bytemuck::Pod, bytemuck::Zeroable, bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub struct BevPoint {
    pub x: i16,
    pub y: i16,
    pub direction: i16,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub struct PointGroup {
    pub kind: u8,
    /// White/yellow like BevAgg Lines; 0 when absent.
    pub color: u8,
    pub start: u32,
    pub len: u32,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Debug, Default)]
pub struct BevPoints {
    pub frame: u16,
    pub packets: Lists<PointGroup>,
    pub points: Column<BevPoint>,
}

impl BevPoints {
    pub fn points(&self, g: &PointGroup) -> &[BevPoint] {
        self.points.slice(g.start as usize, g.len as usize)
    }
}

pub const FORECAST_STRIDE: usize = 7;
pub const FORECAST_POINTS: usize = 40;

/// Type 23 trajectory, spaced in distance. Per point: forward cm, left cm,
/// path cm, speed cm/s, ms, heading mrad, acceleration cm/s².
#[repr(C)]
#[derive(bytemuck::Pod, bytemuck::Zeroable, bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Forecast {
    /// Seconds covered (0 for a stationary packet).
    /// -1 when the path has no timing vector.
    pub duration: f32,
    pub data: [i16; FORECAST_STRIDE * FORECAST_POINTS],
}

/// Type 21 birdseye scan: LZ4 rasters (384 × 255), decoded on demand.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Scan {
    pub frame: u16,
    pub value: Blob,
    pub area: Option<Blob>,
    pub feature: Option<Blob>,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct Transform {
    pub x: f64,
    pub y: f64,
    pub angle: f64,
}

pub fn compose(a: Transform, b: Transform) -> Transform {
    let (s, c) = a.angle.sin_cos();
    Transform { x: a.x + c * b.x - s * b.y, y: a.y + s * b.x + c * b.y, angle: a.angle + b.angle }
}

/// A parking JPEG tile (type 29), left in the file.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Tile {
    pub jpeg: Blob,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub layers: u8,
    /// Dense tiles use 7.5 cm cells, the surface 3.75 cm.
    pub dense: bool,
}

impl Tile {
    pub fn step(&self) -> f32 {
        if self.dense {
            0.075
        } else {
            0.0375
        }
    }
}

pub const DENSE_TILES: usize = 17;

/// One keyframe's parking scene: surface plus up to 17 dense parts.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Parking {
    pub id: u32,
    pub pose: Transform,
    pub surface: Tile,
    pub dense: [Option<Tile>; DENSE_TILES],
}

/// Type 24 parking bay.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Bay {
    pub x: f32,
    pub y: f32,
    pub dx: f32,
    pub dy: f32,
    pub length: f32,
    pub width: f32,
}

/// Planar type 20 layers report whole centimetres. Keep them that way
/// until a diagnostic layer actually draws a packet.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlanarPoint {
    pub x_cm: i16,
    pub y_cm: i16,
    pub color: u32,
}

impl From<PlanarPoint> for ObsPoint {
    fn from(p: PlanarPoint) -> Self {
        Self { x: (f64::from(p.x_cm) / 100.) as f32, y: (f64::from(p.y_cm) / 100.) as f32, z: 0., color: p.color }
    }
}

/// Type 20 observation point (metres) with its 0xRRGGBB colour.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct ObsPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub color: u32,
}

/// Type 27 packed volume; the runs alternate skip and occupied lengths.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub struct VolumeHead {
    /// Rows, columns, layers (384, 255, 12).
    pub grid: [u16; 3],
    pub extent_cm: [u16; 3],
    pub origin_cm: [i16; 3],
    pub occupied: u32,
}

/// Radians.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// The payload reader understood the packet.
    Read,
    /// A table without fields.
    Empty,
    /// Unknown type or a layout the reader rejects.
    Unsupported,
}

/// An inspector index entry: time, status and the record's place in the file.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Packet {
    pub time: f64,
    /// offset (37 bits) · status (2) · size (25).
    loc: u64,
}

const SIZE_BITS: u32 = 25;

impl Packet {
    pub(crate) fn new(time: f64, offset: u64, size: usize, status: Status) -> Self {
        let s = match status {
            Status::Read => 0,
            Status::Empty => 1,
            Status::Unsupported => 2,
        };
        Packet { time, loc: offset << (SIZE_BITS + 2) | s << SIZE_BITS | size as u64 }
    }
    /// Byte offset of the record in the file.
    pub fn offset(&self) -> u64 {
        self.loc >> (SIZE_BITS + 2)
    }
    /// Record size including its 18-byte header and source.
    pub fn size(&self) -> usize {
        (self.loc & ((1 << SIZE_BITS) - 1)) as usize
    }
    pub fn status(&self) -> Status {
        match self.loc >> SIZE_BITS & 3 {
            0 => Status::Read,
            1 => Status::Empty,
            _ => Status::Unsupported,
        }
    }
}

/// Largest file offset a [`Packet`] can hold (128 GiB).
pub const MAX_OFFSET: u64 = (1 << 37) - 1;

#[derive(bincode::Encode, bincode::Decode, Clone, Debug, Default)]
pub struct Channel {
    /// UISV message type (`ape::MESSAGES`).
    pub id: u8,
    pub packets: Column<Packet>,
    pub empty: u32,
    pub unsupported: u32,
}

impl Channel {
    pub fn index_at(&self, t: f64) -> Option<usize> {
        self.packets.partition_point(|p| p.time <= t).checked_sub(1)
    }
}

#[derive(Clone, Debug, Default)]
pub struct Log {
    pub(crate) blocks: super::block::Index,
    /// Unix milliseconds of the first record.
    pub start_ms: i64,
    /// Time of the last record.
    pub duration: f64,
    pub records: u64,
    pub sequence: super::health::Sequence,
    /// Why decoding stopped early ("" when it didn't).
    pub warning: String,
    /// Per message type, sorted by id.
    pub channels: Vec<Channel>,

    /// Type 1: km/h.
    pub speed: Stream<f32>,
    pub motion: Stream<Motion>,
    pub brakes: Stream<bool>,
    /// Source `;state=` tag: `Scene.state` openings bits (park bit 7 clear).
    pub openings: Held<u16>,
    /// Type 1 field 11 poses chained across frame resets.
    pub poses: Vec<LocalPose>,
    /// Change-only: type 1 field 5 (FSD engaged), type 31 field 0
    /// (intervention counter), type 41 field 0 (FSD available).
    pub engaged: Stream<u32>,
    pub interventions: Stream<u32>,
    pub available: Stream<u32>,
    /// Change-only: type 1 field 0, an index into `ape::GEARS`.
    pub gears: Stream<u8>,
    /// Type 2.
    pub tracks: Lists<Track>,
    pub landmarks: Lists<Landmark>,
    /// Type 3.
    pub objects: Lists<Object>,
    pub signals: Lists<Signal>,
    /// Type 4.
    pub lanes: Lanes,
    /// Type 9: GPS route, estimated remaining route metres.
    pub route: Vec<Fix>,
    pub remaining: Stream<f32>,
    pub nav_states: Stream<NavState>,
    pub notices: Stream<String>,
    /// Type 14: degrees in [0, 360).
    pub compass: Stream<f32>,
    /// Type 15: 360 (forward, left) cm contour samples, interleaved.
    pub proximity: Stream<[i16; 720]>,
    /// The same packets' per-point clearance from the car's own body, cm;
    /// −1 where the point's flag is clear. The firmware draws those points
    /// transparent (libApVizGodot `colorFromRubberbandPoint`); recordings
    /// flag real obstacles behind the car that way too. Same times and
    /// indices as `proximity`.
    pub proximity_cm: Stream<[i16; 360]>,
    /// File-backed Type 15 contour record handles (`Blob::Record`), used on
    /// browser replay instead of holding all 360-point rings in WASM memory.
    pub(crate) proximity_records: Stream<Blob>,
    /// Type 20 observation layers.
    pub edges: Lists<ObsPoint>,
    pub line_points: Lists<PlanarPoint>,
    pub planner: Lists<PlanarPoint>,
    pub destination: Lists<ObsPoint>,
    /// Raw furniture classes, with the class code in color.
    pub furniture: Lists<ObsPoint>,
    pub lagu: Lists<PlanarPoint>,
    /// Type 21.
    pub raster: Stream<Scan>,
    /// Type 23.
    pub points: BevPoints,
    pub forecasts: Stream<Forecast>,
    /// Type 24: bays, with the status text index in `texts` as header.
    pub autopark: Series<u32, Bay>,
    pub texts: Vec<String>,
    /// Type 27.
    pub volumes: Series<VolumeHead, u16>,
    /// Type 29.
    pub parking: Stream<Parking>,
    /// Type 42: navigation destination.
    pub targets: Stream<LatLon>,
    /// The recorder's map replies (`super::map`): matched edges, and the
    /// edges described so far by ascending id.
    pub matches: Held<super::map::MapMatch>,
    pub map_edges: Vec<super::map::MapEdge>,

    pub blobs: Blobs,
    /// Transient bounded cache of file-backed Type 21 rasters (`Blob::Record`).
    pub(crate) raster_cache: RasterCache,
    /// Transient bounded cache of file-backed Type 15 contours (`Blob::Record`).
    pub(crate) contour_cache: ContourCache,
    /// Registered parking frame poses by type 29 packet index, for the
    /// inspector (the only details that depend on earlier packets).
    pub(crate) park_poses: Vec<(u32, [f64; 3])>,
}

fn cap<T>(v: &Vec<T>) -> usize {
    v.capacity() * size_of::<T>()
}

impl Log {
    /// The bytes of a blob kept in memory (`None`: read it from the file).
    pub fn blob(&self, b: Blob) -> Option<&[u8]> {
        self.blobs.get(b)
    }

    /// Passes the bytes of `b` (from `Blobs` or the transient raster cache) to `f`.
    /// Records a cache miss for `Blob::Record` so the renderer can fetch its block.
    pub fn with_blob<R>(&self, b: Blob, f: impl FnOnce(&[u8]) -> R) -> Option<R> {
        match b {
            Blob::Memory { .. } => self.blobs.get(b).map(f),
            Blob::Record { offset, .. } => self.raster_cache.get_or_want(offset, f),
        }
    }

    pub fn proximity_first_time(&self) -> Option<f64> {
        if !self.proximity.is_empty() {
            Some(self.proximity.time(0))
        } else if !self.proximity_records.is_empty() {
            Some(self.proximity_records.time(0))
        } else {
            None
        }
    }

    pub fn proximity_index_at(&self, t: f64) -> Option<usize> {
        if !self.proximity.is_empty() {
            self.proximity.index_at(t)
        } else {
            self.proximity_records.index_at(t)
        }
    }

    pub fn proximity_time(&self, i: usize) -> f64 {
        if !self.proximity.is_empty() {
            self.proximity.time(i)
        } else {
            self.proximity_records.time(i)
        }
    }

    /// Passes contour `i` (from memory or the transient contour cache) to `f`.
    /// Records a cache miss for file-backed contours so the renderer can fetch their block.
    pub fn with_proximity<R>(&self, i: usize, f: impl FnOnce(&[i16; 720], Option<&[i16; 360]>) -> R) -> Option<R> {
        if !self.proximity.is_empty() {
            let ring = self.proximity.value(i);
            let cm = (self.proximity_cm.len() == self.proximity.len()).then(|| self.proximity_cm.value(i));
            return Some(f(ring, cm));
        }
        match *self.proximity_records.value(i) {
            Blob::Record { offset, .. } => self.contour_cache.get_or_want(offset, |r, c| f(r, Some(c))),
            Blob::Memory { .. } => None,
        }
    }

    /// Passes the proximity contour at or before `t` (within 0.5 s) to `f`.
    pub fn with_proximity_sample<R>(&self, t: f64, f: impl FnOnce(&[i16; 720], Option<&[i16; 360]>) -> R) -> Option<R> {
        let i = self.proximity_index_at(t).filter(|&i| t - self.proximity_time(i) < 0.5)?;
        self.with_proximity(i, f)
    }

    /// Last reported gear at `t` (`ape::GEARS` index, 0 = Unknown).
    pub fn gear_at(&self, t: f64) -> u8 {
        self.gears.index_at(t).map_or(0, |i| *self.gears.value(i))
    }

    /// Whom the car follows in a type 2 packet: the one that sets its speed,
    /// else the closest one in its path.
    pub fn followed(&self, packet: usize) -> Option<&Track> {
        let tracks = self.tracks.items(packet);
        tracks.iter().find(|t| t.alert.state == 1).or_else(|| tracks.iter().find(|t| t.alert.lead))
    }

    pub fn channel(&self, id: u8) -> Option<&Channel> {
        self.channels.binary_search_by_key(&id, |c| c.id).ok().map(|i| &self.channels[i])
    }

    pub(crate) fn channel_index(&mut self, id: u8) -> usize {
        match self.channels.binary_search_by_key(&id, |c| c.id) {
            Ok(i) => i,
            Err(i) => {
                self.channels.insert(i, Channel { id, ..Channel::default() });
                i
            }
        }
    }

    pub fn text(&self, i: u32) -> &str {
        &self.texts[i as usize]
    }

    pub(crate) fn intern(&mut self, s: String) -> u32 {
        match self.texts.iter().position(|t| *t == s) {
            Some(i) => i as u32,
            None => {
                self.texts.push(s);
                self.texts.len() as u32 - 1
            }
        }
    }

    /// The minor object warning tests VehicleState.4 (indicator). A newer
    /// speed-only packet implicitly clears a previously reported indicator.
    pub fn signaling(&self, time: f64) -> bool {
        let Some(i) = self.motion.index_at(time) else { return false };
        time - self.motion.time(i) < 0.5 && self.motion.value(i).indicator.is_some()
            && self.speed.index_at(time).is_some_and(|j| self.speed.time(j) == self.motion.time(i))
    }

    /// Heap bytes per column (capacities), largest first.
    pub fn heap(&self) -> Vec<(&'static str, usize)> {
        let mut v = vec![
            ("channels", self.channels.iter().map(|c| c.packets.heap()).sum::<usize>() + cap(&self.channels)),
            ("speed", self.speed.heap()),
            ("navigation", self.nav_states.heap()),
            ("planner", self.planner.heap() + self.destination.heap()),
            ("furniture", self.furniture.heap()),
            ("notices", self.notices.heap() + self.notices.iter().map(|(_, s)| s.capacity()).sum::<usize>()),
            ("motion", self.motion.heap()),
            ("brakes", self.brakes.heap() + self.openings.heap()),
            ("poses", cap(&self.poses)),
            ("autopilot", self.engaged.heap() + self.interventions.heap() + self.available.heap() + self.gears.heap()),
            ("tracks", self.tracks.heap()),
            ("landmarks", self.landmarks.heap()),
            ("objects", self.objects.heap()),
            ("signals", self.signals.heap()),
            ("lanes", self.lanes.packets.heap() + self.lanes.points.heap() + self.lanes.support.heap()),
            ("route", cap(&self.route) + self.remaining.heap() + self.compass.heap() + self.targets.heap()),
            ("proximity", self.proximity.heap() + self.proximity_cm.heap() + self.proximity_records.heap()),
            ("observations", self.edges.heap() + self.line_points.heap() + self.lagu.heap()),
            ("raster", self.raster.heap()),
            ("points", self.points.packets.heap() + self.points.points.heap()),
            ("forecasts", self.forecasts.heap()),
            ("autopark", self.autopark.heap() + self.texts.iter().map(|s| s.capacity()).sum::<usize>()),
            ("volumes", self.volumes.heap()),
            ("parking", self.parking.heap() + cap(&self.park_poses)),
            ("map", self.matches.heap() + cap(&self.map_edges) + self.map_edges.iter().map(|e| cap(&e.line)).sum::<usize>()),
            ("blobs", self.blobs.heap()),
        ];
        v.sort_by(|a, b| b.1.cmp(&a.1));
        v
    }

    /// Releases growth headroom once the log is complete.
    pub(crate) fn shrink(&mut self) {
        for c in &mut self.channels {
            c.packets.shrink();
        }
        self.speed.shrink();
        self.motion.shrink();
        self.brakes.shrink();
        self.openings.shrink();
        self.poses.shrink_to_fit();
        self.engaged.shrink();
        self.interventions.shrink();
        self.available.shrink();
        self.gears.shrink();
        self.tracks.shrink();
        self.landmarks.shrink();
        self.objects.shrink();
        self.signals.shrink();
        self.lanes.packets.shrink();
        self.lanes.points.shrink();
        self.lanes.support.shrink();
        self.route.shrink_to_fit();
        self.remaining.shrink();
        self.notices.shrink();
        self.compass.shrink();
        self.proximity.shrink();
        self.proximity_cm.shrink();
        self.proximity_records.shrink();
        self.edges.shrink();
        self.line_points.shrink();
        self.nav_states.shrink();
        self.planner.shrink();
        self.destination.shrink();
        self.furniture.shrink();
        self.lagu.shrink();
        self.raster.shrink();
        self.points.packets.shrink();
        self.points.points.shrink();
        self.forecasts.shrink();
        self.autopark.shrink();
        self.volumes.shrink();
        self.parking.shrink();
        self.targets.shrink();
        self.matches.shrink();
        self.map_edges.shrink_to_fit();
        self.park_poses.shrink_to_fit();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packets_pack_offset_status_and_size() {
        let p = Packet::new(1.5, MAX_OFFSET, (1 << 25) - 1, Status::Unsupported);
        assert_eq!((p.offset(), p.size(), p.status()), (MAX_OFFSET, (1 << 25) - 1, Status::Unsupported));
        let p = Packet::new(0.0, 12345, 18, Status::Empty);
        assert_eq!((p.offset(), p.size(), p.status()), (12345, 18, Status::Empty));
    }

    #[test]
    fn series_commit_and_rollback() {
        let mut s = Lists::<u8>::default();
        s.stage(1).unwrap();
        s.stage(2).unwrap();
        s.commit(0.0, ());
        s.stage(3).unwrap();
        s.rollback();
        s.commit(1.0, ());
        assert_eq!((s.items(0), s.items(1)), (&[1, 2][..], &[][..]));
        assert_eq!(s.sample(1.4), Some(1));
        assert_eq!(s.sample(1.5), None);
        assert_eq!(s.index_at(-1.0), None);
    }

    #[test]
    fn columns_keep_groups_contiguous_across_chunks() {
        let mut c = Column::<u64>::default();
        let cap = Column::<u64>::CAP;
        for i in 0..cap - 2 {
            c.push(i as u64);
        }
        let mut start = c.len();
        for v in [7, 8, 9, 10] {
            c.push_group(&mut start, v).unwrap();
        }
        assert_eq!((start, c.slice(start, 4)), (cap, &[7, 8, 9, 10][..]));
        assert_eq!(c.get(cap - 3), Some(&(cap as u64 - 3)));
        assert_eq!(c.get(cap - 2), None);
        c.truncate(cap - 2);
        assert_eq!(c.len(), cap - 2);
        let mut sorted = Column::<u64>::default();
        for i in 0..2 * cap + 5 {
            assert_eq!(sorted.push(i as u64), i);
        }
        assert_eq!(sorted.partition_point(|&v| v < cap as u64 + 3), cap + 3);
        assert_eq!(sorted.partition_point(|_| true), 2 * cap + 5);
        let (mut g, mut start) = (Column::<u64>::default(), 0);
        assert!((0..cap).all(|i| g.push_group(&mut start, i as u64).is_some()));
        assert!(g.push_group(&mut start, 0).is_none());
    }

    #[test]
    fn blobs_never_move() {
        let mut b = Blobs::default();
        let a = b.add(&[1; 1000]);
        let big = b.add(&vec![2; 600 << 10]);
        let c = b.add(&[3; 10]);
        assert_eq!(b.get(a), Some(&[1; 1000][..]));
        assert_eq!(b.get(big).unwrap().len(), 600 << 10);
        assert_eq!(b.get(c), Some(&[3; 10][..]));
    }
}
