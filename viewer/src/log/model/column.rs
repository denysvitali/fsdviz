//! Append-only containers of the decoded log (overview: [`super`]).
use std::mem::size_of;

/// Bytes per [`Column`] chunk once a column outgrows its first chunk.
const CHUNK_BYTES: usize = 1 << 20;

/// An append-only vector in fixed-size chunks. Growing never copies more
/// than one chunk, so loading a long drive doesn't leave a doubled
/// reallocation behind in WebAssembly memory (which never shrinks).
/// Indices are virtual (`chunk << shift | offset`); a group of items kept
/// contiguous by [`Column::push_group`] may leave a gap at a chunk's end.
#[derive(bincode::Encode, bincode::Decode, Clone, Debug)]
pub struct Column<T> {
    pub(in crate::log) chunks: Vec<Vec<T>>,
}

impl<T> Default for Column<T> {
    fn default() -> Self {
        Self { chunks: vec![] }
    }
}

impl<T> Column<T> {
    // Items above CHUNK_BYTES fail to compile (ilog2 of 0).
    const SHIFT: u32 = (CHUNK_BYTES / if size_of::<T>() == 0 { 1 } else { size_of::<T>() }).ilog2();
    pub(in crate::log) const CAP: usize = 1 << Self::SHIFT;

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
    pub(super) fn heap(&self) -> usize {
        self.chunks.iter().map(|c| c.capacity() * size_of::<T>()).sum::<usize>() + cap(&self.chunks)
    }
    pub(super) fn shrink(&mut self) {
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
    pub(in crate::log) time: Column<f64>,
    pub(in crate::log) value: Column<T>,
}

impl<T> Default for Stream<T> {
    fn default() -> Self {
        Self { time: Column::default(), value: Column::default() }
    }
}

pub(super) fn index_at(times: &Column<f64>, t: f64) -> Option<usize> {
    times.partition_point(|&x| x <= t).checked_sub(1)
}

pub(super) fn sample_at(times: &Column<f64>, t: f64) -> Option<usize> {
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
    pub(super) fn heap(&self) -> usize {
        self.time.heap() + self.value.heap()
    }
    pub(super) fn shrink(&mut self) {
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
    pub(in crate::log) fn within(&self, from: f64, to: f64) -> impl Iterator<Item = (f64, &T)> + '_ {
        let end = self.0.index_at(to).map_or(0, |i| i + 1);
        let start = (0..end).rev().take_while(|&i| self.0.time(i) >= from).last().unwrap_or(end);
        (start..end).map(|i| (self.0.time(i), self.0.value(i)))
    }
    pub(crate) fn push(&mut self, time: f64, value: T) {
        self.0.push(time, value);
    }
    pub(super) fn heap(&self) -> usize {
        self.0.heap()
    }
    pub(super) fn shrink(&mut self) {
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
    pub(super) fn heap(&self) -> usize {
        self.time.heap() + self.head.heap() + self.range.heap() + self.items.heap()
    }
    pub(super) fn shrink(&mut self) {
        self.time.shrink();
        self.head.shrink();
        self.range.shrink();
        self.items.shrink();
    }
}

/// Heap bytes of a `Vec`, not counting what its items hold.
pub(super) fn cap<T>(v: &Vec<T>) -> usize {
    v.capacity() * size_of::<T>()
}
