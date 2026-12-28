//! Seekable release assets. The snapshot knows the first frame's size and
//! hash. That frame is the usual z10 index: its sizes give every other offset.
//! Keep the layout immutable. A different ordering or split needs a new name.
use crate::object::{hex, Error};
use crate::proto::{Object, TileIndex};
use std::collections::HashSet;

/// Well below the 2 GiB ceiling, even for a dense city. Never split a frame.
pub const PART: u32 = 512 << 20;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Position {
    pub part: u32,
    pub offset: u32,
}

impl Position {
    pub fn file(&self, index: &Object) -> String {
        format!("tiles-v1-{}-{}.zst", hex(&index.sha256), self.part)
    }

    /// Reserve space for a frame, returning its start.
    pub fn take(&mut self, object: &Object) -> Result<Self, Error> {
        if !object.valid() {
            return Err(Error::Size);
        }
        if self.offset + object.size > PART {
            self.part = self.part.checked_add(1).ok_or(Error::Size)?;
            self.offset = 0;
        }
        let at = *self;
        self.offset += object.size;
        Ok(at)
    }
}

/// First the index itself. Keep render tiles of one level together, nearby
/// ones consecutive in Morton order. A run of them costs one request. Roads
/// and inspector data come separately so they never interrupt such a run.
pub fn layout<'a>(index: &'a Object, tiles: &'a TileIndex) -> Result<Vec<(Position, &'a Object)>, Error> {
    // At most 64 by 64 tiles per shard at z16.
    let spread = |v: u32| (0..6).fold(0, |bits, i| bits | ((v >> i) & 1) << (2 * i));
    let mut entries: Vec<_> = tiles.tiles.iter().collect();
    entries.sort_by_cached_key(|t| (t.z, spread(t.x) | (spread(t.y) << 1)));
    let mut seen = HashSet::new();
    let mut next = Position::default();
    std::iter::once(index)
        .chain(entries.iter().filter_map(|t| t.render.as_ref()))
        .chain(entries.iter().filter_map(|t| t.semantic.as_ref()))
        .chain(entries.iter().filter_map(|t| t.debug.as_ref()))
        .filter(|o| seen.insert(*o))
        .map(|o| Ok((next.take(o)?, o)))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::object::MAX_SIZE;
    use crate::proto::TileEntry;

    fn object(n: u8) -> Object {
        Object { sha256: vec![n; 32], size: MAX_SIZE, raw: 100 }
    }

    #[test]
    fn v1_keeps_each_level_and_kind_together_in_morton_order() {
        let tiles = TileIndex { tiles: [(16, 2, 0), (16, 0, 1), (16, 1, 1), (14, 0, 0), (16, 1, 0)].into_iter()
            .enumerate().map(|(i, (z, x, y))| TileEntry {
                z, x, y, render: Some(object(i as u8)), semantic: (z == 14).then(|| object(5)),
                debug: (z == 14).then(|| object(6)), ..Default::default()
            }).collect() };
        let index = object(99);
        let order: Vec<_> = layout(&index, &tiles).unwrap().iter().map(|(_, o)| o.sha256[0]).collect();
        assert_eq!(order, [99, 3, 4, 1, 2, 0, 5, 6]);
        assert_eq!(Position::default().file(&index), format!("tiles-v1-{}-0.zst", "63".repeat(32)));
    }

    #[test]
    fn positions_are_stable_at_a_split_and_objects_are_shared() {
        let tiles = TileIndex { tiles: (0..32).rev().map(|x| TileEntry {
            z: 16, x, render: Some(object(x as u8)), semantic: Some(object(40)), ..Default::default()
        }).collect() };
        let index = object(99);
        let entries = layout(&index, &tiles).unwrap();
        assert_eq!(entries.len(), 34);
        assert_eq!(entries[0], (Position::default(), &index));
        assert_eq!(entries[31], (Position { part: 0, offset: PART - MAX_SIZE }, &object(30)));
        assert_eq!(entries[32], (Position { part: 1, offset: 0 }, &object(31)));
        assert_eq!(entries[33], (Position { part: 1, offset: MAX_SIZE }, &object(40)));
        assert_eq!(layout(&Object::default(), &tiles), Err(Error::Size));
    }
}
