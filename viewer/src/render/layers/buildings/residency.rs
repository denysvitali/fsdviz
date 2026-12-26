//! Which chunks of the buildings are meshed.
use crate::render::layers::buildings_mesh::CHUNK_VERTICES;
use crate::scenery::TileId;

/// Chunks considered per frame, empty ones included.
pub(super) const FRAME_CHUNKS: usize = 24;

/// A chunk the layer wants or holds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot {
    pub tile: TileId,
    pub chunk: usize,
    /// From the car, metres.
    pub distance: f64,
    /// With every detail. Kept when the chunk falls behind.
    pub fine: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Resident {
    slot: Slot,
    vertices: usize,
}

/// Which chunks are meshed: nearest first, bounded per frame and in total.
#[derive(Default)]
pub struct Residency {
    resident: Vec<Resident>,
}

impl Residency {
    pub fn vertices(&self) -> usize {
        self.resident.iter().map(|r| r.vertices).sum()
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.resident.len()
    }

    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.resident.is_empty()
    }

    /// Metres to the nearest resident chunk.
    pub fn nearest(&self) -> Option<f64> {
        self.resident.iter().map(|r| r.slot.distance).min_by(f64::total_cmp)
    }

    /// Resident in at least the detail wanted.
    pub fn holds(&self, slot: &Slot) -> bool {
        self.resident.iter().any(|r| r.slot.tile == slot.tile && r.slot.chunk == slot.chunk && (r.slot.fine || !slot.fine))
    }

    /// Forgets a tile's chunks.
    pub fn forget(&mut self, tile: TileId) {
        self.resident.retain(|r| r.slot.tile != tile);
    }

    /// Forgets everything, for a different mesh of the same tiles.
    pub fn clear(&mut self) -> impl Iterator<Item = Slot> + '_ {
        self.resident.drain(..).map(|r| r.slot)
    }

    /// One frame: refreshes distances from `distance`, drops chunks past
    /// `keep` metres, then meshes wanted chunks (`wanted`, nearest first)
    /// with `mesh(slot, cap) -> vertices` until `frame` vertices were made,
    /// evicting farther residents to stay under `total`. True when anything changed.
    pub fn step(
        &mut self,
        wanted: &[Slot],
        distance: impl Fn(&Slot) -> Option<f64>,
        keep: f64,
        (total, frame): (usize, usize),
        mut mesh: impl FnMut(Slot, usize) -> usize,
        mut drop: impl FnMut(Slot),
    ) -> bool {
        let mut changed = false;
        self.resident.retain_mut(|r| match distance(&r.slot) {
            Some(d) if d <= keep => {
                r.slot.distance = d;
                true
            }
            _ => {
                drop(r.slot);
                changed = true;
                false
            }
        });
        let (mut made, mut tried) = (0, 0);
        for &slot in wanted {
            if made >= frame || tried >= FRAME_CHUNKS {
                break;
            }
            if self.holds(&slot) {
                continue;
            }
            // The finer mesh replaces the plain one.
            self.resident.retain(|r| r.slot.tile != slot.tile || r.slot.chunk != slot.chunk);
            // Make room from the farthest residents beyond this chunk.
            let mut room = total.saturating_sub(self.vertices());
            while room < CHUNK_VERTICES.min(total) / 4 {
                let far = self.resident.iter().enumerate().filter(|(_, r)| r.slot.distance > slot.distance).max_by(|a, b| a.1.slot.distance.total_cmp(&b.1.slot.distance));
                let Some((i, _)) = far else { break };
                let r = self.resident.swap_remove(i);
                drop(r.slot);
                room += r.vertices;
            }
            if room == 0 {
                break;
            }
            tried += 1;
            let vertices = mesh(slot, room.min(CHUNK_VERTICES));
            self.resident.push(Resident { slot, vertices });
            made += vertices.max(1024);
            changed = true;
        }
        changed
    }
}
