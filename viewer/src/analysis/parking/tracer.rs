//! Folds scans and reads their markings, in steps short enough for a frame.
use super::feed::Folded;
use super::marks::{Mark, Marks};
use super::memory::{Memory, Place, Scan, CELL};
use glam::Vec2;
use std::sync::Arc;

/// Side of the map of observed ground, in blocks.
pub const SEEN: usize = 128;
/// Cells along a block.
const BLOCK: i32 = 8;
/// A block in metres.
pub const SEEN_STEP: f32 = BLOCK as f32 * CELL;

/// The paint after some scans, ready to draw.
#[derive(Clone, Default)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Trace {
    pub done: Folded,
    /// Changes with the markings.
    pub revision: u64,
    pub marks: Arc<[Mark]>,
    /// The memory's frame in that of the run's first pose.
    pub place: Place,
    /// Where the scans decide what is painted, 0–255 per block, and the
    /// first block's corner in the memory, metres.
    pub seen: Arc<[u8]>,
    pub corner: Vec2,
}

#[derive(Default)]
pub struct Tracer {
    memory: Memory,
    marks: Marks,
    done: Folded,
    car: Vec2,
}

impl Tracer {
    pub fn fold(&mut self, restart: bool, time: f64, scan: Scan) {
        if restart {
            let revision = self.marks.revision + 1;
            *self = Self { marks: Marks::after(revision), ..Self::default() };
        }
        let car = scan.car;
        self.memory.fold(scan);
        self.car = car.then(self.memory.place().inverse()).at;
        if self.done.count == 0 { self.done.first = time; }
        self.done.last = time;
        self.done.count += 1;
    }

    /// The second step of a scan. `read` makes up for it when left out.
    pub fn vote(&mut self) {
        self.memory.vote();
    }

    /// Stabilise marks on the usual scans even while catching up after a
    /// seek. Only the last scan in a batch needs to build the display mask.
    pub fn finish_scan(&mut self) {
        self.vote();
        if self.done.count <= 10 || self.done.count.is_multiple_of(2) { self.marks.update(&mut self.memory); }
    }

    pub fn read(&mut self) -> Trace {
        self.finish_scan();
        let marks: Arc<[Mark]> = self.marks.shown().cloned().collect();
        let first = (self.car / SEEN_STEP).round() - SEEN as f32 * 0.5;
        let mut seen = vec![0u8; SEEN * SEEN];
        // One or two scans are not enough to overrule anything.
        if self.done.count >= 3 {
            let waiting: Vec<_> = self.memory.crossings.suspected()
                .filter(|z| !marks.iter().any(|m| matches!(m, Mark::Zebra(b) if b.centre().distance(z.centre()) < 3.))).collect();
            self.memory.observed(BLOCK, |[x, y], evidence| {
                let (u, v) = (x / BLOCK - first.x as i32, y / BLOCK - first.y as i32);
                if !(0..SEEN as i32).contains(&u) || !(0..SEEN as i32).contains(&v) { return; }
                let middle = (Vec2::new(x as f32, y as f32) + BLOCK as f32 * 0.5) * CELL;
                if waiting.iter().any(|z| z.covers(middle, 0.6)) { return; }
                seen[v as usize * SEEN + u as usize] = ((evidence - 0.05) / 0.15 * 255.).clamp(0., 255.) as u8;
            });
        }
        Trace { done: self.done, revision: self.marks.revision, marks, place: self.memory.place(), seen: seen.into(), corner: first * SEEN_STEP }
    }
}
