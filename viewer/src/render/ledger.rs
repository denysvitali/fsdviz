//! What a test's renderer compiled and drew. The AP pane may do neither for
//! the first time once it is visible (docs/performance.md).
use std::cell::RefCell;
use std::collections::{BTreeMap, HashSet};

#[derive(Default)]
pub struct Ledger {
    /// Pipelines by label, in order.
    pub compiled: Vec<String>,
    /// The meshes of models that reached the screen, each with its material.
    pub drawn: HashSet<(usize, usize)>,
    /// Who first made this picture differ from the last. A paused page stops
    /// drawing when nobody does.
    pub changed: Option<&'static str>,
    /// The last upload to each place, by the line that made it.
    pub written: BTreeMap<(&'static str, u32, (u32, u32)), u64>,
    /// Stands in for the wall clock, ms.
    clock: Option<f64>,
}

thread_local! {
    static LEDGER: RefCell<Ledger> = RefCell::default();
}

pub fn compiled(label: Option<&str>) {
    LEDGER.with_borrow_mut(|l| l.compiled.push(label.unwrap_or("unnamed").into()));
}

pub fn drew(mesh: usize, material: usize) {
    LEDGER.with_borrow_mut(|l| l.drawn.insert((mesh, material)));
}

pub fn changed(by: &'static str) {
    LEDGER.with_borrow_mut(|l| { l.changed.get_or_insert(by); });
}

#[track_caller]
pub fn wrote(at: (u32, u32), data: &[u8]) {
    let by = std::panic::Location::caller();
    LEDGER.with_borrow_mut(|l| l.written.insert((by.file(), by.line(), at), xxhash_rust::xxh3::xxh3_64(data)));
}

/// From now on this thread's clock stands at `now`, but for a little that
/// each look at it takes: work within a time budget always gets as far.
pub fn set_clock(now: f64) {
    LEDGER.with_borrow_mut(|l| l.clock = Some(now));
}

pub fn tick() -> Option<f64> {
    LEDGER.with_borrow_mut(|l| {
        let clock = l.clock.as_mut()?;
        *clock += 0.25;
        Some(*clock)
    })
}

/// Everything since the last call.
pub fn take() -> Ledger {
    LEDGER.take()
}
