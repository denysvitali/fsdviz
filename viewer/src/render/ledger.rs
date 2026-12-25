//! What a test's renderer compiled and drew. The AP pane may do neither for
//! the first time once it is visible (docs/performance.md).
use std::cell::RefCell;
use std::collections::HashSet;

#[derive(Default)]
pub struct Ledger {
    /// Pipelines by label, in order.
    pub compiled: Vec<String>,
    /// The meshes of models that reached the screen, each with its material.
    pub drawn: HashSet<(usize, usize)>,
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

/// Everything since the last call.
pub fn take() -> Ledger {
    LEDGER.take()
}
