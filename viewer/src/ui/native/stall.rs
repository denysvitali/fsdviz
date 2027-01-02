//! Says what the drawing thread is stuck in while it is. The controller
//! kills the pane after a second without a frame, and the counters of that
//! time die with it. What went to stderr is out by then.
use crate::render::trace;
use std::sync::{atomic::{AtomicU64, Ordering}, Arc};
use std::time::Duration;

/// Reported after this long in one turn of the loop, then each time it has
/// doubled. Milliseconds.
const LONG: u64 = 250;
const LOOK: Duration = Duration::from_millis(50);

/// Counts the turns of the drawing loop.
pub(super) struct Pulse(Arc<AtomicU64>);

impl Pulse {
    pub fn watch() -> Self {
        let turns = Arc::new(AtomicU64::new(0));
        let seen = Arc::downgrade(&turns);
        trace::follow();
        let _ = std::thread::Builder::new().name("stall".into()).spawn(move || {
            let mut watch = Watch::default();
            while let Some(turn) = seen.upgrade().map(|t| t.load(Ordering::Relaxed)) {
                if let Some(ms) = watch.look(turn, trace::now_ms() as u64) {
                    eprintln!("Stalled for {ms} ms in {}", trace::stuck_in());
                }
                std::thread::sleep(LOOK);
            }
        });
        Self(turns)
    }

    /// At work from here on, or done and waiting for input. Waiting is no stall.
    pub fn beat(&self, working: bool) {
        let turn = self.0.load(Ordering::Relaxed);
        self.0.store((turn / 2 + 1) * 2 + u64::from(working), Ordering::Relaxed);
    }
}

#[derive(Default)]
struct Watch {
    turn: u64,
    since: u64,
    next: u64,
}

impl Watch {
    /// How long a turn has taken, when that is due to be said. Odd turns work.
    fn look(&mut self, turn: u64, now: u64) -> Option<u64> {
        if turn != self.turn || turn.is_multiple_of(2) {
            *self = Self { turn, since: now, next: LONG };
            return None;
        }
        let ms = now - self.since;
        (ms >= self.next).then(|| { self.next = 2 * ms; ms })
    }
}

#[test]
fn a_stall_is_told_while_it_lasts_but_waiting_is_none() {
    let mut w = Watch::default();
    assert_eq!([0, 1000, 5000].map(|t| w.look(4, t)), [None; 3]);
    assert_eq!([5000, 5200, 5250, 5300, 5500, 5900].map(|t| w.look(7, t)), [None, None, Some(250), None, Some(500), None]);
    assert_eq!([6000, 6249, 6250].map(|t| w.look(9, t)), [None, None, Some(250)]);
}
