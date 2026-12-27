use crate::RequestId;

const FIRST_MS: f64 = 500.;
const LONGEST_MS: f64 = 30_000.;
/// So often a store may not have an object it names, about 15 s.
const MISSES: u32 = 5;

/// When to ask for something again.
#[derive(Default)]
pub struct Load {
    pub request: Option<RequestId>,
    tries: u32,
    after: f64,
    missing: bool,
    damaged: bool,
    /// Damaged twice or never there: give up on it.
    pub dead: bool,
}

impl Load {
    pub fn due(&self, now: f64) -> bool {
        // The caller's clock may have been set back.
        !self.dead && self.request.is_none() && (now >= self.after || self.after - now > 2. * LONGEST_MS)
    }

    pub fn arrived(&mut self) {
        (self.request, self.tries, self.missing) = (None, 0, false);
    }

    pub fn failed(&mut self, now: f64, missing: bool) {
        self.after = now + (FIRST_MS * f64::from(1u32 << self.tries.min(10))).min(LONGEST_MS);
        (self.request, self.tries, self.missing) = (None, self.tries + 1, missing);
        self.dead |= missing && self.tries >= MISSES;
    }

    /// Its content was wrong. Tried once more, in case a cache was.
    pub fn damaged(&mut self) {
        self.request = None;
        self.dead = self.damaged;
        self.damaged = true;
    }

    /// The connection works again.
    pub fn hurry(&mut self, now: f64) {
        if !self.missing {
            self.after = self.after.min(now);
        }
    }
}
