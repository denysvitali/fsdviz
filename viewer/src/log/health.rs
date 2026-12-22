//! UISV's envelope counter is shared across the observed UDP sources.
//! Track holes in a sliding window so out-of-order packets can fill them
//! without keeping a full set of packet IDs. These are sequence gaps, not
//! proof of network loss. Counter jumps or resets split the observation.
//! Packets the recorder left out on purpose (`;omit=N`) cancel as many holes.
#[derive(Default, Debug, Clone, bincode::Encode, bincode::Decode)]
pub struct Sequence {
    high: Option<u64>,
    seen: u128,
    span: u32,
    /// Announced omissions not yet matched to a hole; 0 while `missing` isn't.
    omitted: u64,
    pub missing: u64,
    pub discontinuities: u64,
    pub absent: u64,
}

impl Sequence {
    /// The recorder left out `n` packets before the next record.
    pub(super) fn omit(&mut self, n: u64) {
        self.omitted = self.omitted.saturating_add(n);
        self.settle();
    }

    fn settle(&mut self) {
        let n = self.omitted.min(self.missing);
        self.omitted -= n;
        self.missing -= n;
    }

    pub(super) fn observe(&mut self, id: Option<u64>) {
        let Some(id) = id else {
            self.absent += 1;
            return;
        };
        if let Some(last) = self.high {
            if id <= last && last - id < self.span as u64 {
                let bit = 1u128 << (last - id);
                if self.seen & bit == 0 {
                    // A late packet can fill a hole already put down to an omission.
                    match self.missing.checked_sub(1) {
                        Some(n) => self.missing = n,
                        None => self.omitted += 1,
                    }
                    self.seen |= bit;
                }
                return;
            }
            if id > last && id - last <= 1_000_000 {
                let delta = (id - last) as u32;
                self.missing += (delta - 1) as u64;
                self.settle();
                self.seen = self.seen.checked_shl(delta).unwrap_or(0) | 1;
                self.span = (self.span + delta).min(128);
                self.high = Some(id);
                return;
            }
            self.discontinuities += 1;
            self.omitted = 0;
        }
        self.high = Some(id);
        self.span = 1;
        self.seen = 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reordered_duplicates_and_reset() {
        let mut seq = Sequence::default();
        for n in [10, 12, 11, 11, 13, 145, 144, 144, 1, 2, u64::MAX] {
            seq.observe(Some(n));
        }
        assert_eq!((seq.missing, seq.discontinuities), (130, 2));
    }

    #[test]
    fn omissions_are_not_gaps_but_real_loss_still_is() {
        // 11, 12 and 15 were left out, 14 arrives late and 17 is lost.
        let mut seq = Sequence::default();
        for (n, omit) in [(10, 0), (13, 2), (16, 1), (14, 0), (18, 0)] {
            seq.omit(omit);
            seq.observe(Some(n));
        }
        assert_eq!((seq.missing, seq.omitted), (1, 0));
        // Announced before its hole shows up.
        let mut seq = Sequence::default();
        for (n, omit) in [(10, 0), (12, 0), (11, 1), (14, 0)] {
            seq.omit(omit);
            seq.observe(Some(n));
        }
        assert_eq!((seq.missing, seq.omitted), (0, 0));
        // A counter reset drops whatever was not matched.
        seq.omit(5);
        seq.observe(Some(1));
        seq.observe(Some(3));
        assert_eq!((seq.missing, seq.discontinuities), (1, 1));
    }
}
