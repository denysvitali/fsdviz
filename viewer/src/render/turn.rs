//! Spreads work that can wait over the frames of a playing replay: any two
//! of these jobs in one frame can miss it.

/// Work a layer can put off, by how long it may wait.
#[derive(Clone, Copy, Debug)]
pub enum Job {
    /// What the next scan of a recording shows of the roadside, in half a
    /// dozen steps by the time it's due.
    Roadside,
    /// One part of the next street map, due within 48 m of driving.
    Map,
    /// Matching the lanes with the photo, four times a second.
    Snap,
    /// The raised ground, decoding a tile or building the field.
    Hills,
}

const JOBS: usize = 4;

impl Job {
    /// Frames to wait before going ahead anyway.
    fn patience(self) -> u8 {
        match self {
            Job::Roadside | Job::Map => 1,
            Job::Snap => 6,
            Job::Hills => 12,
        }
    }
}

#[derive(Debug, Default)]
pub struct Turn {
    taken: bool,
    waited: [u8; JOBS],
}

impl Turn {
    /// This frame did work that could not wait.
    pub fn take(&mut self) {
        self.taken = true;
    }

    /// Whether `job` runs now. Ask only with something to do.
    pub fn may(&mut self, job: Job, playing: bool) -> bool {
        let waited = &mut self.waited[job as usize];
        if playing && self.taken && *waited < job.patience() {
            *waited += 1;
            return false;
        }
        *waited = 0;
        self.taken = true;
        true
    }

    pub fn next_frame(&mut self) {
        self.taken = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jobs_take_turns_but_none_waits_for_long() {
        let mut turn = Turn::default();
        assert!(turn.may(Job::Map, true) && !turn.may(Job::Snap, true));
        turn.next_frame();
        assert!(turn.may(Job::Snap, true));
        // Every frame is busy.
        let mut ran = [0; JOBS];
        for _ in 0..70 {
            turn.next_frame();
            turn.take();
            for job in [Job::Map, Job::Snap, Job::Hills] { ran[job as usize] += u32::from(turn.may(job, true)); }
        }
        assert_eq!([Job::Map, Job::Snap, Job::Hills].map(|job| ran[job as usize]), [35, 10, 5]);
        turn.next_frame();
        assert!(turn.may(Job::Map, false) && turn.may(Job::Snap, false));
    }
}
