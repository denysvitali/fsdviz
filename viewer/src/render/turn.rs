//! Spreads work that can wait over the frames of a moving replay: any two of
//! these jobs in one frame can miss it. A resting one catches up instead.

/// Work a layer can put off, by how long it may wait.
#[derive(Clone, Copy, Debug)]
pub enum Job {
    /// What the next scan of a recording shows of the roadside, in half a
    /// dozen steps by the time it's due.
    Roadside,
    /// One part of the next street map, due within 48 m of driving.
    Map,
    /// Planning the street lamps on a new map or with new details.
    Lamps,
    /// Matching the lanes with the photo, four times a second.
    Snap,
    /// The raised ground, decoding a tile or building the field.
    Hills,
}

const JOBS: usize = 5;

impl Job {
    /// Frames to wait before going ahead anyway.
    fn patience(self) -> u8 {
        match self {
            Job::Roadside | Job::Map => 1,
            Job::Lamps | Job::Snap => 6,
            Job::Hills => 12,
        }
    }
}

/// Milliseconds a frame may add to catch up while the playhead is dragged,
/// and while it rests.
const CATCH_UP: [f64; 2] = [4., 10.];

#[derive(Debug, Default)]
pub struct Turn {
    taken: bool,
    waited: [u8; JOBS],
    /// Where the playhead was, unless it plays by itself.
    paused: Option<f64>,
    rests: bool,
    until: f64,
}

impl Turn {
    /// This frame did work that could not wait.
    pub fn take(&mut self) {
        self.taken = true;
    }

    /// Whether `job` runs now. Ask only with something to do.
    pub fn may(&mut self, job: Job) -> bool {
        self.may_or_due(job, false)
    }

    /// A job with a deadline in metres or time can run out of road
    /// before it runs out of frames. Charge it to this frame either way.
    pub fn may_or_due(&mut self, job: Job, due: bool) -> bool {
        let waited = &mut self.waited[job as usize];
        if !due && !self.rests && self.taken && *waited < job.patience() {
            *waited += 1;
            return false;
        }
        *waited = 0;
        self.taken = true;
        true
    }

    /// Whether a layer goes on with its next part instead of leaving it for
    /// the next frame. All layers share the time.
    pub fn more(&self, now: f64) -> bool {
        now < self.until
    }

    /// `paused` is the playhead's time, unless it plays or is live.
    pub fn next_frame(&mut self, now: f64, paused: Option<f64>) {
        self.taken = false;
        self.rests = paused.is_some() && self.paused == paused;
        self.until = paused.map_or(0., |_| now + CATCH_UP[usize::from(self.rests)]);
        self.paused = paused;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jobs_take_turns_but_none_waits_for_long() {
        let mut turn = Turn::default();
        assert!(turn.may(Job::Map) && !turn.may(Job::Snap));
        turn.next_frame(0., None);
        assert!(turn.may(Job::Snap));
        // Every frame is busy.
        let mut ran = [0; JOBS];
        for _ in 0..70 {
            turn.next_frame(0., None);
            turn.take();
            for job in [Job::Map, Job::Snap, Job::Hills] { ran[job as usize] += u32::from(turn.may(job)); }
        }
        assert_eq!([Job::Map, Job::Snap, Job::Hills].map(|job| ran[job as usize]), [35, 10, 5]);
        // At rest nothing is there to stutter.
        turn.next_frame(0., Some(5.));
        assert!(turn.may(Job::Map) && !turn.may(Job::Snap));
        turn.next_frame(0., Some(5.));
        assert!(turn.may(Job::Map) && turn.may(Job::Snap));
    }

    #[test]
    fn a_survey_cannot_wait_for_thirteen_frames_after_its_deadline() {
        let mut turn = Turn::default();
        for i in 1..=24 {
            turn.next_frame(0., None);
            turn.take();
            assert_eq!(turn.may_or_due(Job::Hills, i % 4 == 0), i % 4 == 0);
            assert!(!turn.may(Job::Hills));
        }
    }

    #[test]
    fn a_resting_playhead_catches_up_faster_than_a_dragged_one() {
        let mut turn = Turn::default();
        let mut spare = |at| {
            turn.next_frame(100., at);
            (0..50).take_while(|ms| turn.more(100. + f64::from(*ms))).count()
        };
        assert_eq!([None, Some(5.), Some(6.), Some(6.), None].map(&mut spare), [0, 4, 4, 10, 0]);
    }
}
