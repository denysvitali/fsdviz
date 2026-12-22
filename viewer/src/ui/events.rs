//! Recorded replay events. Index each new packet once while a drive loads.
use crate::log::{fields, model::Log};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Warning { id: u16, minor: bool },
    Intervention(Option<u8>),
    Abort(u8),
}

impl Kind {
    pub fn key(self) -> &'static str {
        match self {
            Self::Warning { .. } => "warning",
            Self::Intervention(_) => "intervention",
            Self::Abort(_) => "abort",
        }
    }

    fn title(self) -> String {
        match self {
            Self::Warning { id, minor } => {
                let label = if minor { "Minor warning" } else { "Collision warning" };
                format!("{label} · track #{id}")
            }
            Self::Intervention(reason) => {
                let detail = match reason {
                    Some(1) => "stalk",
                    Some(2) => "brake",
                    Some(3) => "steering",
                    Some(4) => "accelerator",
                    Some(5) => "Autopilot stack switch",
                    _ => return "Intervention recorded".into(),
                };
                format!("Intervention · {detail}")
            }
            Self::Abort(code) => {
                let name = fields::label("9", 18, code.into()).unwrap_or_default();
                let reason = name.trim_start_matches("ABORTING_").replace('_', " ").to_lowercase();
                format!("Lane change aborted · {reason}")
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Marker {
    pub kind: Kind,
    pub start: f64,
    pub end: f64,
}

impl Marker {
    pub fn title(self, log: &Log) -> String {
        let mut title = self.kind.title();
        match self.kind {
            Kind::Warning { .. } if self.end > self.start => {
                title.push_str(&format!(" · {:.2} s", self.end - self.start));
            }
            Kind::Intervention(_) if stayed_on(log, self.start) => title.push_str(" · FSD stayed on"),
            _ => {}
        }
        title
    }
}

// Engagement only stores changes. Speed records every type 1 timestamp.
// Evaluate at display time so a later chunk can complete the evidence.
fn stayed_on(log: &Log, time: f64) -> bool {
    let (start, end) = (time - 0.5, time + 0.5);
    let Some(i) = log.engaged.index_at(start) else { return false };
    if *log.engaged.value(i) != 1 || log.engaged.index_at(end) != Some(i) {
        return false;
    }
    let c = &log.interventions;
    if let Some(j) = c.index_at(end) {
        if j > 0 && c.time(j) >= start {
            return false;
        }
    }
    let speed = &log.speed;
    let Some(first) = speed.index_at(start) else { return false };
    let Some(last) = speed.index_at(end) else { return false };
    let through = if speed.time(last) < end { last + 1 } else { last };
    through < speed.len() && (first..through).all(|j| speed.time(j + 1) - speed.time(j) < 0.5)
}

#[derive(Default)]
pub struct Events {
    pub markers: Vec<Marker>,
    tracks: usize,
    nav: usize,
    // Only warnings present in the previous packet can continue.
    active: Vec<usize>,
}

impl Events {
    fn add(&mut self, time: f64, kind: Kind) -> usize {
        self.markers.push(Marker { kind, start: time, end: time });
        self.markers.len() - 1
    }

    pub fn extend(&mut self, log: &Log) {
        let nav = &log.nav_states;
        for i in self.nav..nav.len() {
            let (time, state) = (nav.time(i), nav.value(i));
            let prev = i.checked_sub(1).map(|j| nav.value(j));
            // Last reason persists. Never infer a new event from the reason alone.
            if let Some(old) = prev.filter(|old| state.counter > old.counter) {
                let fresh = state.counter - old.counter == 1 && state.reason != old.reason
                    && time - nav.time(i - 1) < 0.5;
                self.add(time, Kind::Intervention(fresh.then_some(state.reason)));
            }
            let code = state.lane_change;
            if prev.is_none_or(|old| old.lane_change != code || time - nav.time(i - 1) >= 0.5)
                && fields::label("9", 18, code.into()).is_some_and(|s| s.starts_with("ABORTING_"))
            {
                self.add(time, Kind::Abort(code));
            }
        }
        self.nav = nav.len();

        let mut next = vec![];
        for i in self.tracks..log.tracks.len() {
            let time = log.tracks.time(i);
            for t in log.tracks.items(i) {
                let minor = match t.alert.state {
                    4 => false,
                    7 if log.signaling(time) => true,
                    _ => continue,
                };
                let kind = Kind::Warning { id: t.id, minor };
                let index = self.active.iter().copied().find(|&j| {
                    let m = self.markers[j];
                    m.kind == kind && time - m.end < 0.5
                }).unwrap_or_else(|| self.add(time, kind));
                self.markers[index].end = time;
                next.push(index);
            }
            std::mem::swap(&mut self.active, &mut next);
            next.clear();
        }
        self.tracks = log.tracks.len();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{analysis::velocity::test_track, log::model::NavState};

    #[test]
    fn staying_engaged_requires_data_through_the_window() {
        let mut log = Log::default();
        log.engaged.push(0., 1);
        log.interventions.push(0., 7);
        for i in 0..6 {
            log.speed.push(i as f64 / 4., 30.);
        }
        assert!(!stayed_on(&log, 1.));
        log.speed.push(1.5, 30.);
        assert!(stayed_on(&log, 1.));
        log.interventions.push(1.4, 8);
        assert!(!stayed_on(&log, 1.));
        log.interventions = Default::default();
        log.engaged.push(1.2, 0);
        assert!(!stayed_on(&log, 1.));
    }

    #[test]
    fn warnings_end_on_cancellation_or_gap() {
        let mut log = Log::default();
        let mut events = Events::default();
        let mut car = test_track(14, 8, 10., 0., 0.);
        for (time, state) in [(0., 4), (0.1, 4), (0.2, 7), (0.3, 4), (1., 4)] {
            car.alert.state = state;
            log.tracks.stage(car).unwrap();
            log.tracks.commit(time, ());
            events.extend(&log);
        }
        assert_eq!(events.markers.len(), 3);
        assert_eq!(events.markers[0].end, 0.1);
        assert_eq!(events.markers[1].start, 0.3);
    }

    #[test]
    fn repeated_reason_and_abort_do_not_imply_new_events() {
        let mut log = Log::default();
        let mut events = Events::default();
        for (i, (counter, reason, lane_change)) in [(2, 1, 26), (3, 2, 23), (3, 2, 23), (4, 2, 10)].into_iter().enumerate() {
            log.nav_states.push(i as f64 * 0.1, NavState { counter, reason, lane_change, ..Default::default() });
        }
        events.extend(&log);
        events.extend(&log);
        let kinds: Vec<_> = events.markers.iter().map(|m| m.kind).collect();
        assert_eq!(kinds, [Kind::Intervention(Some(2)), Kind::Abort(23), Kind::Intervention(None)]);
    }
}
