//! FSD engagement from the recording.
//!
//! Type 1 field 5 is 1 while FSD drives: on the CH sample every 1 → 0
//! change is matched within 50 ms by the type 31 intervention counter
//! stepping up, and type 9 code 64 mirrors it. Type 41 field 0 reads 1 for
//! 1–3 s before each engagement, and once without one while Autopark asked
//! to centre the wheel, so it's shown as an inferred "engaging" state. The
//! log doesn't say how the driver took over (wheel, brake or stalk); the
//! context is what FSD was doing just before.
use crate::log::model::{Indicator, Log, Stream};

/// A time interval in seconds, `end` exclusive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Span {
    pub start: f64,
    pub end: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EngagementKind {
    Engaged,
    Disengaged,
    /// "Engaging…" that didn't lead to an engagement.
    Attempt,
}

impl EngagementKind {
    /// The TypeScript name, also the `data-kind` value replay.css styles.
    pub fn as_str(self) -> &'static str {
        match self {
            EngagementKind::Engaged => "engaged",
            EngagementKind::Disengaged => "disengaged",
            EngagementKind::Attempt => "attempt",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signalled {
    Left,
    Right,
    Hazard,
}

impl Signalled {
    pub fn as_str(self) -> &'static str {
        match self {
            Signalled::Left => "left",
            Signalled::Right => "right",
            Signalled::Hazard => "hazard",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Engagement {
    pub kind: EngagementKind,
    pub time: f64,
    /// Disengagements: the intervention counter stepped within 0.5 s.
    pub counted: bool,
    /// Indicator in the 5 s before a disengagement (FSD was driving, but
    /// the driver can also request a lane change with the stalk).
    pub signalled: Option<Signalled>,
    /// Disengagements: km/h at the takeover.
    pub speed: Option<f32>,
}

impl Engagement {
    pub fn describe(&self) -> String {
        match self.kind {
            EngagementKind::Engaged => "FSD engaged".into(),
            EngagementKind::Attempt => "Engage attempt".into(),
            EngagementKind::Disengaged if !self.counted => "FSD disengaged".into(),
            EngagementKind::Disengaged => match self.signalled {
                None => "Driver took over".into(),
                Some(Signalled::Hazard) => "Driver took over · hazards on".into(),
                Some(s) => format!("Driver took over · {} indicator on", s.as_str()),
            },
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Autopilot {
    pub spans: Vec<Span>,
    /// Sorted by time.
    pub events: Vec<Engagement>,
}

impl Autopilot {
    pub fn engaged_at(&self, time: f64) -> bool {
        self.spans.iter().any(|s| time >= s.start && time < s.end)
    }
    /// The latest takeover within 5 s, so the pill says what just happened
    /// (Replay.tsx).
    pub fn takeover_at(&self, time: f64) -> Option<&Engagement> {
        self.events
            .iter()
            .rev()
            .find(|e| e.kind == EngagementKind::Disengaged && e.time <= time && time - e.time < 5.0)
    }
}

pub fn autopilot(log: &Log) -> Autopilot {
    let mut spans: Vec<Span> = vec![];
    let mut events = vec![];
    for (time, &value) in log.engaged.iter() {
        let open = spans.last().is_some_and(|s| s.end == f64::INFINITY);
        if value == 1 && !open {
            spans.push(Span { start: time, end: f64::INFINITY });
            events.push(Engagement { kind: EngagementKind::Engaged, time, counted: false, signalled: None, speed: None });
        } else if value != 1 && open {
            spans.last_mut().unwrap().end = time;
            let c = &log.interventions;
            let counted = (1..c.len()).any(|i| (c.time(i) - time).abs() < 0.5 && c.value(i) > c.value(i - 1));
            events.push(Engagement {
                kind: EngagementKind::Disengaged,
                time,
                counted,
                signalled: signalled(log, time),
                speed: log.speed.sample(time).copied(),
            });
        }
    }
    if let Some(last) = spans.last_mut().filter(|s| s.end == f64::INFINITY) {
        last.end = log.duration;
    }
    // A pending engagement that didn't lead to one within 1.5 s.
    let e = &log.engaging;
    for i in 0..e.len() {
        let (time, value) = (e.time(i), *e.value(i));
        if value != 1 {
            continue;
        }
        let end = (i + 1..e.len()).find(|&j| e.time(j) > time && *e.value(j) != 1).map_or(log.duration, |j| e.time(j));
        if !spans.iter().any(|s| s.start >= time - 0.1 && s.start <= end + 1.5) {
            events.push(Engagement { kind: EngagementKind::Attempt, time, counted: false, signalled: None, speed: None });
        }
    }
    events.sort_by(|a, b| a.time.total_cmp(&b.time));
    Autopilot { spans, events }
}

/// Change-only streams hold their value until the next entry.
fn held(stream: &Stream<u32>, time: f64) -> Option<u32> {
    stream.index_at(time).map(|i| *stream.value(i))
}

fn signalled(log: &Log, time: f64) -> Option<Signalled> {
    let m = &log.motion;
    let i = m.index_at(time)?;
    (0..=i).rev().take_while(|&i| m.time(i) >= time - 5.0).find_map(|i| {
        m.value(i).indicator.map(|d| match d {
            Indicator::Left => Signalled::Left,
            Indicator::Right => Signalled::Right,
            Indicator::Both => Signalled::Hazard,
        })
    })
}

/// "Engaging…" while type 41 says so and FSD isn't driving yet.
pub fn engaging_at(log: &Log, time: f64) -> bool {
    held(&log.engaging, time) == Some(1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::test_stream as stream;
    use crate::log::model::Motion;

    /// The 1:09 overtake from the CH sample: FSD signals right, the driver
    /// takes over.
    fn log() -> Log {
        let m = |t, indicator| (t, Motion { indicator, ..Motion::default() });
        Log {
            engaged: stream(&[(0.0, 0), (42.9, 1), (69.95, 0), (78.99, 1)]),
            interventions: stream(&[(0.0, 11), (69.91, 12)]),
            engaging: stream(&[(0.0, 0), (10.9, 1), (13.9, 0), (75.9, 1), (78.97, 0)]),
            motion: stream(&[m(60.0, None), m(66.8, Some(Indicator::Right)), m(69.4, None), m(70.0, None)]),
            speed: stream(&[(69.9, 41.0)]),
            duration: 100.0,
            ..Log::default()
        }
    }

    #[test]
    fn finds_engaged_spans_and_explains_the_takeover() {
        let ap = autopilot(&log());
        assert_eq!(ap.spans, vec![Span { start: 42.9, end: 69.95 }, Span { start: 78.99, end: 100.0 }]);
        let off = ap.events.iter().find(|e| e.kind == EngagementKind::Disengaged).unwrap();
        assert_eq!((off.time, off.counted, off.signalled, off.speed), (69.95, true, Some(Signalled::Right), Some(41.0)));
        assert_eq!(off.describe(), "Driver took over · right indicator on");
        assert!(ap.engaged_at(50.0));
        assert!(!ap.engaged_at(70.0));
        assert_eq!(ap.takeover_at(74.9).unwrap().time, 69.95);
        assert!(ap.takeover_at(74.95).is_none());
    }

    #[test]
    fn uncorroborated_disengagement_is_neutral() {
        let mut log = log();
        log.interventions = Stream::default();
        let ap = autopilot(&log);
        assert_eq!(ap.takeover_at(70.).unwrap().describe(), "FSD disengaged");
    }

    #[test]
    fn keeps_a_pending_engagement_that_led_nowhere_as_an_attempt() {
        let log = log();
        let ap = autopilot(&log);
        let attempts: Vec<f64> = ap.events.iter().filter(|e| e.kind == EngagementKind::Attempt).map(|e| e.time).collect();
        assert_eq!(attempts, vec![10.9]);
        assert!(engaging_at(&log, 12.0));
        assert!(!engaging_at(&log, 20.0));
    }
}
