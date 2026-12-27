//! Route-map highlights: takeovers, top speed, stops, traffic lights and
//! turns.
use super::autopilot::{autopilot, EngagementKind};
use crate::log::model::Log;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChapterKind {
    Peak,
    Stop,
    Left,
    Right,
    Lights,
    Takeover,
}

impl ChapterKind {
    pub fn as_str(self) -> &'static str {
        match self {
            ChapterKind::Peak => "peak",
            ChapterKind::Stop => "stop",
            ChapterKind::Left => "left",
            ChapterKind::Right => "right",
            ChapterKind::Lights => "lights",
            ChapterKind::Takeover => "takeover",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Chapter {
    pub kind: ChapterKind,
    pub time: f64,
    pub end: f64,
    pub label: String,
}

#[derive(Clone, Copy)]
struct Run {
    start: f64,
    end: f64,
    previous: f64,
    integral: f64,
}

#[derive(Default)]
struct Runs {
    finished: Vec<Run>,
    current: Option<Run>,
}

impl Runs {
    // Keep the unfinished interval across input blocks. A short flicker
    // can resume, but a telemetry outage or a change of sign splits it.
    fn add(&mut self, time: f64, amount: f64, gap: f64, minimum: f64) {
        if amount == 0. { return; }
        if let Some(run) = &mut self.current {
            let dt = time - run.end;
            if dt <= gap && amount * run.previous >= 0. {
                run.integral += (amount + run.previous) * 0.5 * dt;
                run.previous = amount;
                run.end = time;
                return;
            }
            if run.end - run.start >= minimum {
                self.finished.push(*run);
            }
        }
        self.current = Some(Run { start: time, end: time, previous: amount, integral: 0. });
    }

    fn iter(&self, minimum: f64) -> impl Iterator<Item = &Run> {
        self.finished.iter().chain(self.current.iter().filter(move |r| r.end - r.start >= minimum))
    }
}

const STOP: f64 = 2.;
const LIGHT: f64 = 1.;
const TURN: f64 = 0.7;

/// One index per growing drive. Telemetry streams can arrive independently.
#[derive(Default)]
pub(crate) struct Journey {
    speed: usize,
    motion: usize,
    signals: usize,
    peak: Option<(f64, f32)>,
    pub acceleration: (f32, f32),
    stops: Runs,
    lights: Runs,
    turns: Runs,
}

impl Journey {
    pub fn extend(&mut self, log: &Log) {
        let s = &log.speed;
        for i in self.speed..s.len() {
            let v = s.value(i).abs();
            if self.peak.is_none_or(|(_, b)| v > b) {
                self.peak = Some((s.time(i), v));
            }
            if v < 1. { self.stops.add(s.time(i), 1., 0.25, STOP); }
        }
        self.speed = s.len();
        let s = &log.signals;
        for i in self.signals..s.len() {
            if s.items(i).iter().any(|l| l.x > 0. && l.x < 35. && l.y.abs() < 12.) {
                self.lights.add(s.time(i), 1., 0.45, LIGHT);
            }
        }
        self.signals = s.len();
        let s = &log.motion;
        for i in self.motion..s.len() {
            let m = s.value(i);
            self.acceleration.0 = self.acceleration.0.max(m.longitudinal.abs());
            self.acceleration.1 = self.acceleration.1.max(m.lateral.abs());
            if m.yaw_rate.abs() > 0.08 {
                self.turns.add(s.time(i), m.yaw_rate.into(), 0.35, TURN);
            }
        }
        self.motion = s.len();
    }

    pub fn chapters(&self, ap: &super::autopilot::Autopilot, events: &mut Vec<Chapter>) {
        events.clear();
        for e in &ap.events {
            if e.kind == EngagementKind::Disengaged {
                events.push(Chapter { kind: ChapterKind::Takeover, time: (e.time - 3.).max(0.), end: e.time, label: e.describe() });
            }
        }
        if let Some((t, _)) = self.peak.filter(|p| p.1 > 1.) {
            events.push(Chapter { kind: ChapterKind::Peak, time: t, end: t, label: "Top speed".into() });
        }
        for r in self.stops.iter(STOP) {
            events.push(Chapter { kind: ChapterKind::Stop, time: r.start, end: r.end, label: format!("Stopped · {} s", (r.end - r.start).round()) });
        }
        for r in self.lights.iter(LIGHT) {
            events.push(Chapter { kind: ChapterKind::Lights, time: r.start, end: r.end, label: "Traffic lights".into() });
        }
        for r in self.turns.iter(TURN) {
            let degrees = r.integral.to_degrees().abs().round();
            if degrees < 40. { continue; }
            let (kind, side) = if r.integral > 0. { (ChapterKind::Left, "Left") } else { (ChapterKind::Right, "Right") };
            events.push(Chapter { kind, time: r.start, end: r.end, label: format!("{side} turn · {degrees}°") });
        }
        events.sort_by(|a, b| a.time.total_cmp(&b.time));
    }
}

pub fn chapters(log: &Log) -> Vec<Chapter> {
    let mut index = Journey::default();
    index.extend(log);
    let mut events = vec![];
    index.chapters(&autopilot(log), &mut events);
    events
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::test_stream;
    use crate::log::model::{Motion, Signal};

    #[test]
    fn extending_a_partial_drive_matches_a_full_rebuild() {
        let mut index = Journey::default();
        let mut events = vec![];
        let mut log = Log::default();
        for i in 0..90 {
            let t = i as f64 * 0.1 + if i < 50 { 0. } else { 1. };
            log.speed.push(t, if i < 25 { 0. } else { i as f32 });
            let yaw_rate = if i < 20 { 0.5 } else { -0.5 };
            log.motion.push(t, Motion { yaw_rate, longitudinal: -2., ..Default::default() });
            log.signals.stage(Signal { x: 15., y: 0., height: 3., state: 1, right_arrow: false }).unwrap();
            log.signals.commit(t, ());
            index.extend(&log);
            index.extend(&log);
            index.chapters(&autopilot(&log), &mut events);
            assert_eq!(events, chapters(&log));
            assert_eq!(index.acceleration, (2., 0.));
        }
    }

    #[test]
    fn identifies_sustained_turns_and_ignores_brief_corrections() {
        let motion: Vec<_> = (0..31)
            .map(|i| (i as f64 * 0.1, Motion { yaw_rate: if i < 26 { -0.5 } else { 0.5 }, ..Motion::default() }))
            .collect();
        let log = Log { motion: test_stream(&motion), ..Log::default() };
        assert_eq!(
            chapters(&log),
            vec![Chapter { kind: ChapterKind::Right, time: 0.0, end: 2.5, label: "Right turn · 72°".into() }]
        );
    }

    #[test]
    fn never_joins_separate_low_speed_events_across_a_data_outage() {
        let speed: Vec<_> = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 30, 31, 32, 33, 34, 35].iter().map(|&i| (i as f64 / 10.0, 0.0f32)).collect();
        assert!(chapters(&Log { speed: test_stream(&speed), ..Log::default() }).is_empty());
    }

    #[test]
    fn orders_top_speed_signal_approaches_and_stops_even_when_their_intervals_overlap() {
        let speed: Vec<_> = (0..35).map(|i| (i as f64 / 10.0, if i < 10 { 40.0 - i as f32 } else { 0.0 })).collect();
        let mut log = Log { speed: test_stream(&speed), ..Log::default() };
        for &(time, _) in &speed {
            log.signals.stage(Signal { x: if time >= 0.5 { 15.0 } else { 100.0 }, y: 1.0, height: 5.0, state: 1, right_arrow: false }).unwrap();
            log.signals.commit(time, ());
        }
        let got: Vec<_> = chapters(&log).iter().map(|c| (c.kind, c.time)).collect();
        assert_eq!(got, vec![(ChapterKind::Peak, 0.0), (ChapterKind::Lights, 0.5), (ChapterKind::Stop, 1.0)]);
    }
}
