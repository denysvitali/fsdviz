//! Forecast panel chart (ForecastPanel.tsx): APE's planned speed against the
//! recorded speed over the plan, in a `-18 0 254 68` SVG.
use crate::analysis::forecast::{current_forecast, travel, ForecastPoint, RecordedPoint};
use crate::log::Log;

/// The default cursor: the last of the 40 trajectory samples.
pub const LAST: usize = 39;

/// Once per fifth of a second for routine numbers during playback.
/// The state, warnings and the path itself use the current packet.
fn glance(time: f64) -> f64 { (time * 5.).floor() / 5. }

/// Signed speed in km/h for the stage and exported clip. Keep a steady
/// cadence for small changes, but never hold across a stop or gear change.
pub fn shown_speed(log: &Log, time: f64, playing: bool) -> Option<f32> {
    let &now = log.speed.sample(time)?;
    if !playing || now == 0. { return Some(now); }
    let t = glance(time);
    let recent = log.speed.sample(t).copied().filter(|&v| {
        v != 0. && v.signum() == now.signum() && (v - now).abs() < 0.5 && log.gear_at(t) == log.gear_at(time)
    });
    Some(recent.unwrap_or(now))
}

/// Caption only. The hatching belongs to the current frame, but spelling
/// out a one-packet disagreement flashes a whole line of text. Show it
/// immediately on inspection, and never carry it past the disagreement.
#[derive(Default)]
pub struct OverlapCaption {
    previous: Option<f64>,
    since: Option<f64>,
    visible: bool,
}

impl OverlapCaption {
    pub fn update(&mut self, time: f64, playing: bool, overlap: bool) -> bool {
        let continuous = self.previous.replace(time).is_some_and(|t| (0.0..=0.25).contains(&(time - t)));
        if overlap {
            let start = *self.since.get_or_insert(time);
            self.visible |= !playing || !continuous || time - start >= 0.16;
        } else {
            self.since = None;
            self.visible = false;
        }
        self.visible
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Readout {
    pub label: &'static str,
    pub distance: String,
    pub horizon: Option<String>,
}

/// Shared by the clip and the collapsed forecast panel. Pausing or
/// inspecting a sample restores tenths from the current packet.
pub fn readout(log: &Log, time: f64, playing: bool) -> Option<Readout> {
    let (_, plan) = current_forecast(log, time)?;
    let engaged = |t| log.engaged.index_at(t).is_some_and(|i| *log.engaged.value(i) == 1);
    let label = if engaged(time) { "Plan" } else { "Forecast" };
    let metres = travel(plan);
    let seconds = plan.duration;
    if metres <= 0. || seconds == 0. {
        return Some(Readout { label, distance: "Stationary".into(), horizon: None });
    }
    let distance = if playing {
        // Don't carry a number across a shift, a takeover or a replan.
        let t = glance(time);
        let d = current_forecast(log, t)
            .filter(|(_, p)| (p.duration - seconds).abs() < 0.5 && p.duration != 0.
                && log.gear_at(t) == log.gear_at(time) && engaged(t) == engaged(time))
            .map(|(_, p)| travel(p))
            .filter(|d| *d > 0. && (*d - metres).abs() <= (metres * 0.1).clamp(0.4, 1.))
            .unwrap_or(metres);
        let step = if d < 3. { 0.1 } else if d < 15. { 0.5 } else { 1. };
        if d < 0.1 { "<0.1 m".into() } else { format!("≈{} m", super::format::reading((d / step).round() * step)) }
    } else {
        format!("{metres:.1} m")
    };
    let horizon = if seconds < 0. { "Path only".into() }
        else if !playing { format!("{seconds:.1} s") }
        else if seconds < 1. { "<1 s".into() }
        else { format!("≈{seconds:.0} s") };
    Some(Readout { label, distance, horizon: Some(horizon) })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chart {
    pub low: f64,
    pub high: f64,
    seconds: f64,
}

impl Chart {
    /// Axis from both series, rounded out to 5 km/h (at least 5 apart).
    pub fn new(path: &[ForecastPoint], actual: &[RecordedPoint]) -> Self {
        let speeds = path
            .iter()
            .map(|p| p.speed)
            .chain(actual.iter().filter_map(|p| p.speed));
        let (min, max) = speeds.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
            (lo.min(v), hi.max(v))
        });
        let low = if min.is_finite() {
            (min / 5.0).floor() * 5.0
        } else {
            0.0
        };
        let high = if max.is_finite() {
            (low + 5.0).max((max / 5.0).ceil() * 5.0)
        } else {
            low + 5.0
        };
        let end = path.last().map_or(0.0, |p| p.seconds);
        Chart {
            low,
            high,
            seconds: if end != 0.0 { end } else { 1.0 },
        }
    }
    pub fn x(&self, seconds: f64) -> f64 {
        6.0 + 224.0 * seconds / self.seconds
    }
    pub fn y(&self, speed: f64) -> f64 {
        60.0 - 52.0 * (speed - self.low) / (self.high - self.low)
    }
    /// Path through (seconds, speed) points, broken where speed is missing.
    pub fn line(&self, points: impl IntoIterator<Item = (f64, Option<f64>)>) -> String {
        let mut d = String::new();
        let mut joined = false;
        for (s, v) in points {
            match v {
                Some(v) => {
                    if !d.is_empty() {
                        d.push(' ');
                    }
                    d += &format!(
                        "{}{:.2} {:.2}",
                        if joined { "L" } else { "M" },
                        self.x(s),
                        self.y(v)
                    );
                    joined = true;
                }
                None => joined = false,
            }
        }
        d
    }
}

/// The plan's last sample when the car is meant to move (`moving` in TS).
pub fn moving(path: &[ForecastPoint]) -> Option<&ForecastPoint> {
    path.last().filter(|e| e.meters > 0.0 && e.seconds > 0.0)
}

/// Distance between planned and reached position at a sample.
pub fn apart(point: &ForecastPoint, reached: Option<&RecordedPoint>) -> Option<f64> {
    reached.map(|r| (r.x - point.x).hypot(r.z - point.z))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log::{Forecast, FORECAST_POINTS, FORECAST_STRIDE};

    #[test]
    fn both_speed_displays_follow_stops_shifts_and_missing_data() {
        let mut log = Log::default();
        log.gears.push(0., crate::log::ape::DRIVE);
        log.gears.push(0.27, crate::log::ape::REVERSE);
        for (time, v) in [(0., 0.), (0.05, 0.1), (0.2, 0.2), (0.25, 0.3), (0.28, 0.4), (0.3, 0.), (0.4, -0.5), (0.45, -1.)] {
            log.speed.push(time, v);
        }
        let at = |t| shown_speed(&log, t, true);
        assert_eq!(at(0.05), Some(0.1));
        assert_eq!(at(0.25), Some(0.2));
        assert_eq!(shown_speed(&log, 0.25, false), Some(0.3));
        assert_eq!(at(0.28), Some(0.4));
        assert_eq!(at(0.3), Some(0.));
        assert_eq!(at(0.45), Some(-1.));
        assert_eq!(at(1.), None);
    }

    #[test]
    fn transient_disagreements_do_not_flash_the_caption() {
        for hz in [10, 30, 60, 120] {
            let mut caption = OverlapCaption::default();
            for i in 0..hz {
                let t = f64::from(i) / f64::from(hz);
                let hit = (0.1..0.25).contains(&t) || (0.4..0.9).contains(&t);
                assert_eq!(caption.update(t, true, hit), (0.56..0.9).contains(&t), "at {t}, {hz} Hz");
            }
            assert!(!caption.update(1., true, true));
            assert!(caption.update(1., false, true));
            assert!(caption.update(1.01, true, true));
            assert!(!caption.update(1.02, true, false));
            assert!(caption.update(0.05, true, true));
            assert!(!caption.update(0.06, true, false));
            assert!(caption.update(8., true, true));
        }
    }

    #[test]
    fn playback_numbers_settle_but_stops_replans_and_missing_packets_are_immediate() {
        let plan = |cm, duration| {
            let mut data = [0; FORECAST_STRIDE * FORECAST_POINTS];
            data[(FORECAST_POINTS - 1) * FORECAST_STRIDE + 2] = cm;
            Forecast { data, duration }
        };
        let mut log = Log::default();
        log.engaged.push(0., 1);
        log.forecasts.push(0., plan(815, 2.86));
        log.forecasts.push(0.05, plan(842, 2.78));
        log.forecasts.push(0.10, plan(231, 2.77));
        log.forecasts.push(0.15, plan(0, 0.));
        log.engaged.push(0.2, 0);
        log.forecasts.push(0.2, plan(412, -1.));
        let at = |t| readout(&log, t, true).unwrap();
        assert_eq!(at(0.), at(0.05));
        assert_eq!(at(0.05), Readout { label: "Plan", distance: "≈8 m".into(), horizon: Some("≈3 s".into()) });
        assert_eq!(readout(&log, 0.05, false).unwrap().distance, "8.4 m");
        assert_eq!(at(0.1).distance, "≈2.3 m");
        assert_eq!(at(0.15).distance, "Stationary");
        assert_eq!(at(0.2), Readout { label: "Forecast", distance: "≈4 m".into(), horizon: Some("Path only".into()) });
        assert_eq!(readout(&log, 0.36, true), None);
    }

    fn p(seconds: f64, speed: f64) -> ForecastPoint {
        ForecastPoint {
            seconds,
            meters: seconds * 10.0,
            speed,
            x: 0.0,
            z: -seconds,
            ..Default::default()
        }
    }

    #[test]
    fn chart_rounds_axis_and_breaks_lines() {
        let path = [p(0.0, 31.0), p(4.0, 44.0)];
        let actual = [
            RecordedPoint {
                seconds: 0.0,
                speed: Some(29.0),
                ..Default::default()
            },
            RecordedPoint {
                seconds: 2.0,
                speed: None,
                ..Default::default()
            },
            RecordedPoint {
                seconds: 4.0,
                speed: Some(40.0),
                ..Default::default()
            },
        ];
        let c = Chart::new(&path, &actual);
        assert_eq!((c.low, c.high), (25.0, 45.0));
        assert_eq!((c.x(0.0), c.x(4.0)), (6.0, 230.0));
        assert_eq!((c.y(25.0), c.y(45.0)), (60.0, 8.0));
        let d = c.line(actual.iter().map(|a| (a.seconds, a.speed)));
        assert_eq!(d.matches('M').count(), 2);
        assert!(!d.contains('L'));
        assert_eq!(
            c.line(path.iter().map(|a| (a.seconds, Some(a.speed))))
                .matches('L')
                .count(),
            1
        );
        assert!(moving(&path).is_some() && moving(&[p(0.0, 0.0)]).is_none());
        assert_eq!(apart(&path[1], Some(&actual[2])), Some(4.0));
    }

    #[test]
    fn empty_chart_has_a_five_kmh_axis() {
        let c = Chart::new(&[], &[]);
        assert_eq!((c.low, c.high), (0.0, 5.0));
    }
}
