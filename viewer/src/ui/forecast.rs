//! Forecast panel chart (ForecastPanel.tsx): APE's planned speed against the
//! recorded speed over the plan, in a `-18 0 254 68` SVG.
use crate::analysis::forecast::{ForecastPoint, RecordedPoint};

/// The default cursor: the last of the 40 trajectory samples.
pub const LAST: usize = 39;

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
