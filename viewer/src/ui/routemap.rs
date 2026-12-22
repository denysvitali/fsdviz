//! Route map geometry (RouteMap.tsx): north-up projection into the
//! 320 × 232 SVG, the simplified path, speed/acceleration colouring and
//! picking the nearest point.
use std::collections::BTreeMap;

use crate::analysis::route::{route_index, Fix};

/// Fits the route into the map's 272 × 184 drawing area around (160, 116).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    scale: f64,
    east: f64,
    north: f64,
}

impl Projection {
    pub fn fit(route: &[Fix]) -> Self {
        let (mut left, mut right, mut top, mut bottom) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
        );
        for p in route {
            left = left.min(p.east);
            right = right.max(p.east);
            top = top.max(p.north);
            bottom = bottom.min(p.north);
        }
        if route.is_empty() {
            (left, right, top, bottom) = (0.0, 0.0, 0.0, 0.0);
        }
        let scale = (272.0 / (right - left).max(1.0)).min(184.0 / (top - bottom).max(1.0));
        Projection {
            scale,
            east: (left + right) / 2.0,
            north: (top + bottom) / 2.0,
        }
    }
    pub fn x(&self, east: f64) -> f64 {
        160.0 + (east - self.east) * self.scale
    }
    pub fn y(&self, north: f64) -> f64 {
        116.0 - (north - self.north) * self.scale
    }
}

/// The projected route: SVG path and the route indices it kept (points
/// closer than half a pixel are dropped, except gaps and the last point).
#[derive(Clone, Debug, PartialEq)]
pub struct RouteShape {
    pub projection: Projection,
    pub path: String,
    pub samples: Vec<usize>,
    /// How many fixes it was made from, and the last one.
    fixes: usize,
    last: Option<Fix>,
}

/// Points closer than this on the map don't show.
const PIXELS: f64 = 0.45;

impl RouteShape {
    pub fn new(route: &[Fix]) -> Self {
        let projection = Projection::fit(route);
        let (mut path, mut samples) = (String::new(), Vec::new());
        let mut prev: Option<&Fix> = None;
        for (i, p) in route.iter().enumerate() {
            let last = i + 1 == route.len();
            if let Some(q) = prev {
                if !p.gap && (p.meters - q.meters) * projection.scale < PIXELS && !last {
                    continue;
                }
            }
            path += &format!(
                "{}{:.2},{:.2}",
                if p.gap { "M" } else { "L" },
                projection.x(p.east),
                projection.y(p.north)
            );
            prev = Some(p);
            samples.push(i);
        }
        RouteShape {
            projection,
            path,
            samples,
            fixes: route.len(),
            last: route.last().copied(),
        }
    }

    /// Whether a longer `route` still looks like this. The compact map asks
    /// at every fix, and drawing an hour's drive again takes a whole frame.
    pub fn shows(&self, route: &[Fix]) -> bool {
        let Some(last) = &self.last else { return route.is_empty() };
        let Some(added) = route.get(self.fixes - 1..).filter(|r| r.first() == Some(last)) else { return false };
        added[1..].iter().all(|p| !p.gap && (p.meters - last.meters) * self.projection.scale < PIXELS)
    }

    /// The kept route point nearest to an SVG coordinate.
    pub fn nearest(&self, route: &[Fix], x: f64, y: f64) -> Option<usize> {
        let pr = &self.projection;
        self.samples.iter().copied().min_by(|&a, &b| {
            let d =
                |i: usize| (x - pr.x(route[i].east)).powi(2) + (y - pr.y(route[i].north)).powi(2);
            d(a).total_cmp(&d(b))
        })
    }

    /// Coloured segments of the expanded map, one path per colour.
    pub fn trace(
        &self,
        route: &[Fix],
        mode: Mode,
        max: f64,
        metric: impl Fn(f64) -> Option<f64>,
    ) -> Vec<(String, String)> {
        let mut bins: BTreeMap<String, String> = BTreeMap::new();
        let mut prev = String::new();
        let pr = &self.projection;
        for &i in &self.samples {
            let p = &route[i];
            let color = mode.color(metric(p.time), max);
            let point = format!("{:.2},{:.2}", pr.x(p.east), pr.y(p.north));
            if !prev.is_empty() && !p.gap {
                let d = bins.entry(color).or_default();
                *d += &format!("M{prev}L{point}");
            }
            prev = point;
        }
        bins.into_iter().collect()
    }
}

/// The map's SVG size (`viewBox="0 0 320 232"`).
pub const WIDTH: f64 = 320.0;
pub const HEIGHT: f64 = 232.0;

/// A client position inside the map's box (left, top, width, height) in
/// SVG coordinates, for the default `xMidYMid meet` scaling.
pub fn svg_point(rect: (f64, f64, f64, f64), client: (f64, f64)) -> (f64, f64) {
    let (left, top, w, h) = rect;
    let scale = (w / WIDTH).min(h / HEIGHT);
    if scale <= 0.0 {
        return (0.0, 0.0);
    }
    let (dx, dy) = ((w - WIDTH * scale) / 2.0, (h - HEIGHT * scale) / 2.0);
    (
        (client.0 - left - dx) / scale,
        (client.1 - top - dy) / scale,
    )
}

/// Route position at `t` (the first point before any data).
pub fn position(route: &[Fix], t: f64) -> Option<&Fix> {
    route.get(route_index(route, t).unwrap_or(0))
}

/// The car marker's rotation in degrees: course when known, else heading.
pub fn rotation(course: Option<f32>, heading: f64) -> f64 {
    match course {
        Some(c) => f64::from(c) - 90.0,
        None if heading.is_finite() => -heading.to_degrees(),
        None => 0.0,
    }
}

/// What the expanded map colours the route by.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Mode {
    #[default]
    Speed,
    Longitudinal,
    Lateral,
}

impl Mode {
    pub const ALL: [Mode; 3] = [Mode::Speed, Mode::Longitudinal, Mode::Lateral];
    pub fn label(self) -> &'static str {
        match self {
            Mode::Speed => "Speed",
            Mode::Longitudinal => "Accel.",
            Mode::Lateral => "Lateral",
        }
    }
    /// `data-mode` of the scale (routeMap.css gradients).
    pub fn key(self) -> &'static str {
        match self {
            Mode::Speed => "speed",
            Mode::Longitudinal => "longitudinal",
            Mode::Lateral => "lateral",
        }
    }
    pub fn unit(self) -> &'static str {
        if self == Mode::Speed {
            "km/h"
        } else {
            "m/s²"
        }
    }
    /// Scale maximum: speed rounded up to 10 km/h (at least 10),
    /// acceleration to 1 m/s² (at least 1).
    pub fn max(self, peak: f64) -> f64 {
        match self {
            Mode::Speed => ((peak / 10.0).ceil() * 10.0).max(10.0),
            _ => peak.ceil().max(1.0),
        }
    }
    pub fn color(self, v: Option<f64>, max: f64) -> String {
        match (self, v) {
            (_, None) => "#91a6bb".into(),
            (Mode::Speed, Some(v)) => format!(
                "hsl({} 79% 46%)",
                ((256.0 - 83.0 * v / max) / 3.0).round() * 3.0
            ),
            (_, Some(v)) => format!(
                "hsl({} 86% {}%)",
                if v < 0.0 { 12 } else { 213 },
                75.0 - (v.abs() * 12.0 / max).round() * 3.0
            ),
        }
    }
    /// Scale labels: low end, high end.
    pub fn scale(self, max: f64) -> (String, String) {
        match self {
            Mode::Speed => ("0".into(), format!("{max} km/h")),
            Mode::Lateral => (format!("{max} R"), format!("{max} L m/s²")),
            Mode::Longitudinal => (format!("−{max}"), format!("{max} m/s²")),
        }
    }
    /// Readout of a value: lateral shows the side.
    pub fn reading(self, v: Option<f64>) -> String {
        match v {
            None => format!("— {}", self.unit()),
            Some(v) if self == Mode::Lateral => {
                format!(
                    "{:.1}{} {}",
                    v.abs(),
                    if v < 0.0 { " R" } else { " L" },
                    self.unit()
                )
            }
            Some(v) => format!("{v:.1} {}", self.unit()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fix(time: f64, east: f64, north: f64, meters: f64) -> Fix {
        Fix {
            time,
            lat: 0.0,
            lon: 0.0,
            east,
            north,
            meters,
            heading: 0.0,
            gap: time == 0.0,
        }
    }

    #[test]
    fn projects_north_up_and_simplifies() {
        let route = [
            fix(0.0, 0.0, 0.0, 0.0),
            fix(1.0, 0.001, 0.0, 0.001),
            fix(2.0, 100.0, 0.0, 100.0),
            fix(3.0, 100.0, 50.0, 150.0),
        ];
        let shape = RouteShape::new(&route);
        let pr = shape.projection;
        assert_eq!((pr.x(0.0), pr.x(100.0)), (24.0, 296.0));
        assert!(pr.y(50.0) < pr.y(0.0), "north is up");
        assert_eq!(shape.samples, vec![0, 2, 3]);
        assert!(shape.path.starts_with("M24.00,"));
        assert_eq!(shape.nearest(&route, 290.0, pr.y(0.0)), Some(2));
        assert!(RouteShape::new(&route[..0]).shows(&[]) && !RouteShape::new(&route[..0]).shows(&route));
        // A tenth of a metre doesn't show at 2.7 px/m. A gap, another drive
        // and a rewind do.
        let longer = |p| [&route[..], &[p]].concat();
        assert!(shape.shows(&route) && shape.shows(&longer(fix(3.1, 100.0, 50.1, 150.1))));
        assert!(!shape.shows(&longer(fix(4.0, 100.0, 51.0, 151.0))) && !shape.shows(&longer(fix(0.0, 100.0, 50.0, 150.0))));
        assert!(!shape.shows(&route[..3]) && !shape.shows(&route.map(|p| Fix { lat: 1.0, ..p })));
        assert_eq!(position(&route, -1.0).unwrap().time, 0.0);
        assert_eq!(position(&route, 2.5).unwrap().time, 2.0);
    }

    #[test]
    fn trace_bins_segments_by_colour() {
        let route = [
            fix(0.0, 0.0, 0.0, 0.0),
            fix(1.0, 10.0, 0.0, 10.0),
            fix(2.0, 20.0, 0.0, 20.0),
        ];
        let shape = RouteShape::new(&route);
        let paths = shape.trace(&route, Mode::Speed, 10.0, |t| (t < 1.5).then_some(0.0));
        assert_eq!(paths.len(), 2);
        assert!(paths.iter().any(|(c, _)| c == "#91a6bb"));
        assert!(paths.iter().any(|(c, _)| c == "hsl(255 79% 46%)"));
    }

    #[test]
    fn mode_scales_and_readings() {
        assert_eq!(Mode::Speed.max(57.0), 60.0);
        assert_eq!(Mode::Lateral.max(0.2), 1.0);
        assert_eq!(Mode::Lateral.reading(Some(-1.24)), "1.2 R m/s²");
        assert_eq!(Mode::Longitudinal.scale(3.0).0, "−3");
        assert_eq!(Mode::Longitudinal.color(Some(-3.0), 3.0), "hsl(12 86% 39%)");
        assert_eq!(rotation(Some(90.0), 1.0), 0.0);
        assert_eq!(
            svg_point((10.0, 0.0, 640.0, 232.0), (170.0, 116.0)),
            (0.0, 116.0)
        );
        assert!((rotation(None, std::f64::consts::FRAC_PI_2) + 90.0).abs() < 1e-9);
    }
}
