//! Paint colours by country. APE reports
//! white (1) or yellow (2) per line group, but on Swiss roads it emits both
//! classes for the same white centre line. Where centre lines are white,
//! yellow paint is the exception (bike lanes, bus stops, parking rules) and
//! APE's class can't tell those apart. Line colours use regional defaults.
//! Crossings and the driving side have separate geographic boundaries.
use super::route::{route_index, Fix};
use std::sync::LazyLock;

/// South, west, north, east.
type Box = [f64; 4];

fn inside(lat: f64, lon: f64, [s, w, n, e]: Box) -> bool {
    lat >= s && lat <= n && lon >= w && lon <= e
}

// Europe, North Africa coast and Turkey use white centre lines, except
// Norway, Finland and Iceland (yellow). Australia and New Zealand too.
const WHITE_LINES: [Box; 2] = [[34.0, -11.0, 72.0, 45.0], [-48.0, 110.0, -9.0, 180.0]];
const YELLOW_LINES: [Box; 3] = [
    [57.9, 4.0, 71.5, 12.0],   // Norway west of Sweden
    [64.5, 12.0, 71.5, 31.5],  // northern Norway
    [59.7, 20.5, 70.1, 31.5],  // Finland
];
/// Swiss and Liechtenstein national territories from swissBOUNDARIES3D
/// © swisstopo, simplified to 30 m (docs/scenery.md).
/// Closed rings in 0.0001° from (5° E, 45° N), separated by zero pairs.
const BORDER: &[u8] = include_bytes!("../../../assets/landscape/swiss-border.bin");

/// Left-driving territories from Natural Earth 1:10m with a coastal
/// margin for offshore tile centres. See docs/scenery.md for the scales.
const LEFT: &[u8] = include_bytes!("../../../assets/landscape/traffic-left.bin");

/// Index edges by latitude so a tile with many crossings doesn't have to
/// walk the entire border for every feature. Each band is 512 units wide.
type Edge = [u16; 4];
struct Bands([Vec<Edge>; 128]);

impl Bands {
    fn new(bytes: &[u8]) -> Self {
        let mut bands = std::array::from_fn(|_| Vec::new());
        let (mut a, mut b) = (0u16, 0u16);
        for &[u, v, w, z] in bytes.as_chunks::<4>().0 {
            let (c, d) = (u16::from_le_bytes([u, v]), u16::from_le_bytes([w, z]));
            if a != 0 && c != 0 && b != d {
                for band in &mut bands[usize::from(b.min(d) >> 9)..=usize::from(b.max(d) >> 9)] {
                    band.push([a, b, c, d]);
                }
            }
            (a, b) = (c, d);
        }
        Self(bands)
    }

    fn contains(&self, x: f64, y: f64) -> bool {
        let Some(edges) = self.0.get(y as usize >> 9) else { return false; };
        let mut hit = false;
        for edge in edges {
            let [a, b, c, d] = edge.map(f64::from);
            if (b > y) != (d > y) && x < (a - c) * (y - d) / (b - d) + c {
                hit = !hit;
            }
        }
        hit
    }
}

fn swiss(lat: f64, lon: f64) -> bool {
    static BANDS: LazyLock<Bands> = LazyLock::new(|| Bands::new(BORDER));
    inside(lat, lon, [45.8, 5.95, 47.81, 10.5])
        && BANDS.contains((lon - 5.) * 10000., (lat - 45.) * 10000.)
}

/// Side for illustrative paint and lamps at a map point in radians.
/// Never moves the car or a reported line or traffic participant.
pub fn left_hand((lat, lon): (f64, f64)) -> bool {
    static BANDS: LazyLock<Bands> = LazyLock::new(|| Bands::new(LEFT));
    BANDS.contains(1. + (lon.to_degrees() + 180.) * 180., 1. + (lat.to_degrees() + 90.) * 360.)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PaintRules {
    /// Draw APE's yellow class yellow (else every line is white).
    pub yellow_lines: bool,
    pub yellow_crossings: bool,
    /// Infer cycle lanes (`markings::cycle_lanes`) and draw them yellow.
    pub yellow_cycle_lanes: bool,
}

impl Default for PaintRules {
    /// Without a fix: APE's line colours and the common white crossing.
    fn default() -> Self {
        Self { yellow_lines: true, yellow_crossings: false, yellow_cycle_lanes: false }
    }
}

/// Rules at the latest available fix, also on a drive crossing a border.
pub fn at_time(route: &[Fix], time: f64) -> PaintRules {
    paint_rules(route_index(route, time).map(|i| (route[i].lat, route[i].lon)))
}

/// Rules at a GPS fix (`lat`/`lon` in radians, as in `Fix`).
pub fn paint_rules(fix: Option<(f64, f64)>) -> PaintRules {
    let Some((lat, lon)) = fix else { return PaintRules::default() };
    let (lat, lon) = ((lat * 180.0) / std::f64::consts::PI, (lon * 180.0) / std::f64::consts::PI);
    let white = WHITE_LINES.iter().any(|&b| inside(lat, lon, b)) && !YELLOW_LINES.iter().any(|&b| inside(lat, lon, b));
    let ch = swiss(lat, lon);
    PaintRules { yellow_lines: !white, yellow_crossings: ch, yellow_cycle_lanes: ch }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(lat: f64, lon: f64) -> PaintRules {
        paint_rules(Some((lat.to_radians(), lon.to_radians())))
    }

    #[test]
    fn draws_swiss_centre_lines_white_and_crossings_yellow() {
        assert_eq!(at(47.3769, 8.5417), PaintRules { yellow_lines: false, yellow_crossings: true, yellow_cycle_lanes: true });
    }

    #[test]
    fn paint_follows_the_latest_fix_and_does_not_look_ahead() {
        let route = [Fix { time: 2., lat: 47.3769_f64.to_radians(), lon: 8.5417_f64.to_radians(), ..Fix::default() }];
        assert_eq!(at_time(&route, 1.99), PaintRules::default());
        assert!(at_time(&route, 2.).yellow_crossings);
        assert!(at_time(&route, 3.).yellow_cycle_lanes);
    }

    #[test]
    fn border_data_has_complete_closed_rings() {
        for data in [BORDER, LEFT] {
            let (points, rest) = data.as_chunks::<4>();
            assert!(rest.is_empty());
            let mut rings = 0;
            for ring in points.split(|p| *p == [0; 4]).filter(|r| !r.is_empty()) {
                assert!(ring.len() >= 4);
                assert_eq!(ring.first(), ring.last());
                rings += 1;
            }
            assert!(rings > 1);
        }
    }

    #[test]
    fn keeps_yellow_dividers_in_north_america_and_norway() {
        assert_eq!(at(37.77, -122.42), PaintRules::default());
        assert!(at(59.91, 10.75).yellow_lines);
        assert!(at(60.17, 24.94).yellow_lines);
    }

    #[test]
    fn uses_white_paint_elsewhere_in_europe() {
        assert_eq!(at(48.14, 11.58), PaintRules { yellow_lines: false, yellow_crossings: false, yellow_cycle_lanes: false });
        assert!(!at(59.33, 18.07).yellow_lines);
    }

    #[test]
    fn trusts_ape_without_a_fix() {
        assert_eq!(paint_rules(None), PaintRules::default());
    }
}
