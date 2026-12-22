//! Paint colours by country. APE reports
//! white (1) or yellow (2) per line group, but on Swiss roads it emits both
//! classes for the same white centre line. Where centre lines are white,
//! yellow paint is the exception (bike lanes, bus stops, parking rules) and
//! APE's class can't tell those apart. Regions are coarse boxes around the
//! first GPS fix, in degrees.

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
// Pedestrian crossings and cycle-lane lines are yellow in Switzerland and
// Liechtenstein.
const SWISS: [Box; 1] = [[45.8, 5.95, 47.81, 10.5]];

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

/// Rules at the first GPS fix (`lat`/`lon` in radians, as in `Fix`).
pub fn paint_rules(fix: Option<(f64, f64)>) -> PaintRules {
    let Some((lat, lon)) = fix else { return PaintRules::default() };
    let (lat, lon) = ((lat * 180.0) / std::f64::consts::PI, (lon * 180.0) / std::f64::consts::PI);
    let white = WHITE_LINES.iter().any(|&b| inside(lat, lon, b)) && !YELLOW_LINES.iter().any(|&b| inside(lat, lon, b));
    let ch = SWISS.iter().any(|&b| inside(lat, lon, b));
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
