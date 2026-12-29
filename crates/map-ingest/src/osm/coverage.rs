//! A motorway corridor can pass either side of a city. Keeping every
//! object in its enclosing rectangle makes even a handful of units
//! expensive. Use the spare codes in the existing byte per node for
//! rectangular gaps between the requested units.
use super::Bounds;

pub(super) const NOWHERE: u8 = 0xf;

pub(super) struct Coverage {
    outer: Bounds,
    gaps: Vec<Bounds>,
}

impl Coverage {
    pub(super) fn new(units: &[Bounds]) -> Self {
        let mut outer = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        let mut edges = Vec::with_capacity(2 * units.len());
        for &[w, s, e, n] in units {
            outer = [outer[0].min(w), outer[1].min(s), outer[2].max(e), outer[3].max(n)];
            edges.extend([w, e]);
        }
        edges.sort_by(f64::total_cmp);
        edges.dedup();
        let mut boxes = units.to_vec();
        boxes.sort_by(|a, b| a[1].total_cmp(&b[1]));
        let mut gaps = vec![];
        for strip in edges.windows(2) {
            let (west, east) = (strip[0], strip[1]);
            let mut south = outer[1];
            for &[w, s, e, n] in &boxes {
                if w >= east || e <= west { continue; }
                if s > south { gaps.push([west, south, east, s]); }
                south = south.max(n);
            }
            if outer[3] > south { gaps.push([west, south, east, outer[3]]); }
        }
        // An unencoded gap costs some extra work. Reusing a code could
        // discard a way that crosses a requested unit between two gaps.
        let area = |[w, s, e, n]: Bounds| (e - w) * (n - s);
        gaps.sort_by(|a, b| area(*b).total_cmp(&area(*a)));
        gaps.truncate(usize::from(u8::MAX - NOWHERE));
        gaps.sort_by(|a, b| a[2].total_cmp(&b[2]));
        Self { outer, gaps }
    }

    pub(super) fn code(&self, lat: f64, lon: f64) -> u8 {
        let [w, s, e, n] = self.outer;
        let sides = u8::from(lon < w) | u8::from(lon > e) << 1 | u8::from(lat < s) << 2 | u8::from(lat > n) << 3;
        if sides != 0 { return sides; }
        let start = self.gaps.partition_point(|b| b[2] <= lon);
        for (i, &[west, south, _, north]) in self.gaps.iter().enumerate().skip(start) {
            // Only a strict interior is outside. Keep points exactly on
            // an edge, including edges shared by successive strips.
            if west >= lon { break; }
            if south < lat && lat < north { return NOWHERE + 1 + i as u8; }
        }
        0
    }
}

/// A way, or all outer ways of a multipolygon, can be dropped only if
/// every point shares a separating half plane or one convex gap.
pub(super) fn common(a: u8, b: u8) -> u8 {
    if a == NOWHERE { b }
    else if b == NOWHERE || a == b { a }
    else if a < NOWHERE && b < NOWHERE { a & b }
    else { 0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_endpoints_can_be_outside_a_motorway_unit() {
        let c = Coverage::new(&[[0., 0., 1., 1.], [4., 4., 6., 6.], [8., 8., 9., 9.]]);
        let way = |points: &[(f64, f64)]| points.iter().map(|&(x, y)| c.code(y, x)).fold(NOWHERE, common);
        assert_ne!(way(&[(2., 3.), (3., 5.)]), 0);
        assert_ne!(way(&[(-3., 10.), (-3., -1.)]), 0);
        assert_eq!(way(&[(2., 5.), (7., 5.)]), 0);
        assert_eq!(way(&[(5., 2.), (5., 7.)]), 0);
        assert_eq!(way(&[(5., 2.), (5., 10.)]), 0);
        assert_eq!(way(&[(4., 4.), (4., 6.)]), 0);
        assert_eq!(way(&[(6., 5.)]), 0);
        let a = way(&[(2., 3.), (3., 7.)]);
        let b = way(&[(7., 7.), (7., 3.)]);
        assert_ne!(a, 0);
        assert_ne!(b, 0);
        assert_eq!(common(a, b), 0);
    }

    #[test]
    fn large_regions_never_alias_two_distinct_gaps() {
        let units: Vec<_> = (0..300).map(|i| {
            let x = 0.02 * f64::from(i);
            [x, x, x + 0.01, x + 0.01]
        }).collect();
        let c = Coverage::new(&units);
        assert_eq!(c.gaps.len(), 240);
        let mut seen = std::collections::BTreeSet::new();
        for &[w, s, e, n] in &c.gaps {
            let code = c.code((s + n) / 2., (w + e) / 2.);
            assert!(code > NOWHERE && seen.insert(code));
        }
        for [w, s, e, n] in units {
            assert_eq!(c.code((s + n) / 2., (w + e) / 2.), 0);
        }
    }
}
