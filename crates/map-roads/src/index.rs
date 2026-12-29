//! Which roads are near a place.
use map_core::{geom, Road, P};
use std::collections::HashMap;

const CELL: f64 = 24.;

/// Segments of lines by the cells they pass.
pub struct Index<'a> {
    lines: Vec<&'a [P]>,
    cells: HashMap<(i32, i32), Vec<(u32, u32)>>,
}

fn cell(p: P) -> (i32, i32) {
    ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32)
}

impl<'a> Index<'a> {
    pub fn new(lines: impl IntoIterator<Item = &'a [P]>) -> Self {
        let lines: Vec<&[P]> = lines.into_iter().collect();
        let mut cells: HashMap<_, Vec<_>> = HashMap::new();
        for (i, line) in lines.iter().enumerate() {
            for (j, w) in line.windows(2).enumerate() {
                let (lo, hi) = (cell(w[0].min(w[1])), cell(w[0].max(w[1])));
                for x in lo.0..=hi.0 {
                    for y in lo.1..=hi.1 { cells.entry((x, y)).or_default().push((i as u32, j as u32)); }
                }
            }
        }
        Self { lines, cells }
    }

    pub fn roads(roads: &'a [Road]) -> Self {
        Self::new(roads.iter().map(|r| &r.line[..]))
    }

    /// Line and segment of whatever may reach into a box, in order.
    pub fn segments(&self, [lo, hi]: [P; 2]) -> Vec<(usize, usize)> {
        let (lo, hi) = (cell(lo), cell(hi));
        let mut out: Vec<_> = (lo.0..=hi.0).flat_map(|x| (lo.1..=hi.1).map(move |y| (x, y)))
            .filter_map(|c| self.cells.get(&c)).flatten().map(|&(i, j)| (i as usize, j as usize)).collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Lines within `reach` of a point with the nearest point on each, in order.
    pub fn near(&self, p: P, reach: f64) -> Vec<Near> {
        let mut out: Vec<Near> = vec![];
        for (line, j) in self.segments([p - reach, p + reach]) {
            let (a, b) = (self.lines[line][j], self.lines[line][j + 1]);
            let (d, n) = (b - a, a.distance(b));
            if n < 1e-9 { continue; }
            let at = a + d * ((p - a).dot(d) / (n * n)).clamp(0., 1.);
            let hit = Near { line, at, along: d / n, distance: at.distance(p) };
            if hit.distance > reach { continue; }
            match out.last_mut() {
                Some(last) if last.line == line => if hit.distance < last.distance { *last = hit },
                _ => out.push(hit),
            }
        }
        out
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Near {
    pub line: usize,
    pub at: P,
    pub along: P,
    pub distance: f64,
}

/// Where two segments cross, as fractions of each.
pub fn cross(a: [P; 2], b: [P; 2]) -> Option<(f64, f64)> {
    let (u, v, w) = (a[1] - a[0], b[1] - b[0], b[0] - a[0]);
    let n = u.perp_dot(v);
    if n.abs() < 1e-9 || !geom::overlaps(geom::bounds(&a), geom::bounds(&b)) { return None; }
    // An exact shared node can divide to 1 + one ulp in just one tile.
    // Keep the end hit exact without extending nearly touching segments.
    if a[0] == b[0] { return Some((0., 0.)); }
    if a[0] == b[1] { return Some((0., 1.)); }
    if a[1] == b[0] { return Some((1., 0.)); }
    if a[1] == b[1] { return Some((1., 1.)); }
    let (s, t) = (w.perp_dot(v) / n, w.perp_dot(u) / n);
    ((0. ..=1.).contains(&s) && (0. ..=1.).contains(&t)).then_some((s, t))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_at_a_shared_endpoint_survives_rounding_in_either_direction() {
        let (a, b, joint) = (P::new(4.1, 9.3), P::splat(-3.), P::ZERO);
        for (x, y) in [(a, b), (b, a)] {
            for (first, s) in [([x, joint], 1.), ([joint, x], 0.)] {
                for (second, t) in [([y, joint], 1.), ([joint, y], 0.)] {
                    assert_eq!(cross(first, second), Some((s, t)));
                }
            }
        }
        assert!(cross([a, joint], [b, joint - P::splat(0.0001)]).is_none());
        assert!(cross([a, joint], [joint, -a]).is_none());
    }
}
