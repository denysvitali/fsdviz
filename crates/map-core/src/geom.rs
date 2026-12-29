//! Lines and polygons. Overlays run on a fixed integer grid, so the result
//! doesn't depend on the machine or on what else is in the tile.
use crate::frame::P;
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::clip::FloatClip;
use i_overlay::float::scale::FixedScaleFloatOverlay;
use i_overlay::mesh::float::outline::offset::OutlineOffset;
use i_overlay::mesh::float::stroke::offset::StrokeOffset;
use i_overlay::mesh::float::style::{LineCap, LineJoin, OutlineStyle, StrokeStyle};
use i_overlay::string::clip::ClipRule;
use std::collections::HashMap;

/// Overlay cells per metre.
const GRID: f64 = 4096.;
/// Slivers smaller than this are rounding, m².
const SLIVER: f64 = 1e-4;
/// Angle between the points of a round join or cap.
const ROUND: f64 = 0.35;

/// An outer ring, counterclockwise, then holes, clockwise. Rings are open:
/// they don't repeat their first point.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Polygon {
    pub rings: Vec<Vec<P>>,
}

/// Any number of disjoint polygons.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shape(pub Vec<Polygon>);

type Raw = Vec<Vec<Vec<[f64; 2]>>>;

pub fn ring_area(ring: &[P]) -> f64 {
    let Some(&o) = ring.first() else { return 0. };
    (0..ring.len()).map(|i| (ring[i] - o).perp_dot(ring[(i + 1) % ring.len()] - o)).sum::<f64>() / 2.
}

pub fn ring_contains(ring: &[P], p: P) -> bool {
    let mut inside = false;
    for (i, &a) in ring.iter().enumerate() {
        let b = ring[(i + 1) % ring.len()];
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            inside = !inside;
        }
    }
    inside
}

/// Smallest and largest coordinates. Inverted for no points.
pub fn bounds<'a>(points: impl IntoIterator<Item = &'a P>) -> [P; 2] {
    points.into_iter().fold([P::INFINITY, P::NEG_INFINITY], |[lo, hi], &p| [lo.min(p), hi.max(p)])
}

/// The tightest box around an outline: its middle, the long axis and half
/// the extents along and across.
pub fn oriented_box(ring: &[P]) -> (P, P, P) {
    let mut best = (f64::INFINITY, (P::ZERO, P::X, P::ZERO));
    for i in 0..ring.len() {
        let d = (ring[(i + 1) % ring.len()] - ring[i]).normalize_or_zero();
        if d == P::ZERO { continue; }
        let turned: Vec<P> = ring.iter().map(|p| P::new(p.dot(d), p.dot(d.perp()))).collect();
        let [lo, hi] = bounds(&turned);
        let (size, middle) = (hi - lo, (lo + hi) / 2.);
        if size.x * size.y < best.0 - 1e-6 {
            let centre = d * middle.x + d.perp() * middle.y;
            best = (size.x * size.y, if size.x >= size.y { (centre, d, size / 2.) } else { (centre, d.perp(), P::new(size.y, size.x) / 2.) });
        }
    }
    best.1
}

pub fn overlaps(a: [P; 2], b: [P; 2]) -> bool {
    a[0].cmple(b[1]).all() && b[0].cmple(a[1]).all()
}

impl Polygon {
    pub fn new(mut rings: Vec<Vec<P>>) -> Self {
        for (i, ring) in rings.iter_mut().enumerate() {
            if ring.len() > 1 && ring.first() == ring.last() {
                ring.pop();
            }
            if (ring_area(ring) < 0.) == (i == 0) {
                ring.reverse();
            }
        }
        Self { rings }
    }

    /// Four corners in order, either way round.
    pub fn quad(corners: [P; 4]) -> Self {
        Self::new(vec![corners.to_vec()])
    }

    pub fn rectangle([lo, hi]: [P; 2]) -> Self {
        Self::quad([lo, P::new(hi.x, lo.y), hi, P::new(lo.x, hi.y)])
    }

    pub fn area(&self) -> f64 {
        self.rings.iter().map(|r| ring_area(r)).sum()
    }

    pub fn bounds(&self) -> [P; 2] {
        bounds(self.rings.first().into_iter().flatten())
    }

    pub fn contains(&self, p: P) -> bool {
        self.rings.iter().filter(|r| ring_contains(r, p)).count() % 2 == 1
    }

    /// Of the outer ring.
    pub fn centroid(&self) -> P {
        let Some(ring) = self.rings.first().filter(|r| !r.is_empty()) else { return P::ZERO };
        let o = ring[0];
        let (mut sum, mut area) = (P::ZERO, 0.);
        for i in 0..ring.len() {
            let (a, b) = (ring[i] - o, ring[(i + 1) % ring.len()] - o);
            let cross = a.perp_dot(b);
            sum += (a + b) * cross;
            area += cross;
        }
        if area.abs() < 1e-9 { ring.iter().sum::<P>() / ring.len() as f64 } else { o + sum / (3. * area) }
    }

    /// Triangles over the rings' points in order, counterclockwise.
    pub fn triangulate(&self) -> (Vec<P>, Vec<[u32; 3]>) {
        let points: Vec<P> = self.rings.iter().flatten().copied().collect();
        let mut holes = vec![];
        let mut n = 0;
        for ring in &self.rings {
            if n > 0 { holes.push(n as u32); }
            n += ring.len();
        }
        let mut out: Vec<u32> = vec![];
        earcut::Earcut::new().earcut(points.iter().map(|p| [p.x, p.y]), &holes, &mut out);
        let faces = out.chunks_exact(3).map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]];
            let at = |i: u32| points[i as usize];
            if (at(b) - at(a)).perp_dot(at(c) - at(a)) < 0. { [a, c, b] } else { [a, b, c] }
        }).collect();
        (points, faces)
    }
}

impl From<Polygon> for Shape {
    fn from(p: Polygon) -> Self {
        Self(vec![p])
    }
}

fn raw(shape: &Shape) -> Raw {
    shape.0.iter().map(|p| p.rings.iter().map(|r| r.iter().map(|p| [p.x, p.y]).collect()).collect()).collect()
}

fn cooked(raw: Raw) -> Shape {
    Shape(raw.into_iter().map(|rings| Polygon::new(rings.into_iter().map(|r| r.into_iter().map(P::from).collect()).collect()))
        .filter(|p| p.rings.first().is_some_and(|r| r.len() > 2) && p.area() > SLIVER).collect())
}

fn overlay(a: &Shape, b: &Shape, rule: OverlayRule) -> Shape {
    // Fails only for coordinates over 500 km from the frame's middle.
    raw(a).overlay_with_fixed_scale(&raw(b), rule, FillRule::NonZero, GRID).map(cooked).unwrap_or_default()
}

impl Shape {
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    pub fn area(&self) -> f64 {
        self.0.iter().map(Polygon::area).sum()
    }

    pub fn contains(&self, p: P) -> bool {
        self.0.iter().any(|s| s.contains(p))
    }

    pub fn bounds(&self) -> [P; 2] {
        bounds(self.0.iter().filter_map(|p| p.rings.first()).flatten())
    }

    /// Merges polygons that may overlap, and repairs each.
    pub fn union(polygons: impl IntoIterator<Item = Polygon>) -> Self {
        let all = Self(polygons.into_iter().collect());
        overlay(&all, &Self::default(), OverlayRule::Subject)
    }

    pub fn or(&self, other: &Self) -> Self {
        overlay(self, other, OverlayRule::Union)
    }

    pub fn and(&self, other: &Self) -> Self {
        // What can't meet needn't be sorted.
        let (a, b) = (self.near(other.bounds()), other.near(self.bounds()));
        if a.is_empty() || b.is_empty() { return Self::default(); }
        overlay(&a, &b, OverlayRule::Intersect)
    }

    pub fn minus(&self, other: &Self) -> Self {
        let other = other.near(self.bounds());
        if other.is_empty() { return self.clone(); }
        overlay(self, &other, OverlayRule::Difference)
    }

    fn near(&self, area: [P; 2]) -> Self {
        Self(self.0.iter().filter(|p| overlaps(p.bounds(), area)).cloned().collect())
    }

    /// Grows by `by` metres, or shrinks when negative. Round corners.
    pub fn buffer(&self, by: f64) -> Self {
        if self.is_empty() || by.abs() < 1e-6 { return self.clone(); }
        let style = OutlineStyle::new(by).line_join(LineJoin::Round(ROUND));
        raw(self).outline_fixed_scale(&style, GRID).map(cooked).unwrap_or_default()
    }

    /// Fills what is narrower than `gap`. Never takes anything away, as growing
    /// and shrinking alone may where many edges meet.
    pub fn close(&self, gap: f64) -> Self {
        self.buffer(gap / 2.).buffer(-gap / 2.).or(self)
    }

    /// The parts of a line inside, or outside.
    pub fn clip(&self, line: &[P], inside: bool) -> Vec<Vec<P>> {
        if self.is_empty() { return if inside { vec![] } else { vec![line.to_vec()] }; }
        let path: Vec<[f64; 2]> = line.iter().map(|p| [p.x, p.y]).collect();
        let rule = ClipRule { invert: !inside, boundary_included: false };
        path.clip_by_fixed_scale(&raw(self), FillRule::NonZero, rule, GRID).unwrap_or_default().into_iter()
            .map(|l| l.into_iter().map(P::from).collect()).collect()
    }
}

/// The edges of a shape by rows of [`Self::ROW`] metres, for many questions
/// about small places in a large one.
#[derive(Clone, Debug, Default)]
pub struct Rows(HashMap<i32, Vec<[P; 2]>>);

impl Rows {
    const ROW: f64 = 4.;

    pub fn new(shape: &Shape) -> Self {
        let mut rows: HashMap<_, Vec<_>> = HashMap::new();
        for ring in shape.0.iter().flat_map(|p| &p.rings) {
            for (i, &a) in ring.iter().enumerate() {
                let b = ring[(i + 1) % ring.len()];
                for y in Self::row(a.y.min(b.y))..=Self::row(a.y.max(b.y)) { rows.entry(y).or_default().push([a, b]); }
            }
        }
        Self(rows)
    }

    fn row(y: f64) -> i32 {
        (y / Self::ROW).floor() as i32
    }

    pub fn contains(&self, p: P) -> bool {
        let crossed = |&&[a, b]: &&[P; 2]| (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x;
        self.0.get(&Self::row(p.y)).is_some_and(|r| r.iter().filter(crossed).count() % 2 == 1)
    }

    /// Edges whose bounds reach into a box. One may come more than once.
    pub fn edges(&self, area: [P; 2]) -> impl Iterator<Item = [P; 2]> + '_ {
        (Self::row(area[0].y)..=Self::row(area[1].y)).filter_map(|y| self.0.get(&y)).flatten().copied().filter(move |e| overlaps(bounds(e), area))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cap {
    Butt,
    Round,
}

/// The area within `width / 2` of a line, with round joins.
pub fn stroke(line: &[P], width: f64, cap: Cap) -> Shape {
    let end = || if cap == Cap::Round { LineCap::Round(ROUND) } else { LineCap::Butt };
    let style = StrokeStyle::new(width).line_join(LineJoin::Round(ROUND)).start_cap(end()).end_cap(end());
    let path: Vec<[f64; 2]> = line.iter().map(|p| [p.x, p.y]).collect();
    path.stroke_fixed_scale(style, false, GRID).map(cooked).unwrap_or_default()
}

pub fn length(line: &[P]) -> f64 {
    line.windows(2).map(|w| w[0].distance(w[1])).sum()
}

/// The point `station` metres along a line and the direction there. Clamped
/// to its ends. None for a line without length.
pub fn at(line: &[P], station: f64) -> Option<(P, P)> {
    let mut left = station.max(0.);
    let mut last = None;
    for w in line.windows(2) {
        let d = w[1] - w[0];
        let n = d.length();
        if n < 1e-9 { continue; }
        if left <= n { return Some((w[0] + d * (left / n), d / n)); }
        left -= n;
        last = Some((w[1], d / n));
    }
    last
}

/// The station nearest to `p` and its distance.
pub fn project(line: &[P], p: P) -> (f64, f64) {
    let (mut best, mut along) = ((0., line.first().map_or(f64::INFINITY, |a| a.distance(p))), 0.);
    for w in line.windows(2) {
        let d = w[1] - w[0];
        let n = d.length();
        if n < 1e-9 { continue; }
        let t = ((p - w[0]).dot(d) / (n * n)).clamp(0., 1.);
        let off = p.distance(w[0] + d * t);
        if off < best.1 { best = (along + t * n, off); }
        along += n;
    }
    best
}

/// Between values given at a line's points, at the place on it nearest to `p`.
pub fn value(line: &[P], values: &[f64], p: P) -> f64 {
    let (station, _) = project(line, p);
    let mut along = 0.;
    for (w, v) in line.windows(2).zip(values.windows(2)) {
        let n = w[0].distance(w[1]);
        if station <= along + n && n > 0. { return v[0] + (v[1] - v[0]) * (station - along) / n; }
        along += n;
    }
    values.last().copied().unwrap_or_default()
}

/// The part of a line between two stations.
pub fn slice(line: &[P], from: f64, to: f64) -> Vec<P> {
    let mut out = vec![];
    let mut along = 0.;
    let mut push = |p: P| if out.last().is_none_or(|q: &P| q.distance(p) > 1e-6) { out.push(p) };
    if to <= from { return vec![]; }
    for w in line.windows(2) {
        let n = w[0].distance(w[1]);
        if n < 1e-9 { continue; }
        let (a, b) = ((from - along) / n, (to - along) / n);
        if b >= 0. && a <= 1. {
            push(w[0].lerp(w[1], a.clamp(0., 1.)));
            push(w[0].lerp(w[1], b.clamp(0., 1.)));
        }
        along += n;
    }
    out
}

/// Parallel to a line, `by` metres to its left. Mitred, with the corner's
/// reach limited: for paint and kerbs, not for areas (use [`stroke`]).
pub fn offset(line: &[P], by: f64) -> Vec<P> {
    let mut points: Vec<P> = vec![];
    for &p in line {
        if points.last().is_none_or(|q| q.distance(p) > 1e-6) { points.push(p); }
    }
    if points.len() < 2 { return vec![]; }
    let normals: Vec<P> = points.windows(2).map(|w| (w[1] - w[0]).normalize().perp()).collect();
    (0..points.len()).map(|i| {
        let (a, b) = (normals[i.saturating_sub(1)], normals[i.min(normals.len() - 1)]);
        let m = a + b;
        points[i] + if m.length_squared() < 0.5 { a } else { m * (2. / m.length_squared()) } * by
    }).collect()
}

/// Leaves out points closer than `tolerance` to the line without them.
pub fn simplify(line: &[P], tolerance: f64) -> Vec<P> {
    if line.len() < 3 { return line.to_vec(); }
    let mut keep = vec![false; line.len()];
    (keep[0], keep[line.len() - 1]) = (true, true);
    let mut spans = vec![(0, line.len() - 1)];
    while let Some((a, b)) = spans.pop() {
        let far = (a + 1..b).map(|i| (i, project(&[line[a], line[b]], line[i]).1)).max_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((i, d)) = far.filter(|f| f.1 > tolerance) {
            keep[i] = d > 0.;
            spans.extend([(a, i), (i, b)]);
        }
    }
    line.iter().zip(keep).filter(|k| k.1).map(|k| *k.0).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(x: f64, y: f64, side: f64) -> Shape {
        Polygon::rectangle([P::new(x, y), P::new(x + side, y + side)]).into()
    }

    #[test]
    fn overlays_keep_area_and_orientation() {
        let (a, b) = (square(0., 0., 10.), square(5., 5., 10.));
        assert!((a.or(&b).area() - 175.).abs() < 0.01);
        assert!((a.and(&b).area() - 25.).abs() < 0.01);
        assert!((a.minus(&b).area() - 75.).abs() < 0.01);
        let ring = a.minus(&square(2., 2., 3.));
        assert_eq!(ring.0.len(), 1);
        assert_eq!(ring.0[0].rings.len(), 2);
        assert!((ring.area() - 91.).abs() < 0.01);
        assert!(ring.contains(P::new(1., 1.)) && !ring.contains(P::new(3., 3.)));
        let (points, faces) = ring.0[0].triangulate();
        let total: f64 = faces.iter().map(|f| {
            let [a, b, c] = f.map(|i| points[i as usize]);
            (b - a).perp_dot(c - a) / 2.
        }).sum();
        assert!((total - 91.).abs() < 0.01);
        assert!(a.and(&square(50., 50., 1.)).is_empty());
        let rows = Rows::new(&ring);
        for i in 0..400 {
            let p = P::new(f64::from(i % 20), f64::from(i / 20)) * 0.6 - 0.93;
            assert_eq!(rows.contains(p), ring.contains(p), "{p}");
        }
        assert!(rows.edges([P::splat(1.8), P::splat(2.2)]).count() > 0 && rows.edges([P::splat(3.), P::splat(4.)]).count() == 0);
    }

    #[test]
    fn buffers_and_strokes() {
        let grown = square(0., 0., 10.).buffer(1.);
        assert!((grown.area() - (100. + 40. + std::f64::consts::PI)).abs() < 0.2, "{}", grown.area());
        assert!((square(0., 0., 10.).buffer(-1.).area() - 64.).abs() < 0.05);
        let two = square(0., 0., 4.).or(&square(5., 0., 4.));
        // Round, so the ends of the slot stay a little open.
        assert!((35. ..36.).contains(&two.close(1.5).area()) && (two.close(0.5).area() - 32.).abs() < 0.05);
        assert!(two.minus(&two.close(1.5)).is_empty());
        let road = stroke(&[P::ZERO, P::new(20., 0.), P::new(20., 20.)], 6., Cap::Butt);
        assert!((road.area() - (240. - 9. + 9. * std::f64::consts::FRAC_PI_4)).abs() < 0.3, "{}", road.area());
        assert!(road.contains(P::new(10., 2.9)) && !road.contains(P::new(10., 3.1)));
    }

    #[test]
    fn stations_and_slices() {
        let line = [P::ZERO, P::new(10., 0.), P::new(10., 10.)];
        assert_eq!(length(&line), 20.);
        assert_eq!(at(&line, 15.), Some((P::new(10., 5.), P::Y)));
        assert_eq!(project(&line, P::new(12., 4.)), (14., 2.));
        assert_eq!(slice(&line, 5., 15.), [P::new(5., 0.), P::new(10., 0.), P::new(10., 5.)]);
        assert_eq!(offset(&line, 1.), [P::new(0., 1.), P::new(9., 1.), P::new(9., 10.)]);
        assert_eq!(simplify(&[P::ZERO, P::new(5., 0.01), P::new(10., 0.)], 0.05).len(), 2);
        let inside = square(5., -5., 10.).clip(&line, true);
        assert_eq!(inside.len(), 1);
        assert!((length(&inside[0]) - 10.).abs() < 0.01);
    }
}
