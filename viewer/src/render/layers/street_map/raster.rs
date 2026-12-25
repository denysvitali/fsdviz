//! Signed distance to paved road, with kerbs rounded where two roads meet
//! at an angle. Two passes: the nearest road of each cell first, then the
//! fillets of every other road against it, so drawing order is irrelevant.
use super::super::rounded_byte;
pub use super::strokes::REFUGE;
use super::{Grid, RIM, SIZE};
use crate::scenery::details::Class;
use glam::Vec2;
use std::ops::Range;

/// The largest kerb radius, metres.
const FILLET: f32 = 7.;
/// A nearest road farther than this leaves a cell empty, fillets included:
/// they take at most this much off (`joined`).
pub const ROUNDED: f32 = FILLET * 0.25;
const SEEN: f32 = RIM + ROUNDED;

#[derive(Clone, Copy, Debug)]
pub struct Segment {
    pub a: Vec2,
    pub b: Vec2,
    pub half: f32,
    /// Whether the road ends at `a` and `b`, not just the segment.
    pub ends: [bool; 2],
    /// Bridge or tunnel.
    pub structure: bool,
    pub class: Class,
}

impl Segment {
    fn direction(&self) -> Vec2 {
        let ab = self.b - self.a;
        ab / ab.length_squared().max(1e-6).sqrt() * self.half
    }

    /// Whether any cell of the grid is within its reach.
    pub fn on_grid(&self, grid: Grid) -> bool {
        let edge = Vec2::splat(grid.span() * 0.5 + self.half + FILLET.max(RIM));
        self.a.min(self.b).cmple(edge).all() && self.a.max(self.b).cmpge(-edge).all()
    }

    fn drawn(&self, grid: Grid) -> bool {
        let norm = (self.b - self.a).length_squared();
        norm >= 0.0001 && norm.is_finite() && self.on_grid(grid)
    }

    /// Those with a cell within `reach` of its kerb.
    fn rows(&self, grid: Grid, reach: f32) -> Range<usize> {
        if !self.drawn(grid) { return 0..0; }
        let (low, high) = if self.a.y < self.b.y { (self.a.y, self.b.y) } else { (self.b.y, self.a.y) };
        grid.index(low - self.half - reach)..(grid.index(high + self.half + reach) + 1).min(SIZE)
    }

    /// Its kerb from `p`, and which way it runs there.
    pub fn near(&self, p: Vec2) -> Near {
        let (ab, delta) = (self.b - self.a, p - self.a);
        let norm = ab.length_squared().max(1e-6);
        let t = delta.dot(ab) / norm;
        let mut d = (delta - ab * t.clamp(0., 1.)).length();
        // Blunt ends: a wide road must not poke out past a narrow one
        // it runs into.
        if (t < 0. && self.ends[0]) || (t > 1. && self.ends[1]) {
            d += 0.6 * (t.max(1. - t) - 1.) * norm.sqrt();
        }
        Near { d: d - self.half, road: self.direction(), beside: (0. ..=1.).contains(&t) }
    }

    /// The distances of [`Self::near`] in a row of cells from `at` on, and how
    /// far along the segment each lies, 0..1 beside it. Four cells at a time.
    fn measure(&self, grid: Grid, at: [usize; 2], past: &mut [f32], along: &mut [f32]) {
        let Self { a, half, .. } = *self;
        let ab = self.b - a;
        let norm = ab.length_squared().max(1e-6);
        let long = norm.sqrt();
        let up = middle(grid, 0, at[1]).y - a.y;
        for (x, (past, along)) in (at[0] as i32..).zip(past.iter_mut().zip(along)) {
            let right = grid.metres(x as f32 + 0.5) - a.x;
            let t = (right * ab.x + up * ab.y) / norm;
            let on = t.clamp(0., 1.);
            let (e, n) = (right - ab.x * on, up - ab.y * on);
            let (blunt, over) = if t < 0. { (self.ends[0], 1. - t) } else { (self.ends[1] && t > 1., t) };
            *past = (e * e + n * n).sqrt() + if blunt { 0.6 * (over - 1.) * long } else { 0. } - half;
            *along = t;
        }
    }
}

#[derive(Clone, Copy)]
pub struct Near {
    pub d: f32,
    /// Direction times half width: opposite signs are the same road.
    pub road: Vec2,
    pub beside: bool,
}

/// Metres past the kerb of all these roads together.
pub fn union(roads: &[Near]) -> f32 {
    match roads {
        [] => f32::MAX,
        [only] => only.d,
        [a, b] => joined(*a, *b),
        _ => {
            let first = roads.iter().min_by(|a, b| a.d.total_cmp(&b.d)).unwrap();
            roads.iter().fold(first.d, |d, n| d.min(joined(*first, *n)))
        }
    }
}

/// Only a cell beside a road and within reach of a rounded kerb
/// needs a second pass. Else the distance alone determines its colour.
const CLOSED: u32 = u32::MAX;

/// Draws `segments`, a band of rows at a time. The scratch buffers
/// only need space for the largest band.
pub struct Drawing {
    grid: Grid,
    pub segments: Vec<Segment>,
    /// Those with a cell within reach of each.
    rows: Vec<Range<usize>>,
    /// Per cell: metres past the nearest kerb, and whose that is.
    near: Vec<f32>,
    nearest: Vec<u32>,
    depth: Vec<f32>,
    /// Cells left to visit in each pass, over all bands.
    work: [usize; 2],
}

impl Drawing {
    pub fn new(grid: Grid, segments: Vec<Segment>, work: usize) -> Self {
        let rows = segments.iter().map(|s| s.rows(grid, FILLET)).collect();
        Self { grid, segments, rows, work: [work / 2; 2], near: Vec::new(), nearest: Vec::new(), depth: Vec::new() }
    }

    /// Distances of `rows` in `out`: 255 is `RIM` inside, 0 `RIM` outside.
    pub fn band(&mut self, rows: Range<usize>, out: &mut [u8]) {
        let grid = self.grid;
        let cells = rows.start * SIZE..rows.end * SIZE;
        let first = cells.start;
        let Self { segments, rows: spans, near, nearest, depth, work: [first_pass, second_pass], .. } = self;
        let here: Vec<usize> = (0..segments.len()).filter(|&k| spans[k].start < rows.end && spans[k].end > rows.start).collect();
        near.clear();
        near.resize(cells.len(), f32::MAX);
        nearest.clear();
        nearest.resize(cells.len(), CLOSED);
        let mut row = Row::default();
        for &k in &here {
            let s = &segments[k];
            // Past a bend the next piece of the road is as near, but for the
            // wedge between them. A blunt end is not.
            let past = |other: Option<usize>, joined: fn(&Segment, &Segment) -> bool| {
                let next = other.and_then(|o| segments.get(o)).filter(|o| joined(s, o) && o.half == s.half && o.drawn(grid));
                let turn = next.map(|o| [s, o].map(|s| (s.b - s.a).normalize_or_zero())).filter(|[u, v]| u.dot(*v) > 0.);
                (s.half + SEEN) * turn.map_or(1., |[u, v]| u.perp_dot(v).abs())
            };
            let past = [past(k.checked_sub(1), |s, o| o.b == s.a && !o.ends[0]), past(Some(k + 1), |s, o| o.a == s.b && !o.ends[1])];
            scan(grid, s, SEEN, past, rows.clone(), first_pass, |y, cells| {
                let (past, along) = row.measure(grid, s, y, cells.clone());
                let cells = y * SIZE - first + cells.start..y * SIZE - first + cells.end;
                let near = near[cells.clone()].iter_mut().zip(&mut nearest[cells]);
                for ((near, nearest), (&d, &t)) in near.zip(past.iter().zip(along)) {
                    let nearer = d < *near;
                    let open = t == t.clamp(0., 1.) && d > -RIM && d < SEEN;
                    *near = if nearer { d } else { *near };
                    *nearest = if !nearer { *nearest } else if open { k as u32 } else { CLOSED };
                }
            });
        }
        depth.clear();
        depth.extend_from_slice(near);
        for &k in &here {
            // A run of cells between the same two roads shares one radius.
            let (mut previous, mut radius) = (CLOSED, 0.);
            // Beyond an end there is no arc.
            scan(grid, &segments[k], FILLET, [0.; 2], rows.clone(), second_pass, |y, cells| {
                for x in cells {
                    let i = y * SIZE - first + x;
                    let own = nearest[i];
                    if own == CLOSED || own == k as u32 { continue; }
                    if own != previous { (previous, radius) = (own, fillet(segments[own as usize].direction(), segments[k].direction())); }
                    if radius < LEAST { continue; }
                    let n = segments[k].near(middle(grid, x, y));
                    if n.beside { depth[i] = depth[i].min(rounded(near[i].min(n.d), (near[i] - n.d).abs(), radius)); }
                }
            });
        }
        for (cell, &d) in out[cells].iter_mut().zip(depth.iter()) {
            *cell = rounded_byte((RIM - d) * (255. / (2. * RIM)));
        }
    }
}

#[cfg(test)]
pub fn draw(segments: &[Segment], out: &mut [u8], work: &mut usize) {
    let mut drawing = Drawing::new(super::NEAR, segments.to_vec(), *work);
    drawing.band(0..SIZE, out);
    *work = drawing.work.iter().sum();
}

/// The union of two roads. The kerb between them is an arc when both run
/// past this point; ends and continuations add nothing.
fn joined(a: Near, b: Near) -> f32 {
    let least = a.d.min(b.d);
    // Too far apart for even the largest arc.
    if !a.beside || !b.beside || (a.d - b.d).abs() >= FILLET {
        return least;
    }
    rounded(least, (a.d - b.d).abs(), fillet(a.road, b.road))
}

fn fillet(a: Vec2, b: Vec2) -> f32 {
    let (ha, hb) = (a.length(), b.length());
    let sine = (a.perp_dot(b) / (ha * hb).max(1e-6)).abs();
    (1.8 * ha.min(hb)).min(FILLET) * ((sine - 0.12) / 0.88).max(0.)
}

/// Smaller arcs don't show, metres.
const LEAST: f32 = 0.05;

fn rounded(least: f32, gap: f32, k: f32) -> f32 {
    if k < LEAST {
        return least;
    }
    let h = (k - gap).max(0.) / k;
    least - h * h * k * 0.25
}

pub(super) fn middle(grid: Grid, x: usize, y: usize) -> Vec2 {
    Vec2::new(grid.metres(x as f32 + 0.5), grid.metres(y as f32 + 0.5))
}

/// What [`Segment::measure`] finds.
struct Row([[f32; SIZE]; 2]);

impl Default for Row {
    fn default() -> Self {
        Self([[0.; SIZE]; 2])
    }
}

impl Row {
    fn measure(&mut self, grid: Grid, s: &Segment, y: usize, cells: Range<usize>) -> (&[f32], &[f32]) {
        let [past, along] = &mut self.0;
        let (past, along) = (&mut past[..cells.len()], &mut along[..cells.len()]);
        s.measure(grid, [cells.start, y], past, along);
        (&*past, &*along)
    }
}

/// Visits the cells of `rows` near the segment that are `wanted`, with the
/// metres past its kerb and how far along it they lie, 0..1 beside it.
pub fn visit(grid: Grid, s: &Segment, rows: Range<usize>, work: &mut usize, wanted: impl Fn(usize) -> bool, mut cell: impl FnMut(usize, f32, f32)) {
    let reach = FILLET.max(RIM);
    // Most lie in other rows.
    let r = s.half + reach + grid.step;
    let [low, high] = [rows.start, rows.end].map(|y| grid.metres(y as f32));
    if s.a.y - r > high && s.b.y - r > high || s.a.y + r < low && s.b.y + r < low { return; }
    let mut row = Row::default();
    scan(grid, s, reach, [f32::INFINITY; 2], rows, work, |y, cells| {
        // Often few are, and side by side.
        let wanted = |x: &usize| wanted(y * SIZE + x);
        let Some(from) = cells.clone().find(wanted) else { return };
        let to = cells.rev().find(wanted).unwrap_or(from);
        let first = y * SIZE + from;
        let (past, along) = row.measure(grid, s, y, from..to + 1);
        for (i, (&d, &t)) in (first..).zip(past.iter().zip(along)).filter(|(i, _)| wanted(&(i % SIZE))) { cell(i, d, t); }
    });
}

/// Visits the cells of each row within `reach` of the kerb, up to so far
/// `past` its ends.
fn scan(grid: Grid, s: &Segment, reach: f32, past: [f32; 2], rows: Range<usize>, work: &mut usize, mut run: impl FnMut(usize, Range<usize>)) {
    let (a, b) = (s.a, s.b);
    let ab = b - a;
    let long = ab.length();
    let r = s.half + reach;
    let own = s.rows(grid, reach);
    for y in own.start.max(rows.start)..own.end.min(rows.end) {
        let north = grid.metres(y as f32 + 0.5);
        // Bound each scanline by the segment's overlap with a horizontal strip.
        // A long diagonal should cost about the same as a horizontal road.
        let (lo, hi) = if ab.y.abs() < 0.001 { (a.x, b.x) } else {
            let x = |d: f32| a.x + ab.x * ((north + d - a.y) / ab.y).clamp(0., 1.);
            (x(-r), x(r))
        };
        let (mut lo, mut hi) = if lo < hi { (lo - r, hi + r) } else { (hi - r, lo + r) };
        // Then by its ends, rounded away from them.
        let along = (north - a.y) * ab.y / long;
        let (from, to) = (-past[0] - 0.5 - along, long + past[1] + 0.5 - along);
        let lean = ab.x / long;
        if lean.abs() > 0.001 {
            let (p, q) = (a.x + from / lean, a.x + to / lean);
            let (p, q) = if p < q { (p, q) } else { (q, p) };
            (lo, hi) = (if p > lo { p } else { lo }, if q < hi { q } else { hi });
        } else if from > 0. || to < 0. {
            continue;
        }
        if lo > hi { continue; }
        let cells = grid.index(lo)..(grid.index(hi) + 1).min(SIZE);
        if cells.is_empty() { continue; }
        let some = cells.start..cells.end.min(cells.start + *work);
        *work -= some.len();
        run(y, some);
    }
}

// A narrow median can fall between successive pixel centres on a bend.
// Average signed distances before thresholding. Straight kerbs keep their
// zero crossing and gaps smaller than one pixel close instead of flickering.
// Where a cell is as large as a narrow road (`whole`), that would wear the
// road away: only close the gaps.
pub fn filter_gaps(pixels: &mut [u8], whole: bool) {
    let mean = |a, b, c| (((u16::from(a) + u16::from(b) + u16::from(c) + 1) / 3) as u8).max(if whole { b } else { 0 });
    // Read each triplet from a saved row. Neighbouring cells no longer
    // depend on the previous write, so the compiler can vectorise both passes.
    let mut last = [0; SIZE];
    for row in pixels.chunks_exact_mut(SIZE) {
        last.copy_from_slice(row);
        for x in 1..SIZE - 1 {
            row[x] = mean(last[x - 1], last[x], last[x + 1]);
        }
    }
    last.copy_from_slice(&pixels[..SIZE]);
    for y in 1..SIZE - 1 {
        let (rows, rest) = pixels.split_at_mut((y + 1) * SIZE);
        let row = &mut rows[y * SIZE..][..SIZE];
        let next = &rest[..SIZE];
        for x in 0..SIZE {
            let value = mean(last[x], row[x], next[x]);
            last[x] = std::mem::replace(&mut row[x], value);
        }
    }
}

/// Takes a traffic island out of the road.
pub fn refuge(grid: Grid, out: &mut [u8], line: [Vec2; 2]) {
    let cell = |m: f32| grid.cell(m).clamp(0., SIZE as f32) as usize;
    let (lo, hi) = (line[0].min(line[1]) - RIM - REFUGE, line[0].max(line[1]) + RIM + REFUGE);
    for y in cell(lo.y)..cell(hi.y) {
        for x in cell(lo.x)..cell(hi.x) {
            let p = Vec2::new(grid.metres(x as f32 + 0.5), grid.metres(y as f32 + 0.5));
            let level = (127.5 * (1. - (REFUGE - from_line(p, line)) / RIM)).clamp(0., 255.) as u8;
            out[y * SIZE + x] = out[y * SIZE + x].min(level);
        }
    }
}

pub fn from_line(p: Vec2, [a, b]: [Vec2; 2]) -> f32 {
    let ab = b - a;
    p.distance(a + ab * ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.))
}

/// A disc rising to 255 within a metre across its rim, so a kerb line the
/// car saw there does not bite into it.
pub fn island(grid: Grid, out: &mut [u8], centre: Vec2, radius: f32) {
    if radius < 1. { return; }
    let radius = radius + 0.6;
    let cell = |m: f32| grid.cell(m).clamp(0., SIZE as f32) as usize;
    for y in cell(centre.y - radius)..cell(centre.y + radius) {
        for x in cell(centre.x - radius)..cell(centre.x + radius) {
            let p = Vec2::new(x as f32, y as f32) + 0.5;
            let p = Vec2::new(grid.metres(p.x), grid.metres(p.y));
            let value = ((radius - p.distance(centre)) * 255.) as u8;
            out[y * SIZE + x] = out[y * SIZE + x].max(value);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::layers::street_map::{NEAR, SPAN, STEP};

    const WORK: usize = 4_000_000;

    fn field(segments: &[[Vec2; 2]], half: f32) -> Vec<u8> {
        let mut out = vec![0; SIZE * SIZE];
        let segments: Vec<_> = segments.iter().map(|&[a, b]| Segment { a, b, half, ends: [true; 2], structure: false, class: Class::Residential }).collect();
        draw(&segments, &mut out, &mut { WORK });
        out
    }

    /// Metres outside the road.
    fn at(field: &[u8], x: f32, y: f32) -> f32 {
        let [i, j] = [x, y].map(|v| ((v + SPAN * 0.5) / STEP) as usize);
        RIM * (1. - f32::from(field[j * SIZE + i]) / 127.5)
    }

    #[test]
    fn work_is_bounded_and_a_reversed_diagonal_stays_put() {
        let a = Vec2::new(260., 100.);
        let (p, q) = (field(&[[a, -a]], 3.), field(&[[-a, a]], 3.));
        assert!(p.iter().zip(q).all(|(&x, y)| x.abs_diff(y) <= 1));
        assert!(at(&p, 0., 0.) < -2.5);
        let mut work = WORK;
        let one = [Segment { a, b: -a, half: 3., ends: [true; 2], structure: false, class: Class::Residential }];
        draw(&one, &mut vec![0; SIZE * SIZE], &mut work);
        assert!(work > WORK - 80_000);
        let mut work = 8;
        draw(&one, &mut vec![0; SIZE * SIZE], &mut work);
        assert_eq!(work, 0);
    }

    #[test]
    fn bands_match_a_whole_drawing() {
        let line = |a: [f32; 2], b: [f32; 2]| Segment { a: a.into(), b: b.into(), half: 4., ends: [true; 2], structure: false, class: Class::Residential };
        let roads = vec![line([-150., -90.], [170., 60.]), line([-20., 120.], [10., -140.]), line([0., 0.3], [90., 1.])];
        let (mut whole, mut bands) = (vec![0; SIZE * SIZE], vec![0; SIZE * SIZE]);
        draw(&roads, &mut whole, &mut { WORK });
        let mut drawing = Drawing::new(NEAR, roads, WORK);
        for rows in [200..SIZE, 0..199, 199..200] { drawing.band(rows, &mut bands); }
        assert_eq!(drawing.near.len(), SIZE);
        assert_eq!(drawing.depth.len(), SIZE);
        assert!(bands == whole);
    }

    /// Against every road measured in every cell.
    #[test]
    fn cells_and_roads_left_out_change_nothing() {
        let line = |a: [f32; 2], b: [f32; 2], half| Segment { a: a.into(), b: b.into(), half, ends: [true; 2], structure: false, class: Class::Residential };
        let roads = [
            line([-150., -90.], [170., 60.], 3.), line([-20., 120.], [10., -140.], 5.6), line([0., 0.3], [90., 1.], 2.),
            line([185., -230.], [230., -150.], 4.), line([-60., -205.], [60., -196.], 3.), line([-60., -400.], [60., -390.], 3.),
        ];
        assert_eq!(roads.map(|s| s.on_grid(NEAR)), [true, true, true, true, true, false]);
        // One that bends, a little and sharply, doubles back and ends bluntly.
        let bends = [[99., 100.], [100., 100.], [130., 104.], [150., 118.], [140., 150.], [143., 151.], [120., 170.], [150., 165.], [150.004, 165.], [170., 160.], [171., 161.]];
        let bends = bends.windows(2).enumerate().map(|(i, w)| Segment { ends: [i == 0, i == bends.len() - 2], ..line(w[0], w[1], 3.) });
        let roads: Vec<_> = roads.into_iter().chain(bends).collect();
        let mut drawn = vec![0; SIZE * SIZE];
        draw(&roads, &mut drawn, &mut { WORK });
        let visit = |cell: &mut dyn FnMut(usize, Near)| for s in &roads {
            super::visit(NEAR, s, 0..SIZE, &mut { WORK }, |_| true, |i, _, _| cell(i, s.near(middle(NEAR, i % SIZE, i / SIZE))));
        };
        let mut near = vec![Near { d: f32::MAX, road: Vec2::ZERO, beside: false }; SIZE * SIZE];
        visit(&mut |i, n| if n.d < near[i].d { near[i] = n });
        let mut depth: Vec<f32> = near.iter().map(|n| n.d).collect();
        visit(&mut |i, n| depth[i] = depth[i].min(joined(near[i], n)));
        assert!(drawn.iter().zip(depth).all(|(&v, d)| v == ((RIM - d) * (255. / (2. * RIM))).round() as u8));
    }

    #[test]
    fn corners_are_rounded_only_between_the_arms_of_a_junction() {
        let (w, e, s) = (Vec2::X * -90., Vec2::X * 90., Vec2::Y * -90.);
        let tee = field(&[[w, Vec2::ZERO], [Vec2::ZERO, e], [Vec2::ZERO, s]], 3.);
        // No kerb inside the junction, an arc in both corners.
        assert!(at(&tee, 0., 0.) < -2.5 && at(&tee, 0., -3.) < -2.);
        for x in [-3.8, 3.8] {
            assert!(at(&tee, x, -3.8) < 0.);
            assert!(at(&tee, 2.2 * x, -8.4) > 2.);
        }
        // Opposite the side road the kerb runs straight on.
        for x in [-6., -2., 0., 2., 6.] {
            assert!((at(&tee, x, 4.5) - at(&tee, 40., 4.5)).abs() < 0.05);
        }
    }

    #[test]
    fn a_wide_road_stays_within_the_narrow_one_it_meets() {
        let line = |a: Vec2, b: Vec2, half| Segment { a, b, half, ends: [true; 2], structure: false, class: Class::Residential };
        let (w, e, s) = (Vec2::X * -90., Vec2::X * 90., Vec2::Y * -90.);
        let mut out = vec![0; SIZE * SIZE];
        draw(&[line(w, e, 3.), line(s, Vec2::ZERO, 4.5)], &mut out, &mut { WORK });
        assert!((at(&out, 0., 3.8) - at(&out, 40., 3.8)).abs() < 0.05);
    }

    #[test]
    fn overlapping_parallel_roads_do_not_bulge() {
        let lanes = [2., -2.].map(|y| [Vec2::new(-90., y), Vec2::new(90., y)]);
        let both = field(&lanes, 3.);
        assert!((at(&both, 0., 6.) - at(&field(&lanes[..1], 3.), 0., 6.)).abs() < 0.05);
    }

    #[test]
    fn gap_filter_matches_two_independent_passes_including_the_edges() {
        let source: Vec<_> = (0..SIZE * SIZE).map(|i| ((i * 27 + i / SIZE * 43 + i % 17 * 5) & 255) as u8).collect();
        for whole in [false, true] {
            let mut expected = source.clone();
            for stride in [1, SIZE] {
                let old = expected.clone();
                for (i, value) in expected.iter_mut().enumerate() {
                    if (1..SIZE - 1).contains(&(i / stride % SIZE)) {
                        let sum = [i - stride, i, i + stride].map(|j| u16::from(old[j])).iter().sum::<u16>();
                        let mean = ((sum + 1) / 3) as u8;
                        *value = if whole { mean.max(old[i]) } else { mean };
                    }
                }
            }
            let mut actual = source.clone();
            filter_gaps(&mut actual, whole);
            assert!(actual == expected);
        }
    }

    #[test]
    fn a_subpixel_gap_does_not_draw_a_dotted_median() {
        let along = Vec2::new(135., 65.);
        let lines = [-1., 1.].map(|s| {
            let offset = along.normalize().perp() * (5.85 * s);
            [offset - along, offset + along]
        });
        let mut p = field(&lines, 5.6);
        filter_gaps(&mut p, false);
        for i in -120..120 {
            let point = along.normalize() * i as f32;
            assert!(at(&p, point.x, point.y) < 0.);
        }
    }
}
