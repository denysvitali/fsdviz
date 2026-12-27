//! Fast lookups, and randomness that depends on the place alone.
use map_core::{geom, Frame, Shape, MARGIN, P};
use std::collections::HashMap;

const CELL: f64 = 16.;
const ROW: f64 = 4.;

/// Edges of areas or lines, each with an owner, on a uniform grid.
pub struct Segments {
    half: f64,
    n: usize,
    list: Vec<(P, P, u32)>,
    cells: Vec<Vec<u32>>,
    rows: Vec<Vec<u32>>,
}

impl Segments {
    pub fn new(frame: &Frame) -> Self {
        let half = frame.side / 2. + MARGIN;
        let n = (2. * half / CELL).ceil() as usize;
        Self { half, n, list: vec![], cells: vec![vec![]; n * n], rows: vec![vec![]; (2. * half / ROW).ceil() as usize] }
    }

    pub fn of(frame: &Frame, shape: &Shape) -> Self {
        let mut out = Self::new(frame);
        out.area(shape.0.iter().flat_map(|p| &p.rings), 0);
        out
    }

    fn cell(&self, v: f64) -> usize {
        (((v + self.half) / CELL).max(0.) as usize).min(self.n - 1)
    }

    pub fn push(&mut self, a: P, b: P, owner: u32) {
        let i = self.list.len() as u32;
        self.list.push((a, b, owner));
        let (lo, hi) = (a.min(b), a.max(b));
        if hi.y >= -self.half && lo.y <= self.half {
            let row = |y: f64| (((y + self.half) / ROW).max(0.) as usize).min(self.rows.len() - 1);
            for r in row(lo.y)..=row(hi.y) { self.rows[r].push(i); }
            if hi.x >= -self.half && lo.x <= self.half {
                for y in self.cell(lo.y)..=self.cell(hi.y) {
                    for x in self.cell(lo.x)..=self.cell(hi.x) {
                        let middle = (P::new(x as f64, y as f64) + 0.5) * CELL - self.half;
                        if nearest_on(a, b, middle).distance(middle) <= CELL * 0.72 { self.cells[y * self.n + x].push(i); }
                    }
                }
            }
        }
    }

    pub fn area<'a>(&mut self, rings: impl IntoIterator<Item = &'a Vec<P>>, owner: u32) {
        for ring in rings {
            for (i, &a) in ring.iter().enumerate() { self.push(a, ring[(i + 1) % ring.len()], owner); }
        }
    }

    pub fn line(&mut self, line: &[P], owner: u32) {
        for w in line.windows(2) { self.push(w[0], w[1], owner); }
    }

    /// The nearest point within `reach` that `pick` accepts, its owner and
    /// its distance.
    pub fn nearest_of(&self, p: P, reach: f64, pick: impl Fn(u32) -> bool) -> Option<(P, u32, f64)> {
        let (cx, cy) = (self.cell(p.x) as i64, self.cell(p.y) as i64);
        let (mut best, mut limit) = (None, reach);
        for r in 0..=(reach / CELL) as i64 + 1 {
            if (r - 1) as f64 * CELL > limit { break; }
            for y in (cy - r).max(0)..=(cy + r).min(self.n as i64 - 1) {
                let step = if (y - cy).abs() == r { 1 } else { (2 * r).max(1) };
                for x in (cx - r..=cx + r).step_by(step as usize).filter(|&x| x >= 0 && x < self.n as i64) {
                    for &i in &self.cells[y as usize * self.n + x as usize] {
                        let (a, b, owner) = self.list[i as usize];
                        let q = nearest_on(a, b, p);
                        let d = q.distance(p);
                        if d < limit && pick(owner) { (best, limit) = (Some((q, owner, d)), d); }
                    }
                }
            }
        }
        best
    }

    pub fn nearest(&self, p: P, reach: f64) -> Option<(P, u32, f64)> {
        self.nearest_of(p, reach, |_| true)
    }

    /// Owners of the areas around `p`. Areas may overlap.
    pub fn containing(&self, p: P) -> Vec<u32> {
        if p.y.abs() >= self.half { return vec![]; }
        let mut crossed: Vec<u32> = self.rows[((p.y + self.half) / ROW) as usize].iter().filter_map(|&i| {
            let (a, b, owner) = self.list[i as usize];
            ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x).then_some(owner)
        }).collect();
        crossed.sort_unstable();
        crossed.chunk_by(|a, b| a == b).filter(|c| c.len() % 2 == 1).map(|c| c[0]).collect()
    }

    pub fn contains(&self, p: P) -> bool {
        !self.containing(p).is_empty()
    }

    /// Whether `p` lies inside or within `by` of an edge.
    pub fn within(&self, p: P, by: f64) -> bool {
        self.nearest(p, by).is_some() || self.contains(p)
    }

    /// Owners with an edge in cells touching a box. Sorted.
    pub fn around(&self, [lo, hi]: [P; 2]) -> Vec<u32> {
        let mut out = vec![];
        for y in self.cell(lo.y)..=self.cell(hi.y) {
            for x in self.cell(lo.x)..=self.cell(hi.x) {
                out.extend(self.cells[y * self.n + x].iter().map(|&i| self.list[i as usize].2));
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

fn nearest_on(a: P, b: P, p: P) -> P {
    let d = b - a;
    let n = d.length_squared();
    if n < 1e-12 { a } else { a + d * ((p - a).dot(d) / n).clamp(0., 1.) }
}

/// Points that are added over time.
#[derive(Default)]
pub struct Points(HashMap<(i32, i32), Vec<(P, u32)>>);

impl Points {
    const CELL: f64 = 20.;

    pub fn push(&mut self, p: P, value: u32) {
        self.0.entry(((p.x / Self::CELL).floor() as i32, (p.y / Self::CELL).floor() as i32)).or_default().push((p, value));
    }

    pub fn within(&self, p: P, r: f64) -> impl Iterator<Item = (P, u32)> + '_ {
        let [lo, hi] = [p - r, p + r].map(|q| ((q.x / Self::CELL).floor() as i32, (q.y / Self::CELL).floor() as i32));
        (lo.1..=hi.1).flat_map(move |y| (lo.0..=hi.0).map(move |x| (x, y))).filter_map(|k| self.0.get(&k)).flatten()
            .filter(move |q| q.0.distance(p) < r).copied()
    }

    pub fn any(&self, p: P, r: f64) -> bool {
        self.within(p, r).next().is_some()
    }
}

/// A large shape in blocks, so that an overlay with something small is cheap.
pub struct Blocks {
    half: f64,
    n: usize,
    shapes: Vec<Shape>,
}

impl Blocks {
    pub fn new(frame: &Frame, shape: &Shape) -> Self {
        let n = 16;
        let mut out = Self { half: frame.side / 2. + MARGIN, n, shapes: vec![Shape::default(); n * n] };
        out.split(shape.clone(), 0, 0, n);
        out
    }

    fn corner(&self, x: usize, y: usize) -> P {
        P::new(x as f64, y as f64) * (2. * self.half / self.n as f64) - self.half
    }

    fn split(&mut self, shape: Shape, x: usize, y: usize, n: usize) {
        let shape = shape.and(&geom::Polygon::rectangle([self.corner(x, y), self.corner(x + n, y + n)]).into());
        if shape.is_empty() { return; }
        if n == 1 {
            self.shapes[y * self.n + x] = shape;
            return;
        }
        for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] { self.split(shape.clone(), x + dx * n / 2, y + dy * n / 2, n / 2); }
    }

    /// The shape in and around a box.
    pub fn near(&self, [lo, hi]: [P; 2]) -> Shape {
        let cell = |v: f64| (((v + self.half) / (2. * self.half) * self.n as f64).max(0.) as usize).min(self.n - 1);
        Shape::union((cell(lo.y)..=cell(hi.y)).flat_map(|y| (cell(lo.x)..=cell(hi.x)).map(move |x| (x, y)))
            .flat_map(|(x, y)| self.shapes[y * self.n + x].0.iter().cloned()))
    }
}

/// SplitMix64 over a seed and a salt.
pub fn hash(seed: u64, salt: u64) -> u64 {
    let mut z = seed.wrapping_add((salt + 1).wrapping_mul(0x9e37_79b9_7f4a_7c15));
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// From 0 to 1.
pub fn chance(seed: u64, salt: u64) -> f64 {
    (hash(seed, salt) >> 11) as f64 / (1u64 << 53) as f64
}

pub fn between(seed: u64, salt: u64, lo: f64, hi: f64) -> f64 {
    lo + (hi - lo) * chance(seed, salt)
}

/// The world's cells with `n` of them along a unit's edge: neighbouring units
/// see the same ones.
#[derive(Clone, Copy)]
pub struct Lattice {
    pub frame: Frame,
    pub n: i64,
}

impl Lattice {
    pub fn step(&self) -> f64 {
        self.frame.side / self.n as f64
    }

    /// Of the cell at a column from the west and a row from the south, which
    /// may lie beyond the unit.
    pub fn seed(&self, x: i64, y: i64) -> u64 {
        let (gx, gy) = (i64::from(self.frame.tile.x) * self.n + x, (i64::from(self.frame.tile.y) + 1) * self.n - 1 - y);
        hash(gx as u64, gy as u64)
    }

    pub fn middle(&self, x: i64, y: i64) -> P {
        (P::new(x as f64, y as f64) + 0.5) * self.step() - self.frame.side / 2.
    }

    pub fn cell(&self, p: P) -> (i64, i64) {
        let q = ((p + self.frame.side / 2.) / self.step()).floor();
        (q.x as i64, q.y as i64)
    }

    /// Cells whose middle is in a box, at most `reach` beyond the unit.
    pub fn cells(&self, [lo, hi]: [P; 2], reach: f64) -> impl Iterator<Item = (i64, i64)> {
        let limit = P::splat(self.frame.side / 2. + reach);
        let (a, b) = (self.cell(lo.max(-limit)), self.cell(hi.min(limit)));
        (a.1..=b.1).flat_map(move |y| (a.0..=b.0).map(move |x| (x, y)))
    }
}

/// Evenly spaced stations along a line, about `spacing` true metres apart, from
/// half a space after its start.
pub fn stations(frame: &Frame, line: &[P], spacing: f64) -> Vec<f64> {
    let length = geom::length(line);
    let Some(&first) = line.first() else { return vec![] };
    let n = (length * frame.scale(first) / spacing).round() as usize;
    (0..n).map(|i| (i as f64 + 0.5) / n as f64 * length).collect()
}

/// A line in straight pieces of about `size` true metres that meet at its
/// corners. Counted anew from places that any unit finds again, as lengths
/// over kilometres differ a little between them.
pub fn panels(frame: &Frame, line: &[P], closed: bool, size: f64) -> Vec<[P; 2]> {
    let mut points: Vec<P> = vec![];
    for &p in line { if points.last().is_none_or(|q| q.distance(p) > 0.05) { points.push(p); } }
    if closed && points.len() > 2 && points[0].distance(points[points.len() - 1]) < 0.05 { points.pop(); }
    let n = points.len();
    if n < 2 { return vec![]; }
    let mark = |i: usize| { let (lat, lon) = frame.unproject(points[i]); map_core::Id::derived("panel", lat, lon).0 };
    let anchor = |i: usize| {
        let (a, b) = (points[i] - points[(i + n - 1) % n], points[(i + 1) % n] - points[i]);
        a.angle_to(b).abs() > 0.45 || mark(i).is_multiple_of(5)
    };
    let mut at: Vec<usize> = (0..n).filter(|&i| !closed && (i == 0 || i == n - 1) || anchor(i)).collect();
    if at.is_empty() { at.push((0..n).min_by_key(|&i| mark(i)).unwrap_or(0)); }
    if closed { at.push(at[0] + n); }
    let mut out = vec![];
    for w in at.windows(2) {
        let run: Vec<P> = (w[0]..=w[1]).map(|i| points[i % n]).collect();
        let length = geom::length(&run);
        let count = (length * frame.scale(run[0]) / size).round().max(1.);
        let ends: Vec<P> = (0..=count as u32).filter_map(|k| Some(geom::at(&run, length * f64::from(k) / count)?.0)).collect();
        out.extend(ends.windows(2).map(|e| [e[0], e[1]]));
    }
    out
}

/// Clockwise from north.
pub fn yaw(d: P) -> f64 {
    d.x.atan2(d.y).rem_euclid(std::f64::consts::TAU)
}
