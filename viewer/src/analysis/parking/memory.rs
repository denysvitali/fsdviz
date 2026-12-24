//! Road paint accumulated from the surface scans of one approach, in a grid
//! that stays fixed to the ground. One scan is blurred and jitters by a few
//! centimetres. Together they give clean edges, and the paint stays after it
//! leaves the scan. Everything here depends only on the scans folded so far.
use super::{bars::Crossings, SURFACE};
use crate::analysis::pose::Relative;
use glam::Vec2;
use std::collections::BTreeMap;

/// Grid spacing, metres. The scan has 3.75 cm cells.
pub const CELL: f32 = 0.05;
/// Scans place paint about 5 % too close to the car. Driving past the same
/// markings shows it: they slide forward by that share of the distance.
const STRETCH: f32 = 1.05;
const PIXEL: f32 = 0.0375 * STRETCH;
/// Middle of the car, ahead of the rear axle.
const MIDDLE: Vec2 = Vec2::new(0., -1.45);
/// Cells along one side of a chunk (3.2 m).
const SIDE: i32 = 64;
/// Chunks further than this from the car are forgotten.
pub const REACH: f32 = 45.;
/// Evidence stops growing here, so worn or repainted lines can still change.
const FULL: f32 = 1.5;

/// A rigid move on the ground: x right, z back.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Place {
    /// Cosine and sine, rotating like three.js `rotation.y`.
    pub turn: Vec2,
    pub at: Vec2,
}

impl Default for Place {
    fn default() -> Self {
        Self { turn: Vec2::X, at: Vec2::ZERO }
    }
}

impl From<Relative> for Place {
    fn from(r: Relative) -> Self {
        Self { turn: Vec2::new(r.c as f32, r.s as f32).normalize_or(Vec2::X), at: Vec2::new(r.dx as f32, r.dz as f32) }
    }
}

impl Place {
    pub fn new(angle: f32, at: Vec2) -> Self {
        Self { turn: Vec2::from_angle(angle), at }
    }

    pub fn dir(self, p: Vec2) -> Vec2 {
        Vec2::new(p.x * self.turn.x + p.y * self.turn.y, p.y * self.turn.x - p.x * self.turn.y)
    }

    pub fn point(self, p: Vec2) -> Vec2 {
        self.dir(p) + self.at
    }

    /// This move, then `next`.
    pub fn then(self, next: Self) -> Self {
        Self { turn: self.turn.rotate(next.turn), at: next.point(self.at) }
    }

    pub fn inverse(self) -> Self {
        let back = Self { turn: Vec2::new(self.turn.x, -self.turn.y), at: Vec2::ZERO };
        Self { at: -back.dir(self.at), ..back }
    }

    fn towards(self, to: Self, k: f32) -> Self {
        Self { turn: self.turn.lerp(to.turn, k).normalize_or(Vec2::X), at: self.at.lerp(to.at, k) }
    }
}

/// A vehicle standing on the road: its centre and heading, half its length
/// and half its width, in the car's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Body {
    pub at: Vec2,
    pub along: Vec2,
    pub half: Vec2,
}

impl Body {
    const MARGIN: f32 = 0.3;

    /// The paint around the wheels is hidden too.
    fn hides(&self, p: Vec2) -> bool {
        let d = p - self.at;
        d.dot(self.along).abs() < self.half.x + Self::MARGIN && d.perp_dot(self.along).abs() < self.half.y + Self::MARGIN
    }
}

/// One bit per cell in a chunk. Walk just the rectangles under vehicles
/// instead of testing every vehicle at every visible cell of a scan.
fn hidden(bodies: &[Body], car: Place, origin: Vec2) -> [u64; SIDE as usize] {
    const _: () = assert!(SIDE == u64::BITS as i32);
    let mut rows = [0; SIDE as usize];
    let to_car = car.inverse();
    for body in bodies {
        let at = car.point(body.at) / CELL - origin;
        let along = car.dir(body.along);
        // Round outwards by a cell. Do the exact test in the car's frame
        // even at the border of a chunk or a tyre.
        let half = (along.abs() * (body.half.x + Body::MARGIN)
            + along.perp().abs() * (body.half.y + Body::MARGIN)) / CELL + 1.;
        let lo = at - half;
        let hi = at + half;
        let x = lo.x as usize..(hi.x as usize).min(SIDE as usize);
        if x.is_empty() { continue; }
        for (y, row) in rows.iter_mut().enumerate().take(hi.y as usize).skip(lo.y as usize) {
            let start = (origin + Vec2::Y * y as f32) * CELL;
            for x in x.clone() {
                if body.hides(to_car.point(start + Vec2::X * (x as f32 * CELL))) {
                    *row |= 1 << x;
                }
            }
        }
    }
    rows
}

#[test]
fn chunk_masks_match_each_wheel_clearance_across_borders() {
    for turn in [0., 0.65, -1.1, 2.8] {
        let car = Place::new(turn, Vec2::new(-3.2, 0.5));
        let bodies = [0., 1.2, 2.9].map(|angle| Body {
            at: Vec2::new(angle * 2. - 3., angle - 1.), along: Vec2::from_angle(angle), half: Vec2::new(2.3, 0.9),
        });
        for x in -3..=0 {
            for y in -2..=1 {
                let origin = Vec2::new(x as f32, y as f32) * SIDE as f32;
                let rows = hidden(&bodies, car, origin);
                for (j, row) in rows.iter().enumerate() {
                    let start = (origin + Vec2::Y * j as f32) * CELL;
                    for i in 0..SIDE {
                        let p = car.inverse().point(start + Vec2::X * (i as f32 * CELL));
                        assert_eq!(row & (1 << i) != 0, bodies.iter().any(|body| body.hides(p)));
                    }
                }
            }
        }
    }
}

/// One surface scan with everything needed to place it.
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Scan {
    /// Grey levels, `SURFACE` pixels, the first row furthest ahead.
    pub mask: Vec<u8>,
    /// The first pixel's place and the pixel axes, metres, in the memory.
    pub plane: Place,
    /// The car's frame in the memory.
    pub car: Place,
    pub bodies: Vec<Body>,
    /// Reported line points in the car's frame, and whether they are yellow.
    pub colours: Vec<(Vec2, bool)>,
    /// The kerb raster (channel 107) and its place in the memory.
    pub kerb: Option<(Vec<u8>, Place)>,
}

#[derive(Clone, Copy, Default)]
struct Cell {
    ink: f32,
    seen: f32,
    /// The clearest view so far. Much poorer ones are ignored.
    best: f32,
}

type Chunk = Vec<Cell>;

#[derive(Default)]
pub struct Memory {
    // Ordered, so sums never depend on hashing.
    chunks: BTreeMap<[i32; 2], Chunk>,
    /// Moves a scan from the odometry onto the paint already seen.
    drift: Place,
    shown: Place,
    pub scans: usize,
    /// Yellow minus white reports in half-metre squares.
    hues: BTreeMap<[i32; 2], i32>,
    pub crossings: Crossings,
    /// The last scan on the grid, still to vote on crossings.
    latest: Option<(Field, Scan)>,
    /// The last kerb raster and its place, until the markings read it.
    pub kerb: Option<(Vec<u8>, Place)>,
}

/// How well the cameras resolve paint at `p` in the car's frame. Marks merge
/// a few metres out, sooner behind the car, and nothing under it is seen.
fn clarity(p: Vec2) -> f32 {
    let d = (p - MIDDLE).abs() - Vec2::new(0.95, 2.4);
    if d.max_element() < 0. { return 0.1; }
    let mut away = d.max(Vec2::ZERO);
    if p.y > MIDDLE.y { away.y *= 1.4; }
    let far = away.length() / 4.5;
    1. / (1. + far * far)
}

/// How far to trust the rhythm of a crossing around `p`. Bars partly under
/// the car are drawn from memory by the network, with the wrong spacing.
fn rhythm(p: Vec2) -> f32 {
    let away = ((p - MIDDLE).abs() - Vec2::new(0.95, 2.4)).max(Vec2::ZERO).length();
    clarity(p).powi(2) * (0.2 + 0.8 * (away / 1.5).min(1.).powi(2))
}

/// Ink of a grey level. The JPEG's black reaches 20.
fn ink(v: u8) -> f32 {
    (f32::from(v) - 20.).clamp(0., 200.) / 200.
}

impl Scan {
    /// Where the first pixel lies: `tile` is its forward and left offset in
    /// the keyframe, `key` the keyframe in the car's frame.
    pub fn plane(tile: Vec2, key: Place, car: Place) -> Place {
        let mut plane = Place { turn: Vec2::X, at: Vec2::new(-tile.y, -tile.x) }.then(key);
        plane.at = MIDDLE + (plane.at - MIDDLE) * STRETCH;
        plane.then(car)
    }

    fn grey(&self, x: i32, y: i32) -> f32 {
        let [w, h] = SURFACE.map(|n| n as i32);
        if x < 0 || y < 0 || x >= w || y >= h { return 0.; }
        ink(self.mask[(y * w + x) as usize])
    }
}

impl Memory {
    /// The memory's frame relative to the odometry, eased between scans.
    pub fn place(&self) -> Place {
        self.shown.inverse()
    }

    /// Ink at a point and its slope per metre, from the four cells around it.
    fn ink(&self, p: Vec2) -> Option<(f32, Vec2)> {
        // Not `fract`, which is negative left of the origin.
        let (a, p) = ((p / CELL).floor(), p / CELL);
        let f = p - a;
        let (x, y) = (a.x as i32, a.y as i32);
        let key = |x: i32, y: i32| [x.div_euclid(SIDE), y.div_euclid(SIDE)];
        // Nearly every four-cell stencil lies in one chunk.
        let here = key(x, y);
        let chunk = self.chunks.get(&here)?;
        let at = |dx, dy| {
            let (x, y) = (x + dx, y + dy);
            let k = key(x, y);
            let cells = if k == here { chunk } else { self.chunks.get(&k)? };
            let c = cells[(y.rem_euclid(SIDE) * SIDE + x.rem_euclid(SIDE)) as usize];
            (c.seen > 0.).then(|| c.ink / c.seen)
        };
        let (a, b, c, d) = (at(0, 0)?, at(1, 0)?, at(0, 1)?, at(1, 1)?);
        let slope = Vec2::new((b - a) * (1. - f.y) + (d - c) * f.y, (c - a) * (1. - f.x) + (d - b) * f.x);
        Some(((a * (1. - f.x) + b * f.x) * (1. - f.y) + (c * (1. - f.x) + d * f.x) * f.y, slope / CELL))
    }

    pub fn fold(&mut self, mut scan: Scan) {
        self.vote();
        if scan.mask.len() != SURFACE[0] * SURFACE[1] { return; }
        self.align(&scan);
        self.shown = if self.scans == 0 { self.drift } else { self.shown.towards(self.drift, 0.35) };
        self.scans += 1;
        let latest = self.add(&scan);
        let to_memory = scan.car.then(self.drift);
        for &(p, yellow) in &scan.colours {
            *self.hues.entry(Self::hue(to_memory.point(p))).or_default() += if yellow { 1 } else { -1 };
        }
        let car = to_memory.at;
        self.crossings.forget(car, REACH);
        self.chunks.retain(|k, _| (Vec2::new(k[0] as f32 + 0.5, k[1] as f32 + 0.5) * SIDE as f32 * CELL).distance(car) < REACH);
        if let Some((area, at)) = scan.kerb.take() {
            self.kerb = Some((area, at.then(self.drift)));
        }
        self.latest = Some((latest, scan));
    }

    /// Let the last scan vote on crossings, if it hasn't yet.
    pub fn vote(&mut self) {
        let Some((latest, scan)) = self.latest.take() else { return };
        let to_car = scan.car.then(self.drift).inverse();
        let to_pixel = scan.plane.then(self.drift).inverse();
        let size = Vec2::new(SURFACE[0] as f32, SURFACE[1] as f32);
        self.crossings.look(&latest, |p| {
            let (c, q) = (to_car.point(p), to_pixel.point(p) / PIXEL);
            if q.min(size - q).min_element() < 4. || scan.bodies.iter().any(|b| b.hides(c)) { return 0.; }
            rhythm(c)
        });
    }

    /// Slide the scan onto the paint already known: a few centimetres of pose
    /// noise per scan would otherwise blur it. Where the paint can't tell
    /// (along a single line) the odometry decides.
    fn align(&mut self, scan: &Scan) {
        if self.scans == 0 { return; }
        let car = scan.car.at;
        let to_car = scan.car.inverse();
        let mut edges = vec![];
        for y in (4..SURFACE[1] as i32 - 4).step_by(2) {
            for x in (4..SURFACE[0] as i32 - 4).step_by(2) {
                let (dx, dy) = (scan.grey(x + 2, y) - scan.grey(x - 2, y), scan.grey(x, y + 2) - scan.grey(x, y - 2));
                if dx.abs() + dy.abs() < 0.2 { continue; }
                let p = scan.plane.point(Vec2::new(x as f32, y as f32) * PIXEL);
                let clear = clarity(to_car.point(p));
                if clear > 0.12 { edges.push((p, scan.grey(x, y), clear)); }
            }
        }
        let every = edges.len().div_ceil(1500).max(1);
        let edges: Vec<_> = edges.into_iter().step_by(every).collect();
        let mut best = self.drift;
        for _ in 0..5 {
            // Normal equations for a small move and turn about the car.
            // Neighbouring pixels repeat the same evidence.
            const NOISE: f32 = 1. / (0.3 * 0.3 * 25.);
            let from = self.drift;
            let turned = from.turn.perp_dot(best.turn);
            let prior = [1. / (0.04 * 0.04), 1. / (0.005 * 0.005)];
            let mut h = [[prior[0], 0., 0.], [0., prior[0], 0.], [0., 0., prior[1]]];
            // The prior holds the car, not the memory's origin.
            let shift = best.point(car) - from.point(car);
            let mut b = [-shift.x * prior[0], -shift.y * prior[0], -turned * prior[1]];
            let mut n = 0;
            for &(p, ink, clear) in &edges {
                let q = best.point(p);
                let Some((now, g)) = self.ink(q) else { continue };
                let arm = q - best.point(car);
                // d(q)/d(turn) for the three.js sense of rotation.
                let j = [g.x, g.y, g.x * arm.y - g.y * arm.x];
                let (e, w) = (ink - now, NOISE * clear);
                for r in 0..3 {
                    b[r] += w * j[r] * e;
                    for c in 0..3 { h[r][c] += w * j[r] * j[c]; }
                }
                n += 1;
            }
            if n < 60 { return; }
            let Some([dx, dz, turn]) = solve(h, b) else { return };
            let centre = best.point(car);
            let step = Place::new(turn, Vec2::ZERO);
            let next = Place { turn: best.turn.rotate(step.turn).normalize_or(Vec2::X), at: Vec2::ZERO };
            best = Place { at: centre + Vec2::new(dx, dz) - next.dir(car), ..next };
            if dx.hypot(dz) < 0.0005 && turn.abs() < 0.0001 { break; }
        }
        // A jump is a wrong match, never motion.
        if best.point(car).distance(self.drift.point(car)) < 0.25 && self.drift.turn.dot(best.turn) > 0.9995 {
            self.drift = best;
        }
    }

    /// Returns the scan alone, laid on the same grid.
    fn add(&mut self, scan: &Scan) -> Field {
        let plane = scan.plane.then(self.drift);
        let size = Vec2::new(SURFACE[0] as f32, SURFACE[1] as f32);
        let corners = [Vec2::ZERO, Vec2::X, Vec2::Y, Vec2::ONE].map(|c| plane.point(c * size * PIXEL) / CELL);
        let lo = corners.iter().fold(Vec2::MAX, |a, &b| a.min(b));
        let hi = corners.iter().fold(Vec2::MIN, |a, &b| a.max(b));
        let to_pixel = plane.inverse();
        let car = scan.car.then(self.drift);
        let to_car = car.inverse();
        let chunk = |v: f32| (v.floor() as i32).div_euclid(SIDE);
        let from = [chunk(lo.x), chunk(lo.y)];
        let [w, h] = [chunk(hi.x) + 1 - from[0], chunk(hi.y) + 1 - from[1]].map(|n| (n * SIDE) as usize);
        let mut latest = Field { from: from.map(|v| v * SIDE), w, h, ink: vec![0.; w * h] };
        // Walk the rows with fixed steps. Clarity changes slowly, so one value
        // serves four cells.
        let (step, stride) = (to_pixel.dir(Vec2::X * CELL) / PIXEL, SURFACE[0]);
        // A turned scan can leave nearly half its bounding box empty.
        // Project a whole chunk onto both pixel axes before allocating it.
        let half = SIDE as f32 * 0.5;
        let reach = half * (step.x.abs() + step.y.abs());
        let grey: [f32; 256] = std::array::from_fn(|v| ink(v as u8));
        let sample = |i: usize| grey[usize::from(scan.mask[i])];
        // The cells of a row inside the scan, less a rim of two pixels.
        let inside = |first: Vec2| {
            let (mut lo, mut hi) = (0f32, SIDE as f32 - 1.);
            for (q, d, end) in [(first.x, step.x, size.x), (first.y, step.y, size.y)] {
                let (a, b) = ((2. - q) / d, (end - 3. - q) / d);
                if d.abs() < 1e-6 {
                    if !(2. ..=end - 3.).contains(&q) { hi = -1.; }
                } else {
                    lo = lo.max(a.min(b));
                    hi = hi.min(a.max(b));
                }
            }
            lo.ceil().max(0.) as usize..(hi.floor() + 1.).max(0.) as usize
        };
        for cy in chunk(lo.y)..=chunk(hi.y) {
            for cx in chunk(lo.x)..=chunk(hi.x) {
                let origin = Vec2::new((cx * SIDE) as f32, (cy * SIDE) as f32);
                let centre = to_pixel.point((origin + half) * CELL) / PIXEL;
                if centre.min(size - centre).min_element() < -reach { continue; }
                let cells = self.chunks.entry([cx, cy]).or_insert_with(|| vec![Cell::default(); (SIDE * SIDE) as usize]);
                let hidden = hidden(&scan.bodies, car, origin);
                for (row, cells) in cells.chunks_exact_mut(SIDE as usize).enumerate() {
                    let start = Vec2::new((cx * SIDE) as f32, (cy * SIDE + row as i32) as f32) * CELL;
                    let first = to_pixel.point(start) / PIXEL;
                    let out = ((cy - from[1]) * SIDE) as usize + row;
                    let out = out * w + ((cx - from[0]) * SIDE) as usize;
                    let (mut view, mut block) = (0., usize::MAX);
                    for x in inside(first) {
                        let cell = &mut cells[x];
                        let c = || to_car.point(start + Vec2::X * (x as f32 * CELL));
                        if x / 4 != block { (view, block) = (clarity(c()), x / 4); }
                        let q = first + step * x as f32;
                        let rim = q.min(size - 1. - q).min_element();
                        let f = q.fract();
                        let i = q.y as usize * stride + q.x as usize;
                        let ink = (sample(i) * (1. - f.x) + sample(i + 1) * f.x) * (1. - f.y)
                            + (sample(i + stride) * (1. - f.x) + sample(i + stride + 1) * f.x) * f.y;
                        latest.ink[out + x] = ink;
                        let clear = view * (rim / 20.).min(1.);
                        if clear < 0.5 * cell.best || clear < 0.02 { continue; }
                        // A vehicle hides the road. That says nothing about paint.
                        if hidden[row] & (1 << x) != 0 { continue; }
                        // A closer look outweighs any number of distant ones.
                        let keep = (cell.best / clear).min(1.).powi(2) * (FULL / cell.seen.max(FULL));
                        let w = clear * clear;
                        cell.ink = cell.ink * keep + w * ink;
                        cell.seen = cell.seen * keep + w;
                        cell.best = cell.best.max(clear);
                    }
                }
            }
        }
        latest
    }

    fn hue(p: Vec2) -> [i32; 2] {
        (p * 2.).round().to_array().map(|v| v as i32)
    }

    /// Whether the reported lines along `path` are mostly yellow.
    pub fn yellow(&self, path: &[Vec2]) -> bool {
        path.iter().filter_map(|&p| self.hues.get(&Self::hue(p))).map(|n| n.signum()).sum::<i32>() > 0
    }

    pub fn field(&self) -> Field {
        let inked = |c: &Chunk| c.iter().any(|c| c.ink > 0.3 * c.seen && c.seen > 0.);
        let keys: Vec<_> = self.chunks.iter().filter(|(_, c)| inked(c)).map(|(k, _)| *k).collect();
        let Some(&first) = keys.first() else { return Field::default() };
        // One chunk of margin, so a filter never leaves the field.
        let lo = keys.iter().fold(first, |a, k| [a[0].min(k[0]), a[1].min(k[1])]).map(|v| v - 1);
        let hi = keys.iter().fold(first, |a, k| [a[0].max(k[0]), a[1].max(k[1])]).map(|v| v + 2);
        let [w, h] = [0, 1].map(|i| ((hi[i] - lo[i]) * SIDE) as usize);
        let mut field = Field { from: lo.map(|v| v * SIDE), w, h, ink: vec![0.; w * h] };
        for (&[cx, cy], chunk) in self.chunks.range([lo[0], i32::MIN]..[hi[0], i32::MIN]) {
            if cy < lo[1] || cy >= hi[1] { continue; }
            let (x, y) = (((cx - lo[0]) * SIDE) as usize, ((cy - lo[1]) * SIDE) as usize);
            for (row, cells) in chunk.chunks_exact(SIDE as usize).enumerate() {
                let at = (y + row) * w + x;
                for (i, c) in cells.iter().enumerate() {
                    if c.seen > 0. {
                        field.ink[at + i] = c.ink / c.seen;
                    }
                }
            }
        }
        field
    }

    /// Blocks of `size` cells with enough observations to say what is and
    /// what isn't painted there, as (corner in cells, evidence).
    pub fn observed(&self, size: i32, mut emit: impl FnMut([i32; 2], f32)) {
        for (&[cx, cy], chunk) in &self.chunks {
            for y in (0..SIDE).step_by(size as usize) {
                for x in (0..SIDE).step_by(size as usize) {
                    let c = chunk[((y + size / 2) * SIDE + x + size / 2) as usize];
                    if c.seen > 0. { emit([cx * SIDE + x, cy * SIDE + y], c.seen); }
                }
            }
        }
    }
}

#[test]
fn a_turned_scan_keeps_every_interior_cell_without_allocating_empty_corners() {
    let [w, h] = SURFACE;
    let size = Vec2::new(w as f32, h as f32);
    for angle in [0.78, -1.13] {
        let mut memory = Memory::default();
        let plane = Place::new(angle, Vec2::new(-11.3, -8.2));
        let field = memory.add(&Scan {
            mask: vec![220; w * h], plane, car: Place::default(), bodies: vec![], colours: vec![], kerb: None,
        });
        assert!(memory.chunks.len() * ((SIDE * SIDE) as usize) < field.ink.len());
        for (i, &ink) in field.ink.iter().enumerate() {
            let pixel = plane.inverse().point(field.point(i)) / PIXEL;
            let rim = pixel.min(size - 1. - pixel).min_element();
            if rim > 2.01 { assert!(ink > 0.99, "{pixel:?}"); }
            if rim < 1.99 { assert_eq!(ink, 0.); }
        }
    }
}

/// Gauss elimination for the symmetric 3 × 3 system.
fn solve(mut a: [[f32; 3]; 3], mut b: [f32; 3]) -> Option<[f32; 3]> {
    for i in 0..3 {
        let pivot = a[i][i];
        if pivot.abs() < 1e-6 { return None; }
        for r in i + 1..3 {
            let k = a[r][i] / pivot;
            let row = a[i];
            for (v, u) in a[r].iter_mut().zip(row).skip(i) { *v -= k * u; }
            b[r] -= k * b[i];
        }
    }
    for i in (0..3).rev() {
        let known: f32 = (i + 1..3).map(|c| a[i][c] * b[c]).sum();
        b[i] = (b[i] - known) / a[i][i];
    }
    b.iter().all(|v| v.is_finite()).then_some(b)
}

/// The ink probability of every cell around the paint, for recognition.
#[derive(Clone, Default)]
pub struct Field {
    /// Grid coordinates of the first cell.
    pub from: [i32; 2],
    pub w: usize,
    pub h: usize,
    pub ink: Vec<f32>,
}

impl Field {
    pub fn index(&self, p: Vec2) -> Option<usize> {
        let c = (p / CELL).round();
        let (x, y) = (c.x as i32 - self.from[0], c.y as i32 - self.from[1]);
        (x >= 0 && y >= 0 && x < self.w as i32 && y < self.h as i32).then(|| y as usize * self.w + x as usize)
    }

    pub fn point(&self, i: usize) -> Vec2 {
        Vec2::new((self.from[0] + (i % self.w) as i32) as f32, (self.from[1] + (i / self.w) as i32) as f32) * CELL
    }

    pub fn sample(&self, p: Vec2) -> f32 {
        let p = p / CELL - Vec2::new(self.from[0] as f32, self.from[1] as f32);
        if p.min_element() < 0. || p.x >= self.w as f32 - 1. || p.y >= self.h as f32 - 1. { return 0.; }
        let i = p.y as usize * self.w + p.x as usize;
        let f = p.fract();
        let row = |i: usize| self.ink[i] * (1. - f.x) + self.ink[i + 1] * f.x;
        row(i) * (1. - f.y) + row(i + self.w) * f.y
    }

    // Recognition erases pixels in a copy of the ink. Only the resulting
    // trails need the evidence, so read it in place in the original chunks.
    fn cell(&self, memory: &Memory, p: Vec2) -> Option<Cell> {
        let i = self.index(p)?;
        let x = self.from[0] + (i % self.w) as i32;
        let y = self.from[1] + (i / self.w) as i32;
        let chunk = memory.chunks.get(&[x.div_euclid(SIDE), y.div_euclid(SIDE)])?;
        Some(chunk[(y.rem_euclid(SIDE) * SIDE + x.rem_euclid(SIDE)) as usize])
    }

    /// Whether the scans looked here well enough to miss paint.
    pub fn known(&self, memory: &Memory, p: Vec2) -> bool {
        self.cell(memory, p).is_some_and(|c| c.seen > 0.02)
    }

    pub fn view(&self, memory: &Memory, p: Vec2) -> f32 {
        self.cell(memory, p).map_or(0., |c| c.best)
    }

    /// Erase what a recognised marking explains.
    pub fn clear(&mut self, lo: Vec2, hi: Vec2, inside: impl Fn(Vec2) -> bool) {
        let from = Vec2::new(self.from[0] as f32, self.from[1] as f32);
        let a = (lo / CELL - from).max(Vec2::ZERO);
        let b = hi / CELL - from + 1.;
        for y in a.y as usize..(b.y.max(0.) as usize).min(self.h) {
            for x in a.x as usize..(b.x.max(0.) as usize).min(self.w) {
                let i = y * self.w + x;
                if self.ink[i] > 0. && inside(self.point(i)) { self.ink[i] = 0.; }
            }
        }
    }
}
