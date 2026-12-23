//! The edge of the road as lines, from summed evidence (`memory`). The
//! boundary of the drivable area gives their course and their side. It can't
//! cross itself, and it closes around an island by construction. The edge
//! returns then move it onto the lip and give its height.
use super::memory::{Evidence, Return, CELL, SIZE};
use glam::Vec2;

/// Non-drivable share at the edge. The channel is soft over a metre: this
/// level lies along the front row of the returns.
const LEVEL: f32 = 0.29;
/// Total weight below which a cell is unknown, and above which it's sure.
const KNOWN: f32 = 0.03;
const SURE: f32 = 0.3;
/// Distance between points, metres.
const STEP: f32 = 0.5;
/// Shorter outlines are noise or a post.
const SHORTEST: f32 = 5.;
/// Returns this far to either side of the boundary can belong to its lip.
/// The nearest count most, or a second row behind makes the line jump.
const ASIDE: f32 = 0.9;
const BLUR: f32 = 0.35;
/// A face runs on for at least this long, metres.
const FACE: f32 = 4.;
/// One set back from the edge must be this high, and is at most this far.
/// Lower things on a verge are mostly plants and posts.
const HIGH: f32 = 1.;
const BACK: f32 = 2.6;
/// Returns stop at this height: whatever is taller reads the same.
const CEILING: f32 = 1.5;
/// Where most of a face reaches the ceiling, only a lower bound is known.
/// Walls, hedges and buildings beside a road are mostly two to three metres,
/// so draw half as much again. That is a rule of thumb, not a measurement.
const TALLER: f32 = 0.75;

/// A point of the outline, metres from the grid's centre (x east, y south).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lip {
    pub at: Vec2,
    /// Of the face above the road. 0 where no returns support one.
    pub height: f32,
    /// Whether this is a raised kerb, 0..1: neither flat ground nor the foot
    /// or the end of a wall.
    pub kerb: f32,
    /// How well the edge is known here, 0..1.
    pub sure: f32,
}

#[derive(Default)]
pub struct Outline {
    /// Land lies along each step's `perp()`, road on the other side. The
    /// last point of a closed one repeats the first.
    pub lines: Vec<Vec<Lip>>,
    /// High faces set back from the edge.
    pub faces: Vec<Vec<Lip>>,
    /// Per cell: known road (negative) or land (positive), by confidence.
    pub known: Vec<i8>,
}

const NONE: u32 = u32::MAX;

/// The level's crossings of the grid as directed chains (see [`Outline`]).
fn trace(share: &[f32]) -> Vec<Vec<Vec2>> {
    // Crossing 2i lies between cells i and i + 1, 2i + 1 between i and the
    // cell below. Every crossing starts one segment and ends another.
    let mut next = vec![NONE; 2 * SIZE * SIZE];
    let mut entered = vec![false; 2 * SIZE * SIZE];
    let mut starts = vec![];
    for y in 0..SIZE - 1 {
        let (top, low) = (&share[y * SIZE..][..SIZE], &share[(y + 1) * SIZE..][..SIZE]);
        for x in 0..SIZE - 1 {
            let [a, b, c, d] = [top[x], top[x + 1], low[x + 1], low[x]];
            let bits = [a, b, c, d].iter().enumerate().fold(0, |n, (k, v)| n | usize::from(*v > LEVEL) << k);
            if bits == 0 || bits == 15 || !(a + b + c + d).is_finite() { continue; }
            let i = (y * SIZE + x) as u32;
            // Crossings above, right, below and left of this square.
            let e = [2 * i, 2 * (i + 1) + 1, 2 * (i + SIZE as u32), 2 * i + 1];
            let mut link = |from: usize, to: usize| {
                next[e[from] as usize] = e[to];
                entered[e[to] as usize] = true;
                starts.push(e[from]);
            };
            let joined = a + b + c + d > 4. * LEVEL;
            match bits {
                1 => link(0, 3),
                2 => link(1, 0),
                3 => link(1, 3),
                4 => link(2, 1),
                5 => if joined { link(0, 1); link(2, 3) } else { link(0, 3); link(2, 1) },
                6 => link(2, 0),
                7 => link(2, 3),
                8 => link(3, 2),
                9 => link(0, 2),
                10 => if joined { link(3, 0); link(1, 2) } else { link(1, 0); link(3, 2) },
                11 => link(1, 2),
                12 => link(3, 1),
                13 => link(0, 1),
                _ => link(3, 0),
            }
        }
    }
    let point = |e: u32| {
        let i = (e / 2) as usize;
        let (dx, dy, j) = if e.is_multiple_of(2) { (1., 0., i + 1) } else { (0., 1., i + SIZE) };
        let t = (LEVEL - share[i]) / (share[j] - share[i]);
        (Vec2::new((i % SIZE) as f32 + dx * t, (i / SIZE) as f32 + dy * t) + 0.5) * CELL
    };
    let mut out = vec![];
    // Open ends first, then what is left are loops.
    for open in [true, false] {
        for &start in &starts {
            if next[start as usize] == NONE || open && entered[start as usize] { continue; }
            let mut line = vec![point(start)];
            let mut at = start;
            while next[at as usize] != NONE {
                at = std::mem::replace(&mut next[at as usize], NONE);
                line.push(point(at));
            }
            out.push(line);
        }
    }
    out
}

/// Points every `STEP` or so along `line`, without the grid's staircase.
fn even(line: &[Vec2]) -> Vec<Vec2> {
    let length: f32 = line.windows(2).map(|w| w[0].distance(w[1])).sum();
    if length < SHORTEST { return vec![]; }
    let n = (length / STEP).round() as usize;
    let mut out = vec![line[0]];
    let (mut i, mut passed) = (0, 0.);
    for k in 1..n {
        let want = length * k as f32 / n as f32;
        while passed + line[i].distance(line[i + 1]) < want {
            passed += line[i].distance(line[i + 1]);
            i += 1;
        }
        out.push(line[i].lerp(line[i + 1], (want - passed) / line[i].distance(line[i + 1]).max(1e-6)));
    }
    out.push(line[line.len() - 1]);
    blend(&mut out, 2);
    out
}

fn closed(line: &[Vec2]) -> bool {
    line[0].distance_squared(line[line.len() - 1]) < 1e-6
}

/// Neighbours of point `i`, around the seam of a loop.
fn beside(n: usize, looped: bool, i: usize, step: isize) -> usize {
    let j = i as isize + step;
    if looped { j.rem_euclid(n as isize - 1) as usize } else { j.clamp(0, n as isize - 1) as usize }
}

fn blend(line: &mut [Vec2], passes: usize) {
    let (n, looped) = (line.len(), closed(line));
    for _ in 0..passes {
        let old = line.to_vec();
        for (i, p) in line.iter_mut().enumerate() {
            if !looped && (i == 0 || i + 1 == n) { continue; }
            *p = 0.25 * (old[beside(n, looped, i, -1)] + 2. * old[i] + old[beside(n, looped, i, 1)]);
        }
    }
}

/// The returns in squares of half a metre.
struct Hash {
    first: Vec<u32>,
    sorted: Vec<Return>,
}

impl Hash {
    const PER_METRE: f32 = 2.;
    const N: usize = (SIZE as f32 * CELL * Self::PER_METRE) as usize;

    fn new(returns: &[Return]) -> Self {
        let key = |r: &Return| {
            let p = r.at * Self::PER_METRE;
            (p.min_element() >= 0. && p.max_element() < Self::N as f32).then(|| p.y as usize * Self::N + p.x as usize)
        };
        let mut first = vec![0; Self::N * Self::N + 1];
        for k in returns.iter().filter_map(key) { first[k + 1] += 1; }
        for i in 1..first.len() { first[i] += first[i - 1]; }
        let mut slot = first.clone();
        let mut sorted = vec![Return { at: Vec2::ZERO, height: 0., weight: 0. }; first[first.len() - 1] as usize];
        for r in returns {
            let Some(k) = key(r) else { continue };
            sorted[slot[k] as usize] = *r;
            slot[k] += 1;
        }
        Self { first, sorted }
    }

    /// Visits at least those within `reach` of `p` either way.
    fn near(&self, p: Vec2, reach: f32, mut visit: impl FnMut(&Return)) {
        let cell = |v: f32| (v * Self::PER_METRE).clamp(0., Self::N as f32 - 1.) as usize;
        let (lo, hi) = (p - reach, p + reach);
        for y in cell(lo.y)..=cell(hi.y) {
            let row = |x: f32| y * Self::N + cell(x);
            for r in &self.sorted[self.first[row(lo.x)] as usize..self.first[row(hi.x) + 1] as usize] { visit(r); }
        }
    }
}

/// Weighted values between two limits, binned: no sorting, and a value on a
/// bin's edge can't make the result jump.
struct Spread {
    lo: f32,
    size: f32,
    bins: [f32; Self::N + 1],
    weight: f32,
}

impl Spread {
    const N: usize = 48;

    fn over(lo: f32, hi: f32) -> Self {
        Self { lo, size: (hi - lo) / Self::N as f32, bins: [0.; Self::N + 1], weight: 0. }
    }

    fn add(&mut self, value: f32, weight: f32) {
        let at = ((value - self.lo) / self.size).clamp(0., Self::N as f32 - 0.001);
        let (k, t) = (at as usize, at.fract());
        self.bins[k] += weight * (1. - t);
        self.bins[k + 1] += weight * t;
        self.weight += weight;
    }

    /// The value below which `part` of the weight lies, 0 without any.
    fn quantile(&self, part: f32) -> f32 {
        if self.weight <= 0. { return 0.; }
        let mut left = part * self.weight;
        for (k, &w) in self.bins.iter().enumerate() {
            // Each bin spreads half a bin to either side.
            if left <= w { return (self.lo + (k as f32 - 0.5 + left / w.max(1e-9)) * self.size).clamp(self.lo, self.lo + Self::N as f32 * self.size); }
            left -= w;
        }
        self.lo + Self::N as f32 * self.size
    }
}

/// Average along the line of `values` with their weights, `reach` points to
/// either side. `rest` is the weight of 0 at every point.
fn along<const N: usize>(values: &[([f32; N], f32)], looped: bool, reach: isize, rest: f32) -> Vec<([f32; N], f32)> {
    let n = values.len();
    (0..n).map(|i| {
        let (mut sum, mut weight, mut kernel) = ([0.; N], 0., 0.);
        for step in -reach..=reach {
            if !looped && !(0..n as isize).contains(&(i as isize + step)) { continue; }
            let (v, w) = values[beside(n, looped, i, step)];
            let k = 1. - (step as f32 / (reach + 1) as f32).powi(2);
            for (s, v) in sum.iter_mut().zip(v) { *s += k * w * v; }
            weight += k * w;
            kernel += k;
        }
        (sum.map(|s| s / (weight + rest * kernel).max(1e-6)), weight / kernel)
    }).collect()
}

fn step(v: f32, lo: f32, hi: f32) -> f32 {
    let t = ((v - lo) / (hi - lo)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// Towards the land at each point.
fn normals(line: &[Vec2], looped: bool) -> Vec<Vec2> {
    let n = line.len();
    (0..n).map(|i| (line[beside(n, looped, i, 1)] - line[beside(n, looped, i, -1)]).normalize_or_zero().perp()).collect()
}

/// What rises along a line.
struct Rise {
    /// 0 where there is no face.
    height: f32,
    kerb: f32,
    /// How many returns there are around this point.
    count: f32,
}

fn rise(line: &[Vec2], normal: &[Vec2], looped: bool, returns: &Hash) -> Vec<Rise> {
    let n = line.len();
    let mut own = vec![];
    let faces: Vec<_> = line.iter().zip(normal).map(|(&p, &out)| {
        let mut heights = Spread::over(-0.9, CEILING);
        let (mut count, mut full) = (0., 0.);
        returns.near(p, 1., |r| {
            let d = r.at - p;
            let along = d.perp_dot(out).abs();
            if along < 0.9 && (-0.45..0.4).contains(&d.dot(out)) {
                // A sloping road tilts what is far away.
                heights.add(r.height, r.weight * r.weight);
                if r.height > CEILING - 0.02 { full += r.weight * r.weight; }
                if along < 0.45 { count += r.weight; }
            }
        });
        own.push(([], count));
        ([heights.quantile(0.5), full / heights.weight.max(1e-6)], heights.weight.min(0.5))
    }).collect();
    // What most of three metres either way agree on. One pillar in a kerb
    // must not pull up its neighbours.
    let middle: Vec<_> = (0..n).map(|i| {
        let (mut height, mut full) = (Spread::over(-0.9, CEILING), Spread::over(0., 1.));
        for s in (-6..=6).filter(|s| looped || (0..n as isize).contains(&(i as isize + s))) {
            let ([h, f], w) = faces[beside(n, looped, i, s)];
            height.add(h, w);
            full.add(f, w);
        }
        ([height.quantile(0.5), full.quantile(0.5)], 1.)
    }).collect();
    let heights = along(&middle, looped, 3, 0.);
    // It needs returns of its own, as many as along the rest of it. A
    // driveway has none.
    let (own, usual) = (along::<0>(&own, looped, 1, 0.), along::<0>(&own, looped, 8, 0.));
    let mut out: Vec<_> = (0..n).map(|i| {
        let [height, full] = heights[i].0;
        let there = step(own[i].1, 0.3, 1.) * step(own[i].1 / usual[i].1.max(1e-6), 0.1, 0.4);
        there * (height.max(0.) + TALLER * step(full, 0.3, 0.6))
    }).collect();
    // A post, a sign or a bin is no wall: lower what stands out for less
    // than `FACE` to its surroundings.
    let reach = (FACE / STEP * 0.5) as isize;
    for pick in [f32::min, f32::max] {
        let old = out.clone();
        for (i, h) in out.iter_mut().enumerate() {
            *h = (-reach..=reach).map(|k| old[beside(n, looped, i, k)]).fold(old[i], pick);
        }
    }
    // A kerb is continuous: judge it by what is known a few metres around,
    // whether or not a wall is about to grow out of it.
    out.into_iter().zip(&heights).zip(&usual).map(|((height, (seen, _)), (_, count))| {
        Rise { height, kerb: step(*count, 0.2, 0.5) * step(seen[0], 0.04, 0.09) * (1. - step(seen[0], 0.25, 0.45)), count: *count }
    }).collect()
}

/// Moves a boundary onto the lip its returns show. Second, a high face that
/// stands back from it across a pavement or a parking bay, if there is one.
fn fit(mut line: Vec<Vec2>, returns: &Hash, sure: impl Fn(Vec2, Vec2) -> f32) -> [Vec<Lip>; 2] {
    let looped = closed(&line);
    let clear: Vec<_> = line.iter().zip(normals(&line, looped)).map(|(&p, out)| ([sure(p, out)], 1.)).collect();
    let clear = along(&clear, looped, 5, 0.);
    // Twice: the first fit can turn the line a little.
    for _ in 0..2 {
        let normal = normals(&line, looped);
        let shifts: Vec<_> = line.iter().zip(&normal).map(|(&p, &out)| {
            let mut row = Spread::over(-ASIDE, ASIDE);
            returns.near(p, 1., |r| {
                let d = r.at - p;
                let (across, along) = (d.dot(out), d.perp_dot(out).abs());
                if along < 0.6 && across.abs() < ASIDE { row.add(across, r.weight * (-(across / BLUR).powi(2)).exp()); }
            });
            // The front row, not what stands behind it.
            ([row.quantile(0.4)], row.weight.min(1.))
        }).collect();
        for ((p, out), ([shift], _)) in line.iter_mut().zip(&normal).zip(along(&shifts, looped, 8, 1.)) { *p += *out * shift; }
        blend(&mut line, 1);
    }
    let normal = normals(&line, looped);
    let centre = SIZE as f32 * CELL * 0.5;
    let kerb = rise(&line, &normal, looped, returns);
    let lip: Vec<_> = kerb.iter().zip(&line).zip(&clear)
        .map(|((k, p), ([sure], _))| {
            let clear = step(*sure, 0.1, 0.4);
            Lip { at: p - centre, height: k.height * clear, kerb: k.kerb * clear, sure: *sure }
        }).collect();

    let back: Vec<_> = line.iter().zip(&normal).map(|(&p, &out)| {
        let mut row = Spread::over(0.4, BACK);
        returns.near(p + out * 0.5 * (0.4 + BACK), 1.2, |r| {
            let d = r.at - p;
            if d.perp_dot(out).abs() < 0.6 && (0.4..BACK).contains(&d.dot(out)) && r.height > HIGH { row.add(d.dot(out), r.weight); }
        });
        ([row.quantile(0.25)], row.weight.min(1.))
    }).collect();
    let mean = along(&back, looped, 8, 0.);
    // Scattered plants lie at any distance, a wall keeps its own.
    let spread: Vec<_> = back.iter().zip(&mean).map(|(b, m)| ([(b.0[0] - m.0[0]).abs()], b.1)).collect();
    let spread = along(&spread, looped, 8, 0.);
    let line: Vec<_> = line.iter().zip(&normal).zip(&mean).map(|((p, out), ([d], _))| *p + *out * *d).collect();
    let face = rise(&line, &normals(&line, looped), looped, returns).into_iter().enumerate().map(|(i, Rise { height: h, count, .. })| {
        // A fence of posts returns less than the kerb in front of it.
        let there = step(count / kerb[i].count.max(0.1), 0.35, 0.7) * step(h, HIGH, HIGH + 0.2) * (1. - step(lip[i].height, 0.3, 0.5)) * (1. - step(spread[i].0[0], 0.25, 0.5)) * step(lip[i].sure, 0.1, 0.4);
        Lip { at: line[i] - centre, height: h * there, kerb: 0., sure: lip[i].sure }
    }).collect();
    [lip, face]
}

pub fn outline(evidence: &Evidence) -> Outline {
    let share: Vec<f32> = evidence.cells.iter().map(|[w, v]| if *w < KNOWN { f32::NAN } else { v / w }).collect();
    let returns = Hash::new(&evidence.returns);
    let trust = |w: f32| ((w - KNOWN) / (SURE - KNOWN)).clamp(0., 1.);
    let at = |p: Vec2| {
        let c = (p / CELL - 0.5).clamp(Vec2::ZERO, Vec2::splat(SIZE as f32 - 1.001));
        let (i, t) = (c.y as usize * SIZE + c.x as usize, c.fract());
        let mix = |a: f32, b: f32, t: f32| a + (b - a) * t;
        (i, mix(mix(share[i], share[i + 1], t.x), mix(share[i + SIZE], share[i + SIZE + 1], t.x), t.y))
    };
    let sure = |p: Vec2, out: Vec2| {
        // A gentle rise from road to land says there is no clear edge.
        let rise = at(p + out).1 - at(p - out).1;
        if rise.is_nan() { 0. } else { trust(evidence.cells[at(p).0][0]) * ((rise - 0.15) / 0.3).clamp(0., 1.) }
    };
    let (mut lines, mut faces) = (vec![], vec![]);
    for line in trace(&share).iter().map(|l| even(l)).filter(|l| l.len() > 2) {
        let [lip, face] = fit(line, &returns, sure);
        lines.push(lip);
        // Its stretches that stand. The rest of the line means nothing.
        faces.extend(face.chunk_by(|a, b| a.height > 0. && b.height > 0.).filter(|f| f.len() > 2).map(<[Lip]>::to_vec));
    }
    let known = evidence.cells.iter().zip(&share).map(|([w, _], s)| {
        if s.is_nan() { return 0; }
        (127. * trust(*w) * if *s > LEVEL { 1. } else { -1. }) as i8
    }).collect();
    Outline { lines, faces, known }
}
