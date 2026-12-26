//! The edge of the road as lines, from summed evidence (`memory`). The
//! boundary of the drivable area gives their course and their side. It can't
//! cross itself, and it closes around an island by construction. The edge
//! returns then move it onto the lip and give its height.
use super::memory::{Evidence, Kind, Parked, Return, CELL, SIZE};
use glam::Vec2;

/// Non-drivable share at the edge. The channel is soft over a metre: this
/// level lies along the front row of the returns.
const LEVEL: f32 = 0.29;
/// Total weight below which a cell is unknown, and above which it's sure.
const KNOWN: f32 = 0.015;
const SURE: f32 = 0.15;
/// Distance between points, metres.
pub const STEP: f32 = 0.5;
/// Shorter outlines are noise or a post.
const SHORTEST: f32 = 5.;
/// Returns this far to either side of the boundary can belong to its lip.
/// The nearest count most, or a second row behind makes the line jump.
const ASIDE: f32 = 0.9;
const BLUR: f32 = 0.35;
/// A face runs on for at least this long, metres, and so does a kerb.
pub const FACE: f32 = 4.;
const KERB: f32 = 8.;
/// A wall stands where the first of its tall returns are, this far from the
/// boundary towards the land. The soft channel cuts corners by a metre.
const FRONT: [f32; 2] = [-1.2, 0.4];
/// What a wall's bends cost against the distance to its returns.
const STIFF: f64 = 10.;
/// A wall shorter than this in the end is drawn as no wall at all.
const WALL: f32 = 6.;
/// A kerbed island is at least this large, square metres, and this wide.
const ISLAND: [f32; 2] = [2.5, 0.9];
/// Up to this size it is a refuge: paved, with a kerb all around.
const REFUGE: f32 = 30.;
/// One set back from the edge must be this high, and is at most this far.
/// Lower things on a verge are mostly plants and posts.
const HIGH: f32 = 1.;
const BACK: f32 = 2.6;
/// Abutments stand up to this far behind the edge. So do house fronts, hedges
/// and trees, so it takes the map to tell.
const FAR: [f32; 2] = [1., 5.5];
/// Returns off the kerb and the ground behind it are lower than this.
const LOW: f32 = 0.3;
/// Returns stop at this height: whatever is taller reads the same.
pub const CEILING: f32 = 1.5;
/// Where most of a face reaches the ceiling, only a lower bound is known.
/// Walls, hedges and buildings beside a road are mostly two to three metres,
/// so draw half as much again. That is a rule of thumb, not a measurement.
const TALLER: f32 = 0.75;

/// Only a clipped solid wall can retain a terrace. Open fencing and
/// unmapped faces are capped at CEILING. The hillside mask stores metres
/// in 127ths, so leave half a cell at the join.
pub fn retention(height: f32) -> f32 {
    step(height, CEILING + 0.005, CEILING + TALLER * 0.5)
}

/// Guard rails end below this height. Low walls do too.
pub const RAIL: f32 = 1.2;
/// Beams stand at much the same height everywhere and return little from
/// below. A face with this share of its returns there is a guard rail: in
/// photos of 33 rails and 24 low walls, banks and beds, 10 rails and no other.
const BEAM: std::ops::Range<f32> = 0.5..0.85;
const RAILS: f32 = 0.7;
/// Some have more to them. But walls this low stop at every gate and drive,
/// so one that runs on for `LONG` metres is a rail: 20 of 23 in photos.
const LONG: f32 = 30.;
const HEIGHTS: std::ops::Range<f32> = 0.6..0.93;
/// So does what grows on a strip of land this wide between two roads. A wall
/// there is higher or the strip thinner. Behind a garden wall it is wider.
const SHRUB: f32 = 1.1;
const STRIP: [f32; 2] = [1.5, 4.2];

/// Walls return next to nothing off a building site's things. A face with
/// this share of them is one's fence.
const LOOSE: f32 = 0.09;
/// A wall behind a kerb still has this share of returns of its own.
const OWN: f32 = 0.3;

/// What a raised face can be, by its returns, its height and what is behind
/// it. The map has the last word (`render`).
#[cfg_attr(any(target_arch = "wasm32", test), derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Face {
    /// Stands there, but whether as a wall, a fence or a hedge is unknown.
    #[default]
    Wall,
    /// A wall all the way up. Only the map can tell.
    Solid,
    /// Low enough for a guard rail.
    Low,
    /// A guard rail.
    Rail,
    /// Low on a strip between two roads, or tall well back from the edge.
    Planting,
    /// See-through: a building site's, or mapped.
    Fence,
    /// Little but the road's own edge: a guard rail or, in town, nothing.
    Edge,
}

/// A point of the outline, metres from the grid's centre (x east, y south).
#[cfg_attr(any(target_arch = "wasm32", test), derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lip {
    pub at: Vec2,
    /// Of the face above the road. 0 where no returns support one.
    pub height: f32,
    /// Whether this is a raised kerb, 0..1: neither flat ground nor the foot
    /// or the end of a wall.
    pub kerb: f32,
    /// How well the edge is known here, 0..1: seen clearly, and with returns.
    pub sure: f32,
    /// The part of its face's returns at the ceiling, 0..1, by the twelve
    /// metres to either side. A house goes on far above it, a garden wall
    /// ends near it.
    pub tall: f32,
    pub face: Face,
}

#[derive(Default)]
pub struct Outline {
    /// Land lies along each step's `perp()`, road on the other side. The
    /// last point of a closed one repeats the first.
    pub lines: Vec<Vec<Lip>>,
    /// High faces set back from the edge.
    pub faces: Vec<Vec<Lip>>,
    /// Tall ones set back farther. Most that are no houses are hedges, bushes
    /// and trees: 40 of 64 in photos, and 14 walls.
    pub far: Vec<Vec<Lip>>,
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
pub struct Hash {
    first: Vec<u32>,
    sorted: Vec<Return>,
}

impl Hash {
    const PER_METRE: f32 = 2.;
    const N: usize = (SIZE as f32 * CELL * Self::PER_METRE) as usize;

    pub fn new(returns: &[Return]) -> Self {
        let key = |r: &Return| {
            let p = r.at * Self::PER_METRE;
            (p.min_element() >= 0. && p.max_element() < Self::N as f32).then(|| p.y as usize * Self::N + p.x as usize)
        };
        let mut first = vec![0; Self::N * Self::N + 1];
        for k in returns.iter().filter_map(key) { first[k + 1] += 1; }
        for i in 1..first.len() { first[i] += first[i - 1]; }
        let mut slot = first.clone();
        let mut sorted = vec![Return { at: Vec2::ZERO, height: 0., weight: 0., kind: Kind::Solid }; first[first.len() - 1] as usize];
        for r in returns {
            let Some(k) = key(r) else { continue };
            sorted[slot[k] as usize] = *r;
            slot[k] += 1;
        }
        Self { first, sorted }
    }

    /// Visits at least those within `reach` of `p` either way.
    pub fn near(&self, p: Vec2, reach: f32, mut visit: impl FnMut(&Return)) {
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

/// For a closed line copy through the seam once, including the repeated
/// endpoint. On an open line clip the kernel at each end. Either way the
/// inner filters read a contiguous slice, even on a very short island.
fn neighbourhoods<T: Copy>(values: &[T], looped: bool, reach: usize, mut visit: impl FnMut(usize, usize, &[T])) {
    let n = values.len();
    if looped {
        let padded: Vec<_> = (0..n + 2 * reach)
            .map(|i| values[beside(n, true, i, -(reach as isize))]).collect();
        for (i, window) in padded.windows(2 * reach + 1).enumerate() {
            visit(i, 0, window);
        }
    } else {
        for i in 0..n {
            visit(i, reach.saturating_sub(i), &values[i.saturating_sub(reach)..(i + reach + 1).min(n)]);
        }
    }
}

/// Average along the line of `values` with their weights, `reach` points to
/// either side. `rest` is the weight of 0 at every point.
fn along<const N: usize>(values: &[([f32; N], f32)], looped: bool, reach: usize, rest: f32) -> Vec<([f32; N], f32)> {
    let weights: Vec<_> = (0..=2 * reach).map(|i| 1. - (i.abs_diff(reach) as f32 / (reach + 1) as f32).powi(2)).collect();
    let mut out = Vec::with_capacity(values.len());
    neighbourhoods(values, looped, reach, |_, start, window| {
        let (mut sum, mut weight, mut kernel) = ([0.; N], 0., 0.);
        for (&(v, w), &k) in window.iter().zip(&weights[start..]) {
            for (s, v) in sum.iter_mut().zip(v) { *s += k * w * v; }
            weight += k * w;
            kernel += k;
        }
        out.push((sum.map(|s| s / (weight + rest * kernel).max(1e-6)), weight / kernel));
    });
    out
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

fn extrema(input: &[f32], output: &mut [f32], looped: bool, length: f32, pick: impl Fn(f32, f32) -> f32) {
    let reach = (length / STEP * 0.5) as usize;
    neighbourhoods(input, looped, reach, |i, _, window| {
        output[i] = window.iter().copied().fold(input[i], &pick);
    });
}

/// Min then max removes short peaks. Max then min fills short dips.
/// Keep both operators inline in the inner loop, including in Wasm.
fn sustained(values: &mut [f32], looped: bool, length: f32, first: impl Fn(f32, f32) -> f32, second: impl Fn(f32, f32) -> f32) {
    let mut scratch = vec![0.; values.len()];
    extrema(values, &mut scratch, looped, length, first);
    extrema(&scratch, values, looped, length, second);
}

#[test]
fn filters_keep_the_same_weights_and_extrema_across_a_short_seam() {
    let raw = [4., 9., 6., 2., 4.];
    let samples = raw.map(|x| ([x], 0.5));
    for looped in [false, true] {
        let smooth = along(&samples, looped, 8, 1.);
        let mut low = [0.; 5];
        extrema(&raw, &mut low, looped, KERB, f32::min);
        for i in 0..raw.len() {
            let (mut sum, mut weight, mut least) = (0., 0., raw[i]);
            for step in -8..=8 {
                if !looped && !(0..raw.len() as isize).contains(&(i as isize + step)) { continue; }
                let v = raw[beside(raw.len(), looped, i, step)];
                let k = 1. - (step as f32 / 9.).powi(2);
                sum += k * 0.5 * v;
                weight += k;
                least = least.min(v);
            }
            assert_eq!(smooth[i], ([sum / (weight * 0.5 + weight)], 0.5));
            assert_eq!(low[i], least);
        }
    }
}

/// Draws a kerb or a wall as built, in straight pieces and plain bends: least
/// total turning, by reweighted least squares. A bend costs what it turns
/// however wide it is, a wave costs every swing. `held` is how much each
/// point counts.
fn straighten(line: &mut [Vec2], looped: bool, held: &[f32]) {
    // A loop goes on past its ends.
    let over = if looped { 24 } else { 0 };
    let n = line.len() + 2 * over;
    if n < 3 { return; }
    let at = |i: usize| if looped { (i + (line.len() - 1) * over - over) % (line.len() - 1) } else { i };
    let mut wall: Vec<_> = (0..n).map(|i| line[at(i)].as_dvec2()).collect();
    let held: Vec<_> = (0..n).map(|i| f64::from(held[at(i)].clamp(0.02, 1.))).collect();
    let seen: Vec<_> = wall.iter().zip(&held).map(|(p, w)| p * *w).collect();
    for _ in 0..6 {
        // The normal equations have two diagonals to either side.
        let mut rows: Vec<_> = held.iter().map(|w| [*w, 0., 0.]).collect();
        for (i, w) in wall.windows(3).enumerate() {
            let bend = STIFF / ((w[0] - 2. * w[1] + w[2]).length() + 0.004);
            for (row, by) in rows[i..].iter_mut().zip([[1., -2., 1.], [4., -2., 0.], [1., 0., 0.]]) {
                for (to, by) in row.iter_mut().zip(by) { *to += bend * by; }
            }
        }
        let mut sum = seen.clone();
        for i in 0..n {
            let [d, a, b] = rows[i];
            if i + 1 < n {
                rows[i + 1][0] -= a * a / d;
                rows[i + 1][1] -= a * b / d;
                sum[i + 1] = sum[i + 1] - sum[i] * (a / d);
            }
            if i + 2 < n {
                rows[i + 2][0] -= b * b / d;
                sum[i + 2] = sum[i + 2] - sum[i] * (b / d);
            }
        }
        for i in (0..n).rev() {
            let [d, a, b] = rows[i];
            let after = |k: usize| wall.get(i + k).copied().unwrap_or_default();
            wall[i] = (sum[i] - after(1) * a - after(2) * b) / d;
        }
    }
    for (p, w) in line.iter_mut().zip(&wall[over..]) { *p = w.as_vec2(); }
    if looped { line[line.len() - 1] = line[0]; }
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
        let (mut count, mut full, mut low) = (0., 0., 0.);
        returns.near(p, 1., |r| {
            let d = r.at - p;
            let along = d.perp_dot(out).abs();
            if along < 0.9 && (-0.45..0.4).contains(&d.dot(out)) {
                // From 9 m on often only the foot of a wall returns, and a
                // sloping road tilts it.
                let close = r.weight.powi(8);
                heights.add(r.height, close);
                if r.height > CEILING - 0.02 { full += close; }
                if r.height < LOW { low += close; }
                if along < 0.45 { count += r.weight; }
            }
        });
        own.push(([], count));
        ([heights.quantile(0.5), full / heights.weight.max(1e-6), low / heights.weight.max(1e-6)], heights.weight.min(0.5))
    }).collect();
    // What most of three metres either way agree on. One pillar in a kerb
    // must not pull up its neighbours.
    let mut middle = Vec::with_capacity(n);
    neighbourhoods(&faces, looped, 6, |_, _, samples| {
        let (mut height, mut full) = (Spread::over(-0.9, CEILING), Spread::over(0., 1.));
        for &([h, f, _], w) in samples {
            if w == 0. { continue; }
            height.add(h, w);
            full.add(f, w);
        }
        middle.push(([height.quantile(0.5), full.quantile(0.5)], 1.));
    });
    let heights = along(&middle, looped, 3, 0.);
    // It needs returns of its own, as many as along the rest of it. A
    // driveway has none.
    let (own, usual) = (along::<0>(&own, looped, 1, 0.), along::<0>(&own, looped, 8, 0.));
    // It ends where its own returns get low, not where the average does.
    let mut tall: Vec<_> = faces.iter().zip(&heights).map(|((own, _), (mean, _))| own[0] / mean[0].max(LOW)).collect();
    sustained(&mut tall, looped, 3., f32::max, f32::min);
    let mut out: Vec<_> = (0..n).map(|i| {
        let [height, full] = heights[i].0;
        let there = step(own[i].1, 0.3, 1.) * step(own[i].1 / usual[i].1.max(1e-6), 0.1, 0.4) * step(tall[i], 0.3, 0.7);
        if there < 0.5 { 0. } else { height.max(0.) + TALLER * step(full, 0.3, 0.6) * step(height, 1., 1.3) }
    }).collect();
    // A post, a sign or a bin is no wall.
    sustained(&mut out, looped, FACE, f32::min, f32::max);
    // A fence may show the kerb too. Require a clear majority of high
    // returns within five metres. One more post at the far end used to
    // change the verdict for the entire street. Give the bare kerb at
    // either end less say about the last supported metres.
    let local: Vec<_> = faces.iter().map(|&([h, _, fraction], weight)| {
        ([fraction], if h > LOW { weight } else { weight * 0.25 })
    }).collect();
    let low = along(&local, looped, 10, 0.);
    for (h, ([fraction], _)) in out.iter_mut().zip(low) { if fraction > 0.37 { *h = 0.; } }
    // Nor does it sink towards an end whose own returns are as high.
    let mut from = 0;
    for part in out.chunk_by_mut(|a, b| (*a > 0.) == (*b > 0.)) {
        let last = part.len() - 1;
        for i in (0..=last).filter(|_| last >= 6) {
            let inner = part[i.clamp(3, last - 3)];
            if faces[from + i].0[0] > 0.8 * inner.min(CEILING) { part[i] = part[i].max(inner); }
        }
        from += part.len();
    }
    // A kerb is continuous: judge it by what is known a few metres around,
    // whether or not a wall is about to grow out of it.
    let mut kerb: Vec<_> = heights.iter().zip(&usual).map(|((seen, _), (_, count))| {
        step(*count, 0.2, 0.5) * step(seen[0], 0.04, 0.09) * (1. - step(seen[0], 0.25, 0.45))
    }).collect();
    sustained(&mut kerb, looped, FACE, f32::max, f32::min);
    sustained(&mut kerb, looped, KERB, f32::min, f32::max);
    // The pavement behind it narrows away over a few metres.
    let kerb: Vec<_> = kerb.into_iter().map(|k| ([k], 1.)).collect();
    let kerb = along(&kerb, looped, 5, 0.);
    out.into_iter().zip(kerb).zip(&usual).map(|((height, ([kerb], _)), (_, count))| Rise { height, kerb, count: *count }).collect()
}

/// Square metres of land inside a loop, negative for a gap in the land.
fn island(line: &[Vec2]) -> Option<f32> {
    closed(line).then(|| 0.5 * line.windows(2).map(|w| (w[0] - line[0]).perp_dot(w[1] - line[0])).sum::<f32>())
}

/// Whether a loop is too small or thin to be an island, or a gap in one.
fn speck(line: &[Vec2]) -> bool {
    let around: f32 = line.windows(2).map(|w| w[0].distance(w[1])).sum();
    island(line).is_some_and(|area| area.abs() < ISLAND[0] || 4. * area.abs() < ISLAND[1] * around)
}

/// A line moved onto its lip: the points, metres from the corner, the way to
/// the land, and what rises there.
struct Front {
    line: Vec<Vec2>,
    normal: Vec<Vec2>,
    rise: Vec<Rise>,
    lip: Vec<Lip>,
}

// A short recess in the drivable raster can put the height search
// behind a wall. Only straighten a one-sided bow when tall returns
// follow the entire proposed line, including its middle.
fn align_wall(line: &mut [Vec2], returns: &Hash) {
    const HALF: usize = 12;
    for i in HALF..line.len().saturating_sub(HALF) {
        let run = &mut line[i - HALF..=i + HALF];
        let (a, b) = (run[0], run[2 * HALF]);
        let chord = b - a;
        let span = chord.length();
        if span < 9. { continue; }
        let out = chord.perp() / span;
        let depth = (run[HALF] - a).dot(out);
        if !(0.5..2.4).contains(&depth)
            || run.iter().any(|p| !(-0.16..=depth + 0.08).contains(&(*p - a).dot(out)))
            || run.windows(2).any(|p| (p[1] - p[0]).dot(chord) < 0.) { continue; }
        let at = |j: usize| a.lerp(b, j as f32 / (2 * HALF) as f32);
        if !supports_wall(returns, (0..run.len()).map(at), false) { continue; }
        for (j, p) in run.iter_mut().enumerate() { *p = at(j); }
    }
}

// Sample every half metre. Even when bridging behind a parked car,
// four consecutive low or unsupported samples veto the whole span.
fn supports_wall(returns: &Hash, points: impl ExactSizeIterator<Item = Vec2>, allow_gaps: bool) -> bool {
    let n = points.len();
    let (mut seen, mut missing) = (0, 0);
    for p in points {
        let (mut high, mut low) = (0., 0.);
        returns.near(p, 0.8, |r| {
            if r.at.distance_squared(p) >= 0.64 { return; }
            if r.height > HIGH { high += r.weight; }
            if r.height < LOW { low += r.weight; }
        });
        if !allow_gaps && high <= 0.4 { return false; }
        if high > 0.4 && high > 2. * low {
            seen += 1;
            missing = 0;
        } else {
            missing += 1;
            if missing as f32 * STEP >= 2. { return false; }
        }
    }
    seen * 3 >= n * 2
}

#[test]
fn the_raster_can_recede_behind_a_wall_but_a_driveway_stays_open() {
    let recess: Vec<_> = (-12..=12).map(|i| {
        let x = i as f32 * STEP;
        Vec2::new(18. + x, 20. + (1.9 - 0.5 * x.abs()).max(0.))
    }).collect();
    let fit = |gap, low| {
        let mut line = recess.clone();
        let hits: Vec<_> = line.iter().filter_map(|p| {
            let height = if (p.x - 18.).abs() < gap { low? } else { 1.4 };
            Some(Return { at: Vec2::new(p.x, 20.), height, kind: Kind::Solid, weight: 1. })
        }).collect();
        align_wall(&mut line, &Hash::new(&hits));
        line
    };
    assert!(fit(0., None).iter().all(|p| (p.y - 20.).abs() < 1e-5));
    assert_eq!(fit(1.25, None), recess);
    assert_eq!(fit(1.25, Some(0.1)), recess);
}

/// Moves a line onto the lip its returns show.
fn front(mut line: Vec<Vec2>, returns: &Hash, sure: impl Fn(Vec2, Vec2) -> f32) -> Front {
    let looped = closed(&line);
    let clear: Vec<_> = line.iter().zip(normals(&line, looped)).map(|(&p, out)| ([sure(p, out)], 1.)).collect();
    let clear = along(&clear, looped, 5, 0.);
    let mut held = vec![];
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
        held.clear();
        for ((p, out), ([shift], count)) in line.iter_mut().zip(&normal).zip(along(&shifts, looped, 8, 1.)) {
            *p += *out * shift;
            held.push(step(count, 0.15, 0.5));
        }
        blend(&mut line, 1);
    }
    straighten(&mut line, looped, &held);
    align_wall(&mut line, returns);
    // Without returns the drivable area is a guess, however crisp. The map's
    // edge is better, and the way over to it takes a few metres.
    let clear: Vec<_> = clear.iter().zip(&held).map(|((c, _), h)| ([step(c[0] * h, 0.1, 0.4)], 1.)).collect();
    let clear = along(&clear, looped, 8, 0.);
    let normal = normals(&line, looped);
    let centre = SIZE as f32 * CELL * 0.5;
    let kerb = rise(&line, &normal, looped, returns);
    let mut from = 0;
    for run in kerb.chunk_by(|a, b| (a.height > LOW) == (b.height > LOW)) {
        let wall = from..from + run.len();
        from = wall.end;
        if run[0].height <= LOW { continue; }
        let held: Vec<_> = line[wall.clone()].iter_mut().zip(&normal[wall.clone()]).zip(run).map(|((p, out), rise)| {
            let mut row = Spread::over(FRONT[0], FRONT[1]);
            returns.near(*p, 1.4, |r| {
                let d = r.at - *p;
                let (across, along) = (d.dot(*out), d.perp_dot(*out).abs());
                if along < 0.6 && (FRONT[0]..FRONT[1]).contains(&across) && r.height > 0.5 * rise.height.min(CEILING) { row.add(across, r.weight); }
            });
            *p += *out * row.quantile(0.2);
            row.weight
        }).collect();
        straighten(&mut line[wall], false, &held);
    }
    let refuge = island(&line).is_some_and(|area| (0. ..REFUGE).contains(&area));
    let lip: Vec<_> = kerb.iter().zip(&line).zip(&clear)
        .map(|((k, p), &([sure], _))| Lip { at: p - centre, height: if sure < 0.5 { 0. } else { k.height }, kerb: if refuge { 1. } else { k.kerb } * sure, sure, ..Default::default() })
        .collect();
    Front { line, normal, rise: kerb, lip }
}

/// Moves a boundary onto the lip its returns show. Second, a high face that
/// stands back from it across a pavement or a parking bay, if there is one.
/// Third, what is high farther behind.
fn fit(line: Vec<Vec2>, returns: &Hash, sure: impl Fn(Vec2, Vec2) -> f32) -> [Vec<Lip>; 3] {
    let looped = closed(&line);
    let Front { line, normal, rise: kerb, lip } = front(line, returns, sure);
    let face = set_back(&line, |i| {
        let (p, out) = (line[i], normal[i]);
        let mut row = Spread::over(0.4, BACK);
        returns.near(p + out * 0.5 * (0.4 + BACK), 0.5 * (BACK - 0.4) + 0.1, |r| {
            let d = r.at - p;
            if d.perp_dot(out).abs() < 0.6 && (0.4..BACK).contains(&d.dot(out)) && r.height > HIGH { row.add(d.dot(out), r.weight); }
        });
        // Few returns get past the front row.
        (row.quantile(0.25), row.weight.min(1.))
    }, &normal, [0.25, 0.5]);
    let face = face.map_or(vec![], |(line, even)| {
        rise(&line, &normals(&line, looped), looped, returns).into_iter().zip(even).enumerate().map(|(i, (Rise { height: h, count, .. }, even))| {
            // A fence of posts returns less than the kerb in front of it.
            let there = step(count / kerb[i].count.max(0.1), 0.35, 0.7) * step(h, HIGH, HIGH + 0.2) * (1. - step(lip[i].height, 0.3, 0.5)) * even * lip[i].sure;
            (line[i], if there < 0.25 { 0. } else { h })
        }).collect()
    });
    // Behind the front row returns are a height map a metre apart. What
    // stands there begins where most of the next metre is high.
    const HALF_STRIP: f32 = 0.8;
    // Search the box containing the rotated strip, with a millimetre
    // of slack for the unit normal. The exact test below is unchanged.
    let reach = Vec2::new(0.5 * (FAR[1] - FAR[0]), HALF_STRIP).length() + 0.001;
    let far: Vec<_> = line.iter().zip(&normal).map(|(&p, &out)| {
        const ROW: f32 = 0.5;
        let middle = 0.5 * (FAR[0] + FAR[1]);
        let mut rows = [[0.; 4]; ((FAR[1] - FAR[0]) / ROW) as usize];
        returns.near(p + out * middle, reach, |r| {
            let (d, aside) = ((r.at - p).dot(out), (r.at - p).perp_dot(out).abs());
            if aside > HALF_STRIP || !(FAR[0]..FAR[1]).contains(&d) { return; }
            let row = &mut rows[((d - FAR[0]) / ROW) as usize];
            row[0] += r.weight;
            if r.height > RAIL { for (sum, v) in row[1..].iter_mut().zip([1., d, r.height]) { *sum += r.weight * v; } }
        });
        let deep = rows.windows(2).map(|w| [0, 1, 2, 3].map(|k| w[0][k] + w[1][k])).find(|[all, high, ..]| *all > 0.8 && *high > 0.75 * all);
        deep.map_or((0., 0., 0.), |[_, high, d, h]| (d / high, h / high, 1.))
    }).collect();
    let far = set_back(&line, |i| (far[i].0, far[i].2), &normal, [0.5, 0.9]).map_or(vec![], |(line, even)| {
        let height: Vec<_> = far.iter().map(|&(_, h, there)| ([h, there], 1.)).collect();
        let height = along(&height, looped, 3, 0.);
        line.into_iter().zip(even).enumerate().map(|(i, (p, even))| {
            let [h, there] = height[i].0;
            let h = h / there.max(1e-6);
            let there = step(there, 0.3, 0.7) * (1. - step(lip[i].height, 0.3, 0.5)) * even * lip[i].sure;
            (p, if there < 0.5 { 0. } else { h + TALLER * step(h, CEILING - 0.15, CEILING - 0.05) })
        }).collect()
    });
    let centre = SIZE as f32 * CELL * 0.5;
    let lips = |face: Vec<(Vec2, f32)>| face.into_iter().zip(&lip).map(|((p, height), lip)| Lip { at: p - centre, height, sure: lip.sure, ..Default::default() }).collect();
    let (face, far) = (lips(face), lips(far));
    [lip, face, far]
}

/// The line `back` metres behind each point, by its weight there, and how
/// well it keeps that distance: scattered plants lie at any, up to the
/// second of `loose` from their mean. None where there is next to nothing.
fn set_back(line: &[Vec2], back: impl Fn(usize) -> (f32, f32), normal: &[Vec2], loose: [f32; 2]) -> Option<(Vec<Vec2>, Vec<f32>)> {
    let looped = closed(line);
    let back: Vec<_> = (0..line.len()).map(|i| { let (d, weight) = back(i); ([d], weight) }).collect();
    if back.iter().filter(|b| b.1 > 0.1).count() as f32 * STEP < WALL { return None; }
    let mean = along(&back, looped, 8, 0.);
    let spread: Vec<_> = back.iter().zip(&mean).map(|(b, m)| ([(b.0[0] - m.0[0]).abs()], b.1)).collect();
    let even = along(&spread, looped, 8, 0.).iter().map(|s| 1. - step(s.0[0], loose[0], loose[1])).collect();
    Some((line.iter().zip(normal).zip(&mean).map(|((p, out), ([d], _))| *p + *out * *d).collect(), even))
}

/// Closes the gaps in a wall and drops one that is too short.
fn mend(wall: &mut [Lip], parked: &[Parked], returns: &Hash) {
    bridge(wall, parked, returns);
    for run in wall.chunk_by_mut(|a, b| (a.height > LOW) == (b.height > LOW)) {
        if run[0].height > LOW && run.len() as f32 * STEP < WALL { run.iter_mut().for_each(|p| p.height = 0.); }
    }
}

/// The lip along a known edge of a road, with its land to the right and
/// points `STEP` apart, metres from the corner of the grid.
pub fn lip_along(edge: Vec<Vec2>, parked: &[Parked], returns: &Hash) -> Vec<Lip> {
    let mut lip = front(edge, returns, |_, _| 1.).lip;
    mend(&mut lip, parked, returns);
    lip
}

/// Closes gaps of up to `GAP` metres in a wall where returns still show it:
/// behind a parked vehicle, or where they are few. A driveway has none. It
/// has to run along the edge, not across the tip of an island.
fn bridge(line: &mut [Lip], parked: &[Parked], returns: &Hash) {
    const GAP: f32 = 16.;
    const NEAR: f32 = 3.;
    let centre = SIZE as f32 * CELL * 0.5;
    // The line bends towards a vehicle next to it.
    let bent = |p: &Lip| parked.iter().any(|b| b.distance(p.at + centre) < NEAR);
    let mut i = 1;
    while i < line.len() {
        if line[i].height > LOW || line[i - 1].height <= LOW { i += 1; continue; }
        let (mut from, first) = (i - 1, i);
        let Some(end) = line[i..].iter().position(|p| p.height > LOW).map(|n| i + n) else { return };
        i = end;
        if (end - first) as f32 * STEP > GAP { continue; }
        // From where the wall still stands at its height and place.
        let mut to = end;
        while from > 0 && first - from < 10 && line[from - 1].height > LOW && (bent(&line[from]) || line[from - 1].height > line[from].height) { from -= 1; }
        while to + 1 < line.len() && to - end < 10 && line[to + 1].height > LOW && (bent(&line[to]) || line[to + 1].height > line[to].height) { to += 1; }
        let (a, b) = (line[from], line[to]);
        let span = |k: usize| (k - from) as f32 / (to - from) as f32;
        if (first..end).any(|k| a.at.lerp(b.at, span(k)).distance(line[k].at) > 1.2) { continue; }
        // The same distant post can return for many scans. Count the
        // agreement at each half metre, including evidence *against* a
        // wall. A row of kerb returns in front of a few high ones is
        // common along a graded bank. Never seal a driveway inside a
        // longer run just because both ends are well observed.
        if !supports_wall(returns, (first..end).map(|k| a.at.lerp(b.at, span(k)) + centre), true) { continue; }
        for (k, p) in line.iter_mut().enumerate().take(to).skip(from + 1) {
            let mix = |a: f32, b: f32| a + (b - a) * span(k);
            *p = Lip { at: a.at.lerp(b.at, span(k)), height: mix(a.height, b.height), sure: mix(a.sure, b.sure), ..Default::default() };
        }
    }
}

/// Tells the faces along `line` apart, each by the twelve metres to either
/// side. `strip` is whether road follows the land beyond a point.
fn tell(line: &mut [Lip], returns: &Hash, strip: impl Fn(Vec2, Vec2) -> bool) {
    let points: Vec<_> = line.iter().map(|p| p.at).collect();
    let looped = closed(&points);
    let centre = SIZE as f32 * CELL * 0.5;
    let seen: Vec<_> = line.iter().zip(normals(&points, looped)).map(|(p, out)| {
        if p.height <= LOW { return ([0.; 7], 0.); }
        let (mut kinds, mut high, mut beam) = ([0.; 3], 0., 0.);
        returns.near(p.at + centre, 1.3, |r| {
            let d = r.at - p.at - centre;
            if r.height > LOW && d.perp_dot(out).abs() < 0.45 && (-0.6..1.2).contains(&d.dot(out)) {
                kinds[r.kind as usize] += r.weight;
                if r.height > CEILING - 0.02 { high += r.weight; }
                if BEAM.contains(&r.height) { beam += r.weight; }
            }
        });
        let [solid, edge, loose] = kinds;
        ([p.height, if strip(p.at, out) { 1. } else { 0. }, solid, edge, loose, high, beam], 1.)
    }).collect();
    for (p, ([height, strip, solid, edge, loose, high, beam], _)) in line.iter_mut().zip(along(&seen, looped, 24, 0.)) {
        let (low, face) = if strip > 0.5 { (SHRUB, Face::Planting) } else { (RAIL, Face::Low) };
        let all = solid + edge + loose;
        p.tall = high / all.max(1e-6);
        p.face = if p.height <= LOW { Face::Wall }
            else if loose > LOOSE * all { Face::Fence }
            else if beam > RAILS * all { Face::Rail }
            else if edge > (1. - OWN) * all { Face::Edge }
            else if height < low { face }
            else { Face::Wall };
    }
    // What carries a wall on is that wall, though lower.
    for run in line.chunk_by_mut(|a, b| (a.height > LOW) == (b.height > LOW)) {
        let walls = run.iter().filter(|p| p.face == Face::Wall).count();
        if walls * 3 >= run.len() {
            for p in run.iter_mut().filter(|p| matches!(p.face, Face::Low | Face::Planting)) { p.face = Face::Wall; }
        }
        // What is a rail for the most part is one all along.
        let railed = |p: &Lip| matches!(p.face, Face::Low | Face::Rail | Face::Edge);
        for part in run.chunk_by_mut(|a, b| railed(a) == railed(b)).filter(|p| railed(&p[0])) {
            let count = |face: Face| part.iter().filter(|p| p.face == face).count() * 2;
            let mut heights: Vec<_> = part.iter().map(|p| p.height).collect();
            let height = *heights.select_nth_unstable_by(part.len() / 2, f32::total_cmp).1;
            let long = part.len() as f32 * STEP >= LONG && HEIGHTS.contains(&height);
            if count(Face::Rail) > part.len() || long && count(Face::Edge) < part.len() { part.iter_mut().for_each(|p| p.face = Face::Rail); }
        }
        // A part between two of a site's fence, and shorter than they are, is
        // that fence too, however little of it returns as a site's.
        let mut parts = vec![];
        for part in run.chunk_by(|a, b| a.face == b.face) {
            let from = parts.last().map_or(0, |(_, r): &(Face, std::ops::Range<usize>)| r.end);
            parts.push((part[0].face, from..from + part.len()));
        }
        for w in parts.windows(3) {
            if w[0].0 == Face::Fence && w[2].0 == Face::Fence && w[1].1.len() < w[0].1.len() + w[2].1.len() {
                run[w[1].1.clone()].iter_mut().for_each(|p| p.face = Face::Fence);
            }
        }
    }
}

#[cfg(test)]
pub fn outline(evidence: &Evidence) -> Outline {
    let mut fitting = Fitting::new(evidence);
    fitting.step(evidence, usize::MAX);
    fitting.finish(evidence)
}

fn trust(weight: f32) -> f32 {
    ((weight - KNOWN) / (SURE - KNOWN)).clamp(0., 1.)
}

/// An outline in the making.
pub struct Fitting {
    /// Of each cell, how much is no road.
    share: Vec<f32>,
    returns: Hash,
    /// Lines yet to fit, the next one last.
    left: Vec<Vec<Vec2>>,
    pub(super) lines: Vec<Vec<Lip>>,
    /// High faces behind each line, and those farther back.
    back: [Vec<Vec<Lip>>; 2],
}

impl Fitting {
    pub fn new(evidence: &Evidence) -> Self {
        let share: Vec<f32> = evidence.cells.iter().map(|[w, v]| if *w < KNOWN { f32::NAN } else { v / w }).collect();
        let left = trace(&share).iter().rev().map(|l| even(l)).filter(|l| l.len() > 2).collect();
        Self { share, returns: Hash::new(&evidence.returns), left, lines: vec![], back: [vec![], vec![]] }
    }

    /// The share around `p` and the first of its cells.
    fn at(&self, p: Vec2) -> (usize, f32) {
        let c = (p / CELL - 0.5).clamp(Vec2::ZERO, Vec2::splat(SIZE as f32 - 1.001));
        let (i, t) = (c.y as usize * SIZE + c.x as usize, c.fract());
        let mix = |a: f32, b: f32, t: f32| a + (b - a) * t;
        let share = &self.share;
        (i, mix(mix(share[i], share[i + 1], t.x), mix(share[i + SIZE], share[i + SIZE + 1], t.x), t.y))
    }

    /// Fits lines until they come to `points`. True when none are left.
    pub fn step(&mut self, evidence: &Evidence, points: usize) -> bool {
        let mut done = 0;
        while let Some(line) = self.left.pop_if(|_| done < points) {
            done += line.len();
            self.line(evidence, line);
        }
        self.left.is_empty()
    }

    fn line(&mut self, evidence: &Evidence, line: Vec<Vec2>) {
        let sure = |p: Vec2, out: Vec2| {
            // A gentle rise from road to land says there is no clear edge.
            let rise = self.at(p + out).1 - self.at(p - out).1;
            if rise.is_nan() { 0. } else { trust(evidence.cells[self.at(p).0][0]) * ((rise - 0.15) / 0.3).clamp(0., 1.) }
        };
        let centre = SIZE as f32 * CELL * 0.5;
        let strip = |p: Vec2, out: Vec2| {
            let mut land = false;
            for d in (1..=(STRIP[1] / CELL) as usize).map(|k| k as f32 * CELL) {
                let share = self.at(p + centre + out * d).1;
                if share.is_nan() { return false; }
                if share <= LEVEL && land { return d >= STRIP[0]; }
                land |= share > LEVEL;
            }
            false
        };
        let returns = &self.returns;
        let speck = speck(&line);
        let [mut lip, mut face, mut behind] = fit(line, returns, |p, out| if speck { 0. } else { sure(p, out) });
        for wall in [&mut lip, &mut face, &mut behind] { mend(wall, &evidence.parked, returns); }
        tell(&mut lip, returns, strip);
        if !face.is_empty() { tell(&mut face, returns, strip); }
        if !behind.is_empty() { tell(&mut behind, returns, strip); }
        self.lines.push(lip);
        self.back[0].push(face);
        self.back[1].push(behind);
    }

    pub fn finish(self, evidence: &Evidence) -> Outline {
        let Self { share, lines, back: [back, far], .. } = self;
        settle(evidence, &share, lines, back, far)
    }
}

/// Puts the fitted lines and what stands behind them together.
fn settle(evidence: &Evidence, share: &[f32], lines: Vec<Vec<Lip>>, mut back: Vec<Vec<Lip>>, mut far: Vec<Vec<Lip>>) -> Outline {
    // Its stretches that stand. The rest of the line means nothing.
    let standing = |line: &[Lip]| -> Vec<Vec<Lip>> {
        let stands = |f: &&[Lip]| f.len() as f32 * STEP > WALL && f[0].height > 0.;
        line.chunk_by(|a, b| a.height > 0. && b.height > 0.).filter(stands).map(<[Lip]>::to_vec).collect()
    };
    // A wall between two roads is the edge of one and stands back from the
    // other, and the two ranges behind an edge overlap. Draw it once.
    let mut walls: Vec<Vec2> = lines.iter().flatten().filter(|p: &&Lip| p.height > 0.5).map(|p| p.at).collect();
    let mut once = |back: &mut [Vec<Lip>]| {
        let mut faces = vec![];
        for face in back {
            for p in face.iter_mut().filter(|p| p.height > 0.) {
                if walls.iter().any(|w| w.distance_squared(p.at) < 1.2 * 1.2) { p.height = 0.; }
            }
            faces.extend(standing(face));
        }
        walls.extend(faces.iter().flatten().map(|p| p.at));
        faces
    };
    let (faces, mut far) = (once(&mut back), once(&mut far));
    far.iter_mut().flatten().filter(|p| p.face != Face::Fence).for_each(|p| p.face = Face::Planting);
    let known = evidence.cells.iter().zip(share).map(|([w, _], s)| {
        if s.is_nan() { return 0; }
        (127. * trust(*w) * if *s > LEVEL { 1. } else { -1. }) as i8
    }).collect();
    Outline { lines, faces, far, known }
}
