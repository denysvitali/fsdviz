//! A clean outline around the lanes the car has seen. Coverage stamped
//! lane by lane is lumpy: blur it over about a lane, then read the
//! distance to the edge from the slope of the blur.
use crate::analysis::terrain::{COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use std::ops::Range;

/// Box radius in texels. Three passes make a bell of about 1.5 m.
const REACH: usize = 4;
const SIGMA: f64 = 1.49;
/// Texels (about 90 m²) below which a patch away from the car is noise.
const SPECK: usize = 800;
const SOLID: u8 = 120;

#[derive(Default)]
pub struct Outline {
    level: Vec<u16>,
    spare: Vec<u16>,
    runs: Vec<Run>,
    /// Blurred coverage to the encoded distance.
    distance: Vec<u8>,
}

/// Neighbouring covered texels of one row.
struct Run {
    from: usize,
    to: usize,
    /// An earlier run of the same patch, or this one, which then holds the
    /// patch's size.
    parent: usize,
    size: usize,
}

impl Outline {
    /// Eases the ends of `coverage` along `path` (tile metres), then writes
    /// the signed distance to channel `to` of every four bytes, as
    /// street_map.rs does: 255 is 4 m inside, 0 is 4 m outside.
    pub fn trace(&mut self, coverage: impl Iterator<Item = u8>, path: &[[f32; 2]], out: &mut [u8], to: usize) {
        self.level.clear();
        self.level.extend(coverage.map(|c| if c > SOLID { 65535 } else { 0 }));
        taper(&mut self.level, path);
        let columns = self.drop_specks();
        self.spare.resize(COUNT, 0);
        for _ in 0..3 {
            blur_rows(&self.level, &mut self.spare, &columns);
            blur_columns(&self.spare, &mut self.level, &columns);
        }
        if self.distance.is_empty() {
            self.distance = (0..=1024).map(|i| {
                let inside = SIGMA * quantile(f64::from(i) / 1024.);
                (127.5 + inside * (127.5 / 4.)).clamp(0., 255.).round() as u8
            }).collect();
        }
        for (pixel, &v) in out.chunks_exact_mut(4).zip(&self.level) {
            pixel[to] = self.distance[usize::from(v) / 64];
        }
    }

    /// Clears small patches the car is not on. Returns the columns the
    /// blur can reach from what is left.
    fn drop_specks(&mut self) -> Range<usize> {
        let runs = &mut self.runs;
        runs.clear();
        fn patch(runs: &mut [Run], mut i: usize) -> usize {
            while runs[i].parent != i {
                runs[i].parent = runs[runs[i].parent].parent;
                i = runs[i].parent;
            }
            i
        }
        let car = ROW as usize * WIDTH + COL as usize;
        let mut above = 0..0;
        for (j, row) in self.level.chunks_exact(WIDTH).enumerate() {
            let first = runs.len();
            let mut at = 0;
            let mut over = above.start;
            while let Some(from) = row[at..].iter().position(|&v| v != 0).map(|n| at + n) {
                let to = row[from..].iter().position(|&v| v == 0).map_or(WIDTH, |n| from + n);
                at = to;
                let (from, to, new) = (j * WIDTH + from, j * WIDTH + to, runs.len());
                let size = if (from..to).contains(&car) { SPECK } else { to - from };
                runs.push(Run { from, to, parent: new, size });
                // Runs of the row above, left to right. The last one that
                // touches can also touch the next run.
                while over < above.end && runs[over].to + WIDTH <= from { over += 1; }
                for k in over..above.end {
                    if runs[k].from + WIDTH >= to { break; }
                    let (a, b) = (patch(runs, k), patch(runs, new));
                    if a != b {
                        let (a, b) = (a.min(b), a.max(b));
                        runs[b].parent = a;
                        runs[a].size += runs[b].size;
                    }
                }
            }
            above = first..runs.len();
        }
        let (mut lo, mut hi) = (WIDTH, 0);
        for i in 0..runs.len() {
            let root = patch(runs, i);
            let Run { from, to, .. } = runs[i];
            if runs[root].size < SPECK {
                self.level[from..to].fill(0);
            } else {
                lo = lo.min(from % WIDTH);
                hi = hi.max((to - 1) % WIDTH + 1);
            }
        }
        if lo < hi { lo.saturating_sub(3 * REACH)..(hi + 3 * REACH).min(WIDTH) } else { 0..0 }
    }
}

/// Metre stations along a path and their unit normal to the right.
fn stations(path: &[[f32; 2]]) -> impl Iterator<Item = ([f32; 2], [f32; 2])> + '_ {
    path.windows(2).flat_map(|w| {
        let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
        let long = d[0].hypot(d[1]).max(1e-3);
        // Rounded: short pieces must not all vanish.
        let n = long.min(400.).round().max(1.) as usize;
        (0..n).map(move |i| {
            let t = i as f32 / n as f32;
            ([w[0][0] + d[0] * t, w[0][1] + d[1] * t], [-d[1] / long, d[0] / long])
        })
    })
}

/// Stations over which a side street's mouth does not count as width.
const MOUTH: usize = 7;
/// Metres along the road for each metre of width gained or lost.
const EASE: f32 = 6.;

/// Lanes beside the driven one end bluntly where the view of them did.
/// Paves a wedge past such ends, narrowing towards the path.
fn taper(level: &mut [u16], path: &[[f32; 2]]) {
    let index = |x: f32, z: f32| {
        let (u, v) = (COL as f32 + SCALE as f32 * x + 0.5, ROW as f32 + SCALE as f32 * z + 0.5);
        ((0. ..WIDTH as f32).contains(&u) && (0. ..HEIGHT as f32).contains(&v)).then(|| v as usize * WIDTH + u as usize)
    };
    let along: Vec<_> = stations(path).filter(|(p, _)| index(p[0], p[1]).is_some()).take(400).collect();
    for sign in [-1f32, 1.] {
        let at = |(p, n): &([f32; 2], [f32; 2]), w: f32| index(p[0] + n[0] * sign * w, p[1] + n[1] * sign * w);
        let seen: Vec<f32> = along.iter().map(|s| {
            (0..32).map(|k| k as f32 * 0.5).take_while(|&w| at(s, w).is_some_and(|i| level[i] != 0)).last().unwrap_or(0.)
        }).collect();
        let near = |v: &[f32], i: usize, pick: fn(f32, f32) -> f32| {
            v[i.saturating_sub(MOUTH)..(i + MOUTH + 1).min(v.len())].iter().copied().reduce(pick).unwrap_or(0.)
        };
        let least: Vec<f32> = (0..seen.len()).map(|i| near(&seen, i, f32::min)).collect();
        let mut width: Vec<f32> = (0..seen.len()).map(|i| near(&least, i, f32::max)).collect();
        for i in 1..width.len() {
            width[i] = width[i].max(width[i - 1] - 1. / EASE);
        }
        for i in (1..width.len()).rev() {
            width[i - 1] = width[i - 1].max(width[i] - 1. / EASE);
        }
        for (i, s) in along.iter().enumerate().filter(|&(i, _)| width[i] > seen[i]) {
            // Two rows per texel leave no gaps on the outside of a bend.
            for step in 0..6 {
                let shift = step as f32 / 6.;
                let p = [s.0[0] + s.1[1] * shift, s.0[1] - s.1[0] * shift];
                for k in 0..=(width[i] * 4.) as usize {
                    if let Some(t) = at(&(p, s.1), k as f32 * 0.25) { level[t] = 65535; }
                }
            }
        }
    }
}

/// What a recording laid around the car: a tile of distances and its
/// placement, and the vehicles that stand beside the road. It holds still.
#[derive(Clone, Copy)]
pub struct Laid<'a> {
    pub tile: &'a [u8],
    pub placement: [f32; 4],
    pub stood: &'a [Hull],
}

/// Middle, axis, and half the length and width in the tile's metres.
pub type Hull = [f32; 6];

impl Laid<'_> {
    /// Whether something `gap` wide at a scene point reaches the road, or
    /// what lies beside it.
    pub fn takes(&self, p: [f32; 2], gap: f32) -> bool {
        beyond(self.tile, self.placement, p).is_some_and(|d| d < gap) || self.beside(p, gap)
    }

    /// The same for a forecourt or a vehicle beside the road.
    pub fn beside(&self, [x, z]: [f32; 2], gap: f32) -> bool {
        let [c, s, dx, dz] = self.placement;
        let (u, v) = (x * c + z * s + dx, z * c - x * s + dz);
        past(self.tile, self.placement, [x, z], 3).is_some_and(|d| d < gap) || self.stood.iter().any(|&[a, b, ax, az, long, wide]| {
            let (p, q) = (u - a, v - b);
            (p * ax + q * az).abs() < long + gap && (p * az - q * ax).abs() < wide + gap
        })
    }
}

/// Metres past the outline of the driven and painted road at a scene point,
/// None off the tile.
pub fn beyond(distances: &[u8], placement: [f32; 4], p: [f32; 2]) -> Option<f32> {
    past(distances, placement, p, 1)
}

fn past(distances: &[u8], [c, s, dx, dz]: [f32; 4], [x, z]: [f32; 2], channel: usize) -> Option<f32> {
    let u = COL as f32 + SCALE as f32 * (x * c + z * s + dx) + 0.5;
    let v = ROW as f32 + SCALE as f32 * (z * c - x * s + dz) + 0.5;
    let inside = (0. ..WIDTH as f32).contains(&u) && (0. ..HEIGHT as f32).contains(&v);
    inside.then(|| 4. - f32::from(distances[(v as usize * WIDTH + u as usize) * 4 + channel]) * 8. / 255.)
}

/// Where the outline runs out along `path` (scene x, z, away from the car,
/// ahead or behind): half widths left and right of its direction and metres
/// from the car. The map tapers from there instead of stepping.
pub fn handover(distances: &[u8], placement: [f32; 4], path: &[[f32; 2]]) -> Option<[f32; 3]> {
    let [c, s, dx, dz] = placement;
    let texel = |[x, z]: [f32; 2]| [COL as f32 + SCALE as f32 * (x * c + z * s + dx), ROW as f32 + SCALE as f32 * (z * c - x * s + dz)];
    let paved = |p: [f32; 2]| {
        let [u, v] = texel(p);
        let inside = (0. ..WIDTH as f32).contains(&u) && (0. ..HEIGHT as f32).contains(&v);
        inside && distances[(v as usize * WIDTH + u as usize) * 4] > 127
    };
    // Metre by metre up to where the shader starts fading the tile.
    // Rows left before the tile's border on the way there.
    let ahead = path.last()?[1] < path.first()?[1];
    let left = |p: [f32; 2]| if ahead { texel(p)[1] } else { HEIGHT as f32 - 1. - texel(p)[1] };
    let stations: Vec<_> = stations(path).take_while(|&(p, _)| left(p) > 22.).collect();
    let &(end, _) = stations.last().filter(|&&(p, _)| left(p) < 32.)?;
    // The median of the last 13 m: one ragged lane end must not count.
    let tail = &stations[stations.len().saturating_sub(13)..];
    let side = |sign: f32| {
        let mut widths: Vec<f32> = tail.iter().map(|&(p, n)| {
            (0..44).map(|k| k as f32 * 0.5).take_while(|w| paved([p[0] + n[0] * sign * w, p[1] + n[1] * sign * w])).last().unwrap_or(0.)
        }).collect();
        widths.sort_by(f32::total_cmp);
        widths[widths.len() / 2]
    };
    let [left, right] = [side(-1.), side(1.)];
    (left + right > 3.).then_some([left, right, end[1].abs()])
}

const SIDE: u32 = (2 * REACH + 1) as u32;

/// Running mean along every row, zero past its ends. Only `columns` hold
/// or receive anything.
fn blur_rows(from: &[u16], to: &mut [u16], columns: &Range<usize>) {
    for (from, to) in from.chunks_exact(WIDTH).zip(to.chunks_exact_mut(WIDTH)) {
        let (from, to) = (&from[columns.clone()], &mut to[columns.clone()]);
        let mut sum: u32 = from.iter().take(REACH).map(|&v| u32::from(v)).sum();
        let ahead = from.iter().skip(REACH).chain(std::iter::repeat(&0));
        let behind = std::iter::repeat_n(&0, REACH + 1).chain(from);
        for ((to, &new), &old) in to.iter_mut().zip(ahead).zip(behind) {
            sum = sum + u32::from(new) - u32::from(old);
            *to = (sum / SIDE) as u16;
        }
    }
}

/// The same along every column, a whole row at a time.
fn blur_columns(from: &[u16], to: &mut [u16], columns: &Range<usize>) {
    let row = |j: usize| &from[j * WIDTH..][columns.clone()];
    let mut sums = [0u32; WIDTH];
    let sums = &mut sums[..columns.len()];
    for j in 0..REACH {
        sums.iter_mut().zip(row(j)).for_each(|(s, &v)| *s += u32::from(v));
    }
    for (j, to) in to.chunks_exact_mut(WIDTH).enumerate() {
        if j + REACH < HEIGHT {
            sums.iter_mut().zip(row(j + REACH)).for_each(|(s, &v)| *s += u32::from(v));
        }
        if j > REACH {
            sums.iter_mut().zip(row(j - REACH - 1)).for_each(|(s, &v)| *s -= u32::from(v));
        }
        for (to, &sum) in to[columns.clone()].iter_mut().zip(&*sums) {
            *to = (sum / SIDE) as u16;
        }
    }
}

/// Inverse of the normal distribution, within 0.005 (Shore 1982 style
/// rational fit; Abramowitz and Stegun 26.2.23).
pub fn quantile(p: f64) -> f64 {
    let tail = p.min(1. - p).max(1e-4);
    let t = (-2. * tail.ln()).sqrt();
    let z = t - (2.515517 + t * (0.802853 + t * 0.010328)) / (1. + t * (1.432788 + t * (0.189269 + t * 0.001308)));
    if p < 0.5 { -z } else { z }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::SCALE;

    /// Traces the area where `on(x, z)`, in metres about the car.
    fn trace(on: impl Fn(f64, f64) -> bool) -> impl Fn(f64, f64) -> f64 {
        let mut coverage = vec![0; COUNT * 4];
        for (i, c) in coverage.chunks_exact_mut(4).enumerate() {
            c[0] = if on(((i % WIDTH) as f64 - COL) / SCALE, ((i / WIDTH) as f64 - ROW) / SCALE) { 240 } else { 0 };
        }
        let mut out = coverage.clone();
        Outline::default().trace(coverage.chunks_exact(4).map(|c| c[0]), &[], &mut out, 0);
        move |x, z| {
            let i = (ROW + z * SCALE).round() as usize * WIDTH + (COL + x * SCALE).round() as usize;
            4. - f64::from(out[i * 4]) * 8. / 255.
        }
    }

    #[test]
    fn straight_edges_keep_their_place_and_scale() {
        let d = trace(|x, _| x.abs() < 6.);
        for x in [4., 5., 6., 7., 8.] {
            assert!((d(x, -40.) - (x - 6.)).abs() < 0.3, "{x} {}", d(x, -40.));
        }
    }

    #[test]
    fn a_lane_that_ends_beside_the_path_narrows_gradually() {
        // Seven metres of extra road on the right up to 40 m ahead, and
        // the mouth of a side street on the left.
        let on = |x: f64, z: f64| x.abs() < 2.5 || (0. ..9.5).contains(&x) && z > -40. || (-30. ..0.).contains(&x) && (z + 60.).abs() < 3.;
        let mut level: Vec<u16> = (0..COUNT).map(|i| {
            let (x, z) = (((i % WIDTH) as f64 - COL) / SCALE, ((i / WIDTH) as f64 - ROW) / SCALE);
            if on(x, z) { 65535 } else { 0 }
        }).collect();
        taper(&mut level, &[[0., 15.], [0., -100.]]);
        let paved = |x: f64, z: f64| level[(ROW + z * SCALE).round() as usize * WIDTH + (COL + x * SCALE).round() as usize] != 0;
        assert!(paved(8., -43.) && paved(5.5, -55.) && !paved(8., -55.) && !paved(4., -85.));
        assert!(!paved(-5., -50.) && !paved(-5., -70.) && paved(-20., -60.));
    }

    #[test]
    fn the_width_at_the_far_end_is_measured_about_the_path() {
        let mut pixels = vec![0; COUNT * 4];
        for (i, c) in pixels.chunks_exact_mut(4).enumerate() {
            let x = ((i % WIDTH) as f64 - COL) / SCALE;
            // One ragged row near the end.
            c[0] = if (-15. ..6.).contains(&x) && i / WIDTH != 30 { 255 } else { 0 };
        }
        let path = [[0., 0.], [0., -50.], [0., -220.]];
        let [left, right, end] = handover(&pixels, [1., 0., 0., 0.], &path).unwrap();
        assert!((left - 15.).abs() < 0.6 && (right - 6.).abs() < 0.6, "{left} {right}");
        assert!((end - 102.).abs() < 2., "{end}");
        // Behind the car, looking back: left and right swap.
        let [left, right, end] = handover(&pixels, [1., 0., 0., 0.], &[[0., 0.], [0., 90.]]).unwrap();
        assert!((left - 6.).abs() < 0.6 && (right - 15.).abs() < 0.6 && (end - 10.).abs() < 2., "{left} {right} {end}");
        let mut both = pixels.clone();
        both.chunks_exact_mut(4).for_each(|c| c[1] = c[0]);
        let past = |x| beyond(&both, [1., 0., 2., 0.], [x, -20.]);
        assert!(past(0.).unwrap() < -3.9 && past(5.).unwrap() > 3.9 && past(60.).is_none());
        // A path that stops short or nothing seen there.
        assert_eq!(handover(&pixels, [1., 0., 0., 0.], &path[..2]), None);
        assert_eq!(handover(&vec![0; COUNT * 4], [1., 0., 0., 0.], &path), None);
    }

    #[test]
    fn lumps_level_out_and_specks_vanish() {
        let bumpy = trace(|x, z| x.abs() < 5. + 0.8 * (z * 2.).sin() || (x - 25.).hypot(z + 60.) < 3.);
        let along: Vec<f64> = (0..60).map(|i| bumpy(5., -20. - f64::from(i) / 3.)).collect();
        let (lo, hi) = along.iter().fold((9f64, -9f64), |(l, h), &v| (l.min(v), h.max(v)));
        assert!(hi - lo < 0.5, "{lo} {hi}");
        assert!(bumpy(25., -60.) > 3.5);
        // The car's own patch always counts.
        assert!(trace(|x, z| x.hypot(z) < 2.5)(0., 0.) < 0.);
    }

    /// The straightforward version: flood fill and whole-tile blurs.
    fn reference(level: &mut Vec<u16>) {
        let mut seen = vec![false; COUNT];
        for start in 0..COUNT {
            let mut patch = vec![];
            if level[start] != 0 && !std::mem::replace(&mut seen[start], true) { patch.push(start); }
            let mut next = 0;
            while let Some(&i) = patch.get(next) {
                next += 1;
                let x = i % WIDTH;
                let near = [(x > 0).then(|| i - 1), (x + 1 < WIDTH).then_some(i + 1), i.checked_sub(WIDTH), Some(i + WIDTH).filter(|&k| k < COUNT)];
                for k in near.into_iter().flatten() {
                    if level[k] != 0 && !std::mem::replace(&mut seen[k], true) { patch.push(k); }
                }
            }
            if patch.len() < SPECK && !patch.contains(&(ROW as usize * WIDTH + COL as usize)) {
                patch.iter().for_each(|&i| level[i] = 0);
            }
        }
        let blur = |from: &[u16], n: usize, step: usize| -> Vec<u16> {
            (0..COUNT).map(|i| {
                let at = i / step % n;
                let line = i - at * step;
                let sum: u32 = (at.saturating_sub(REACH)..(at + REACH + 1).min(n)).map(|k| u32::from(from[line + k * step])).sum();
                (sum / SIDE) as u16
            }).collect()
        };
        for _ in 0..3 {
            *level = blur(&blur(level, WIDTH, 1), HEIGHT, WIDTH);
        }
    }

    #[test]
    fn patches_and_blurs_match_a_plain_flood_fill() {
        let mut seed = 7u32;
        let mut random = move |n: u32| { seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); (seed >> 8) % n };
        for case in 0..12 {
            // Rings, combs and blobs, some over the tile's border.
            let mut coverage = vec![0u8; COUNT];
            for _ in 0..case * 4 {
                let (x, y) = (random(WIDTH as u32) as f64, random(HEIGHT as u32) as f64);
                let (outer, hole) = (f64::from(4 + random(40)), f64::from(random(30)));
                let comb = random(2) == 0;
                for (i, c) in coverage.iter_mut().enumerate() {
                    let d = ((i % WIDTH) as f64 - x).hypot((i / WIDTH) as f64 - y);
                    if d < outer && d >= hole && !(comb && i % 3 == 0 && !(i / WIDTH).is_multiple_of(17)) { *c = 240; }
                }
            }
            let mut outline = Outline::default();
            outline.trace(coverage.iter().copied(), &[], &mut vec![0; 4 * COUNT], 0);
            let mut plain: Vec<u16> = coverage.iter().map(|&c| if c > SOLID { 65535 } else { 0 }).collect();
            reference(&mut plain);
            assert!(outline.level == plain, "case {case}");
        }
    }
}
