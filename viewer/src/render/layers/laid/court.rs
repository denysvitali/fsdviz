//! Ground beside the road that vehicles stand on: a forecourt, a drive, a
//! yard. Maps rarely know it. A vehicle off the road is no proof of paving
//! by itself. The car has to see a way onto it, and something that a meadow
//! doesn't have: open ground around a vehicle, a wall beside it or a row.
use super::{all_poses, to_plane, to_scene, Place, Span, Track, BAND, HINDSIGHT};
use crate::analysis::barriers::off_tracks;
use crate::analysis::pose::{drive_poses, pose_at, with_poses, PoseSample};
use crate::analysis::route::{Pose, Timed};
use crate::analysis::terrain::{COL, HEIGHT, ROW, SCALE, WIDTH};
use crate::analysis::velocity::ground_velocity;
use crate::log::model::Log;
use crate::render::layers::lane_road::vehicle;
use crate::render::layers::street_map::seen::{quantile, Hull};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Metres per cell, as in the scans.
const CELL: f64 = 1. / SCALE;
/// The path is looked at from this far before a band, every few metres.
const WATCHED: f64 = 40.;
const LOOK: f64 = 2.;
/// Looks that have to agree on a vehicle.
const AGREED: u32 = 3;
/// Metres off the path: next to our own lane, and out of sight.
const OFF: std::ops::Range<f64> = 2.6..22.;
/// Vehicles and returns are measured well this near, metres.
const NEAR: f64 = 30.;
/// Returns higher than a kerb belong to a face: a wall, a house, a bank.
const HIGH: f32 = 0.35;
/// Below this share of channel 107 a cell is road.
const ROAD: f32 = 0.29;
/// The furthest way from a vehicle to the road, and along a drive that ends
/// at a wall.
const WAY: f32 = 2.8;
const DRIVE: f64 = 10.;
/// Paving reaches this far from a vehicle over ground half open.
const REACH: f32 = 4.;
/// Cells and passes of the blur that smooths the outline, and its sigma.
const BLUR: usize = 2;
const PASSES: usize = 3;
const SIGMA: f64 = 2.45 * CELL;

/// A vehicle standing beside the road, in the pose plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stood {
    at: [f64; 2],
    /// Its axis, towards the path.
    axis: [f64; 2],
    /// Half its length and width.
    half: [f64; 2],
    along: bool,
    /// Its place on the path lies in this band.
    own: bool,
}

impl Stood {
    /// Metres along its axis from the middle, and across.
    fn local(&self, p: [f64; 2]) -> [f64; 2] {
        let (x, y) = (p[0] - self.at[0], p[1] - self.at[1]);
        [x * self.axis[0] + y * self.axis[1], y * self.axis[0] - x * self.axis[1]]
    }

    /// Metres past its outline.
    fn past(&self, p: [f64; 2]) -> f64 {
        let [u, v] = self.local(p);
        let (u, v) = (u.abs() - self.half[0], v.abs() - self.half[1]);
        u.max(0.).hypot(v.max(0.)) + u.max(v).min(0.)
    }

    fn point(&self, u: f64, v: f64) -> [f64; 2] {
        [self.at[0] + u * self.axis[0] - v * self.axis[1], self.at[1] + u * self.axis[1] + v * self.axis[0]]
    }

    /// Side by side with another, as in a row of bays.
    fn beside(&self, other: &Self) -> bool {
        let [u, v] = self.local(other.at);
        let cos = self.axis[0] * other.axis[0] + self.axis[1] * other.axis[1];
        cos.abs() > 0.93 && u.abs() < 3. && (1.8..7.5).contains(&v.abs())
    }

    /// Not on the road, or nosed out onto it from ground where the car could
    /// not drive. Most vehicles beside the path are on the road.
    fn off_road(&self, share: impl Fn([f64; 2]) -> f32) -> bool {
        const N: usize = 5;
        let spread = |i: usize| (i as f64 + 0.5) / N as f64 * 2. - 1.;
        let on = (0..N * N).filter(|i| share(self.point(spread(i % N) * self.half[0], spread(i / N) * self.half[1])) < ROAD).count();
        let behind = || (0..N * N).map(|i| share(self.point(-self.half[0] - 0.95 + spread(i % N) * 0.65, spread(i / N) * self.half[1]))).sum::<f32>();
        10 * on < 3 * N * N || !self.along && behind() > 0.5 * (N * N) as f32
    }

    /// Middle, axis and half size in the scene of `origin`.
    pub(super) fn hull(&self, origin: &PoseSample) -> Hull {
        let ([x, z], [a, b]) = (to_scene(origin, self.at), to_scene(origin, self.point(1., 0.)));
        [x, z, a - x, b - z, self.half[0], self.half[1]].map(|v| v as f32)
    }
}

/// What the car saw beside a band.
#[derive(Default)]
pub(super) struct Beside {
    stood: Vec<Stood>,
    /// Returns off faces around them.
    faces: Vec<[f64; 2]>,
}

impl Beside {
    /// The vehicles that are this band's to draw ground for.
    pub(super) fn own(&self) -> impl Iterator<Item = &Stood> {
        self.stood.iter().filter(|s| s.own)
    }

    pub(super) fn look(log: &Log, stretch: Span, index: i64, middle: &PoseSample, track: &Track) -> Self {
        let mut looks = vec![];
        let mut seen: Vec<(f64, Stood)> = vec![];
        all_poses!(log, route => {
            let run = &route[stretch.first..=stretch.last];
            // The same looks for every band: all find a vehicle in one place.
            let mut next = ((middle.meters - WATCHED) / LOOK).ceil() * LOOK;
            let from = run.partition_point(|p| p.meters() < next);
            for p in run[from..].iter().take_while(|p| p.meters() <= middle.meters + HINDSIGHT) {
                if p.meters() < next { continue; }
                next = ((p.meters() / LOOK).floor() + 1.) * LOOK;
                looks.push(p.time());
                let Some(packet) = log.tracks.sample(p.time()) else { continue };
                let time = log.tracks.time(packet);
                let Some(pose) = pose_at(run, time) else { continue };
                let (speed, turn) = (log.speed.sample(time).map(|&v| f64::from(v)), log.motion.sample(time).map(|m| f64::from(m.yaw_rate)));
                for t in log.tracks.items(packet) {
                    let range = f64::from(t.x.hypot(t.y));
                    if range > NEAR || !(2.8..=9.).contains(&t.length) || !(1.3..=2.8).contains(&t.width) || !vehicle(t) { continue; }
                    if ground_velocity(t, speed, turn).is_some_and(|(x, y)| x.hypot(y) > 1.2 + 0.05 * range) { continue; }
                    let at = to_plane(&pose, [-f64::from(t.y), -f64::from(t.x)]);
                    let Place { off, at: station, right, along } = track.locate(at);
                    if !OFF.contains(&off) { continue; }
                    let (sin, cos) = (pose.heading - f64::from(t.yaw)).sin_cos();
                    let long = along[0].hypot(along[1]).max(1e-9);
                    let (ahead, left) = ((cos * along[0] + sin * along[1]) / long, (sin * along[0] - cos * along[1]) / long);
                    let sign = if (left > 0.) == right { 1. } else { -1. };
                    seen.push((range, Stood {
                        at, axis: [cos * sign, sin * sign], half: [t.length, t.width].map(|v| 0.5 * f64::from(v)),
                        along: ahead.abs() > 0.95, own: (station / BAND).floor() as i64 == index,
                    }));
                }
            }
        });
        // The nearest view of a vehicle counts.
        seen.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut found: Vec<(u32, Stood)> = vec![];
        for (_, s) in seen {
            let same = |f: &(u32, Stood)| {
                let [u, v] = f.1.local(s.at);
                u.abs() < f.1.half[0] && v.abs() < f.1.half[1] + 0.3
            };
            match found.iter_mut().find(|f| same(f)) {
                Some(f) => f.0 += 1,
                None => found.push((1, s)),
            }
        }
        let stood: Vec<Stood> = found.into_iter().filter(|f| f.0 >= AGREED).map(|f| f.1).collect();
        let mut faces = vec![];
        if stood.iter().any(|s| s.own) {
            let mut packets: Vec<_> = looks.into_iter().filter_map(|t| log.edges.sample(t)).collect();
            packets.dedup();
            for packet in packets {
                let time = log.edges.time(packet);
                let Some(pose) = all_poses!(log, route => pose_at(&route[stretch.first..=stretch.last], time)) else { continue };
                let place = |x: f32, y: f32| to_plane(&pose, [-f64::from(y), -f64::from(x)]);
                let around = |p: [f64; 2]| stood.iter().any(|s| s.own && (p[0] - s.at[0]).abs().max((p[1] - s.at[1]).abs()) < 15.);
                let near: Vec<_> = log.edges.items(packet).iter()
                    .filter(|p| p.z > HIGH && f64::from(p.x.hypot(p.y)) < NEAR - 2. && around(place(p.x, p.y))).copied().collect();
                let tracks = log.tracks.sample(time).map_or(&[][..], |i| log.tracks.items(i));
                faces.extend(off_tracks(&near, tracks).iter().map(|p| place(p.x, p.y)).filter(|&p| stood.iter().all(|s| s.past(p) > 0.45)));
            }
        }
        Self { stood, faces }
    }

    /// The paving this band's own vehicles stand on. `area` is channel 107
    /// around `origin`.
    pub(super) fn court(&self, origin: &PoseSample, area: &[u8]) -> Option<Court> {
        let share = |p: [f64; 2]| share(area, to_scene(origin, p));
        let rows = self.rows(share);
        if rows.is_empty() { return None; }
        let ground = Ground::new(&rows, self, share);
        let mut seeds = vec![];
        for row in &rows {
            // One way in serves a whole row.
            let ways: Vec<_> = row.iter().map(|s| ground.way_in(s, row.len() > 2)).collect();
            if ways.iter().all(|w| w.is_none()) { continue; }
            for (s, way) in row.iter().zip(ways).filter(|(s, _)| s.own) {
                let drive = s.half[0]..s.half[0] + way.unwrap_or(0.);
                seeds.extend(ground.grid.around(s, DRIVE + 1.).filter(|&i| {
                    let p = ground.grid.centre(i);
                    let [u, v] = s.local(p);
                    s.past(p) < 0.3 || drive.contains(&u) && v.abs() < s.half[1] + 0.5
                }));
            }
        }
        (!seeds.is_empty()).then(|| Court { texels: ground.outline(&ground.paved(&seeds)), grid: ground.grid })
    }

    /// Vehicles off the road, those side by side together, wherever the band
    /// ends. Only what has one of its own.
    fn rows(&self, share: impl Fn([f64; 2]) -> f32 + Copy) -> Vec<Vec<&Stood>> {
        let mut rows: Vec<Vec<&Stood>> = vec![];
        for s in self.stood.iter().filter(|s| s.off_road(share)) {
            let (joined, apart): (Vec<_>, _) = rows.into_iter().partition(|row| row.iter().any(|o| s.beside(o)));
            rows = apart;
            rows.push(joined.into_iter().flatten().chain([s]).collect());
        }
        rows.retain(|row| row.iter().any(|s| s.own));
        rows
    }
}

/// The ground around some vehicles.
struct Ground {
    grid: Grid,
    share: Vec<f32>,
    /// Cells of a face, and those with the ones next to them.
    face: Vec<bool>,
    block: Vec<bool>,
}

impl Ground {
    fn new(rows: &[Vec<&Stood>], beside: &Beside, share: impl Fn([f64; 2]) -> f32) -> Self {
        let edge = |k: usize, sign: f64| sign * rows.iter().flatten().map(|s| sign * s.at[k] + s.half[0] + DRIVE + 1.).fold(f64::NEG_INFINITY, f64::max);
        let corner = [0, 1].map(|k| (edge(k, -1.) / CELL).floor() * CELL);
        let grid = Grid { corner, size: [0, 1].map(|k| ((edge(k, 1.) - corner[k]) / CELL).ceil() as usize) };
        let cells = 0..grid.size[0] * grid.size[1];
        let mut hits = vec![0.; cells.len()];
        for i in beside.faces.iter().filter_map(|&p| grid.cell(p)) { hits[i] += 1.; }
        // Two returns within a metre.
        let face: Vec<bool> = grid.blurred(&hits, 1).iter().map(|&v| v * 9. > 1.5).collect();
        let block = cells.clone().map(|i| {
            (face[i] || grid.next(i).take(4).any(|(k, _)| face[k])) && beside.stood.iter().all(|s| s.past(grid.centre(i)) > 0.1)
        }).collect();
        Self { share: cells.map(|i| share(grid.centre(i))).collect(), grid, face, block }
    }

    fn road(&self, i: usize) -> bool {
        self.share[i] < ROAD
    }

    fn cost(&self, i: usize, cost: f32) -> f32 {
        if self.block[i] { f32::INFINITY } else { cost }
    }

    /// How the car could have got there: 0 next to the road, or metres of
    /// drive straight out from it. None if nothing speaks for paving.
    fn way_in(&self, s: &Stood, row: bool) -> Option<f64> {
        let near: Vec<_> = self.grid.around(s, 1.9).map(|i| (i, s.past(self.grid.centre(i)))).collect();
        let within = |range: std::ops::Range<f64>| near.iter().filter(move |c| range.contains(&c.1)).map(|c| c.0);
        let open = 4 * within(0.2..1.).filter(|&i| self.share[i] < 0.75).count() >= within(0.2..1.).count().max(1);
        // More than a square metre.
        let held = within(-9. ..1.8).filter(|&i| self.face[i]).count() > 9;
        if !open && !held && !row { return None; }
        let hull: Vec<_> = within(-9. ..0.3).collect();
        let ways = self.grid.walk(&hull, WAY, |i| self.cost(i, 1.));
        if ways.iter().enumerate().any(|(i, d)| d.is_finite() && self.road(i)) { return Some(0.); }
        // Between walls a longer one is plain to see.
        let across = (2. * s.half[1] / CELL).ceil() as usize;
        for along in (1..=(DRIVE / CELL) as usize).filter(|_| held).map(|k| k as f64 * CELL) {
            let line = (0..=across).map(|k| self.grid.cell(s.point(s.half[0] + along, (k as f64 / across as f64 * 2. - 1.) * s.half[1])));
            let line = line.collect::<Option<Vec<_>>>()?;
            if line.iter().any(|&i| self.block[i]) { return None; }
            if line.iter().any(|&i| self.road(i)) { return Some(along + 0.3); }
        }
        None
    }

    /// Around `seeds`, further over open ground, and up to the road.
    fn paved(&self, seeds: &[usize]) -> Vec<bool> {
        let cells = 0..self.share.len();
        let grown = self.grid.walk(seeds, REACH, |i| self.cost(i, if self.road(i) { 1.3 } else { 0.5 + 3. * self.share[i] * self.share[i] }));
        let shore: Vec<_> = cells.clone().filter(|&i| self.road(i) && self.grid.next(i).any(|(k, _)| !self.road(k))).collect();
        let [from, to] = [(seeds, 3.), (&shore[..], 3.2)].map(|(seeds, limit)| self.grid.walk(seeds, limit, |i| self.cost(i, 1.)));
        cells.map(|i| grown[i].is_finite() || from[i] + to[i] < 3.2 || self.road(i) && from[i].is_finite()).collect()
    }

    /// Round corners, straight along the road and right up to a face.
    fn outline(&self, paved: &[bool]) -> Vec<u8> {
        let cells = 0..paved.len();
        let smooth = |on: &dyn Fn(usize) -> bool| {
            let level = cells.clone().map(|i| f32::from(u8::from(on(i)))).collect();
            (0..PASSES).fold(level, |v: Vec<f32>, _| self.grid.blurred(&v, BLUR))
        };
        let (own, all) = (smooth(&|i| paved[i]), smooth(&|i| paved[i] || self.road(i) || self.block[i]));
        let past = |v: f32| -SIGMA * quantile(f64::from(v).clamp(1e-4, 1. - 1e-4));
        // Nothing shows behind a face.
        let ground: Vec<_> = cells.clone().filter(|&i| paved[i]).collect();
        let before = self.grid.walk(&ground, 3., |i| if self.face[i] { f32::INFINITY } else { 1. });
        cells.clone().map(|i| {
            if own[i] < 1e-4 || !before[i].is_finite() && !self.grid.next(i).any(|(k, _)| before[k].is_finite()) { return 0; }
            (127.5 - past(all[i]).max(past(own[i]) - 0.45) * (127.5 / 4.)).clamp(0., 255.) as u8
        }).collect()
    }
}

/// How closed the ground is at a scene point: 0 where the car could drive
/// to 1, and where nothing is known.
fn share(area: &[u8], [x, z]: [f64; 2]) -> f32 {
    let (u, v) = (COL + x * SCALE, ROW + z * SCALE);
    if !(0. ..(WIDTH - 1) as f64).contains(&u) || !(0. ..(HEIGHT - 1) as f64).contains(&v) { return 1.; }
    let (i, j) = (v as usize * WIDTH + u as usize, [u.fract() as f32, v.fract() as f32]);
    let row = |i: usize| f32::from(area[i]) + (f32::from(area[i + 1]) - f32::from(area[i])) * j[0];
    ((row(i) + (row(i + WIDTH) - row(i)) * j[1]) / 240.).min(1.)
}

/// Cells of the pose plane.
struct Grid {
    corner: [f64; 2],
    size: [usize; 2],
}

impl Grid {
    fn centre(&self, i: usize) -> [f64; 2] {
        [self.corner[0] + ((i % self.size[0]) as f64 + 0.5) * CELL, self.corner[1] + ((i / self.size[0]) as f64 + 0.5) * CELL]
    }

    fn cell(&self, p: [f64; 2]) -> Option<usize> {
        let [i, j] = [0, 1].map(|k| ((p[k] - self.corner[k]) / CELL).floor());
        ((0. ..self.size[0] as f64).contains(&i) && (0. ..self.size[1] as f64).contains(&j)).then(|| j as usize * self.size[0] + i as usize)
    }

    /// Cells within `room` of a vehicle, and some more.
    fn around(&self, s: &Stood, room: f64) -> impl Iterator<Item = usize> + '_ {
        let reach = s.half[0].hypot(s.half[1]) + room;
        let [[i0, i1], [j0, j1]] = [0, 1].map(|k| [-1., 1.].map(|d| ((s.at[k] + d * reach - self.corner[k]) / CELL).clamp(0., self.size[k] as f64) as usize));
        (j0..j1).flat_map(move |j| (i0..i1).map(move |i| j * self.size[0] + i))
    }

    /// The cells around one, the four nearest first, and metres to each.
    fn next(&self, i: usize) -> impl Iterator<Item = (usize, f32)> + '_ {
        const STEPS: [[isize; 2]; 8] = [[0, 1], [1, 0], [0, -1], [-1, 0], [1, 1], [1, -1], [-1, 1], [-1, -1]];
        let (x, y) = (i % self.size[0], i / self.size[0]);
        STEPS.iter().enumerate().filter_map(move |(n, [dx, dy])| {
            let (x, y) = (x.checked_add_signed(*dx)?, y.checked_add_signed(*dy)?);
            (x < self.size[0] && y < self.size[1]).then(|| (y * self.size[0] + x, CELL as f32 * if n < 4 { 1. } else { std::f32::consts::SQRT_2 }))
        })
    }

    /// The cheapest way from any of `seeds` to every cell, infinite from
    /// `limit` on.
    fn walk(&self, seeds: &[usize], limit: f32, cost: impl Fn(usize) -> f32) -> Vec<f32> {
        let mut out = vec![f32::INFINITY; self.size[0] * self.size[1]];
        let mut open = BinaryHeap::new();
        for &i in seeds {
            out[i] = 0.;
            open.push((Reverse(0u32), i));
        }
        while let Some((Reverse(key), i)) = open.pop() {
            let way = out[i];
            if key > way.to_bits() { continue; }
            for (k, step) in self.next(i) {
                let to = way + step * 0.5 * (cost(i).min(1e3) + cost(k));
                if to < limit && to < out[k] {
                    out[k] = to;
                    // Positive floats sort like their bits.
                    open.push((Reverse(to.to_bits()), k));
                }
            }
        }
        out
    }

    /// The mean of the square `reach` cells around each. The border repeats.
    fn blurred(&self, v: &[f32], reach: usize) -> Vec<f32> {
        let [wide, tall] = self.size;
        let pass = |v: &[f32], n: usize, step: usize, lines: usize, stride: usize| {
            let mut out = vec![0.; v.len()];
            for line in 0..lines {
                let at = |i: isize| line * stride + i.clamp(0, n as isize - 1) as usize * step;
                let r = reach as isize;
                let mut sum: f32 = (-r..=r).map(|i| v[at(i)]).sum();
                for i in 0..n as isize {
                    out[at(i)] = sum / (2 * reach + 1) as f32;
                    sum += v[at(i + r + 1)] - v[at(i - r)];
                }
            }
            out
        };
        pass(&pass(v, wide, 1, tall, wide), tall, wide, wide, 1)
    }
}

/// Metres to the outline of the paving, as in the tile.
pub(super) struct Court {
    grid: Grid,
    texels: Vec<u8>,
}

impl Court {
    /// Adds it to the alpha of a tile about `origin`.
    pub(super) fn stamp(&self, origin: &PoseSample, pixels: &mut [u8]) {
        let [wide, tall] = self.grid.size;
        let far = [0, 1].map(|k| self.grid.corner[k] + self.grid.size[k] as f64 * CELL);
        let corners = [[0, 0], [1, 0], [0, 1], [1, 1]].map(|c| {
            let [x, z] = to_scene(origin, [0, 1].map(|k| if c[k] == 0 { self.grid.corner[k] } else { far[k] }));
            [COL + x * SCALE, ROW + z * SCALE]
        });
        let span = |k: usize, most: usize| {
            let (low, high) = corners.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), c| (a.min(c[k]), b.max(c[k])));
            low.clamp(0., most as f64) as usize..(high + 1.).clamp(0., most as f64) as usize
        };
        for j in span(1, HEIGHT) {
            for i in span(0, WIDTH) {
                let p = to_plane(origin, [(i as f64 - COL) / SCALE, (j as f64 - ROW) / SCALE]);
                let [u, v] = [0, 1].map(|k| (p[k] - self.grid.corner[k]) / CELL - 0.5);
                if !(0. ..(wide - 1) as f64).contains(&u) || !(0. ..(tall - 1) as f64).contains(&v) { continue; }
                let (n, x, y) = (v as usize * wide + u as usize, u.fract() as f32, v.fract() as f32);
                let row = |n: usize| f32::from(self.texels[n]) * (1. - x) + f32::from(self.texels[n + 1]) * x;
                let alpha = &mut pixels[4 * (j * WIDTH + i) + 3];
                *alpha = (*alpha).max((row(n) * (1. - y) + row(n + wide) * y) as u8);
            }
        }
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::analysis::pose::relative;
    use crate::analysis::road_paint::PaintRules;
    use crate::analysis::terrain::{tests::raster, COUNT};
    use crate::analysis::velocity::test_track;
    use crate::log::model::{Motion, ObsPoint, Scan, Track as Vehicle};
    use crate::render::layers::laid::{tests::{at, drive}, tile::Tiles, trunks::Trunk, Laid};
    use crate::render::layers::street_map::seen;
    use std::f32::consts::FRAC_PI_2;
    use std::rc::Rc;

    /// Beside a straight road 7 m wide: vehicles as metres along and left of
    /// the drive, yaw and speed, walls between two points, posts, and how
    /// closed the ground looks there.
    #[derive(Default)]
    pub struct Scene<'a> {
        pub vehicles: &'a [[f32; 4]],
        pub walls: &'a [[[f32; 2]; 2]],
        pub posts: &'a [[f32; 2]],
        pub closed: Option<fn(f64, f64) -> f64>,
    }

    /// The tile after playing between two times, and its placement.
    pub struct Played {
        pub pixels: Rc<Vec<u8>>,
        pub placement: [f32; 4],
        pub stood: Rc<Vec<Hull>>,
        pub trunks: Rc<Vec<Trunk>>,
    }

    impl Scene<'_> {
        fn log(&self) -> Log {
            let mut log = drive();
            let poses: Vec<_> = log.poses.iter().map(|p| (p.time(), p.east())).collect();
            for (i, (time, scan)) in std::mem::take(&mut log.raster).iter().enumerate() {
                let mut plane = raster(0, None);
                let start = plane.len() - COUNT;
                for n in 0..COUNT {
                    let (x, z) = (((n % WIDTH) as f64 - COL) / SCALE, ((n / WIDTH) as f64 - ROW) / SCALE);
                    let closed = if x.abs() < 3.5 { 0. } else { self.closed.map_or(1., |f| f(poses[i].1 - z, -x)) };
                    plane[start + n] = (240. * closed) as u8;
                }
                let area = Some(log.blobs.add(&plane));
                log.raster.push(time, Scan { area, ..*scan });
            }
            for (i, &(t, east)) in poses.iter().enumerate() {
                log.speed.push(t, 13. * 3.6);
                log.motion.push(t, Motion::default());
                for (id, &[x, y, yaw, speed]) in self.vehicles.iter().enumerate() {
                    // The car frame's yaw runs clockwise.
                    let (vx, vy) = (speed * yaw.cos() - 13., speed * yaw.sin());
                    let x = x + speed * yaw.cos() * (i as f32 - 35.) * 0.2;
                    log.tracks.stage(Vehicle { vx, vy, ..test_track(id as u16, 1, x - east as f32, y, -yaw) }).unwrap();
                }
                for [a, b] in self.walls {
                    let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / 0.3) as usize;
                    for k in 0..=n {
                        let k = k as f32 / n as f32;
                        log.edges.stage(ObsPoint { x: a[0] + (b[0] - a[0]) * k - east as f32, y: a[1] + (b[1] - a[1]) * k, z: 1.1, color: 0 }).unwrap();
                    }
                }
                for [x, y] in self.posts.iter().filter(|p| (p[0] - east as f32).abs() < 20.) {
                    for z in [0.8, 1.2, 1.5, 1.5] { log.edges.stage(ObsPoint { x: x - east as f32 + 0.1 * z, y: y - 0.1 * z, z, color: 0 }).unwrap(); }
                }
                log.tracks.commit(t, ());
                log.edges.commit(t, ());
            }
            log
        }

        pub fn play(&self, from: f64, to: f64) -> Played {
            let log = self.log();
            let (mut laid, mut tiles) = (Laid::default(), Tiles::default());
            for i in 0..=((to - from) * 10.) as usize {
                let pose = at(&log, from + i as f64 / 10.);
                while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
                while tiles.follow(&laid, &pose, true).unwrap().1 {}
            }
            let pose = at(&log, to);
            let tile = tiles.follow(&laid, &pose, true).unwrap().0;
            let r = relative(Some(&pose), Some(&tile.origin));
            Played { pixels: tile.pixels.clone(), placement: [r.c, r.s, r.dx, r.dz].map(|v| v as f32), stood: tile.stood.clone(), trunks: tile.trunks.clone() }
        }

        /// Whether the ground is paved or taken by a vehicle, seven seconds
        /// and 91 m into the drive.
        fn taken(&self, from: f64) -> impl Fn(f32, f32) -> [bool; 2] {
            let Played { pixels, placement, stood, .. } = self.play(from, 7.);
            move |along, left| {
                let on = |stood: &[Hull]| seen::Laid { tile: &pixels, placement, stood }.beside([-left, 91. - along], 0.);
                let paved = on(&[]);
                [paved, on(&stood)]
            }
        }
    }

    const ACROSS: f32 = FRAC_PI_2;

    #[test]
    fn a_forecourt_is_paved_from_the_road_to_its_walls() {
        let scene = Scene {
            vehicles: &[[88.5, 7.5, ACROSS, 0.], [93., 7.3, ACROSS, 0.]],
            walls: &[[[82., 11.], [99., 11.]]],
            posts: &[],
            closed: Some(|x, y| if (85. ..97.).contains(&x) && (0. ..10.).contains(&y) { 0.55 } else { 1. }),
        };
        let taken = scene.taken(7.);
        for (x, y) in [(90.7, 7.), (90.7, 4.), (88.5, 10.3), (93., 5.)] { assert!(taken(x, y)[0], "{x} {y}"); }
        for (x, y) in [(90.7, 12.5), (72., 6.), (110., 6.), (90., -6.)] { assert!(!taken(x, y)[1], "{x} {y}"); }
        // The same after playing there.
        let played = scene.taken(4.);
        for i in 0..60 * 40 {
            let (x, y) = (70. + (i % 60) as f32 * 0.7, (i / 60) as f32 * 0.4 - 1.);
            assert_eq!(taken(x, y), played(x, y), "{x} {y}");
        }
    }

    #[test]
    fn a_car_on_a_meadow_only_takes_its_own_place() {
        let taken = Scene { vehicles: &[[90., 8., ACROSS, 0.]], ..Default::default() }.taken(7.);
        assert_eq!(taken(90., 8.), [false, true]);
        for (x, y) in [(90., 5.), (93., 8.), (87., 8.), (90., 11.)] { assert_eq!(taken(x, y), [false; 2], "{x} {y}"); }
    }

    #[test]
    fn vehicles_on_the_road_pave_nothing_beside_it() {
        // Along the kerb, and driving past where the ground is half open.
        let open: fn(f64, f64) -> f64 = |_, y| if (0. ..6.2).contains(&y) { 0. } else { 0.5 };
        let along = Scene { vehicles: &[[84., 5., 0., 0.], [91., 5., 0., 0.], [98., 5., 0., 0.]], closed: Some(open), ..Default::default() }.taken(7.);
        let moving = Scene { vehicles: &[[90., 8., 0., 9.]], closed: Some(|_, _| 0.5), ..Default::default() }.taken(7.);
        for i in 0..40 * 30 {
            let (x, y) = (76. + (i % 40) as f32 * 0.7, (i / 40) as f32 * 0.4 + 0.2);
            assert!(!along(x, y)[0] && moving(x, y) == [false; 2], "{x} {y}");
        }
    }

    #[test]
    fn a_row_of_bays_and_a_drive_that_ends_at_a_house_are_paved() {
        let row = Scene { vehicles: &[[86., 7.9, ACROSS, 0.], [89., 8., ACROSS, 0.], [92., 8.1, ACROSS, 0.]], ..Default::default() }.taken(7.);
        assert!(row(90.5, 8.)[0] && row(89., 4.5)[0] && !row(89., 14.)[0]);
        // The car could drive right up to them, but its own lane stays road.
        let front = Scene {
            vehicles: &[[86., 6.7, ACROSS, 0.], [89., 6.7, ACROSS, 0.], [92., 6.7, ACROSS, 0.]],
            closed: Some(|_, y| if (0. ..4.3).contains(&y) { 0. } else { 1. }),
            ..Default::default()
        }.taken(7.);
        assert!(front(89., 3.)[0] && (0..=20).all(|i| !front(89., 0.1 * i as f32)[0]));
        // One way in serves a row, also at an angle and across bands.
        let bays: Vec<_> = (0..6).map(|i| [80. + 3. * i as f32, 7.8 + 0.4 * i as f32, 1.1, 0.]).collect();
        let row = Scene { vehicles: &bays, ..Default::default() }.taken(7.);
        for [x, y, ..] in bays { assert!(row(x, y)[0], "{x} {y}"); }
        let apart = Scene { vehicles: &[[90., 9.8, 1.1, 0.]], ..Default::default() }.taken(7.);
        assert!(!apart(90., 9.8)[0]);
        // Too far from the road to belong to it but for the way there.
        let walls = [[[87.6, 7.], [87.6, 17.]], [[92.4, 7.], [92.4, 17.]], [[87.6, 17.], [92.4, 17.]]];
        let drive = Scene { vehicles: &[[90., 13.6, ACROSS, 0.]], walls: &walls, ..Default::default() }.taken(7.);
        for y in [4.3, 7., 10., 13., 16.3] { assert!(drive(90., y)[0], "{y}"); }
        assert!(!drive(85., 12.)[0] && !drive(95., 12.)[0] && !drive(90., 19.)[0]);
        let open = Scene { vehicles: &[[90., 13.6, ACROSS, 0.]], ..Default::default() }.taken(7.);
        assert!(!open(90., 7.)[0] && !open(90., 13.6)[0]);
    }
}
