//! Summed evidence of the edges of the road on a grid in the pose plane:
//! drivable area, edge returns and the vehicles standing in front of them.
use super::ObsPoint;
use crate::analysis::pose::PoseSample;
use crate::analysis::terrain::{COL, HEIGHT, ROW, SCALE, WIDTH};
use crate::log::Track;
use glam::Vec2;

/// Cells lie on multiples of this in the pose plane, metres.
pub const CELL: f32 = 0.25;
pub const SIZE: usize = 256;
/// Scans are used this far out, metres. Their errors grow with distance: at
/// `NEAR` one counts half as much as alongside, a return at `FAR`. Many looks
/// back from around the corner must not undo what was seen in passing.
/// They fade over the last `FADE`, or their rims would show as rings.
const REACH: f32 = 28.;
const FADE: f32 = 6.;
const NEAR: f32 = 10.;
const FAR: f32 = 16.;
/// The recording car, from its rear axle: half width, behind and ahead.
pub const BODY: [f32; 3] = [1.05, 1., 3.8];

/// What a return is off. The stream's colours are classes without names:
/// these are from photos of some 130 faces on three drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Walls, fences, hedges and buildings alike.
    Solid,
    /// What lines the road itself: kerbs, verges, guard rails.
    Edge,
    /// Boards, cones and other things of a building site.
    Loose,
}

impl Kind {
    pub fn of(color: u32) -> Self {
        match color {
            0x00ff00 | 0xbfe3b4 => Self::Edge,
            0xffa500 => Self::Loose,
            _ => Self::Solid,
        }
    }
}

/// One edge return, metres from the corner of its grid.
#[derive(Clone, Copy, Debug)]
pub struct Return {
    pub at: Vec2,
    pub height: f32,
    pub weight: f32,
    pub kind: Kind,
}

/// Summed evidence on `SIZE` × `SIZE` cells: x east and y south.
pub struct Evidence {
    /// World cell of the first one.
    pub(super) corner: [i32; 2],
    /// Per cell the total weight and the part that saw no road.
    pub cells: Vec<[f32; 2]>,
    pub returns: Vec<Return>,
    /// Vehicles seen standing.
    pub parked: Vec<Parked>,
}

/// Metres from the corner, the direction it faces and half its size.
#[derive(Clone, Copy)]
pub struct Parked {
    pub(super) centre: Vec2,
    pub(super) axis: Vec2,
    pub(super) half: Vec2,
    /// How far away it was then, squared.
    pub(super) range: f32,
}

impl Parked {
    /// Every scan puts it somewhere else, less so from close by. All of them
    /// together would cover the wall behind it.
    fn note(self, all: &mut Vec<Parked>) {
        const SAME: f32 = 1.6;
        match all.iter_mut().find(|p| p.centre.distance_squared(self.centre) < SAME * SAME) {
            Some(known) => if self.range < known.range { *known = self },
            None => all.push(self),
        }
    }

    /// Metres from `p`, 0 inside.
    pub fn distance(&self, p: Vec2) -> f32 {
        let d = p - self.centre;
        (Vec2::new(d.dot(self.axis), d.perp_dot(self.axis)).abs() - self.half).max(Vec2::ZERO).length()
    }
}

/// Marks the cells of a box.
fn stamp(cells: &mut [u8], b: Parked, value: u8) {
    let reach = b.half.length();
    let span = |v: f32| (((v - reach) / CELL).clamp(0., SIZE as f32) as usize, ((v + reach) / CELL + 1.).clamp(0., SIZE as f32) as usize);
    let ((x0, x1), (y0, y1)) = (span(b.centre.x), span(b.centre.y));
    for y in y0..y1 {
        for x in x0..x1 {
            let d = (Vec2::new(x as f32, y as f32) + 0.5) * CELL - b.centre;
            if d.dot(b.axis).abs() <= b.half.x && d.perp_dot(b.axis).abs() <= b.half.y { cells[y * SIZE + x] = value; }
        }
    }
}

impl Default for Evidence {
    fn default() -> Self {
        Self { corner: [0; 2], cells: vec![[0.; 2]; SIZE * SIZE], returns: vec![], parked: vec![] }
    }
}

impl Evidence {
    /// Empties the grid and centres it `ahead` metres in front of `pose`.
    pub(super) fn reset(&mut self, pose: &PoseSample, ahead: f64) {
        self.corner = [pose.east + ahead * pose.heading.cos(), -pose.north - ahead * pose.heading.sin()]
            .map(|v| (v / f64::from(CELL)).floor() as i32 - SIZE as i32 / 2);
        self.cells.fill([0.; 2]);
        self.returns.clear();
        self.parked.clear();
    }

    /// Metres from the corner to a place in the pose plane (east, north).
    pub fn local(&self, [east, north]: [f64; 2]) -> Vec2 {
        let [x, y] = self.corner.map(metres);
        Vec2::new((east - x) as f32, (-north - y) as f32)
    }

    pub fn plane(&self, p: Vec2) -> [f64; 2] {
        let [x, y] = self.corner.map(metres);
        [x + f64::from(p.x), -y - f64::from(p.y)]
    }

    /// The pose in metres from the corner, and the directions ahead and left.
    pub(super) fn place(&self, pose: &PoseSample) -> [Vec2; 3] {
        let ahead = Vec2::new(pose.heading.cos() as f32, -pose.heading.sin() as f32);
        [self.local([pose.east, pose.north]), ahead, Vec2::new(ahead.y, -ahead.x)]
    }

    pub(super) fn add(&mut self, other: &Evidence) {
        let n = SIZE as i32;
        let [dx, dy] = [0, 1].map(|k| other.corner[k] - self.corner[k]);
        let (left, right) = (dx.max(0), (dx + n).min(n));
        if left >= right { return; }
        for y in dy.max(0)..(dy + n).min(n) {
            let src = &other.cells[((y - dy) * n + left - dx) as usize..][..(right - left) as usize];
            for (a, b) in self.cells[(y * n + left) as usize..].as_flattened_mut().iter_mut().zip(src.as_flattened()) { *a += b; }
        }
        let offset = Vec2::new(dx as f32, dy as f32) * CELL;
        self.returns.extend(other.returns.iter().map(|r| Return { at: r.at + offset, ..*r }));
        for p in &other.parked { Parked { centre: p.centre + offset, ..*p }.note(&mut self.parked); }
    }

    /// Drops the returns off vehicles seen standing there at any time, also
    /// before they were tracked and after.
    pub(super) fn unpark(&mut self, covered: &mut Vec<u8>) {
        covered.clear();
        covered.resize(SIZE * SIZE, 0);
        for &p in &self.parked { stamp(covered, p, 1); }
        self.returns.retain(|r| {
            let c = r.at / CELL;
            c.min_element() < 0. || c.max_element() >= SIZE as f32 || covered[c.y as usize * SIZE + c.x as usize] == 0
        });
    }

    /// The ground under vehicles, and whether they move. Remembers the others.
    pub(super) fn park(&mut self, tracks: &[(Track, bool)], pose: &PoseSample) -> Vec<(Parked, bool)> {
        let [car, ahead, left] = self.place(pose);
        tracks.iter().filter(|(t, _)| t.length <= 25. && t.width <= 10.).map(|&(t, moving)| {
            let (sin, cos) = t.yaw.sin_cos();
            let axis = ahead * cos - left * sin;
            let area = Parked { centre: car + ahead * t.x + left * t.y, axis, half: Vec2::new(t.length, t.width) * 0.5 + 0.3, range: t.x * t.x + t.y * t.y };
            if !moving && t.length > 1.5 { area.note(&mut self.parked); }
            (area, moving)
        }).collect()
    }

    /// One drivable area scan. `area` is 0 on the road and 240 off it.
    /// Ground under a parked vehicle is a guess, under a moving one road.
    pub fn scan(&mut self, area: &[u8], tracks: &[(Track, bool)], pose: &PoseSample, covered: &mut Vec<u8>) {
        let [car, ahead, left] = self.place(pose);
        covered.clear();
        covered.resize(SIZE * SIZE, 0);
        for (area, moving) in self.park(tracks, pose) { stamp(covered, area, if moving { 2 } else { 1 }); }
        let [half, rear, front] = BODY;
        stamp(covered, Parked { centre: car + ahead * (front - rear) * 0.5, axis: ahead, half: Vec2::new((front + rear) * 0.5, half), range: 0. }, 3);

        let first = |v: f32| ((v - REACH) / CELL).clamp(0., SIZE as f32) as usize;
        let last = |v: f32| ((v + REACH) / CELL).clamp(0., SIZE as f32) as usize;
        let scale = SCALE as f32;
        let columns = first(car.x)..last(car.x);
        let mut weights = [0.; SIZE];
        for y in first(car.y)..last(car.y) {
            // In vectors, unlike what follows.
            let down = (y as f32 + 0.5) * CELL - car.y;
            for (x, weight) in weights.iter_mut().enumerate() {
                let across = (x as f32 + 0.5) * CELL - car.x;
                let r2 = across * across + down * down;
                // `min` is a call in WebAssembly.
                let rim = (REACH - r2.sqrt()) / FADE;
                *weight = if rim < 1. { rim } else { 1. } / (1. + (r2 / (NEAR * NEAR)).powi(2));
            }
            for (x, &full) in columns.clone().zip(&weights[columns.clone()]) {
                let d = (Vec2::new(x as f32, y as f32) + 0.5) * CELL - car;
                if d.length_squared() > REACH * REACH { continue; }
                let (u, v) = (COL as f32 - scale * d.dot(left), ROW as f32 - scale * d.dot(ahead));
                if !(1.0..(WIDTH - 2) as f32).contains(&u) || !(1.0..(HEIGHT - 2) as f32).contains(&v) { continue; }
                let i = y * SIZE + x;
                let mut weight = full;
                let mut value = 0.;
                match covered[i] {
                    3 => weight = 2.,
                    2 => {}
                    parked => {
                        let (a, b) = (u as usize, v as usize);
                        let (s, t) = (u - a as f32, v - b as f32);
                        let area = &area[b * WIDTH + a..][..WIDTH + 2];
                        let [a, b, c, d] = [area[0], area[1], area[WIDTH], area[WIDTH + 1]].map(f32::from);
                        let (top, low) = (a + (b - a) * s, c + (d - c) * s);
                        value = (top + (low - top) * t) * (1. / 240.);
                        if parked == 1 { weight *= 0.04; }
                    }
                }
                self.cells[i][0] += weight;
                self.cells[i][1] += weight * value;
            }
        }
    }

    /// Forgets the land and the faces on ground that is road after all.
    pub(super) fn clear(&mut self, road: &Clear) {
        let [dx, dy] = [0, 1].map(|k| road.corner[k] - self.corner[k]);
        for (i, _) in road.cells.iter().enumerate().filter(|c| *c.1 != 0) {
            let (x, y) = ((i % Clear::SIZE) as i32 + dx, (i / Clear::SIZE) as i32 + dy);
            if (0..SIZE as i32).contains(&x) && (0..SIZE as i32).contains(&y) { self.cells[y as usize * SIZE + x as usize][1] = 0.; }
        }
        let corner = self.corner;
        self.returns.retain(|r| {
            let c = (r.at / CELL).floor();
            !road.at([corner[0] + c.x as i32, corner[1] + c.y as i32])
        });
    }

    /// Cells east and south that the faces known so far have to move to lie
    /// where these returns show them.
    pub(super) fn drift(&self, points: &[ObsPoint], pose: &PoseSample) -> Option<[i32; 2]> {
        const NEAR: f32 = 10.;
        const MOST: i32 = 2;
        const ENOUGH: usize = 20;
        /// So much better it has to fit there.
        const GAIN: f32 = 1.05;
        let [car, ahead, left] = self.place(pose);
        let cell = |p: Vec2| (p / CELL).floor().to_array().map(|v| v as i32);
        let new: Vec<_> = points.iter().filter(|p| p.z > 0.6 && (1.4..NEAR * NEAR).contains(&(p.x * p.x + p.y * p.y))).map(|p| cell(car + ahead * p.x + left * p.y)).collect();
        if new.len() < ENOUGH { return None; }
        let index = |[x, y]: [i32; 2]| ((0..SIZE as i32).contains(&x) && (0..SIZE as i32).contains(&y)).then(|| y as usize * SIZE + x as usize);
        let mut known = vec![0_f32; SIZE * SIZE];
        for r in self.returns.iter().filter(|r| r.height > 0.6 && r.at.distance_squared(car) < (NEAR + 1.) * (NEAR + 1.)) {
            if let Some(i) = index(cell(r.at)) { known[i] += 1.; }
        }
        known.iter_mut().for_each(|k| *k = k.sqrt());
        let score = |[x, y]: [i32; 2]| new.iter().filter_map(|c| index([c[0] - x, c[1] - y])).map(|i| known[i]).sum::<f32>();
        let mut best = (score([0; 2]) * GAIN + new.len() as f32 * 0.1, [0; 2]);
        for by in (-MOST..=MOST).flat_map(|y| (-MOST..=MOST).map(move |x| [x, y])) {
            // Along a wall any way is as good: the shortest counts.
            let s = score(by) * (1. - 0.03 * (by[0] as f32).hypot(by[1] as f32));
            if s > best.0 { best = (s, by); }
        }
        (best.1 != [0; 2]).then_some(best.1)
    }

    pub fn edges(&mut self, points: &[ObsPoint], pose: &PoseSample) {
        let [car, ahead, left] = self.place(pose);
        for p in points {
            let r2 = p.x * p.x + p.y * p.y;
            // NaN fails too.
            if !(1.4..REACH * REACH).contains(&r2) || !(-0.8..=3.).contains(&p.z) { continue; }
            let at = car + ahead * p.x + left * p.y;
            self.returns.push(Return { at, height: p.z, weight: 1. / (1. + r2 / (FAR * FAR)), kind: Kind::of(p.color) });
        }
    }
}

/// Ground around the car that is road beyond doubt, whatever was seen
/// before: the car stands on it, or its latest scan shows road there and all
/// around. In a turn on the spot the local pose drifts by a metre or two, and
/// a wall seen before it would stand in the way.
pub(super) struct Clear {
    /// World cell of the first one.
    corner: [i32; 2],
    cells: Vec<u8>,
}

impl Clear {
    /// Cells each way: 8 m around the car.
    const SIZE: usize = 64;
    /// Cells of road all around. The channel is soft over a metre.
    const INSIDE: usize = 3;

    pub(super) fn new(area: &[u8], pose: &PoseSample) -> Self {
        const N: usize = Clear::SIZE;
        let corner = [pose.east, -pose.north].map(|v| (v / f64::from(CELL)).floor() as i32 - N as i32 / 2);
        let [x, y] = corner.map(metres);
        let car = Vec2::new((pose.east - x) as f32, (-pose.north - y) as f32);
        let ahead = Vec2::new(pose.heading.cos() as f32, -pose.heading.sin() as f32);
        let left = Vec2::new(ahead.y, -ahead.x);
        let from_car = |i: usize| (Vec2::new((i % N) as f32, (i / N) as f32) + 0.5) * CELL - car;
        let road: Vec<bool> = (0..N * N).map(|i| {
            let d = from_car(i);
            let (u, v) = (COL as f32 - SCALE as f32 * d.dot(left), ROW as f32 - SCALE as f32 * d.dot(ahead));
            (0. ..WIDTH as f32).contains(&u) && (0. ..HEIGHT as f32).contains(&v) && area[v as usize * WIDTH + u as usize] == 0
        }).collect();
        // Across, then down.
        let shrink = |from: &[bool], step: usize| -> Vec<bool> {
            (0..N * N).map(|i| {
                let k = i / step % N;
                (Self::INSIDE..N - Self::INSIDE).contains(&k) && from[i - Self::INSIDE * step..].iter().step_by(step).take(2 * Self::INSIDE + 1).all(|&r| r)
            }).collect()
        };
        let inside = shrink(&shrink(&road, 1), N);
        let [half, rear, front] = BODY;
        let cells = (0..N * N).map(|i| {
            let d = from_car(i);
            let body = d.perp_dot(ahead).abs() < half && (-rear..front).contains(&d.dot(ahead));
            u8::from(inside[i] || body)
        }).collect();
        Self { corner, cells }
    }

    fn at(&self, cell: [i32; 2]) -> bool {
        let [x, y] = [0, 1].map(|k| cell[k] - self.corner[k]);
        let inside = 0..Self::SIZE as i32;
        inside.contains(&x) && inside.contains(&y) && self.cells[y as usize * Self::SIZE + x as usize] != 0
    }
}

pub(super) fn metres(cell: i32) -> f64 {
    f64::from(cell) * f64::from(CELL)
}

const _: () = assert!(CELL * SIZE as f32 / 2. > REACH);
