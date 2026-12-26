//! What the car has learned about the edges of the road, kept in the plane
//! of its local poses. The inverse drivable area (channel 107) says which
//! side is road, five times a second. The sparse edge returns say where the
//! lip is and how high (`outline`).
//!
//! Evidence is summed per stretch of road driven and whole stretches are
//! forgotten together. What is known at a time depends only on the packets
//! of the last [`KEPT`] stretches, however the viewer got there: playing, a
//! seek and a capture agree exactly. Standing still adds and loses nothing.
//!
//! The local pose drifts, by metres in a turn on the spot. So what is known
//! moves to where the latest returns show it ([`Evidence::drift`]), and what
//! turns out to be road is forgotten ([`Clear`]).
use super::outline::{Fitting, Outline};
use super::profile::{Recent, SCANS};
use super::{off_tracks, ObsPoint};
use crate::analysis::pose::{pose_at, through, PoseSample};
use crate::analysis::route::LocalPose;
use crate::analysis::terrain::{smoothstep, unpack_channel, RasterError, ScanChannel, COL, COUNT, HEIGHT, LAG, ROW, SCALE, SCAN_CLOSE, WIDTH};
use crate::analysis::velocity::ground_velocity;
use crate::log::{Log, Track};
use glam::Vec2;
use std::collections::VecDeque;
use std::rc::Rc;

/// Cells lie on multiples of this in the pose plane, metres.
pub const CELL: f32 = 0.25;
pub const SIZE: usize = 256;
/// Metres driven per stretch, and how many are kept. Both arms of a hairpin
/// fit in with room to spare.
const STRETCH: f64 = 12.;
const KEPT: i64 = 7;
/// A scan counts once the car has moved to another metre or turned to
/// another tenth of a radian since the one before.
const STEP: f64 = 1.;
const TURN: f64 = 0.1;
/// Scans are used this far out, metres. Their errors grow with distance: at
/// `NEAR` one counts half as much as alongside, a return at `FAR`. Many looks
/// back from around the corner must not undo what was seen in passing.
/// They fade over the last `FADE`, or their rims would show as rings.
const REACH: f32 = 28.;
const FADE: f32 = 6.;
const NEAR: f32 = 10.;
const FAR: f32 = 16.;
/// Seconds over which new knowledge replaces old: one scan interval. It
/// starts `LEAD` late, so that fitting the lines and laying them out for the
/// GPU fall on different frames.
pub const EASE: f64 = 0.2;
/// Longest transition on a slow replay. Live keeps the scan interval.
pub const REPLAY_EASE: f64 = 0.56;
const LEAD: f64 = 0.03;
/// A recording's next scan is learned up to this much early, seconds, and
/// lines of so many points at a time: one to two milliseconds on a desktop core.
const SOON: f64 = 0.3;
const POINTS: usize = 200;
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
    fn of(color: u32) -> Self {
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
    corner: [i32; 2],
    /// Per cell the total weight and the part that saw no road.
    pub cells: Vec<[f32; 2]>,
    pub returns: Vec<Return>,
    /// Vehicles seen standing.
    pub parked: Vec<Parked>,
}

/// Metres from the corner, the direction it faces and half its size.
#[derive(Clone, Copy)]
pub struct Parked {
    centre: Vec2,
    axis: Vec2,
    half: Vec2,
    /// How far away it was then, squared.
    range: f32,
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
    fn reset(&mut self, pose: &PoseSample, ahead: f64) {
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

    /// The pose and its forward direction in metres from the corner.
    fn place(&self, pose: &PoseSample) -> (Vec2, Vec2) {
        (self.local([pose.east, pose.north]), Vec2::new(pose.heading.cos() as f32, -pose.heading.sin() as f32))
    }

    fn add(&mut self, other: &Evidence) {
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
    fn unpark(&mut self, covered: &mut Vec<u8>) {
        covered.clear();
        covered.resize(SIZE * SIZE, 0);
        for &p in &self.parked { stamp(covered, p, 1); }
        self.returns.retain(|r| {
            let c = r.at / CELL;
            c.min_element() < 0. || c.max_element() >= SIZE as f32 || covered[c.y as usize * SIZE + c.x as usize] == 0
        });
    }

    /// The ground under vehicles, and whether they move. Remembers the others.
    fn park(&mut self, tracks: &[(Track, bool)], pose: &PoseSample) -> Vec<(Parked, bool)> {
        let (car, ahead) = self.place(pose);
        let left = Vec2::new(ahead.y, -ahead.x);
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
        let (car, ahead) = self.place(pose);
        let left = Vec2::new(ahead.y, -ahead.x);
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
    fn clear(&mut self, road: &Clear) {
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
    fn drift(&self, points: &[ObsPoint], pose: &PoseSample) -> Option<[i32; 2]> {
        const NEAR: f32 = 10.;
        const MOST: i32 = 2;
        const ENOUGH: usize = 20;
        /// So much better it has to fit there.
        const GAIN: f32 = 1.05;
        let (car, ahead) = self.place(pose);
        let left = Vec2::new(ahead.y, -ahead.x);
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
        let (car, ahead) = self.place(pose);
        let left = Vec2::new(ahead.y, -ahead.x);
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
struct Clear {
    /// World cell of the first one.
    corner: [i32; 2],
    cells: Vec<u8>,
}

impl Clear {
    /// Cells each way: 8 m around the car.
    const SIZE: usize = 64;
    /// Cells of road all around. The channel is soft over a metre.
    const INSIDE: usize = 3;

    fn new(area: &[u8], pose: &PoseSample) -> Self {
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

fn metres(cell: i32) -> f64 {
    f64::from(cell) * f64::from(CELL)
}

/// The roadside as known after one scan. Lines and cells are in the scene
/// frame of `origin`, a north-up pose at the centre of the grid.
pub struct Roadside {
    pub origin: PoseSample,
    pub outline: Outline,
    /// Rear axle and forward direction at the scan, in that frame.
    pub axle: Vec2,
    pub facing: Vec2,
    /// When its scan came in, seconds.
    received: f64,
}

#[cfg(test)]
pub(crate) fn test_roadside(origin: PoseSample, outline: Outline) -> Roadside {
    Roadside { origin, outline, axle: Vec2::ZERO, facing: Vec2::NEG_Y, received: 0. }
}

struct Stretch {
    number: i64,
    evidence: Evidence,
}

/// A packet waiting to be added.
#[derive(Clone, Copy)]
struct Step {
    /// Received, seconds.
    time: f64,
    index: usize,
    pose: PoseSample,
    raster: bool,
}

fn stretch(pose: &PoseSample) -> i64 {
    (pose.meters / STRETCH).floor() as i64
}

/// At walking pace `steps` may have no reason to take another scan for
/// a second. Use part of that interval to settle the kerb. Leave room for
/// acceleration and allow for a turn in either direction, including across
/// the heading wrap. These are estimates at receipt, never a future packet.
fn approach(metres: f64, heading: f64, speed: f64, yaw: f64) -> f64 {
    let travel = STEP - metres.rem_euclid(STEP);
    let turn = (heading - (heading / TURN).round() * TURN).abs()
        .min(std::f64::consts::PI - heading.abs()).min(0.1 * TURN);
    let interval = (travel / (speed.abs() + 0.1)).min(turn / yaw.abs().max(0.005));
    (0.8 * interval).clamp(EASE, REPLAY_EASE)
}

#[derive(Default)]
pub struct Memory {
    stretches: VecDeque<Stretch>,
    /// Packets received up to here have been looked at.
    until: Option<f64>,
    /// After each of the last scans, oldest first.
    states: VecDeque<Rc<Roadside>>,
    recent: Recent,
    /// There were others before them.
    more: bool,
    /// Some came after them that nobody asked for.
    skipped: bool,
    /// The next one, from the evidence in `sum`: the car pose and scan.
    fitting: Option<(Fitting, PoseSample, f64)>,
    sum: Option<Evidence>,
    pixels: Vec<u8>,
    covered: Vec<u8>,
    spare: Vec<Evidence>,
}

/// The pose a packet was taken at. Later poses can refine it for as long as
/// a scan stays open, never after.
fn taken(poses: &[LocalPose], received: f64, lag: f64) -> Option<PoseSample> {
    let known = through(poses, received + SCAN_CLOSE);
    let time = received.min(known.first()?.time.max(received - lag));
    pose_at(known, time).filter(|p| p.heading.is_finite())
}

/// When the car will have driven some `metres` more. Without them, the last
/// moment before the poses break or end.
pub fn further(poses: &[LocalPose], time: f64, metres: f64) -> f64 {
    let Some(now) = pose_at(poses, time) else { return time };
    let from = poses.partition_point(|p| p.time <= time);
    let mut last = (time, now.meters);
    for p in poses[from..].iter().take_while(|p| !p.gap) {
        let left = now.meters + metres - last.1;
        if p.meters - last.1 >= left { return last.0 + (p.time - last.0) * left / (p.meters - last.1).max(1e-9); }
        last = (p.time, p.meters);
    }
    last.0
}

/// The steps of one stream received in (`after`, `until`], newest first.
fn steps<'a>(poses: &'a [LocalPose], times: impl Fn(usize) -> f64 + 'a, count: usize, lag: f64, after: f64, raster: bool) -> impl Iterator<Item = Step> + 'a {
    let moved = |a: &PoseSample, b: &PoseSample| {
        let differ = |a: f64, b: f64, step: f64| (a / step).floor() != (b / step).floor();
        differ(a.meters, b.meters, STEP) || differ(a.heading, b.heading, TURN)
    };
    let mut next = count.checked_sub(1).map(|i| (i, taken(poses, times(i), lag)));
    std::iter::from_fn(move || loop {
        let (index, pose) = next?;
        let time = times(index);
        if time <= after { return None; }
        next = index.checked_sub(1).map(|i| (i, taken(poses, times(i), lag)));
        let Some(pose) = pose else { continue };
        if next.and_then(|n| n.1).is_none_or(|p| moved(&p, &pose)) {
            return Some(Step { time, index, pose, raster });
        }
    })
}

fn tracks(log: &Log, time: f64) -> &[Track] {
    log.tracks.sample(time).map_or(&[], |j| log.tracks.items(j))
}

/// The tracks at `time`, and whether each moves.
fn around(log: &Log, time: f64) -> Vec<(Track, bool)> {
    let speed = log.speed.sample(time).map(|&v| f64::from(v));
    let yaw = log.motion.sample(time).map(|m| f64::from(m.yaw_rate));
    tracks(log, time).iter().map(|t| (*t, ground_velocity(t, speed, yaw).is_some_and(|(f, l)| f.hypot(l) > 2.))).collect()
}

/// The returns between two times up to `reach` metres from `centre`, without
/// those off vehicles. No cells.
pub fn gather(log: &Log, centre: &PoseSample, reach: f32, [after, until]: [f64; 2]) -> Evidence {
    let mut evidence = Evidence { corner: [0; 2], cells: vec![], returns: vec![], parked: vec![] };
    evidence.reset(centre, 0.);
    let middle = evidence.local([centre.east, centre.north]);
    let count = log.edges.index_at(until).map_or(0, |i| i + 1);
    for s in steps(through(&log.poses, until), |i| log.edges.time(i), count, 0., after, false) {
        let (car, ahead) = evidence.place(&s.pose);
        let to = middle - car;
        let to = Vec2::new(to.dot(ahead), to.perp_dot(ahead));
        let near: Vec<_> = log.edges.items(s.index).iter().filter(|p| to.distance_squared(Vec2::new(p.x, p.y)) < reach * reach).copied().collect();
        evidence.edges(&off_tracks(&near, tracks(log, s.time)), &s.pose);
        evidence.park(&around(log, s.time), &s.pose);
    }
    evidence.unpark(&mut vec![]);
    evidence
}

impl Memory {
    /// Adds what has arrived by `time`, or starts over from the packets that
    /// still count. Stops short at a raster that has yet to load.
    pub fn follow(&mut self, log: &Log, time: f64) {
        let now = time - SCAN_CLOSE;
        // What it learned early doesn't count yet.
        if self.until.is_some_and(|t| now < t) && self.more && self.count(time) < 2 { self.forget(); }
        if self.until.is_none_or(|t| now >= t) { self.advance(log, time, now); }
        if self.fitting.as_ref().is_some_and(|f| f.2 <= now) { self.fit(usize::MAX); }
        while self.count(time) > 2 {
            self.states.pop_front();
            self.more = true;
        }
    }

    /// The scan of a recording to [`Self::prepare`] for, and when it came in.
    /// After a break in the poses all starts over, but not before.
    pub fn due(&self, log: &Log, time: f64) -> Option<f64> {
        if self.next(time).is_some() { return None; }
        if let Some((_, _, received)) = self.fitting { return Some(received); }
        let until = self.until?;
        let i = log.raster.index_at(until).map_or(0, |i| i + 1);
        let received = (i < log.raster.len()).then(|| log.raster.time(i)).filter(|t| *t < time + SOON)?;
        // A file still loading has it all up to a little before its last pose.
        let loaded = log.poses.last().is_some_and(|p| p.time > received + 2. * SCAN_CLOSE);
        let gap = through(&log.poses, received + SCAN_CLOSE).iter().rev().take_while(|p| p.time > until).any(|p| p.gap);
        (loaded && !gap).then_some(received)
    }

    /// One step towards the state after a scan that is [`Self::due`].
    pub fn prepare(&mut self, log: &Log, received: f64) {
        if self.fitting.is_some() { self.fit(POINTS); } else { self.advance(log, received + SCAN_CLOSE, received); }
    }

    /// How many states were known at `time`.
    fn count(&self, time: f64) -> usize {
        self.states.partition_point(|s| s.received <= time - SCAN_CLOSE)
    }

    /// The state that comes after `time`, if it's [prepared](Self::prepare).
    pub fn next(&self, time: f64) -> Option<&Rc<Roadside>> {
        self.states.get(self.count(time))
    }

    /// Looks at what came in by `now`, with the poses up to `time`.
    fn advance(&mut self, log: &Log, time: f64, now: f64) {
        let poses = through(&log.poses, time);
        // Packets before a break in the poses can't be placed.
        let from = self.until.unwrap_or(f64::NEG_INFINITY);
        let begin = poses.iter().rev().take_while(|p| p.time > from).find(|p| p.gap).map(|p| p.time);
        if begin.is_some() { self.forget(); }
        let after = begin.unwrap_or(from);
        let count = |last: Option<usize>| last.map_or(0, |i| i + 1);
        let scans = count(log.raster.index_at(now));
        let edges = count(log.edges.index_at(now));
        let mut todo: Vec<Step> = vec![];
        let mut oldest = i64::MIN;
        for s in steps(poses, |i| log.raster.time(i), scans, LAG, after, true) {
            // Include the raw profiles needed for the first visible state.
            if todo.len() < SCANS { oldest = stretch(&s.pose) - KEPT + 1; }
            if stretch(&s.pose) < oldest { break; }
            todo.push(s);
        }
        let mut left = todo.len();
        for s in steps(poses, |i| log.edges.time(i), edges, 0., after, false) {
            if oldest == i64::MIN { oldest = stretch(&s.pose) - KEPT; }
            if stretch(&s.pose) < oldest { break; }
            todo.push(s);
        }
        // Load the raster before committing a simultaneous edge packet.
        // Otherwise a cache miss advances `until` past that very scan.
        todo.sort_by(|a, b| a.time.total_cmp(&b.time).then(b.raster.cmp(&a.raster)));
        for (k, s) in todo.iter().enumerate() {
            if s.raster {
                self.pixels.resize(COUNT, 0);
                left -= 1;
                match unpack_channel(log, s.index, ScanChannel::Area, &mut self.pixels) {
                    Ok(true) => {}
                    // Don't block the entire remembered stretch on a
                    // damaged scan. Its later neighbours still count.
                    Ok(false) | Err(RasterError::Malformed) => continue,
                    Err(RasterError::Pending) => {
                        // Ask for the rest as well, or a seek loads one per frame.
                        for s in todo[k..].iter().filter(|s| s.raster) {
                            if let Some(blob) = log.raster.value(s.index).area { log.with_blob(blob, |_| ()); }
                        }
                        return;
                    }
                }
            }
            self.until = Some(s.time);
            let number = stretch(&s.pose);
            if self.stretches.back().is_none_or(|b| b.number < number) {
                while self.stretches.front().is_some_and(|b| b.number <= number - KEPT) {
                    self.spare.extend(self.stretches.pop_front().map(|b| b.evidence));
                }
                let mut evidence = self.spare.pop().unwrap_or_default();
                evidence.reset(&s.pose, STRETCH * 0.5);
                self.stretches.push_back(Stretch { number, evidence });
            }
            if s.raster {
                let road = Clear::new(&self.pixels, &s.pose);
                for part in &mut self.stretches { part.evidence.clear(&road); }
            }
            // A scan lags the returns, so it can still belong to the one before.
            let Some(part) = self.stretches.iter_mut().rfind(|b| b.number == number) else { continue };
            if s.raster {
                part.evidence.scan(&self.pixels, &around(log, s.time), &s.pose, &mut self.covered);
                // Only the last change can still be on its way in.
                if left < SCANS { self.learn(s); } else { (self.skipped, self.fitting) = (true, None); }
            } else {
                let returns = off_tracks(log.edges.items(s.index), tracks(log, s.time));
                // Only its own stretch tells, or a seek would find another
                // drift than playing did. All that is known moves along.
                if let Some([x, y]) = part.evidence.drift(&returns, &s.pose) {
                    for part in &mut self.stretches { part.evidence.corner = [part.evidence.corner[0] + x, part.evidence.corner[1] + y]; }
                }
                let Some(part) = self.stretches.iter_mut().rfind(|b| b.number == number) else { continue };
                part.evidence.edges(&returns, &s.pose);
            }
        }
        self.until = Some(now.max(after));
    }

    fn forget(&mut self) {
        self.spare.extend(self.stretches.drain(..).map(|s| s.evidence));
        self.until = None;
        self.states.clear();
        self.recent = Recent::default();
        (self.more, self.skipped, self.fitting) = (false, false, None);
    }

    fn learn(&mut self, s: &Step) {
        self.fit(usize::MAX);
        let sum = self.sum.get_or_insert_with(Evidence::default);
        sum.reset(&s.pose, 0.);
        for part in &self.stretches { sum.add(&part.evidence); }
        sum.unpark(&mut self.covered);
        self.fitting = Some((Fitting::new(sum), s.pose, s.time));
    }

    /// Goes on with the state of the last scan, by lines of so many `points`.
    fn fit(&mut self, points: usize) {
        let (Some(sum), Some((mut fitting, car, received))) = (&self.sum, self.fitting.take()) else { return };
        if !fitting.step(sum, points) {
            self.fitting = Some((fitting, car, received));
            return;
        }
        if std::mem::take(&mut self.skipped) {
            self.states.clear();
            self.recent = Recent::default();
            self.more = true;
        }
        let [x, y] = sum.corner.map(|c| metres(c + SIZE as i32 / 2));
        let origin = PoseSample { east: x, north: -y, heading: std::f64::consts::FRAC_PI_2, ..car };
        let axle = Vec2::new((car.east - x) as f32, (-car.north - y) as f32);
        let facing = Vec2::new(car.heading.cos() as f32, -car.heading.sin() as f32);
        self.recent.update(sum.corner, received, &mut fitting.lines);
        self.states.push_back(Rc::new(Roadside { origin, outline: fitting.finish(sum), axle, facing, received }));
    }

    pub fn replay_ease(&self, log: &Log, time: f64) -> f64 {
        let count = self.count(time);
        if count < 2 { return EASE; }
        let last = &self.states[count - 1];
        let t = last.received;
        if time - t >= SCAN_CLOSE + LEAD + REPLAY_EASE { return EASE; }
        let (Some(speed), Some(motion)) = (log.speed.sample(t), log.motion.sample(t)) else { return EASE };
        approach(last.origin.meters, last.facing.to_angle().into(), f64::from(*speed) / 3.6, motion.yaw_rate.into())
    }

    /// The roadside at `time` and the one it replaces, with their weights.
    /// `passed` is how far `time` came in the last [`EASE`] seconds of the
    /// viewer: looking ahead, it hardly moves while the car creeps.
    pub fn at(&self, time: f64, passed: f64) -> [Option<(Rc<Roadside>, f32)>; 2] {
        let count = self.count(time);
        let [old, new] = [2, 1].map(|back| count.checked_sub(back).map(|i| self.states[i].clone()));
        let t = new.as_ref().map_or(0., |n| smoothstep(time - (n.received + SCAN_CLOSE + LEAD), 0., passed)) as f32;
        [old.filter(|_| t < 1.).map(|r| (r, 1. - t)), new.map(|r| (r, t))]
    }
}

const _: () = assert!(CELL * SIZE as f32 / 2. > REACH);

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::analysis::barriers::outline::{outline, Face, Lip};
    use crate::analysis::route::add_pose;
    use crate::log::model::{Motion, Scan};

    /// An 11 m wide island between the arms of a hairpin, the road 7 m wide
    /// around it. A wall lines the outside of the first arm, but for a 5 m
    /// driveway. The island has a kerb.
    struct Hairpin {
        seed: u32,
    }

    const SPEED: f64 = 5.;
    const HALF: f32 = 5.5;
    const ROAD: f32 = 7.;
    const WALL_TOP: f32 = 1.2;

    #[test]
    fn slow_paving_settles_before_a_turn_or_a_new_metre() {
        for direction in [-1., 1.] {
            let duration = |m, heading, v, yaw| approach(m, heading * direction, v * direction, yaw * direction);
            assert_eq!(duration(0., 0.05, 0., 0.), REPLAY_EASE);
            assert!((0.36..0.42).contains(&duration(3.25, 0.05, 1.4, 0.002)));
            assert_eq!(duration(3.8, 0.05, 1.4, 0.), EASE);
            assert_eq!(duration(0., 0.05, 5., 0.), EASE);
            assert_eq!(duration(0., 0.05, 0., 0.08), EASE);
            assert_eq!(duration(0., 0.0999, 0., 0.002), EASE);
            assert_eq!(duration(0., std::f64::consts::PI, 0., 0.), EASE);
        }
    }

    /// Metres past the inner edge of the road, x east and y south. The tip
    /// points north at the origin.
    fn past(p: Vec2) -> f32 {
        if p.y > 0. { p.x.abs() - HALF } else { p.length() - HALF }
    }

    /// Not road, metres past the nearest edge.
    fn land(p: Vec2) -> f32 {
        let d = past(p);
        (-d).max(d - ROAD)
    }

    impl Hairpin {
        fn random(&mut self) -> f32 {
            self.seed = self.seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (self.seed >> 8) as f32 / (1 << 24) as f32
        }

        fn noise(&mut self, size: f32) -> f32 {
            (self.random() + self.random() + self.random() - 1.5) * size
        }

        /// Where the car is at `t`: north up the west arm, around the tip and
        /// south down the east one.
        fn pose(t: f64) -> PoseSample {
            use std::f64::consts::{FRAC_PI_2, PI};
            let centre = f64::from(HALF + ROAD * 0.5);
            let s = t * SPEED;
            let around = (s - 40.) / centre;
            let [east, north, heading] = if around < 0. {
                [-centre, s - 40., FRAC_PI_2]
            } else if around < PI {
                [-centre * around.cos(), centre * around.sin(), FRAC_PI_2 - around]
            } else {
                [centre, 40. + PI * centre - s, -FRAC_PI_2]
            };
            PoseSample { time: t, east, north, heading, meters: s, gap: false }
        }

        fn drive(&mut self) -> Log {
            let mut log = Log::default();
            let (mut raster, mut edges) = (0.2, 0.4);
            for i in 0..1080 {
                let t = i as f64 * 0.02;
                let at = Self::pose(t);
                add_pose(&mut log.poses, t, 1, at.east as f32, at.north as f32, at.heading as f32);
                log.speed.push(t, 3.6 * SPEED as f32);
                log.motion.push(t, Motion::default());
                if t >= raster {
                    self.scan(&mut log, t);
                    raster += 0.22;
                }
                if t >= edges {
                    self.edges(&mut log, t, &at);
                    edges += 1.2;
                }
                log.duration = t;
            }
            log
        }

        fn world(at: &PoseSample, forward: f32, left: f32) -> Vec2 {
            let (s, c) = (at.heading.sin() as f32, at.heading.cos() as f32);
            Vec2::new(at.east as f32 + c * forward - s * left, -(at.north as f32 + s * forward + c * left))
        }

        fn scan(&mut self, log: &mut Log, t: f64) {
            // The channel is soft over a metre, and softer and off by more
            // the further out. Taken a little before it arrives.
            let at = Self::pose(t - LAG);
            let (bias, tilt) = (self.noise(0.25), self.noise(0.03));
            let mut area = vec![0u8; COUNT];
            for row in 0..HEIGHT {
                for col in 0..WIDTH {
                    let (f, l) = ((ROW as f32 - row as f32) / SCALE as f32, (COL as f32 - col as f32) / SCALE as f32);
                    let p = Self::world(&at, f, l);
                    let far = f.hypot(l);
                    let wrong = bias * (0.3 + far / 12.) + tilt * far * (l * 0.3).sin();
                    area[row * WIDTH + col] = (70. + (land(p) + wrong + self.noise(0.1)) * 200. / (1. + far * 0.03)).clamp(0., 240.) as u8;
                }
            }
            // One literal run is a valid block.
            let mut packed = vec![0xf0];
            let mut rest = COUNT - 15;
            while rest >= 255 { packed.push(255); rest -= 255; }
            packed.push(rest as u8);
            packed.extend(area);
            let (value, area) = (log.blobs.add(&[]), log.blobs.add(&packed));
            log.raster.push(t, Scan { frame: 0, value, area: Some(area), feature: None });
        }

        fn edges(&mut self, log: &mut Log, t: f64, at: &PoseSample) {
            let mut add = |s: &mut Self, p: Vec2, z: f32| {
                let d = p - Self::world(at, 0., 0.);
                let (sin, cos) = (at.heading.sin() as f32, at.heading.cos() as f32);
                // A fifth of the returns are missing, sometimes a stretch.
                if d.length() > 26. || s.random() < 0.2 || (p.y * 0.3 + t as f32 * 2.).sin() > 0.9 { return; }
                let (e, n) = (d.x + s.noise(0.15), -d.y + s.noise(0.15));
                log.edges.stage(ObsPoint { x: cos * e + sin * n, y: cos * n - sin * e, z: z + s.noise(0.08), color: 0 }).unwrap();
            };
            for i in 0..100 {
                let y = i as f32 * 0.4;
                for x in [-HALF, HALF] { add(self, Vec2::new(x, y), 0.14); }
                if !(12.0..17.).contains(&y) { add(self, Vec2::new(-HALF - ROAD, y), WALL_TOP); }
            }
            for i in 0..44 {
                let a = i as f32 * std::f32::consts::PI / 44.;
                add(self, HALF * Vec2::new(a.cos(), -a.sin()), 0.14);
            }
            // Cars parked against the kerb of the island, a little into the road.
            for y in [20., 26.] {
                for i in 0..12 { add(self, Vec2::new(HALF + 1.9, y + i as f32 * 0.4), 0.9); }
                let d = Vec2::new(HALF + 0.95, y + 2.2) - Self::world(at, 0., 0.);
                let (sin, cos) = (at.heading.sin() as f32, at.heading.cos() as f32);
                log.tracks.stage(Track {
                    x: cos * d.x - sin * d.y, y: -cos * d.y - sin * d.x, yaw: (at.heading - std::f64::consts::FRAC_PI_2) as f32,
                    width: 1.9, height: 1.5, length: 4.6, vx: -5., vy: 0., id: y as u16, alert: Default::default(), kind: 1, indicator: None,
                }).unwrap();
            }
            log.edges.commit(t, ());
            log.tracks.commit(t, ());
        }
    }

    fn known(memory: &Memory, time: f64) -> (Vec2, Rc<Roadside>) {
        let side = memory.at(time, EASE)[1].clone().unwrap().0;
        (Vec2::new(side.origin.east as f32, -side.origin.north as f32), side)
    }

    fn quantile(values: &mut [f32], part: f32) -> f32 {
        values.sort_by(f32::total_cmp);
        values[((values.len() - 1) as f32 * part) as usize]
    }

    /// The nearest distance from `p` to a line of `side`.
    fn off(p: Vec2, shift: Vec2, side: &Roadside) -> f32 {
        side.outline.lines.iter().flat_map(|l| l.windows(2)).map(|w| {
            let (a, ab) = (w[0].at + shift, w[1].at - w[0].at);
            p.distance(a + ab * ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.))
        }).fold(f32::INFINITY, f32::min)
    }

    /// How far the outline within `reach` moves with each scan, and how far
    /// it is from the truth.
    #[test]
    fn a_noisy_hairpin_holds_still_and_true() {
        let log = Hairpin { seed: 7 }.drive();
        let mut memory = Memory::default();
        let mut last: Option<(Vec2, Rc<Roadside>)> = None;
        let (mut moved, mut wrong, mut scans) = (vec![], vec![], 0);
        let mut t = 0.;
        while t < log.duration {
            memory.follow(&log, t);
            t += 0.02;
            if memory.states.is_empty() { continue; }
            let (shift, side) = known(&memory, t);
            if last.as_ref().is_some_and(|l| Rc::ptr_eq(&l.1, &side)) { continue; }
            let car = pose_at(&log.poses, t).map(|p| Vec2::new(p.east as f32, -p.north as f32)).unwrap();
            for p in side.outline.lines.iter().flatten().filter(|p| p.sure > 0.5 && (p.at + shift).distance(car) < 16.) {
                let at = p.at + shift;
                // The parked cars hide the kerb behind them.
                let parked = at.x > 0. && (18. ..33.).contains(&at.y);
                if !parked { wrong.push(land(at).abs()); }
                if let Some((shift, last)) = last.as_ref().filter(|_| scans > 10) { moved.push(off(at, *shift, last)); }
            }
            scans += 1;
            last = Some((shift, side));
        }
        assert!(scans > 80);
        let [m, m95, m99, w, w95] = [quantile(&mut moved, 0.5), quantile(&mut moved, 0.95), quantile(&mut moved, 0.99), quantile(&mut wrong, 0.5), quantile(&mut wrong, 0.95)];
        eprintln!("moves {:.1} cm a scan (95 %: {:.1}, 99 %: {:.1}), off by {:.1} cm (95 %: {:.1})", m * 100., m95 * 100., m99 * 100., w * 100., w95 * 100.);
        assert!(m < 0.01 && m95 < 0.05 && m99 < 0.12);
        assert!(w < 0.06 && w95 < 0.15);
    }

    /// Probe the same physical cross sections after each refit. Comparing
    /// vertex numbers would count resampling as movement and miss a face
    /// that disappeared altogether.
    #[test]
    fn fixed_sections_survive_a_pass_a_pause_and_another_pass() {
        use crate::analysis::barriers::faces;
        let log = Hairpin { seed: 7 }.drive();
        let pass = |stride: i32| {
            let mut memory = Memory::default();
            let mut observations = vec![];
            let mut previous = None;
            for frame in (0..=300).step_by(stride as usize) {
                let t = f64::from(frame) / 50.;
                memory.follow(&log, t);
                if frame < 150 { continue; }
                let (shift, state) = known(&memory, t);
                if frame == 200 {
                    for _ in 0..60 {
                        memory.follow(&log, t);
                        assert!(Rc::ptr_eq(&known(&memory, t).1, &state));
                    }
                }
                if previous == Some(state.received) { continue; }
                previous = Some(state.received);
                let runs = faces(state.outline.lines.iter(), false);
                let sample = |south: f64| {
                    let y = south - f64::from(shift.y);
                    runs.iter().find_map(|run| run.line.windows(2).find_map(|w| {
                        let (a, b) = (w[0], w[1]);
                        let u = (y - a.z) / (b.z - a.z);
                        let x = a.x + u * (b.x - a.x) + f64::from(shift.x);
                        if !(0. ..=1.).contains(&u) || x >= -10. { return None; }
                        let h = a.h + u * (b.h - a.h);
                        Some((x, h, run.face))
                    }))
                };
                if t >= 4. { assert_eq!(sample(14.5), None, "driveway at {t}"); }
                let readings = [20., 22., 24.].map(|y| sample(y).unwrap_or_else(|| panic!("wall lost at {t}, {y}")));
                for (x, h, face) in readings {
                    assert!((x + f64::from(HALF + ROAD)).abs() < 0.2 && (h - f64::from(WALL_TOP)).abs() < 0.15);
                    assert!(matches!(face, Face::Wall | Face::Low));
                }
                observations.push((state.received, readings));
            }
            observations
        };
        let seen = pass(1);
        assert!(seen.len() >= 10);
        assert_eq!(seen, pass(5));
        for pair in seen.windows(2) {
            for (a, b) in pair[0].1.iter().zip(pair[1].1) {
                assert!((a.0 - b.0).abs() < 0.1 && (a.1 - b.1).abs() < 0.1, "{a:?} → {b:?}");
            }
        }
    }

    #[test]
    fn walls_on_both_arms_leave_the_tip_of_the_island_open() {
        // Plants all over the island return as much as a wall would.
        let mut evidence = Evidence::default();
        for (i, c) in evidence.cells.iter_mut().enumerate() {
            let p = (Vec2::new((i % SIZE) as f32, (i / SIZE) as f32) + 0.5) * CELL - 32.;
            *c = [1., (0.29 - (if p.y > 0. { p.x.abs() } else { p.length() } - 4.) * 0.8).clamp(0., 1.)];
        }
        let mut add = |x: f32, y: f32, height: f32| evidence.returns.extend([Return { at: Vec2::new(x, y) + 32., height, weight: 0.9, kind: Kind::Solid }; 2]);
        for k in 0..60 {
            let y = 1. + k as f32 * 0.25;
            for x in [-4., 4.] { add(x, y, 1.2); }
            for x in -6..=6 { add(x as f32 * 0.5, y - 2.5, 1.3); }
        }
        for k in 0..=50 {
            let (s, c) = (k as f32 * std::f32::consts::PI / 50.).sin_cos();
            add(-4. * c, -4. * s, 0.12);
        }
        let known = outline(&evidence);
        let line: Vec<_> = known.lines.iter().flatten().collect();
        assert!(line.iter().any(|p| p.at.y < -3.7));
        assert!(line.iter().filter(|p| p.at.y < -1.5).all(|p| p.height < 0.25));
        assert!(line.iter().filter(|p| (4.0..12.).contains(&p.at.y)).all(|p| p.height > 1.));
    }

    #[test]
    fn both_arms_make_one_island_with_a_wall_only_where_it_was_measured() {
        let log = Hairpin { seed: 3 }.drive();
        let mut memory = Memory::default();
        memory.follow(&log, 13.5);
        let (shift, side) = known(&memory, 13.5);
        // One line runs down both sides of the island.
        let inner = side.outline.lines.iter().find(|l| l.iter().any(|p| past(p.at + shift).abs() < 0.4 && p.at.y + shift.y < -4.)).unwrap();
        let reaches = |x: f32| inner.iter().any(|p| ((p.at + shift) - Vec2::new(x, 8.)).length() < 0.6);
        assert!(reaches(-HALF) && reaches(HALF));
        assert!(inner.iter().all(|p| p.height < 0.25));
        // One kerb all the way, and none at the wall, its ends or its gap.
        let past_wall = |p: &&Lip| (past(p.at + shift) - ROAD).abs() < 0.3 && p.at.x + shift.x < 0. && (2.0..22.).contains(&(p.at.y + shift.y));
        assert!(inner.iter().filter(|p| p.at.y + shift.y < 14.).all(|p| p.kerb > 0.9));
        assert!(side.outline.lines.iter().flatten().filter(past_wall).all(|p| p.kerb < 0.1));
        let wall: Vec<Lip> = side.outline.lines.iter().flatten().filter(|p| p.height > 0.25).copied().collect();
        assert!(wall.iter().all(|p| (past(p.at + shift) - ROAD).abs() < 0.3 && p.at.x + shift.x < 0.));
        let along = |lo: f32, hi: f32| wall.iter().filter(|p| (lo..hi).contains(&(p.at.y + shift.y))).map(|p| p.height).collect::<Vec<_>>();
        let solid = along(2., 11.);
        assert!(solid.len() > 14 && solid.iter().all(|h| (h - WALL_TOP).abs() < 0.12), "{solid:?}");
        assert!(along(13., 16.).is_empty());
    }

    #[test]
    fn playing_and_seeking_agree() {
        let log = Hairpin { seed: 11 }.drive();
        let mut played = Memory::default();
        let mut t = 0.;
        for at in [6.03, 9.5, 13.31, 17.9] {
            while t < at {
                played.follow(&log, t);
                t += 0.05;
            }
            played.follow(&log, at);
            let mut sought = Memory::default();
            sought.follow(&log, at);
            for (a, b) in played.at(at, EASE).into_iter().zip(sought.at(at, EASE)) {
                assert_eq!(a.is_some(), b.is_some());
                let (Some((a, u)), Some((b, v))) = (a, b) else { continue };
                assert!(u == v && a.origin == b.origin && a.outline.lines == b.outline.lines && a.outline.known == b.outline.known);
            }
        }
        // So does one that learns early, also after steps back and jumps.
        let (mut early, mut plain) = (Memory::default(), Memory::default());
        let mut ready = 0;
        for i in 0..700 {
            let t = match i { 0..300 => 0.05 * i as f64, 300..320 => 14. - 0.05 * (i - 300) as f64, 320..400 => 13. + 0.02 * (i - 320) as f64, _ => 4. + 0.04 * (i - 400) as f64 };
            for memory in [&mut early, &mut plain] { memory.follow(&log, t); }
            for (a, b) in early.at(t, EASE).into_iter().zip(plain.at(t, EASE)) {
                assert_eq!(a.as_ref().map(|a| a.1), b.as_ref().map(|b| b.1), "{t}");
                let (Some((a, _)), Some((b, _))) = (a, b) else { continue };
                assert!(a.received == b.received && a.outline.lines == b.outline.lines && a.outline.known == b.outline.known, "{t}");
            }
            for _ in 0..i % 4 {
                if let Some(scan) = early.due(&log, t) { early.prepare(&log, scan); }
            }
            ready += usize::from(early.next(t).is_some());
        }
        assert!(ready > 300, "{ready}");
        // Nothing yet to come shows.
        let mut early = Memory::default();
        let mut cut = Hairpin { seed: 11 }.drive();
        cut.poses.retain(|p| p.time <= 9.5);
        early.follow(&cut, 9.5);
        played.follow(&log, 9.5);
        assert!(known(&early, 9.5).1.outline.lines == known(&played, 9.5).1.outline.lines);
    }

    /// The packets of `log` received from `since` on, as in a new window.
    fn later(log: &Log, since: f64) -> Log {
        let mut next = Log::default();
        next.poses.extend(log.poses.iter().filter(|p| p.time >= since - 0.2));
        for i in 0..log.raster.len() {
            if log.raster.time(i) < since { continue; }
            let area = log.raster.value(i).area.and_then(|b| log.blob(b)).unwrap();
            let (value, area) = (next.blobs.add(&[]), next.blobs.add(area));
            next.raster.push(log.raster.time(i), Scan { frame: 0, value, area: Some(area), feature: None });
        }
        for i in (0..log.edges.len()).filter(|&i| log.edges.time(i) >= since) {
            for &p in log.edges.items(i) { next.edges.stage(p).unwrap(); }
            for &t in log.tracks.items(i) { next.tracks.stage(t).unwrap(); }
            next.edges.commit(log.edges.time(i), ());
            next.tracks.commit(log.tracks.time(i), ());
        }
        for i in (0..log.speed.len()).filter(|&i| log.speed.time(i) >= since) {
            next.speed.push(log.speed.time(i), *log.speed.value(i));
            next.motion.push(log.speed.time(i), Motion::default());
        }
        next
    }

    #[test]
    fn a_new_live_window_knows_what_the_last_one_did() {
        let log = Hairpin { seed: 9 }.drive();
        let mut whole = Memory::default();
        whole.follow(&log, 17.);
        let mut handed = Memory::default();
        for (from, until) in [(0., 6.4), (5.3, 11.27), (10.2, 17.)] { handed.follow(&later(&log, from), until); }
        assert!(known(&whole, 17.).1.outline.lines == known(&handed, 17.).1.outline.lines);
        // The last window alone knows less.
        let mut alone = Memory::default();
        alone.follow(&later(&log, 10.2), 17.);
        assert!(known(&whole, 17.).1.outline.lines != known(&alone, 17.).1.outline.lines);
    }

    #[test]
    fn without_returns_the_edge_is_left_to_the_map() {
        let mut log = Hairpin { seed: 2 }.drive();
        log.edges = Default::default();
        let mut memory = Memory::default();
        memory.follow(&log, 13.5);
        let side = known(&memory, 13.5).1;
        assert!(side.outline.faces.is_empty() && side.outline.lines.iter().flatten().count() > 100);
        assert!(side.outline.lines.iter().flatten().all(|p| (p.sure, p.height, p.kerb) == (0., 0., 0.)));
    }

    #[test]
    fn a_parked_car_leaves_no_returns_from_before_it_was_tracked() {
        let whole = Hairpin { seed: 4 }.drive();
        let mut log = later(&whole, 0.);
        log.tracks = Default::default();
        for i in (0..whole.tracks.len()).filter(|&i| whole.tracks.time(i) > 14.) {
            for &t in whole.tracks.items(i) { log.tracks.stage(t).unwrap(); }
            log.tracks.commit(whole.tracks.time(i), ());
        }
        let mut memory = Memory::default();
        let mut off_cars = |t: f64| {
            memory.follow(&log, t);
            let sum = memory.sum.as_ref().unwrap();
            let corner = Vec2::new(metres(sum.corner[0]) as f32, metres(sum.corner[1]) as f32);
            sum.returns.iter().map(|r| r.at + corner).filter(|p| (p.x - HALF - 1.9).abs() < 0.3 && ((20.2..24.2).contains(&p.y) || (26.2..30.2).contains(&p.y))).count()
        };
        assert!(off_cars(13.5) > 20);
        assert_eq!(off_cars(17.), 0);
    }

    /// A straight edge with land to the east, 32 m in, and returns at it.
    fn edge(heights: impl Fn(f32) -> Vec<f32>) -> Vec<Lip> {
        let mut evidence = Evidence::default();
        for (i, c) in evidence.cells.iter_mut().enumerate() {
            *c = [1., (0.29 + ((i % SIZE) as f32 * CELL + 0.125 - 32.) * 0.8).clamp(0., 1.)];
        }
        for k in 0..160 {
            let y = 12. + k as f32 * 0.25;
            evidence.returns.extend(heights(y).into_iter().map(|height| Return { at: Vec2::new(32., y), height, weight: 0.9, kind: Kind::Solid }));
        }
        let known = outline(&evidence);
        assert_eq!(known.lines.len(), 1);
        known.lines[0].iter().copied().filter(|p| p.at.y.abs() < 17.).collect()
    }

    #[test]
    fn a_wall_goes_on_behind_a_parked_car_only_where_returns_show_it() {
        let wall = |behind: bool| {
            let mut evidence = Evidence::default();
            for (i, c) in evidence.cells.iter_mut().enumerate() {
                let (x, y) = ((i % SIZE) as f32 * CELL + 0.125, (i / SIZE) as f32 * CELL + 0.125);
                // The car hides the edge, so the guess runs in front of it.
                let shade = if (28.0..36.).contains(&y) { 0.8 } else { 0. };
                *c = [if shade > 0. { 0.05 } else { 1. }, (0.29 + (x - 32. + shade) * 0.8).clamp(0., 1.)];
            }
            for k in 0..160 {
                let y = 12. + k as f32 * 0.25;
                let hidden = (28.0..36.).contains(&y);
                if !hidden || behind { evidence.returns.extend([Return { at: Vec2::new(32., y), height: 1.4, weight: 0.9, kind: Kind::Solid }; 2]); }
            }
            evidence.parked.push(Parked { centre: Vec2::new(30.5, 32.), axis: Vec2::Y, half: Vec2::new(2.7, 1.2), range: 0. });
            let line = outline(&evidence).lines[0].clone();
            line.into_iter().filter(|p| p.at.y.abs() < 14.).collect::<Vec<_>>()
        };
        let whole = wall(true);
        assert!(whole.iter().all(|p| p.height > 1.2 && p.at.x.abs() < 0.3), "{:?}", whole.iter().map(|p| (p.at, p.height)).collect::<Vec<_>>());
        assert!(wall(false).iter().filter(|p| p.at.y.abs() < 1.5).all(|p| p.height < 0.25));
    }

    #[test]
    fn sparse_posts_along_a_kerb_do_not_connect_two_walls() {
        // The same high point can appear in every packet. Several metres
        // of consistent low returns between two walls still mean a gap.
        for shift in 0..4 {
            let line = edge(|y| {
                if !(26.0..38.).contains(&y) { return vec![1.5; 3]; }
                let mut values = vec![0.12; 5];
                if (y * 4.) as usize % 4 == shift { values.push(1.4); }
                values
            });
            assert!(line.iter().filter(|p| p.at.y.abs() > 10.).all(|p| p.height > 1.2));
            assert!(line.iter().filter(|p| p.at.y.abs() < 4.).all(|p| p.height < 0.25));
        }
    }

    #[test]
    fn a_refuge_is_kerbed_and_a_speck_is_not_drawn() {
        let island = |half: Vec2| {
            let mut evidence = Evidence::default();
            for (i, c) in evidence.cells.iter_mut().enumerate() {
                let q = ((Vec2::new((i % SIZE) as f32, (i / SIZE) as f32) + 0.5) * CELL - 32.).abs() - half;
                let outside = if q.max_element() < 0. { q.max_element() } else { q.max(Vec2::ZERO).length() };
                *c = [1., (0.29 - outside * 0.8).clamp(0., 1.)];
            }
            for k in 0..400 {
                let (s, c) = (k as f32 * std::f32::consts::TAU / 400.).sin_cos();
                evidence.returns.push(Return { at: Vec2::splat(32.) + (Vec2::new(c, s) * 9.).clamp(-half, half), height: 0.1, weight: 0.9, kind: Kind::Solid });
            }
            outline(&evidence)
        };
        let refuge = island(Vec2::new(0.9, 2.5));
        assert!(refuge.lines.len() == 1 && refuge.lines[0].iter().all(|p| p.sure > 0.9 && p.kerb > 0.9));
        assert!(island(Vec2::new(0.35, 2.5)).lines.iter().flatten().all(|p| p.sure < 0.1 && p.kerb < 0.1));
        // A large one is planted unless its own returns show a kerb.
        assert!(island(Vec2::splat(4.)).lines[0].iter().any(|p| p.kerb > 0.9));
    }

    #[test]
    fn a_wall_is_solid_and_people_in_front_of_a_kerb_are_not() {
        let near = |p: &&Lip| p.at.y.abs() < 1.5;
        let crowd = |y: f32| (28.5..35.5).contains(&y);
        let wall = edge(|y| vec![if crowd(y) { 0.8 } else { 0.14 }; 2]);
        assert!(wall.iter().filter(near).all(|p| (p.height - 0.8).abs() < 0.1 && p.kerb < 0.1));
        let people = edge(|y| if crowd(y) { vec![0.14, 1.5] } else { vec![0.14; 2] });
        assert!(people.iter().all(|p| p.height < 0.25), "{:?}", people.iter().map(|p| p.height).collect::<Vec<_>>());
        // The pavement along a kerb goes on past a gap in the returns, but a
        // few raised metres are none.
        let gap = edge(|y| if (30.0..32.5).contains(&y) { vec![] } else { vec![0.14; 2] });
        assert!(gap.iter().all(|p| p.kerb > 0.9));
        let few = edge(|y| vec![if (30.0..34.0).contains(&y) { 0.14 } else { 0. }; 2]);
        assert!(few.iter().all(|p| p.kerb < 0.1));
    }

    #[test]
    fn a_wall_well_behind_the_kerb_is_kept_apart() {
        // One row of returns 3.5 m behind it, and a height map a metre apart.
        let behind = |height: f32, scatter: f32, ground: fn(f32) -> Option<f32>| {
            let mut evidence = Evidence::default();
            for (i, c) in evidence.cells.iter_mut().enumerate() {
                *c = [1., (0.29 + ((i % SIZE) as f32 * CELL + 0.125 - 32.) * 0.8).clamp(0., 1.)];
            }
            for k in 0..160 {
                let (y, off) = (12. + k as f32 * 0.25, scatter * ((k * 37 % 16) as f32 / 8. - 1.));
                evidence.returns.extend([(32., 0.14), (35.5 + off, height)].map(|(x, height)| Return { at: Vec2::new(x, y), height, weight: 0.9, kind: Kind::Solid }));
            }
            for (y, d) in (0..40).flat_map(|y| (0..6).map(move |d| (y as f32, d as f32))) {
                evidence.returns.extend(ground(d).map(|height| Return { at: Vec2::new(32.4 + d, 12. + y), height, weight: 0.9, kind: Kind::Solid }));
            }
            let known = outline(&evidence);
            assert!(known.faces.is_empty() && known.lines.iter().flatten().all(|p| p.height < 0.25));
            known.far.into_iter().flatten().filter(|p| p.at.y.abs() < 15.).collect::<Vec<_>>()
        };
        let wall = behind(1.5, 0., |_| None);
        assert!(wall.len() > 50 && wall.iter().all(|p| (p.at.x - 3.5).abs() < 0.2), "{wall:?}");
        // A rail or a kerb there is nothing, nor is what grows here and there.
        assert!(behind(0.8, 0., |_| None).is_empty() && behind(1.5, 1.6, |_| Some(0.2)).is_empty());
        // A bank or a pier shows on the map alone.
        let bank = behind(0.2, 0., |d| Some(if d < 2. { 0.2 } else { 1.5 }));
        assert!(bank.len() > 50 && bank.iter().all(|p| (p.at.x - 2.6).abs() < 0.4 && p.height > 2.), "{bank:?}");
    }

    #[test]
    fn a_wall_seen_in_passing_outlasts_many_looks_back() {
        // Alongside it shows its height. From 11 m away only its foot returns.
        let mut evidence = Evidence::default();
        let car = |east: f64, north: f64| PoseSample { time: 0., east, north, heading: std::f64::consts::FRAC_PI_2, meters: 0., gap: false };
        evidence.reset(&car(0., 0.), 0.);
        for (i, c) in evidence.cells.iter_mut().enumerate() {
            *c = [1., (0.29 + ((i % SIZE) as f32 * CELL + 0.125 - 35.) * 0.8).clamp(0., 1.)];
        }
        let mut look = |east: f32, north: f32, height: f32| {
            let points: Vec<_> = (-16..=16).map(|k| ObsPoint { x: 0.5 * k as f32, y: east - 3., z: height, color: 0xffe4c4 }).collect();
            evidence.edges(&points, &car(east.into(), north.into()));
        };
        for k in 0..11 { look(0., 2. * k as f32 - 10., 1.3); }
        for k in 0..14 { look(-8., 1.5 * k as f32 - 10., 0.15); }
        let known = outline(&evidence);
        let wall: Vec<_> = known.lines.iter().flatten().filter(|p| p.at.y.abs() < 8.).collect();
        assert!(wall.len() > 20 && wall.iter().all(|p| p.height > 1.1), "{wall:?}");
    }

    #[test]
    fn a_wall_is_straight_and_ends_square() {
        // The drivable area wavers and rounds a corner off. Returns fill the
        // land behind the wall, and its kerb goes on.
        let mut evidence = Evidence::default();
        for (i, c) in evidence.cells.iter_mut().enumerate() {
            let at = (Vec2::new((i % SIZE) as f32, (i / SIZE) as f32) + 0.5) * CELL - 32.;
            let edge = 0.3 * (at.y * 0.7).sin() + 0.08 * (at.y.abs() - 6.).max(0.);
            *c = [1., (0.29 + (at.x - edge) * 0.6).clamp(0., 1.)];
        }
        for k in 0..240 {
            let y = k as f32 * 0.25 - 30.;
            for row in 0..5 {
                evidence.returns.push(Return { at: Vec2::new(32. + 0.4 * row as f32, 32. + y), height: if y.abs() < 9. { 1.3 } else { 0.14 }, weight: 0.9, kind: Kind::Solid });
            }
        }
        let known = outline(&evidence);
        let wall: Vec<_> = known.lines.iter().flatten().filter(|p| p.height > 0.3).collect();
        let reach = |pick: fn(f32, f32) -> f32| wall.iter().map(|p| p.at.y).reduce(pick).unwrap();
        assert!((reach(f32::min) + 9.).abs() < 1.1 && (reach(f32::max) - 9.).abs() < 1.1, "{wall:?}");
        assert!(wall.iter().all(|p| p.at.x.abs() < 0.2 && p.height > 1.1), "{wall:?}");
        let bends = wall.windows(3).map(|w| (w[0].at - 2. * w[1].at + w[2].at).length()).fold(0., f32::max);
        assert!(bends < 0.03, "{bends}");
    }

    #[test]
    fn a_low_face_on_a_strip_between_two_roads_is_no_wall() {
        // Land from 32 m in the east on, `wide` metres of it, with one height
        // to either side of the car.
        let told = |wide: f32, heights: [f32; 2]| {
            let mut evidence = Evidence::default();
            for (i, c) in evidence.cells.iter_mut().enumerate() {
                let x = (i % SIZE) as f32 * CELL + 0.125 - 32.;
                *c = [1., (0.29 + x.min(wide - x) * 0.8).clamp(0., 1.)];
            }
            evidence.returns.extend((0..200).map(|k| Return { at: Vec2::new(32., 8. + k as f32 * 0.25), height: heights[k / 100], weight: 0.9, kind: Kind::Solid }));
            let known = outline(&evidence);
            let faces: Vec<_> = known.lines.iter().flatten().filter(|p| p.height > 0.5 && p.at.y.abs() < 17.).map(|p| p.face).collect();
            assert!(faces.len() > 60 && faces.iter().all(|f| *f == faces[0]), "{wide} {heights:?}: {faces:?}");
            faces[0]
        };
        assert_eq!(told(2.5, [1.; 2]), Face::Planting);
        assert_eq!(told(12., [1.; 2]), Face::Low);
        // At the height of a beam it is a guard rail, and so is any that low
        // that runs on this far.
        assert_eq!([told(2.5, [0.7; 2]), told(12., [0.9; 2])], [Face::Rail; 2]);
        assert_eq!(told(2.5, [1.4; 2]), Face::Wall);
        // A wall that runs out low is still that wall.
        assert_eq!(told(2.5, [1.4, 1.]), Face::Wall);
    }

    #[test]
    fn the_returns_class_tells_a_wall_from_a_site_fence_and_a_bare_edge() {
        // One return in `every` is of another kind, but for `plain` metres.
        let line = |kind: Kind, every: usize, most: Kind, plain: [f32; 2]| {
            let mut evidence = Evidence::default();
            for (i, c) in evidence.cells.iter_mut().enumerate() {
                *c = [1., (0.29 + ((i % SIZE) as f32 * CELL + 0.125 - 32.) * 0.8).clamp(0., 1.)];
            }
            evidence.returns.extend((0..320).map(|k| {
                let y = k as f32 * 0.125 - 20.;
                Return { at: Vec2::new(32., 32. + y), height: 1.5, weight: 0.9, kind: if k % every == 0 && !(plain[0]..plain[1]).contains(&y) { kind } else { most } }
            }));
            let lines = outline(&evidence).lines;
            let faces: Vec<_> = lines[0].iter().filter(|p| p.at.y.abs() < 15.).map(|p| p.face).collect();
            assert!(lines[0].iter().filter(|p| p.at.y.abs() < 15.).all(|p| p.height > 2.));
            faces
        };
        let told = |kind, every, most| {
            let faces = line(kind, every, most, [0.; 2]);
            assert!(faces.iter().all(|f| *f == faces[0]));
            faces[0]
        };
        // Its own things need not show all along a fence. A wall next to one
        // stays a wall.
        assert!(line(Kind::Loose, 4, Kind::Solid, [-10., 10.]).iter().all(|f| *f == Face::Fence));
        assert!(line(Kind::Loose, 4, Kind::Solid, [-5., 20.]).contains(&Face::Wall));
        assert_eq!(told(Kind::Solid, 1, Kind::Solid), Face::Wall);
        assert_eq!(told(Kind::Loose, 6, Kind::Solid), Face::Fence);
        assert_eq!(told(Kind::Loose, 40, Kind::Solid), Face::Wall);
        assert_eq!(told(Kind::Solid, 6, Kind::Edge), Face::Edge);
        assert_eq!(told(Kind::Solid, 2, Kind::Edge), Face::Wall);
    }

    #[test]
    fn looking_ahead_waits_out_a_stop_but_not_a_break() {
        // 5 m/s, but it stands still from 4 to 10 s.
        let mut poses = vec![];
        for i in 0..=200 {
            let t = f64::from(i) * 0.1;
            add_pose(&mut poses, t, 1, 5. * (t - (t - 4.).clamp(0., 6.)) as f32, 0., 0.);
        }
        let ahead = |poses: &[LocalPose], t: f64| (further(poses, t, 16.) * 100.).round() / 100.;
        assert_eq!([0.5, 3., 4.05, 7., 12., 18.].map(|t| ahead(&poses, t)), [3.7, 12.2, 13.2, 13.2, 15.2, 20.]);
        poses[85].gap = true;
        assert_eq!([3., 8.5, 9.].map(|t| ahead(&poses, t)), [8.4, 13.2, 13.2]);
        assert_eq!(further(&[], 3., 16.), 3.);
    }

    #[test]
    fn a_new_state_eases_in_on_the_viewers_clock() {
        // 1 m/s for 20 m and 10 m/s from there: ahead, time runs at a tenth.
        let mut poses = vec![];
        for i in 0..=300 {
            let t = f64::from(i) * 0.1;
            add_pose(&mut poses, t, 1, (t + 9. * (t - 20.).max(0.)) as f32, 0., 0.);
        }
        let (began, ahead) = (10., |t: f64| further(&poses, t, 16.));
        let state = |since: f64| Rc::new(Roadside { origin: pose_at(&poses, 0.).unwrap(), outline: Outline::default(), axle: Vec2::ZERO, facing: Vec2::NEG_Y, received: since - SCAN_CLOSE - LEAD });
        let memory = Memory { states: [0., ahead(began)].map(state).into(), ..Default::default() };
        let weight = |t: f64| memory.at(ahead(t), ahead(t) - ahead(t - EASE))[1].as_ref().unwrap().1;
        assert!(ahead(began + EASE) - ahead(began) < 0.03);
        assert!(weight(began - 0.01) == 0. && (weight(began + EASE / 2.) - 0.5).abs() < 0.05 && weight(began + EASE + 0.01) == 1.);
    }

    #[test]
    fn a_late_area_waits_but_a_damaged_one_cannot_block_the_road() {
        use crate::log::model::Blob;
        let mut log = Hairpin { seed: 7 }.drive();
        let saved = std::mem::take(&mut log.raster);
        let offset = 710;
        let i = 12;
        let bytes = log.blob(saved.value(i).area.unwrap()).unwrap().to_vec();
        let missing = Blob::Record { offset, size: bytes.len() as u32, start: 0, len: bytes.len() as u32 };
        let at = log.edges.time(2);
        for (k, (time, scan)) in saved.iter().enumerate() {
            if k == i {
                assert!(saved.time(i - 1) < at && at < saved.time(i + 1));
                log.raster.push(at, Scan { area: Some(missing), ..*scan });
            } else {
                log.raster.push(time, *scan);
            }
        }
        let mut waiting = Memory::default();
        let stop = at + SCAN_CLOSE + 0.01;
        waiting.follow(&log, stop);
        assert_eq!(log.raster_cache.take_wanted(), [offset]);
        assert!(waiting.until.unwrap() < at);
        let damaged = log.clone();
        log.raster_cache.insert(offset, &bytes);
        waiting.follow(&log, stop);
        assert_eq!(known(&waiting, stop).1.received, at);

        damaged.raster_cache.insert(offset, &[0xff]);
        let mut memory = Memory::default();
        memory.follow(&damaged, 5.);
        assert!(known(&memory, 5.).1.received > 4.5);
    }

    #[test]
    fn a_break_in_the_poses_forgets_and_a_stop_does_not() {
        let mut log = Hairpin { seed: 5 }.drive();
        let (last, end) = (*log.poses.last().unwrap(), log.duration);
        for i in 1..=600 { log.poses.push(LocalPose { time: end + i as f64 * 0.1, ..last }); }
        let mut memory = Memory::default();
        memory.follow(&log, end + 0.1);
        let before = known(&memory, end + 0.1).1;
        memory.follow(&log, end + 60.);
        assert!(Rc::ptr_eq(&before, &known(&memory, end + 60.).1));
        log.poses.push(LocalPose { time: end + 60.1, gap: true, ..last });
        memory.follow(&log, end + 60.1);
        assert!(memory.at(end + 60.1, EASE)[1].is_none());
    }

    /// `FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_RANGE=60..90`: how far the outline
    /// within 16 m moves from scan to scan, what an update costs, and whether
    /// a seek agrees with playing.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn roadside_of_a_recording() {
        let mut builder = crate::log::LogBuilder::new();
        for chunk in std::fs::read(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap().chunks(1 << 20) { builder.push(chunk); }
        let log = builder.finish().unwrap();
        let range = std::env::var("FSDVIZ_RANGE").unwrap();
        let (mut t, end) = range.split_once("..").map(|(a, b)| (a.parse::<f64>().unwrap(), b.parse::<f64>().unwrap())).unwrap();
        let mut memory = Memory::default();
        let mut last: Option<(Vec2, Rc<Roadside>)> = None;
        let (mut moved, mut cost) = (vec![], vec![]);
        while t < end {
            let start = std::time::Instant::now();
            memory.follow(&log, t);
            let ms = start.elapsed().as_secs_f32() * 1e3;
            if let Some((new, _)) = memory.at(t, EASE)[1].clone().filter(|(n, _)| last.as_ref().is_none_or(|l| !Rc::ptr_eq(&l.1, n))) {
                let at = |s: &Roadside| Vec2::new(s.origin.east as f32, -s.origin.north as f32);
                if let Some((_, old)) = &last {
                    cost.push(ms);
                    let shift = at(&new) - at(old);
                    moved.extend(new.outline.lines.iter().flatten().filter(|p| p.sure > 0.5 && p.at.length() < 16.).map(|p| off(p.at + shift, Vec2::ZERO, old)));
                }
                last = Some((Vec2::ZERO, new));
            }
            t += 0.02;
        }
        let mut sought = Memory::default();
        sought.follow(&log, t);
        memory.follow(&log, t);
        assert!(known(&memory, t).1.outline.lines == known(&sought, t).1.outline.lines);
        println!("{} updates: {:.1} ms, 95 % {:.1}", cost.len(), quantile(&mut cost, 0.5), quantile(&mut cost, 0.95));
        println!("moves {:.1} cm, 90 % {:.1}, 95 % {:.1}, 99 % {:.1}", 100. * quantile(&mut moved, 0.5), 100. * quantile(&mut moved, 0.9), 100. * quantile(&mut moved, 0.95), 100. * quantile(&mut moved, 0.99));
    }

    /// Returns off a wall across the way, `ahead` metres in front of the car.
    fn wall_ahead(ahead: f32) -> Vec<ObsPoint> {
        (-20..=20).map(|k| ObsPoint { x: ahead, y: k as f32 * 0.2, z: 1.2, color: 0 }).collect()
    }

    #[test]
    fn faces_follow_the_drift_of_the_pose() {
        let car = |east| crate::analysis::pose::test_pose(0., east, 0., 0., false);
        let mut evidence = Evidence::default();
        evidence.reset(&car(0.), 0.);
        assert!(evidence.drift(&wall_ahead(6.1), &car(0.)).is_none());
        for _ in 0..4 { evidence.edges(&wall_ahead(6.1), &car(0.)); }
        assert!(evidence.drift(&wall_ahead(6.1), &car(0.)).is_none());
        // As far away as before, though the pose says it came closer.
        assert_eq!(evidence.drift(&wall_ahead(6.1), &car(0.5)), Some([2, 0]));
        // It did come closer.
        assert!(evidence.drift(&wall_ahead(5.6), &car(0.5)).is_none());
    }

    #[test]
    fn no_face_is_left_where_the_car_stands_or_sees_road_all_around() {
        let car = crate::analysis::pose::test_pose(0., 0., 0., 0., false);
        let mut evidence = Evidence::default();
        evidence.reset(&car, 0.);
        for ahead in [3., 6., 7.9] { evidence.edges(&wall_ahead(ahead), &car); }
        let left = |evidence: &Evidence, ahead: f32| evidence.returns.iter().filter(|r| (evidence.plane(r.at)[0] - f64::from(ahead)).abs() < 0.1).count();
        // Land everywhere, but the car is there.
        evidence.clear(&Clear::new(&vec![240; COUNT], &car));
        assert!((25..35).contains(&left(&evidence, 3.)) && left(&evidence, 6.) == 41);
        // All road. At the rim nothing says what is beyond.
        evidence.clear(&Clear::new(&vec![0; COUNT], &car));
        assert_eq!([3., 6., 7.9].map(|a| left(&evidence, a)), [0, 0, 41]);
    }
}
