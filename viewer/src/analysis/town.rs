//! Illustrative street-front buildings for built-up stretches: the
//! planning and placement (meshes live in the renderer).
//!
//! Placement comes only from the recording: channel 107 says where the
//! ground is drivable, tracks say where cars, people and bikes were.
//! Buildings go behind the curb, a sidewalk and a setback, and never on any
//! cell that was seen drivable or occupied. Every lot is seeded by its
//! world position, so a seek or a replay of the same section shows the
//! same town.
//!
//! ```ignore
//! let mut plan = TownPlan::default();
//! let pending = plan.update(&log, &timeline, section, &|t| settlement.at_time(t), &|t| indoor_at(spans, t) > 0.5, now_ms);
//! let (cx, cz) = centre(&pose, fast);
//! for (x, z, lot) in plan.placed(cx, cz, radius(fast)) { /* instance */ }
//! let [left, right] = plan.fields(time);   // open-field share for the landscape
//! ```
use std::collections::HashMap;

use super::meadow::random;
use super::pose::{poses_at, pose_at, with_poses, PoseSample};
use super::route::{route_index, Pose, Timed};
use super::terrain::{js_round, unpack_channel, ScanChannel, Timeline, COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use crate::log::model::Log;

pub const OBSERVED: u8 = 1;
pub const PAVED: u8 = 2;
pub const OCCUPIED: u8 = 4;
pub const BUILT: u8 = 8;
const BLOCKED: u8 = PAVED | OCCUPIED | BUILT;

const TILE: usize = 64 * 64;

/// Sparse 1 m world grid in 64 m tiles of east/north cells: flag bits per
/// cell, plus a channel 107 tally per cell (kept only by the original:
/// [`Grid::clone_cells`] copies the flags for planning).
#[derive(Clone, Debug, Default)]
pub struct Grid {
    tiles: HashMap<(i32, i32), Box<[u8; TILE]>>,
    tallies: HashMap<(i32, i32), Box<[u8; TILE * 3]>>,
}

fn cell(east: f64, north: f64) -> ((i32, i32), usize) {
    let (i, j) = (east.floor() as i32, north.floor() as i32);
    ((i >> 6, j >> 6), ((i & 63) + (j & 63) * 64) as usize)
}

impl Grid {
    pub fn get(&self, east: f64, north: f64) -> u8 {
        let (k, o) = cell(east, north);
        self.tiles.get(&k).map_or(0, |t| t[o])
    }

    pub fn set(&mut self, east: f64, north: f64, bits: u8) {
        let (k, o) = cell(east, north);
        self.tiles.entry(k).or_insert_with(|| Box::new([0; TILE]))[o] |= bits;
    }

    /// The flags without the tallies.
    pub fn clone_cells(&self) -> Grid {
        Grid { tiles: self.tiles.clone(), tallies: HashMap::new() }
    }

    /// Counts a channel 107 value: samples, saturated non-drivable
    /// (≥ 239) and drivable (< 120). Halves all three on overflow.
    pub fn tally(&mut self, east: f64, north: f64, value: u8) {
        let (k, o) = cell(east, north);
        let t = self.tallies.entry(k).or_insert_with(|| Box::new([0; TILE * 3]));
        let o = o * 3;
        if t[o] == 255 {
            for c in 0..3 {
                t[o + c] >>= 1;
            }
        }
        t[o] += 1;
        if value >= 239 {
            t[o + 1] += 1;
        }
        if value < 120 {
            t[o + 2] += 1;
        }
    }

    /// (seen, solid, paved) tallies of a cell.
    pub fn counts(&self, east: f64, north: f64) -> [u8; 3] {
        let (k, o) = cell(east, north);
        self.tallies.get(&k).map_or([0; 3], |t| [t[o * 3], t[o * 3 + 1], t[o * 3 + 2]])
    }

    /// With a nonzero test, require observed cells with none of the test
    /// bits. A zero test stamps even unknown ground (e.g. vehicle tracks).
    #[allow(clippy::too_many_arguments)] // mirrors town.ts `rect`
    pub fn rect(&mut self, cx: f64, cy: f64, ax: f64, ay: f64, half: f64, deep: f64, test: u8, bits: u8) -> bool {
        let ex = ax.abs() * half + ay.abs() * deep;
        let ey = ay.abs() * half + ax.abs() * deep;
        let passes: &[u8] = if test != 0 && bits != 0 { &[test, 0] } else if test != 0 { &[test] } else { &[0] };
        for &pass in passes {
            let mut j = (cy - ey).floor();
            while j <= cy + ey {
                let mut i = (cx - ex).floor();
                while i <= cx + ex {
                    let (x, y) = (i + 0.5 - cx, j + 0.5 - cy);
                    if (x * ax + y * ay).abs() <= half && (-x * ay + y * ax).abs() <= deep {
                        if pass != 0 && self.get(i, j) & (OBSERVED | pass) != OBSERVED {
                            return false;
                        }
                        if pass == 0 && bits != 0 {
                            self.set(i, j, bits);
                        }
                    }
                    i += 1.0;
                }
                j += 1.0;
            }
        }
        true
    }
}

/// Channel 107 in one scan: below 120 is drivable. Samples at 2/3 m so
/// every 1 m cell inside the trusted part of the scan gets a value.
pub fn stamp_scan<P: Pose>(grid: &mut Grid, area: &[u8], pose: &P) {
    let (s, c) = pose.heading().sin_cos();
    let mut v = js_round(ROW - 45.0 * SCALE);
    while v <= (HEIGHT as f64 - 1.0).min(ROW + 10.0 * SCALE) {
        let mut u = COL - 36.0 * SCALE;
        while u <= COL + 36.0 * SCALE {
            let (ahead, right) = ((ROW - v) / SCALE, (u - COL) / SCALE);
            let east = pose.east() + ahead * c + right * s;
            let north = pose.north() + ahead * s - right * c;
            let value = area[v as usize * WIDTH + u as usize];
            grid.set(east, north, if value < 120 { OBSERVED | PAVED } else { OBSERVED });
            grid.tally(east, north, value);
            u += 2.0;
        }
        v += 2.0;
    }
}

/// A path sample every metre of travel, with the unit heading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub east: f64,
    pub north: f64,
    pub dx: f64,
    pub dy: f64,
    pub time: f64,
}

impl Timed for Sample {
    fn time(&self) -> f64 {
        self.time
    }
}

/// A building footprint in world metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lot {
    pub east: f64,
    pub north: f64,
    /// Local x axis (along `width`), radians counterclockwise from east.
    pub angle: f64,
    pub width: f64,
    pub depth: f64,
    pub height: f64,
    /// Facade style 0..4 (also indexes [`ROOFS`]).
    pub style: u8,
    pub pitched: bool,
}

/// Roof colours by style (0xRRGGBB).
pub const ROOFS: [u32; 4] = [0x8c8a86, 0x8e4a38, 0x6f7174, 0x7a3f33];

impl Lot {
    /// A cached plan can lag moving traffic or a turn. Check the full rotated
    /// footprint in car coordinates before drawing the building or its shadow.
    pub fn clear_of_traffic(&self, pose: &PoseSample, tracks: &[crate::log::Track]) -> bool {
        let (s, c) = pose.heading.sin_cos();
        let (e, n) = (self.east - pose.east, self.north - pose.north);
        let (x, y) = (e * c + n * s, n * c - e * s);
        let (s, c) = (self.angle - pose.heading).sin_cos();
        let along = 0.5 * (c.abs() * self.width + s.abs() * self.depth) + 1.0;
        let across = 0.5 * (s.abs() * self.width + c.abs() * self.depth) + 1.0;
        // Leave a clear approach across neighbouring lanes even with no tracks.
        if x + along >= -20.0 && x - along <= 125.0 && y.abs() <= across + 8.0 {
            return false;
        }
        tracks.iter().all(|o| {
            let r = 0.5 * f64::from(o.width.hypot(o.length)).clamp(1.0, 30.0);
            (x - f64::from(o.x)).abs() > along + r || (y - f64::from(o.y)).abs() > across + r
        })
    }

    /// Brightness factor on [`ROOFS`]`[style]`, 0.9..1.1.
    pub fn roof_tint(&self) -> f64 {
        0.9 + 0.2 * random(js_round(self.east) as i32, js_round(self.north) as i32, 3)
    }
}

/// Resamples one pose run every metre of travel within `[from, to)`.
pub fn samples<P: Pose>(route: &[P], from: f64, to: f64) -> Vec<Sample> {
    let mut out: Vec<Sample> = vec![];
    for p in &route[route_index(route, from).unwrap_or(0)..] {
        if p.time() >= to {
            break;
        }
        if p.time() < from || !p.heading().is_finite() {
            continue;
        }
        if out.last().is_some_and(|l| (p.east() - l.east).powi(2) + (p.north() - l.north).powi(2) < 1.0) {
            continue;
        }
        let (dy, dx) = p.heading().sin_cos();
        out.push(Sample { east: p.east(), north: p.north(), dx, dy, time: p.time() });
    }
    out
}

/// Path points in 16 m buckets for clearance tests.
struct PathIndex<'a> {
    path: &'a [Sample],
    buckets: HashMap<(i32, i32), Vec<u32>>,
}

impl<'a> PathIndex<'a> {
    fn new(path: &'a [Sample]) -> Self {
        let mut buckets: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        for (k, p) in path.iter().enumerate() {
            buckets.entry(((p.east / 16.0).floor() as i32, (p.north / 16.0).floor() as i32)).or_default().push(k as u32);
        }
        PathIndex { path, buckets }
    }
    /// True when no path point lies within r (≤ 16 m) of (e, n).
    fn clear(&self, e: f64, n: f64, r: f64) -> bool {
        let (i, j) = ((e / 16.0).floor() as i32, (n / 16.0).floor() as i32);
        for a in i - 1..=i + 1 {
            for b in j - 1..=j + 1 {
                for &k in self.buckets.get(&(a, b)).map_or(&[][..], |v| v) {
                    let p = &self.path[k as usize];
                    if (p.east - e).powi(2) + (p.north - n).powi(2) < r * r {
                        return false;
                    }
                }
            }
        }
        true
    }
}

/// Per path sample, left (0) and right (1) of travel: 0 unclassified, or open
/// ([`FIELD`] / [`CAR_PARK`]).
pub type Sides = [Vec<u8>; 2];
pub const FIELD: u8 = 1;
pub const CAR_PARK: u8 = 2;
const REACH_SIDE: usize = 30;
const ENTER_OPEN: f64 = 1.05;
const LEAVE_OPEN: f64 = 0.9;
const SHORT_RUN: usize = 25;

/// Each side of the street, open or built, from channel 107 beyond the
/// verge: 12–36 m out over ±30 m of travel. Fields, meadows and allotments
/// read saturated non-drivable (≥ 239) in nearly every scan; gardens,
/// driveways and the ground around buildings stay a little uncertain, and
/// car parks read drivable. Checked against SWISSIMAGE for the sample
/// drive (docs/viewer.md). Too few samples leave a side unclassified.
/// The placement test still requires observations under the whole lot.
pub fn open_sides(grid: &Grid, path: &[Sample]) -> Sides {
    let n = path.len();
    let mut result: Sides = [vec![0; n], vec![0; n]];
    let (mut seen, mut solid, mut paved) = (vec![0f64; n + 1], vec![0f64; n + 1], vec![0f64; n + 1]);
    for (s, side) in [1.0, -1.0].into_iter().enumerate() {
        for (k, p) in path.iter().enumerate() {
            let (nx, ny) = (-p.dy * side, p.dx * side);
            let (mut a, mut b, mut c) = (0.0, 0.0, 0.0);
            let mut t = 12.5;
            while t < 36.0 {
                let [count, full, drivable] = grid.counts(p.east + nx * t, p.north + ny * t).map(|v| v as u32);
                t += 1.0;
                if count == 0 {
                    continue;
                }
                a += 1.0;
                if drivable * 2 >= count {
                    c += 1.0;
                } else if full * 10 >= count * 9 {
                    b += 1.0;
                }
            }
            seen[k + 1] = seen[k] + a;
            solid[k + 1] = solid[k] + b;
            paved[k + 1] = paved[k] + c;
        }
        let flags = &mut result[s];
        let mut open = 0;
        for (k, flag) in flags.iter_mut().enumerate() {
            let (from, to) = (k.saturating_sub(REACH_SIDE), n.min(k + REACH_SIDE + 1));
            let total = seen[to] - seen[from];
            if total >= 200.0 {
                let bare = (solid[to] - solid[from]) / total / 0.75;
                let parked = (paved[to] - paved[from]) / total / 0.55;
                let score = bare.max(parked);
                if open == 0 && score >= ENTER_OPEN {
                    open = if bare >= parked { FIELD } else { CAR_PARK };
                } else if open != 0 && score < LEAVE_OPEN {
                    open = 0;
                }
            }
            *flag = open;
        }
        // No open gap or built island shorter than a short block.
        for built in [false, true] {
            let mut k = 0;
            while k < n {
                let mut end = k;
                while end < n && (flags[end] == 0) == (flags[k] == 0) {
                    end += 1;
                }
                if (flags[k] == 0) == built && end - k < SHORT_RUN && k > 0 {
                    let v = flags[k - 1];
                    flags[k..end].fill(v);
                }
                k = end;
            }
        }
    }
    result
}

fn side_open(open: Option<&Sides>, s: usize, k: usize) -> bool {
    open.is_some_and(|o| o[s][k] != 0)
}

const SIDEWALK: f64 = 2.6;
/// Lots per call to [`frontage`].
pub const LIMIT: usize = 4000;

/// Street fronts: walks each side of the path, finds the curb as the first
/// two metres of observed, non-drivable ground, then tries a building
/// behind the sidewalk and a setback. `urban` gives 0..1 for a recording
/// time.
pub fn frontage(grid: &mut Grid, path: &[Sample], urban: &dyn Fn(f64) -> f64, open: Option<&Sides>) -> Vec<Lot> {
    let mut lots = vec![];
    let clear = PathIndex::new(path);
    for side in [1.0f64, -1.0] {
        let s = if side > 0.0 { 0 } else { 1 };
        let mut next = 0;
        for (k, p) in path.iter().enumerate() {
            if lots.len() >= LIMIT {
                break;
            }
            if k < next {
                continue;
            }
            if urban(p.time) < 0.5 || side_open(open, s, k) {
                next = k + 4;
                continue;
            }
            // Outward normal: left of travel for side 1.
            let (nx, ny) = (-p.dy * side, p.dx * side);
            let free = |g: &Grid, e: f64, n: f64| g.get(e, n) & (OBSERVED | BLOCKED) == OBSERVED;
            let mut curb = 0.0;
            let mut t = 1.5;
            while t <= 30.0 && curb == 0.0 {
                let (e, n) = (p.east + nx * t, p.north + ny * t);
                let flags = grid.get(e, n);
                if flags & OBSERVED == 0 {
                    break;
                }
                if flags & BLOCKED == 0 {
                    let mut solid = true;
                    let mut u = 0.5;
                    while u <= 2.0 && solid {
                        solid = free(grid, e + nx * u, n + ny * u);
                        u += 0.5;
                    }
                    if solid {
                        curb = t;
                    }
                }
                t += 0.5;
            }
            if curb == 0.0 {
                next = k + 2;
                continue;
            }
            let seed = (js_round(p.east / 3.0) as i32, js_round(p.north / 3.0) as i32, side as i32);
            let r = |salt: i32| random(seed.0.wrapping_mul(2).wrapping_add(seed.2), seed.1, salt);
            let w = 9.0 + r(1) * 13.0;
            let d = 9.0 + r(2) * 7.0;
            let storeys = 3.0 + (r(3) * 3.4).floor();
            let mut placed = false;
            for back in [1.0 + r(4) * 4.0, 7.0 + r(5) * 4.0] {
                let front = curb + SIDEWALK + back;
                // Along-street axis follows travel; the lot starts at this sample.
                let e = p.east + nx * (front + d / 2.0) + p.dx * (w / 2.0);
                let n = p.north + ny * (front + d / 2.0) + p.dy * (w / 2.0);
                // Include the centres of all 1 m cells touched by rotated corners.
                if !grid.rect(e, n, p.dx, p.dy, w / 2.0 + 1.0, d / 2.0 + 1.0, BLOCKED, 0) {
                    continue;
                }
                // Keep clear of every part of the drive observed so far.
                let reach = front - 0.5;
                let ok = [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (0.0, -1.0), (0.0, 0.0)].iter().all(|&(a, b)| {
                    clear.clear(
                        e + p.dx * a * (w / 2.0) + nx * b * (d / 2.0),
                        n + p.dy * a * (w / 2.0) + ny * b * (d / 2.0),
                        16f64.min(if b == -1.0 { reach } else { reach + d / 2.0 }),
                    )
                });
                if !ok {
                    continue;
                }
                grid.rect(e, n, p.dx, p.dy, w / 2.0 + 1.0, d / 2.0 + 1.0, 0, BUILT);
                let style = (r(6) * 4.0).floor() as u8;
                lots.push(Lot {
                    east: e,
                    north: n,
                    angle: p.dy.atan2(p.dx),
                    width: w,
                    depth: d,
                    height: storeys * 3.0 + 0.4,
                    style,
                    pitched: r(7) < if style == 1 || style == 3 { 0.75 } else { 0.2 },
                });
                next = k + (w + 1.5 + r(8) * 4.0).ceil() as usize;
                placed = true;
                break;
            }
            if !placed {
                next = k + 2;
            }
        }
    }
    lots
}

/// One pose section (a run without gaps); `end` is infinite while open.
/// A section is identified by its start.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    pub time: f64,
    pub end: f64,
}

/// Accumulates observations for one pose section and replans the lots
/// when new scans arrive, at most every two seconds of wall time.
#[derive(Debug)]
pub struct TownPlan {
    section: Option<f64>,
    local: bool,
    grid: Grid,
    scans: usize,
    tracks: usize,
    last: Option<PoseSample>,
    lots: Vec<Lot>,
    path: Vec<Sample>,
    sides: Sides,
    planned: Option<usize>,
    through: f64,
    stamp: f64,
    version: u32,
    data: Vec<u8>,
}

impl Default for TownPlan {
    fn default() -> Self {
        TownPlan {
            section: None,
            local: false,
            grid: Grid::default(),
            scans: 0,
            tracks: 0,
            last: None,
            lots: vec![],
            path: vec![],
            sides: [vec![], vec![]],
            planned: None,
            through: f64::NEG_INFINITY,
            stamp: f64::NEG_INFINITY,
            version: 0,
            data: vec![],
        }
    }
}

/// Fast rendering has no landscape beyond the fogged ground (it turns to
/// sky at 104 m): keep blocks inside it and recentre often.
pub fn radius(fast: bool) -> f64 {
    if fast {
        92.0
    } else {
        430.0
    }
}

/// The snapped scene centre (x = east, z = -north) the visible lots are
/// placed around; replace instances when it or [`TownPlan::version`]
/// changes.
pub fn centre(pose: &PoseSample, fast: bool) -> (f64, f64) {
    let snap = if fast { 8.0 } else { 32.0 };
    (snap * js_round(pose.east / snap), -snap * js_round(pose.north / snap))
}

/// Instances per roof kind (flat, pitched) the renderer allocates.
pub const CAPACITY: usize = 2500;

impl TownPlan {
    /// Changes whenever the lots do.
    pub fn version(&self) -> u32 {
        self.version
    }

    pub fn lots(&self) -> &[Lot] {
        &self.lots
    }

    /// Open-side flags of the current path (see [`open_sides`]).
    pub fn sides(&self) -> &Sides {
        &self.sides
    }

    /// Lots within `radius` of the scene centre (cx, cz), with their scene
    /// offset from it (x east, z south).
    pub fn placed(&self, cx: f64, cz: f64, radius: f64) -> impl Iterator<Item = (f64, f64, &Lot)> + '_ {
        self.lots.iter().filter_map(move |lot| {
            let (x, z) = (lot.east - cx, -lot.north - cz);
            (x * x + z * z <= radius * radius).then_some((x, z, lot))
        })
    }

    /// Share of open field (0..1) left and right of travel around a
    /// recording time, eased over ±15 m. Car parks count as built.
    pub fn fields(&self, time: f64) -> [f64; 2] {
        let Some(k) = route_index(&self.path, time) else { return [0.0; 2] };
        let range = k.saturating_sub(15)..=(self.path.len() - 1).min(k + 15);
        let n = range.clone().count() as f64;
        let mut out = [0.0; 2];
        for i in range {
            for (s, o) in out.iter_mut().enumerate() {
                if self.sides[s][i] == FIELD {
                    *o += 1.0;
                }
            }
        }
        out.map(|v| v / n)
    }

    /// Stamps new scans and tracks of `current` and replans. `sheltered`
    /// marks recording times under a garage slab: no street front there,
    /// and a wider berth around that stretch. Returns true while a plan is
    /// pending (ask for another frame). `now_ms` is wall time.
    pub fn update(
        &mut self,
        log: &Log,
        frames: &Timeline,
        current: Section,
        urban: &dyn Fn(f64) -> f64,
        sheltered: &dyn Fn(f64) -> bool,
        now_ms: f64,
    ) -> bool {
        with_poses!(poses_at(&log.poses, &log.route, current.end), route => self.update_on(route, log, frames, current, urban, sheltered, now_ms))
    }

    #[allow(clippy::too_many_arguments)] // `update` with the pose track resolved
    fn update_on<P: Pose>(
        &mut self,
        route: &[P],
        log: &Log,
        frames: &Timeline,
        current: Section,
        urban: &dyn Fn(f64) -> f64,
        sheltered: &dyn Fn(f64) -> bool,
        now_ms: f64,
    ) -> bool {
        let local = log.poses.first().is_some_and(|p| p.time <= current.end);
        let tracks = log.tracks.index_at(current.end).map_or(0, |i| i + 1);
        let anchors = &frames.anchors;
        if current.end < self.through || self.section != Some(current.time) || self.local != local || anchors.len() < self.scans || tracks < self.tracks {
            let version = self.version + 1;
            let data = std::mem::take(&mut self.data);
            *self = TownPlan { section: Some(current.time), local, version, data, ..TownPlan::default() };
        }
        let total = anchors.len() + tracks;
        if self.planned == Some(total) {
            return false;
        }
        // While streaming, ask for another frame so the last batch is planned.
        if now_ms - self.stamp < 2000.0 && !self.lots.is_empty() {
            return true;
        }
        self.stamp = now_ms;
        // Keep the newest scans for the next pass: the area layer and the
        // poses can arrive after the scan while streaming.
        let settled = anchors.len().saturating_sub(3);
        let horizon = route.last().map_or(f64::NEG_INFINITY, |p| p.time()) - 1.0;
        self.data.resize(COUNT, 0);
        while self.scans < settled && frames.scan(&anchors[self.scans]).time < horizon {
            let scan = *frames.scan(&anchors[self.scans]);
            self.scans += 1;
            let Some(p) = scan.pose else { continue };
            if scan.time < current.time || scan.time >= current.end {
                continue;
            }
            if self.last.is_some_and(|l| (p.east - l.east).powi(2) + (p.north - l.north).powi(2) < 25.0) {
                continue;
            }
            match unpack_channel(log, scan.raster as usize, ScanChannel::Area, &mut self.data) {
                Ok(true) => {}
                Ok(false) => continue,
                Err(_) if log.raster_cache.has_wanted() => {
                    self.scans -= 1;
                    return true;
                }
                Err(_) => continue,
            }
            self.last = Some(p);
            stamp_scan(&mut self.grid, &self.data, &p);
        }
        self.through = current.end;
        if self.last.is_none() {
            // Without an area scan there is no observed ground to build on.
            return false;
        }
        let mut previous = f64::NEG_INFINITY;
        while self.tracks < tracks && log.tracks.time(self.tracks) < horizon {
            let i = self.tracks;
            self.tracks += 1;
            let time = log.tracks.time(i);
            if time < current.time || time >= current.end || time - previous < 0.4 {
                continue;
            }
            let Some(p) = pose_at(route, time) else { continue };
            previous = time;
            let (s, c) = p.heading.sin_cos();
            for o in log.tracks.items(i) {
                let (x, y) = (o.x as f64, o.y as f64);
                if x * x + y * y > 2500.0 {
                    continue;
                }
                let e = p.east + x * c - y * s;
                let n = p.north + x * s + y * c;
                if o.kind == 6 || o.kind == 7 {
                    self.grid.rect(e, n, 1.0, 0.0, 1.2, 1.2, 0, OCCUPIED);
                    continue;
                }
                let (l, w) = (o.length as f64, o.width as f64);
                if !(l > 0.0 && w > 0.0 && l < 25.0 && w < 6.0) {
                    continue;
                }
                // Track yaw is clockwise relative to the car.
                let a = p.heading - o.yaw as f64;
                self.grid.rect(e, n, a.cos(), a.sin(), l / 2.0 + 0.6, w / 2.0 + 0.6, 0, OCCUPIED);
            }
        }
        self.planned = Some(total);
        self.path = samples(route, current.time, current.end);
        // Plan on a copy so lots never block later scans of the same street.
        let mut plan = self.grid.clone_cells();
        for q in &self.path {
            plan.rect(q.east, q.north, q.dx, q.dy, 1.0, if sheltered(q.time) { 8.0 } else { 2.5 }, 0, OCCUPIED);
        }
        let open = |t: f64| if sheltered(t) { 0.0 } else { urban(t) };
        self.sides = open_sides(&self.grid, &self.path);
        self.lots = frontage(&mut plan, &self.path, &open, Some(&self.sides));
        self.version += 1;
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight street along east with 6 m of pavement either side of
    /// the centre line and a side street to the north at 100 m.
    fn street() -> (Grid, Vec<Sample>) {
        let mut grid = Grid::default();
        for e in -20..240 {
            for n in -40..40 {
                let (e, n) = (e as f64, n as f64);
                let road = (n + 0.5).abs() < 6.0 || (n > 0.0 && (e + 0.5 - 100.0).abs() < 4.0);
                grid.set(e, n, if road { 3 } else { 1 });
            }
        }
        let path = (0..=200).map(|e| Sample { east: e as f64, north: 0.0, dx: 1.0, dy: 0.0, time: e as f64 / 10.0 }).collect();
        (grid, path)
    }

    fn corners(l: &Lot) -> Vec<(f64, f64)> {
        let (s, c) = l.angle.sin_cos();
        let mut out = vec![];
        for a in [-1.0, 1.0] {
            for b in [-1.0, 1.0] {
                out.push((l.east + c * a * l.width / 2.0 - s * b * l.depth / 2.0, l.north + s * a * l.width / 2.0 + c * b * l.depth / 2.0));
            }
        }
        out
    }

    fn one(_: f64) -> f64 {
        1.0
    }

    #[test]
    fn lines_both_sides_behind_the_curb_and_a_sidewalk_clear_of_the_side_street() {
        let (grid, path) = street();
        let lots = frontage(&mut grid.clone_cells(), &path, &one, None);
        assert!(lots.iter().filter(|l| l.north > 0.0).count() > 4);
        assert!(lots.iter().filter(|l| l.north < 0.0).count() > 4);
        for l in &lots {
            for (e, n) in corners(l) {
                assert!(n.abs() > 6.0 + 2.6);
                if n > 0.0 {
                    assert!((e - 100.0).abs() > 4.0);
                }
            }
        }
    }

    #[test]
    fn is_deterministic_and_builds_nothing_in_open_country() {
        let ((mut a, pa), (mut b, pb)) = (street(), street());
        assert_eq!(frontage(&mut a, &pa, &one, None), frontage(&mut b, &pb, &one, None));
        let (mut g, p) = street();
        assert!(frontage(&mut g, &p, &|_| 0.0, None).is_empty());
    }

    #[test]
    fn never_overlaps_another_lot() {
        let (grid, path) = street();
        let mut plan = grid.clone_cells();
        let lots = frontage(&mut plan, &path, &one, None);
        for l in &lots {
            assert_eq!(plan.get(l.east, l.north) & BUILT, BUILT);
        }
        for i in 0..lots.len() {
            for j in i + 1..lots.len() {
                assert!((lots[i].east - lots[j].east).hypot(lots[i].north - lots[j].north) > 4.0);
            }
        }
    }

    #[test]
    fn cached_lots_yield_to_the_current_heading_and_traffic() {
        let pose = PoseSample::default();
        let lot = Lot { east: 40.0, north: 0.0, angle: 0.0, width: 18.0, depth: 12.0, height: 10.0, style: 0, pitched: false };
        assert!(!lot.clear_of_traffic(&pose, &[]));
        let side = Lot { north: 20.0, ..lot };
        assert!(side.clear_of_traffic(&pose, &[]));
        let car = crate::analysis::velocity::test_track(1, 1, 40.0, 20.0, 0.0);
        assert!(!side.clear_of_traffic(&pose, &[car]));
        let turned = PoseSample { heading: std::f64::consts::FRAC_PI_2, ..pose };
        let crossing = Lot { east: 17.0, north: 40.0, ..lot };
        assert!(!crossing.clear_of_traffic(&turned, &[]));
    }

    #[test]
    fn a_curb_does_not_establish_the_ground_behind_it() {
        let (_, path) = street();
        let mut g = Grid::default();
        for e in -20..240 {
            for n in -9..9 {
                g.set(e as f64, n as f64, if (-6..6).contains(&n) { OBSERVED | PAVED } else { OBSERVED });
            }
        }
        assert!(frontage(&mut g, &path, &one, None).is_empty());
    }

    #[test]
    fn a_single_unknown_cell_inside_a_rotated_lot_blocks_it() {
        let mut grid = Grid::default();
        let axis = std::f64::consts::FRAC_1_SQRT_2;
        for x in -10..10 {
            for y in -10..10 {
                if (x, y) != (3, 2) {
                    grid.set(x as f64, y as f64, OBSERVED);
                }
            }
        }
        assert!(!grid.rect(0.0, 0.0, axis, axis, 5.0, 3.0, BLOCKED, BUILT));
        assert_eq!(grid.get(0.0, 0.0), OBSERVED);
        grid.set(3.0, 2.0, OBSERVED);
        assert!(grid.rect(0.0, 0.0, axis, axis, 5.0, 3.0, BLOCKED, BUILT));
    }

    #[test]
    fn no_town_ahead_of_an_urban_drive_without_area_scans() {
        let mut log = Log::default();
        for i in 0..=100 {
            crate::analysis::route::add_pose(&mut log.poses, i as f64 * 0.1, 0, i as f32, 0.0, 0.0);
        }
        let mut plan = TownPlan::default();
        plan.update(&log, &Timeline::new(&log), Section { time: 0.0, end: 10.0 }, &one, &|_| false, 0.0);
        assert!(plan.lots().is_empty());
    }

    /// Channel 107 beyond the verge: `left` and `right` give the value
    /// seen 8–40 m out on each side, five scans per cell.
    fn tallied(left: impl Fn(i32) -> u8, right: impl Fn(i32) -> u8) -> (Grid, Vec<Sample>) {
        let (mut grid, path) = street();
        for e in -20..240 {
            for n in 8..40 {
                for _ in 0..5 {
                    grid.tally(e as f64 + 0.5, n as f64 + 0.5, left(e));
                    grid.tally(e as f64 + 0.5, -n as f64 - 0.5, right(e));
                }
            }
        }
        (grid, path)
    }

    #[test]
    fn opens_a_side_of_saturated_non_drivable_ground_and_keeps_gardens_built() {
        // A field on the left; on the right gardens and driveways the
        // network is never quite sure about, then a car park from 120 m.
        let (grid, path) = tallied(|_| 240, |e| if e >= 120 { 40 } else { 225 });
        let sides = open_sides(&grid, &path);
        assert!(sides[0].iter().all(|&v| v == FIELD));
        assert_eq!((sides[1][40], sides[1][180]), (0, CAR_PARK));
        // No street front on the open side, both sides otherwise.
        let lots = frontage(&mut grid.clone_cells(), &path, &one, Some(&sides));
        assert!(!lots.iter().any(|l| l.north > 0.0));
        assert!(lots.iter().filter(|l| l.north < 0.0 && l.east < 100.0).count() > 2);
    }

    #[test]
    fn ignores_short_open_gaps_and_leaves_unobserved_sides_unclassified() {
        let (grid, path) = tallied(|e| if e > 90 && e < 100 { 240 } else { 220 }, |_| 220);
        let sides = open_sides(&grid, &path);
        assert!(sides.iter().all(|s| s.iter().all(|&v| v == 0)));
        assert!(open_sides(&Grid::default(), &path)[0].iter().all(|&v| v == 0));
    }

    #[test]
    fn eases_fields_and_places_around_the_centre() {
        let (grid, path) = tallied(|_| 240, |_| 225);
        let mut plan = TownPlan { sides: open_sides(&grid, &path), path, ..TownPlan::default() };
        assert_eq!(plan.fields(10.0), [1.0, 0.0]);
        assert_eq!(plan.fields(-1.0), [0.0, 0.0]);
        plan.lots = vec![Lot { east: 50.0, north: 20.0, angle: 0.0, width: 10.0, depth: 10.0, height: 9.4, style: 1, pitched: true }];
        assert_eq!(plan.placed(0.0, 0.0, 92.0).count(), 1);
        assert_eq!(plan.placed(200.0, 0.0, 92.0).count(), 0);
        let tint = plan.lots[0].roof_tint();
        assert!((0.9..1.1).contains(&tint));
        assert_eq!(centre(&PoseSample { east: 13.0, north: -20.0, ..PoseSample::default() }, true), (16.0, 16.0));
    }
}
