//! Scan timeline, registration and averaging.
//!
//! # API
//!
//! ```ignore
//! let mut tl = Timeline::default();
//! tl.update(&log);                          // after every publish; keeps settled keys
//! let pose = tl.pose_at(&log, time);
//! let pair = tl.brackets(&log, time, pose.as_ref());   // front surfaces + mix
//! let rear = tl.rear_window(pose.as_ref());            // two scans behind the car
//! let mut avg = ScanAverages::new(fast);    // one per renderer: filter + 3 × 24-anchor caches
//! avg.read(ScanChannel::Pixels, &log, &tl, &pair.a, &mut pixels)?;  // caller-owned COUNT bytes
//! ```
//!
//! A [`Key`] is a run of scans at (nearly) the same place; its `id` changes
//! whenever streaming can change its average, so caches and GPU slots key
//! on `id` (the TypeScript object identity). Raster blobs stay LZ4 in the
//! log and are expanded on demand into reused buffers.
use std::collections::VecDeque;

pub use super::pose::{angle, crosses_pose_gap, pose_at, relative, PoseSample, Relative, POSE_HALF_WINDOW};
use super::pose::{drive_poses, poses_at, through, with_poses, Poses};
use super::route::{route_index, Pose, Timed};
use crate::log::{lz4, Blob, Log, Scan};

/// Scan raster: 255 columns × 384 rows, 3 cells per metre. The car sits at
/// column 127, row 329.5; u = col + 3x, v = row + 3z (x right, z back).
pub const WIDTH: usize = 255;
pub const HEIGHT: usize = 384;
pub const COUNT: usize = WIDTH * HEIGHT;
const _: () = assert!(COUNT.is_multiple_of(8));
pub const COL: f64 = 127.0;
pub const ROW: f64 = 329.5;
pub const SCALE: f64 = 3.0;

/// Channel 38 and its point groups arrive together. Across the recorded
/// turns, their static edges register best ~160 ms before MCU receipt.
/// Only compensate when a local pose is available. Never delay traffic.
pub const LAG: f64 = 0.16;
pub(crate) const SCAN_CLOSE: f64 = 0.1;

/// Anchors cached per channel (three channels stay under 7 MiB).
pub const CACHED_ANCHORS: usize = 24;

/// JavaScript `Math.round` (halves round up).
pub fn js_round(x: f64) -> f64 {
    (x + 0.5).floor()
}

/// A JavaScript store into a `Uint8Array` (truncate, then modulo 256).
pub fn to_u8(v: f64) -> u8 {
    if v.is_finite() {
        (v.trunc() as i64).rem_euclid(256) as u8
    } else {
        0
    }
}

/// `THREE.MathUtils.smoothstep(x, min, max)`.
pub fn smoothstep(x: f64, min: f64, max: f64) -> f64 {
    if x <= min {
        return 0.0;
    }
    if x >= max {
        return 1.0;
    }
    let x = (x - min) / (max - min);
    x * x * (3.0 - 2.0 * x)
}

/// The three registered raster channels of a type 21 scan.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ScanChannel {
    /// Channel 38: dense edges.
    Pixels = 0,
    /// Channel 107: inverse drivable area.
    Area = 1,
    /// Channel 255: crosswalk mask.
    Feature = 2,
}

impl ScanChannel {
    pub const ALL: [ScanChannel; 3] = [ScanChannel::Pixels, ScanChannel::Area, ScanChannel::Feature];
    pub fn blob(self, scan: &Scan) -> Option<Blob> {
        match self {
            ScanChannel::Pixels => Some(scan.value),
            ScanChannel::Area => scan.area,
            ScanChannel::Feature => scan.feature,
        }
    }
}

/// Only a cache miss can be fixed by waiting for the next frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RasterError {
    Pending,
    Malformed,
}

impl std::fmt::Display for RasterError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Pending => "Raster is still loading",
            Self::Malformed => "Unexpected raster size",
        })
    }
}

/// Expands one channel of raster packet `index` into `out` (`Ok(false)`
/// when the scan lacks that channel).
pub fn unpack_channel(log: &Log, index: usize, channel: ScanChannel, out: &mut [u8]) -> Result<bool, RasterError> {
    let Some(blob) = channel.blob(log.raster.value(index)) else { return Ok(false) };
    let unpacked = log.with_blob(blob, |bytes| lz4::unpack(bytes, &mut out[..COUNT]))
        .ok_or(if blob.record().is_some() { RasterError::Pending } else { RasterError::Malformed })?;
    match unpacked {
        Some(COUNT) => Ok(true),
        _ => Err(RasterError::Malformed),
    }
}

/// One raster packet placed on the pose track.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScanRef {
    /// Registered capture time (receipt − [`LAG`] with local poses).
    pub time: f64,
    pub pose: Option<PoseSample>,
    /// Index into `log.raster`.
    pub raster: u32,
    /// The paint observation: index into `log.points.packets`.
    pub points: Option<u32>,
    /// Breaks averaging and blending with the previous scan.
    pub gap: bool,
}

/// A run of scans at one place: `scans[first..=last]`, `time..=end`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Key {
    pub time: f64,
    pub end: f64,
    pub first: u32,
    pub last: u32,
    /// Unique per content: replaced when streaming can change the average.
    pub id: u32,
}

impl Timed for Key {
    fn time(&self) -> f64 {
        self.time
    }
}

/// The two surfaces to show and the blend between them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Brackets {
    pub a: Key,
    pub b: Key,
    pub mix: f64,
}

/// One registered scan of an averaging window.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScanSource {
    pub weight: f64,
    /// From the key's frame into the scan's.
    pub transform: Relative,
    pub raster: u32,
}

#[derive(Clone, Debug, Default)]
pub struct Timeline {
    pub scans: Vec<ScanRef>,
    pub keys: Vec<Key>,
    /// Keys that get their own surface: spatial anchors, both sides of a
    /// gap and every stop.
    pub anchors: Vec<Key>,
    /// Which track the scans were placed on (local poses or GPS).
    local: Option<bool>,
    closed: bool,
    next_id: u32,
    /// The last id issued before starting over: another one can mean
    /// another log.
    epoch: u32,
}

impl Timeline {
    pub fn new(log: &Log) -> Self {
        let mut t = Self::default();
        t.update(log);
        t
    }

    pub fn scan(&self, key: &Key) -> &ScanRef {
        &self.scans[key.first as usize]
    }

    /// Live replaces the entire log, while ScanAverages retains its
    /// allocations. Never reissue a key that the cache can still hold.
    pub fn reset_history(&mut self) {
        *self = self.again();
    }

    fn again(&self) -> Self {
        Self { next_id: self.next_id, epoch: self.next_id, ..Self::default() }
    }

    fn id(&mut self) -> u32 {
        self.next_id += 1;
        self.next_id
    }

    /// Catches up with a growing log. Refreshes the last scan (paint arrives
    /// a few ms later) and gives the three earlier windows that can include
    /// it new ids; settled keys keep theirs. A log with fewer rasters or a
    /// different pose track starts over.
    pub fn update(&mut self, log: &Log) {
        let local = !log.poses.is_empty();
        if self.closed || self.local != Some(local) || log.raster.len() < self.scans.len() {
            *self = Timeline { local: Some(local), ..self.again() };
        }
        with_poses!(drive_poses(&log.poses, &log.route), route => self.extend(log, route, local, log.raster.len()));
    }

    /// Area and feature packets can complete a raster for 100 ms. Admit
    /// only closed scans and freeze registration at that same deadline.
    pub fn update_at(&mut self, log: &Log, time: f64) {
        let poses = poses_at(&log.poses, &log.route, time);
        let local = matches!(poses, Poses::Local(_));
        let count = log.raster.index_at(time - SCAN_CLOSE).map_or(0, |i| i + 1);
        if !self.closed || self.local != Some(local) || count < self.scans.len() {
            *self = Timeline { closed: true, local: Some(local), ..self.again() };
        }
        if count > self.scans.len() {
            with_poses!(poses, route => self.extend(log, route, local, count));
        }
    }

    fn extend<P: Pose>(&mut self, log: &Log, route: &[P], local: bool, count: usize) {
        if self.scans.pop().is_some() {
            let n = self.scans.len();
            let tail = self.keys.last_mut().expect("a scan has a key");
            if tail.first as usize == n {
                self.keys.pop();
            } else {
                tail.last = n as u32 - 1;
                tail.end = self.scans[n - 1].time;
            }
            for i in (0..self.keys.len()).rev() {
                if (self.keys[i].last as usize) + 3 < n {
                    break;
                }
                if n <= self.keys[i].first as usize + 11 {
                    self.keys[i].id = self.id();
                }
            }
        }
        let mut prev_index = self.scans.last().and_then(|s| route_index(route, s.time));
        for i in self.scans.len()..count {
            let received = log.raster.time(i);
            let time = if local { received.min(route[0].time().max(received - LAG)) } else { received };
            let pose = pose_at(if self.closed { through(route, received + SCAN_CLOSE) } else { route }, time);
            let index = route_index(route, time);
            let gap = match self.scans.last() {
                Some(prev) => {
                    prev.pose.is_none()
                        || pose.is_none()
                        || time - prev.time >= 0.5
                        || crosses_pose_gap(route, prev_index, index)
                }
                None => true,
            };
            prev_index = index;
            // The same scan's paint is repeated between raster updates. Take
            // exactly one observation, including the few ms of packet skew.
            let packets = &log.points.packets;
            let points =
                packets.index_at(received + 0.015).filter(|&g| received - packets.time(g) < 0.5).map(|g| g as u32);
            let n = self.scans.len() as u32;
            let scan = ScanRef { time, pose, raster: i as u32, points, gap };
            // Check cumulative motion from the anchor so slow creeping cannot
            // accumulate indefinitely in one stationary interval.
            let same = match (self.keys.last(), pose) {
                (Some(key), Some(p)) if !gap => self.scans[key.first as usize].pose.is_some_and(|o| {
                    p.meters - o.meters < 0.025
                        && (p.east - o.east).hypot(p.north - o.north) < 0.025
                        && angle(p.heading - o.heading).abs() < 0.0015
                }),
                _ => false,
            };
            if same {
                let key = self.keys.last_mut().unwrap();
                key.end = time;
                key.last = n;
            } else {
                let id = self.id();
                self.keys.push(Key { time, end: time, first: n, last: n, id });
            }
            self.scans.push(scan);
        }
        // A burst of new scans while creeping must not redraw a verge every
        // 200 ms. The skipped scans still contribute to the averages.
        self.anchors.clear();
        for i in 0..self.keys.len() {
            let key = self.keys[i];
            let scan = &self.scans[key.first as usize];
            let next = self.keys.get(i + 1);
            let keep = match self.anchors.last() {
                None => true,
                Some(last) => match (self.scans[last.first as usize].pose, scan.pose) {
                    (Some(a), Some(b)) => {
                        scan.gap
                            || next.is_none_or(|n| self.scans[n.first as usize].gap)
                            || key.end - key.time >= 0.8
                            || key.time - last.end >= 2.0
                            || b.meters - a.meters >= 2.0
                            || angle(b.heading - a.heading).abs() >= 0.08
                    }
                    _ => true,
                },
            };
            if keep {
                self.anchors.push(key);
            }
        }
    }

    /// The smoothed pose at `time` on the log's pose track.
    pub fn pose_at(&self, log: &Log, time: f64) -> Option<PoseSample> {
        let poses = poses_at(&log.poses, &log.route, if self.closed { time } else { f64::INFINITY });
        with_poses!(poses, route => pose_at(route, time))
    }

    /// The anchors around `time` and the blend by distance travelled (by
    /// time without poses). `pose` defaults to [`Self::pose_at`].
    pub fn brackets(&self, log: &Log, time: f64, pose: Option<&PoseSample>) -> Option<Brackets> {
        let poses = poses_at(&log.poses, &log.route, if self.closed { time } else { f64::INFINITY });
        with_poses!(poses, route => self.brackets_on(route, time, pose))
    }

    fn brackets_on<P: Pose>(&self, route: &[P], time: f64, pose: Option<&PoseSample>) -> Option<Brackets> {
        let latest = self.keys[route_index(&self.keys, time)?];
        if time - latest.end >= 0.5 {
            return None;
        }
        if self.scan(&latest).pose.is_some()
            && time > latest.end
            && crosses_pose_gap(route, route_index(route, latest.end), route_index(route, time))
        {
            return None;
        }
        let fallback;
        let pose = match pose {
            Some(p) => Some(p),
            None => {
                fallback = pose_at(route, time);
                fallback.as_ref()
            }
        };
        let i = route_index(&self.anchors, time)?;
        let a = self.anchors[i];
        let b = match self.anchors.get(i + 1) {
            Some(b) if !self.scan(b).gap && time > a.end => *b,
            _ => return Some(Brackets { a, b: a, mix: 0.0 }),
        };
        let (start, end) = (self.scan(&a).pose, self.scan(&b).pose);
        let mix = match (pose, start, end) {
            (Some(p), Some(s), Some(e)) if e.meters - s.meters > 0.05 => (p.meters - s.meters) / (e.meters - s.meters),
            _ => (time - a.end) / (b.time - a.end),
        };
        Some(Brackets { a, b, mix: mix.clamp(0.0, 1.0) })
    }

    /// At the live edge both published scans are already behind the
    /// playhead. Blend on publication time, still registering each scan to
    /// the current pose. Never delay traffic or extend the freshness limit.
    pub fn live_brackets(&self, log: &Log, time: f64, pose: Option<&PoseSample>) -> Option<Brackets> {
        let current = self.brackets(log, time, pose)?;
        let [.., a, b] = self.keys.as_slice() else { return Some(current) };
        let scan = self.scan(b);
        if scan.gap || scan.pose.is_none() || pose.is_none() || b.time > time {
            return Some(current);
        }
        let received = log.raster.time(scan.raster as usize);
        let age = time - (received + SCAN_CLOSE);
        let interval = received - log.raster.time(a.last as usize);
        let mix = smoothstep(age, 0., interval.clamp(0.04, 0.18));
        Some(Brackets { a: *a, b: *b, mix })
    }

    /// The averaging window of a key: scan indices and weights. A stop uses
    /// its first 11 scans, so it stays identical as a live file grows;
    /// moving windows taper symmetrically in capture time.
    pub fn window_for(&self, key: &Key) -> Vec<(usize, f64)> {
        let scans = &self.scans;
        let (first, last) = (key.first as usize, key.last as usize);
        let (mut lo, mut hi) = (first, last);
        if hi - lo >= 4 {
            hi = hi.min(lo + 10);
        } else {
            while lo > 0 && !scans[lo].gap && first - lo < 3 && key.time - scans[lo - 1].time < 0.8 {
                lo -= 1;
            }
            while hi + 1 < scans.len() && !scans[hi + 1].gap && hi - last < 3 && scans[hi + 1].time - key.end < 0.8 {
                hi += 1;
            }
        }
        (lo..=hi)
            .map(|i| {
                let t = scans[i].time;
                let q = 0f64.max(key.time - t).max(t - key.end) / 0.38;
                (i, (-0.5 * (q * q)).exp())
            })
            .collect()
    }

    /// The window of `key` registered into its frame (what the TypeScript
    /// viewer posts to its worker).
    pub fn scan_window(&self, key: &Key) -> Vec<ScanSource> {
        let origin = self.scan(key).pose;
        self.window_for(key)
            .into_iter()
            .map(|(i, weight)| {
                let s = &self.scans[i];
                ScanSource { weight, transform: relative(origin.as_ref(), s.pose.as_ref()), raster: s.raster }
            })
            .collect()
    }

    /// The raster extends only 18 m behind the recorder. Two past anchors
    /// fill that blind spot, blended by distance so seeks repeat.
    pub fn rear_window(&self, pose: Option<&PoseSample>) -> Option<Brackets> {
        let pose = pose?;
        let bucket = (pose.meters / 12.0).floor() * 12.0;
        let (mut a, mut b) = (None, None);
        let start = route_index(&self.anchors, pose.time)?;
        for key in self.anchors[..=start].iter().rev() {
            let scan = self.scan(key);
            let Some(p) = scan.pose else { break };
            if (p.heading - pose.heading).cos() < 0.5 {
                break;
            }
            if b.is_none() && p.meters <= bucket - 24.0 {
                b = Some(*key);
            }
            if p.meters <= bucket - 36.0 {
                a = Some(*key);
                break;
            }
            if scan.gap {
                break;
            }
        }
        let b = b?;
        Some(Brackets { a: a.unwrap_or(b), b, mix: (pose.meters - bucket) / 12.0 })
    }
}

/// Weighted registration of scans into one grid. The valid sample weight is
/// tracked separately so clipped corners don't darken during a turn.
///
/// Every new scan joins the windows of the few keys before it, so the last
/// sums are kept: a window that only grew costs its new scans.
pub struct ScanFilter {
    /// Oldest use first.
    sums: Vec<Sum>,
    input: Vec<u8>,
}

/// Sums kept: the two scans shown, for paint and area. 3 MiB.
const SUMS: usize = 4;

struct Sum {
    /// What was added, in order. A scan's channel can arrive after it.
    added: Vec<(ScanSource, Option<Blob>)>,
    channel: ScanChannel,
    sum: Vec<f32>,
    weights: Vec<f32>,
}

impl Default for ScanFilter {
    fn default() -> Self {
        Self { sums: vec![], input: vec![0; COUNT] }
    }
}

impl ScanFilter {
    /// Averages `channel` of `source` into `out` ([`COUNT`] bytes). Scans
    /// without the channel are skipped; cells no scan covers read 0.
    pub fn run(&mut self, log: &Log, source: &[ScanSource], channel: ScanChannel, out: &mut [u8]) -> Result<(), RasterError> {
        self.advance(log, source, channel, out, source.len()).map(|_| ())
    }

    /// Register up to `limit` more scans. Only a complete sum can be
    /// normalised and published. A seek can finish a partial sum on demand.
    fn advance(&mut self, log: &Log, source: &[ScanSource], channel: ScanChannel, out: &mut [u8], limit: usize) -> Result<bool, RasterError> {
        // Most crossing masks are empty. Registering seven empty grids
        // against each other costs as much as a busy intersection. In a
        // mixed window keep every empty grid: its weight still counts.
        if channel == ScanChannel::Feature {
            let mut empty = true;
            for s in source {
                if unpack_channel(log, s.raster as usize, channel, &mut self.input)?
                    && self.input.as_chunks::<8>().0.iter().any(|b| *b != [0; 8]) {
                    empty = false;
                    break;
                }
            }
            if empty {
                out[..COUNT].fill(0);
                return Ok(true);
            }
        }
        let mut wanted: Vec<_> = source.iter().map(|s| (*s, channel.blob(log.raster.value(s.raster as usize)))).collect();
        let grown = |s: &Sum| s.channel == channel && wanted.starts_with(&s.added);
        // Out of the list until complete: an unreadable scan drops it.
        let mut own = match self.sums.iter().rposition(grown) {
            Some(i) => self.sums.remove(i),
            None if self.sums.len() < SUMS => Sum { added: vec![], channel, sum: vec![0.0; COUNT], weights: vec![0.0; COUNT] },
            None => {
                let mut old = self.sums.remove(0);
                old.sum.fill(0.0);
                old.weights.fill(0.0);
                Sum { added: vec![], channel, ..old }
            }
        };
        wanted.truncate(own.added.len() + limit);
        for (s, _) in &wanted[own.added.len()..] {
            if unpack_channel(log, s.raster as usize, channel, &mut self.input)? {
                accumulate(&self.input, &s.transform, s.weight, &mut own.sum, &mut own.weights);
            }
        }
        own.added = wanted;
        if own.added.len() < source.len() {
            self.sums.push(own);
            return Ok(false);
        }
        for ((o, &s), &w) in out[..COUNT].iter_mut().zip(&own.sum).zip(&own.weights) {
            // No scan: 0 / 0 casts to 0. A cast straight to u8 is ten times slower.
            *o = (s / w + 0.5) as u32 as u8;
        }
        self.sums.push(own);
        Ok(true)
    }
}

// Inverse warp of a scan into the key's grid, bilinear. A key averages
// several scans while the car drives, so the inner loop is in 1/65536 texel
// integers and runs only over the columns that land in the scan. Between
// two scans it hardly turns, and long runs step from texel to texel.
fn accumulate(src: &[u8], t: &Relative, w: f64, sum: &mut [f32], weights: &mut [f32]) {
    const ONE: f64 = 65536.0;
    let Relative { c, s, dx, dz } = *t;
    let w = w as f32;
    if c == 1.0 && s == 0.0 && dx == 0.0 && dz == 0.0 {
        for ((v, sm), wt) in src.iter().zip(sum.iter_mut()).zip(weights.iter_mut()) {
            *sm += w * f32::from(*v);
            *wt += w;
        }
        return;
    }
    let x0 = COL + SCALE * dx - c * COL - s * ROW;
    let y0 = ROW + SCALE * dz + s * COL - c * ROW;
    let (wm, hm) = ((WIDTH - 1) as f64, (HEIGHT - 1) as f64);
    let (across, down) = ((c * ONE).round() as i32, (-s * ONE).round() as i32);
    // The runs get too short to be worth it.
    let turned = (across - 65536).abs() + down.abs() > 16000;
    // The steps' rounding can overshoot the scan. Beyond the final
    // texel take the last pair with all the weight on its right end.
    let coordinate = |value: i32, size: usize| {
        let end = (size as i32 - 1) << 16;
        if (0..end).contains(&value) {
            ((value >> 16) as usize, value as u32 & 0xffff)
        } else if value < 0 {
            (0, 0)
        } else {
            (size - 2, 65536)
        }
    };
    let texel = |u: i32, v: i32| {
        let (col, fx) = coordinate(u, WIDTH);
        let (row, fy) = coordinate(v, HEIGHT);
        ([col, row], [fx, fy])
    };
    let sample = |([col, row], at): ([usize; 2], [u32; 2])| {
        let [fx, fy] = at.map(|v| (v >> 8) as i32);
        let k = row * WIDTH + col;
        let cells = &src[k..k + WIDTH + 2];
        let [a, b, c, d] = [cells[0], cells[1], cells[WIDTH], cells[WIDTH + 1]].map(i32::from);
        if (a | b | c | d) == 0 { return 0.; }
        let top = a * 256 + (b - a) * fx;
        let bottom = c * 256 + (d - c) * fx;
        (top * 256 + (bottom - top) * fy) as f32 / 65536.0
    };
    for (i, (sum, weights)) in sum.chunks_exact_mut(WIDTH).zip(weights.chunks_exact_mut(WIDTH)).enumerate() {
        let (x, y) = (x0 + i as f64 * s, y0 + i as f64 * c);
        // Columns where 0 <= start + step * column <= end.
        let within = |start: f64, step: f64, end: f64| {
            if step.abs() < 1e-9 { return if (0.0..=end).contains(&start) { (0.0, wm) } else { (1.0, 0.0) }; }
            let (a, b) = (-start / step, (end - start) / step);
            (a.min(b), a.max(b))
        };
        let ((a, b), (c0, c1)) = (within(x, c, wm), within(y, -s, hm));
        let (lo, hi) = (a.max(c0).max(0.0).ceil(), b.min(c1).min(wm).floor());
        if lo > hi { continue; }
        let mut u = ((x + lo * c) * ONE).round() as i32;
        let mut v = ((y - lo * s) * ONE).round() as i32;
        let columns = lo as usize..hi as usize + 1;
        weights[columns.clone()].iter_mut().for_each(|v| *v += w);
        let mut sum = &mut sum[columns];
        if turned {
            for sum in sum {
                *sum += w * sample(texel(u, v));
                u += across;
                v += down;
            }
            continue;
        }
        while !sum.is_empty() {
            let at @ ([col, row], [fx, fy]) = texel(u, v);
            let run = if u < 0 || v < 0 { 1 } else { stays(fx, across - 65536).min(stays(fy, down)).min(WIDTH - 1 - col).min(sum.len()) };
            let (now, rest) = sum.split_at_mut(run);
            if run > 1 {
                let k = row * WIDTH + col;
                blend(now, &src[k..=k + run], &src[k + WIDTH..=k + WIDTH + run], [fx, fy].map(|v| v as u16), [across, down].map(|v| v as u16), w);
            } else {
                now[0] += w * sample(at);
            }
            sum = rest;
            u += across * run as i32;
            v += down * run as i32;
        }
    }
}

/// How many cells from `at`, in 1/65536 texel, stay in its texel when each
/// goes `step` further.
fn stays(at: u32, step: i32) -> usize {
    match step {
        _ if at >= 65536 => 1,
        0 => usize::MAX,
        1.. => ((65535 - at) / step as u32) as usize + 1,
        _ => (at / step.unsigned_abs()) as usize + 1,
    }
}

/// The cells of a run between two rows of texels, in wrapping 16-bit steps so
/// that eight fit in a vector.
#[inline(never)]
fn blend(sum: &mut [f32], top: &[u8], low: &[u8], [fx, fy]: [u16; 2], [across, down]: [u16; 2], w: f32) {
    let n = sum.len();
    let (a, b, c, d) = (&top[..n], &top[1..=n], &low[..n], &low[1..=n]);
    for i in 0..n {
        let x = fx.wrapping_add(across.wrapping_mul(i as u16)) >> 8;
        let y = fy.wrapping_add(down.wrapping_mul(i as u16)) >> 8;
        let mix = |a: u8, b: u8| u16::from(a) * (256 - x) + u16::from(b) * x;
        let (top, low) = (mix(a[i], b[i]), mix(c[i], d[i]));
        sum[i] += w * ((u32::from(top) * u32::from(256 - y) + u32::from(low) * u32::from(y)) as f32 / 65536.0);
    }
}

/// Recent averages of one channel, by key id, oldest evicted first.
#[derive(Default)]
struct Recent {
    entries: VecDeque<(u32, Box<[u8]>)>,
}

impl Recent {
    fn get(&self, id: u32) -> Option<&[u8]> {
        self.entries.iter().find(|e| e.0 == id).map(|e| &*e.1)
    }
    fn store(&mut self, id: u32, bytes: &[u8]) {
        if self.get(id).is_some() {
            return;
        }
        let mut buf = if self.entries.len() >= CACHED_ANCHORS {
            self.entries.pop_front().unwrap().1
        } else {
            vec![0; COUNT].into_boxed_slice()
        };
        buf.copy_from_slice(&bytes[..COUNT]);
        self.entries.push_back((id, buf));
    }
}

/// Averaged anchors for the renderer: one filter and a bounded cache per
/// channel (24 anchors each). Reuses forward scans in the rear window and
/// on short reverse seeks. In `direct` mode (Fast rendering) reads expand
/// the anchor's own scan without averaging or caching.
pub struct ScanAverages {
    direct: bool,
    filter: Option<ScanFilter>,
    /// The [`Timeline`] epoch of the filter's sums.
    epoch: u32,
    recent: [Recent; 3],
}

impl ScanAverages {
    pub fn new(direct: bool) -> Self {
        Self { direct, filter: None, epoch: 0, recent: Default::default() }
    }

    /// Writes the averaged `channel` of `key` into `out` ([`COUNT`] bytes);
    /// the caller may stamp footprints into it, the cache keeps a clean copy.
    pub fn read(&mut self, channel: ScanChannel, log: &Log, tl: &Timeline, key: &Key, out: &mut [u8]) -> Result<(), RasterError> {
        if self.direct {
            let raster = tl.scan(key).raster as usize;
            return match unpack_channel(log, raster, channel, out)? {
                true => Ok(()),
                false => Err(RasterError::Malformed),
            };
        }
        if let Some(hit) = self.recent[channel as usize].get(key.id) {
            out[..COUNT].copy_from_slice(hit);
            return Ok(());
        }
        self.filter(tl).run(log, &tl.scan_window(key), channel, out)?;
        self.recent[channel as usize].store(key.id, out);
        Ok(())
    }

    /// Spend only part of a frame on speculative work. Keep the sums in
    /// the same bounded cache used by ordinary reads, including after seeks.
    pub(super) fn prepare(&mut self, channel: ScanChannel, log: &Log, tl: &Timeline, key: &Key, out: &mut [u8]) {
        if self.direct || self.has(channel, key) { return; }
        let window = tl.scan_window(key);
        // Crossing masks already have a cheap whole-window emptiness test.
        let limit = if channel == ScanChannel::Feature { window.len() } else { 3 };
        if let Ok(true) = self.filter(tl).advance(log, &window, channel, out, limit) {
            self.recent[channel as usize].store(key.id, out);
        }
    }

    fn filter(&mut self, tl: &Timeline) -> &mut ScanFilter {
        let filter = self.filter.get_or_insert_with(ScanFilter::default);
        if self.epoch != tl.epoch {
            self.epoch = tl.epoch;
            filter.sums.clear();
        }
        filter
    }

    pub fn has(&self, channel: ScanChannel, key: &Key) -> bool {
        self.recent[channel as usize].get(key.id).is_some()
    }

    pub fn direct(&self) -> bool {
        self.direct
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::analysis::route::add_pose;
    use crate::log::{BevPoint, PointGroup};

    /// Literal-only LZ4 block with an optional one-pixel landmark.
    pub(crate) fn raster(background: u8, landmark: Option<usize>) -> Vec<u8> {
        let n = COUNT - 15;
        let tail = 1 + n / 255;
        let mut bytes = vec![background; tail + 1 + COUNT];
        bytes[0] = 0xf0;
        bytes[1..tail].fill(255);
        bytes[tail] = (n % 255) as u8;
        if let Some(l) = landmark {
            bytes[tail + 1 + l] = 255;
        }
        bytes
    }

    pub(crate) fn push_raster(log: &mut Log, time: f64, value: &[u8], area: Option<&[u8]>) {
        let value = log.blobs.add(value);
        let area = area.map(|a| log.blobs.add(a));
        log.raster.push(time, Scan { frame: 0, value, area, feature: None });
    }

    pub(crate) fn recording(positions: &[f64]) -> Log {
        let mut log = Log::default();
        for (i, &x) in positions.iter().enumerate() {
            let t = i as f64 * 0.2;
            add_pose(&mut log.poses, t, 0, x as f32, 0.0, 0.0);
            push_raster(&mut log, t + 0.16, &raster(i as u8, None), None);
        }
        log
    }

    fn set_last_raster(log: &mut Log, bytes: &[u8]) {
        let blob = log.blobs.add(bytes);
        log.raster.last_mut().unwrap().1.value = blob;
    }

    fn points(log: &mut Log, time: f64, kind: Option<u8>) {
        let start = log.points.points.len() as u32;
        if let Some(kind) = kind {
            log.points.points.push(BevPoint { x: 0, y: 0, direction: 0 });
            log.points.packets.stage(PointGroup { kind, color: 0, start, len: 1 }).unwrap();
        }
        log.points.packets.commit(time, ());
    }

    fn average(avg: &mut ScanAverages, ch: ScanChannel, log: &Log, tl: &Timeline, key: &Key) -> Vec<u8> {
        let mut out = vec![0; COUNT];
        avg.read(ch, log, tl, key, &mut out).unwrap();
        out
    }

    #[test]
    fn translated_scan_includes_the_last_texel_and_weights_empty_paint() {
        let mut src = vec![0; COUNT];
        src[COUNT - 1] = 255;
        let shift = Relative { c: 1., s: 0., dx: 1. / SCALE, dz: 1. / SCALE };
        let (mut sum, mut weights) = (vec![1.; COUNT], vec![2.; COUNT]);
        accumulate(&src, &shift, 0.5, &mut sum, &mut weights);
        for i in 0..COUNT {
            let covered = i % WIDTH < WIDTH - 1 && i / WIDTH < HEIGHT - 1;
            assert_eq!(weights[i], if covered { 2.5 } else { 2. });
            assert_eq!(sum[i], if i == COUNT - WIDTH - 2 { 128.5 } else { 1. });
        }
    }

    #[test]
    fn a_turned_scan_warps_to_within_a_level_of_exact_bilinear_sampling() {
        let src: Vec<u8> = (0..COUNT).map(|i| (127.0 + 60.0 * ((i % WIDTH) as f64 / 9.0).sin() + 60.0 * ((i / WIDTH) as f64 / 7.0).cos()) as u8).collect();
        // Also so little that most of a row steps from texel to texel.
        for (yaw, dx, dz) in [(0.0, 0.4, -7.3), (0.0, -2.0, 5.0), (0.002, 0.3, -2.7), (-0.03, -0.6, -1.9), (0.2, 3.0, 5.0), (-1.4, -9.0, 20.0), (3.0, 1.0, -60.0), (0.0, 500.0, 0.0)] {
            let t = Relative { dx, dz, c: f64::cos(yaw), s: f64::sin(yaw) };
            let (mut sum, mut weights) = (vec![0.0; COUNT], vec![0.0; COUNT]);
            accumulate(&src, &t, 0.7, &mut sum, &mut weights);
            for i in 0..COUNT {
                let (x, z) = ((i % WIDTH) as f64 - COL, (i / WIDTH) as f64 - ROW);
                let (u, v) = (COL + SCALE * dx + x * t.c + z * t.s, ROW + SCALE * dz + z * t.c - x * t.s);
                let margin = u.min(v).min((WIDTH - 1) as f64 - u).min((HEIGHT - 1) as f64 - v);
                if margin.abs() < 1e-6 { continue; }
                assert_eq!(weights[i] > 0.0, margin > 0.0, "{yaw} {i}");
                if margin < 0.0 { continue; }
                let (k, fx, fy) = (v as usize * WIDTH + u as usize, u.fract(), v.fract());
                let at = |k: usize| f64::from(src[k]);
                let (top, bottom) = (at(k) + fx * (at(k + 1) - at(k)), at(k + WIDTH) + fx * (at(k + WIDTH + 1) - at(k + WIDTH)));
                let exact = top + fy * (bottom - top);
                assert!((f64::from(sum[i] / weights[i]) - exact).abs() < 0.5, "{yaw} {i}");
            }
        }
    }

    #[test]
    fn a_window_that_grew_averages_like_a_new_one() {
        let mut log = recording(&[0., 0.7, 1.5, 2.4, 3.1, 3.9, 4.6, 5.8, 6.4]);
        let sources = Timeline::new(&log).scan_window(&Timeline::new(&log).keys[4]);
        assert_eq!(sources.len(), 7);
        let average = |filter: &mut ScanFilter, log: &Log, channel, n: usize| {
            let mut out = vec![0; COUNT];
            filter.run(log, &sources[..n], channel, &mut out).unwrap();
            out
        };
        let mut kept = ScanFilter::default();
        for n in [2, 4, 5, 5, 3, 7] {
            // Other channels and windows in between.
            average(&mut kept, &log, ScanChannel::Area, n);
            assert!(average(&mut kept, &log, ScanChannel::Pixels, n) == average(&mut ScanFilter::default(), &log, ScanChannel::Pixels, n), "{n}");
        }
        assert!(kept.sums.len() <= SUMS);
        // The area of a scan already added arrives.
        let blob = log.blobs.add(&raster(77, None));
        let last = ScanSource { raster: 8, ..sources[0] };
        let mut out = vec![0; COUNT];
        for expected in [0, 77] {
            log.raster.last_mut().unwrap().1.area = (expected > 0).then_some(blob);
            kept.run(&log, &[last], ScanChannel::Area, &mut out).unwrap();
            assert!(out.contains(&expected) && out.iter().all(|&v| v == 0 || v == expected));
        }
    }

    fn close(a: f64, b: f64, digits: i32) -> bool {
        (a - b).abs() < 10f64.powi(-digits) / 2.0
    }

    #[test]
    fn live_blends_registered_scans_after_publication_and_expires() {
        let log = recording(&[0., 2.6, 5.2, 7.8, 10.4]);
        let mut tl = Timeline::default();
        for (t, expected) in [(0.47, 0.009), (0.55, 0.5), (0.65, 1.)] {
            tl.update_at(&log, t);
            let pose = tl.pose_at(&log, t);
            let pair = tl.live_brackets(&log, t, pose.as_ref()).unwrap();
            assert_eq!((pair.a.first, pair.b.first), (0, 1));
            assert!((pair.mix - expected).abs() < 0.002, "{pair:?}");
        }
        let pose = tl.pose_at(&log, 0.55);
        tl.scans[1].gap = true;
        let pair = tl.live_brackets(&log, 0.55, pose.as_ref()).unwrap();
        assert_eq!(pair.a, pair.b);
        assert!(tl.live_brackets(&log, 0.8, pose.as_ref()).is_none());
    }

    #[test]
    fn closed_scans_exclude_future_packets_on_seek_and_rewind() {
        let mut log = Log::default();
        push_raster(&mut log, 0.0, &raster(1, None), None);
        push_raster(&mut log, 0.2, &raster(2, None), None);
        let mut tl = Timeline::default();
        for (time, count) in [(0.09, 0), (0.11, 1), (0.31, 2), (0.25, 1), (0.0, 0)] {
            tl.update_at(&log, time);
            assert_eq!(tl.scans.len(), count);
            assert!(tl.keys.iter().all(|k| (k.last as usize) < count));
        }
    }

    #[test]
    fn empty_crossing_masks_still_count_in_a_mixed_window() {
        let mut log = Log::default();
        let mut filter = ScanFilter::default();
        let mut out = vec![255; COUNT];
        for (i, value) in [0, 0, 240].into_iter().enumerate() {
            push_raster(&mut log, i as f64, &raster(0, None), None);
            log.raster.last_mut().unwrap().1.feature = Some(log.blobs.add(&raster(value, None)));
            let sources = (0..=i).map(|k| ScanSource { raster: k as u32, weight: 1., transform: Relative::default() }).collect::<Vec<_>>();
            filter.run(&log, &sources, ScanChannel::Feature, &mut out).unwrap();
            assert!(out.iter().all(|&x| x == if i == 2 { 80 } else { 0 }));
        }
    }

    #[test]
    fn warps_a_fixed_landmark_into_the_same_cell_before_averaging() {
        let mut log = Log::default();
        let landmark = 305 * WIDTH + COL as usize;
        for i in 0..6 {
            let t = i as f64 * 0.2;
            add_pose(&mut log.poses, t, 0, i as f32, 0.0, 0.0);
            push_raster(&mut log, t + 0.16, &raster(0, Some(landmark + 3 * i * WIDTH)), None);
        }
        let tl = Timeline::new(&log);
        let k = tl.keys[2];
        let pixels = average(&mut ScanAverages::new(false), ScanChannel::Pixels, &log, &tl, &k);
        let center = landmark + 6 * WIDTH;
        assert_eq!(pixels[center], 255);
        assert_eq!(pixels[center + 3 * WIDTH], 0);
        assert_eq!(pixels[center - 3 * WIDTH], 0);
        // The surface has moved halfway to the next scan before it arrives.
        let pair = tl.brackets(&log, 0.5, None).unwrap();
        assert_eq!(pair.a.id, k.id);
        assert!(close(pair.mix, 0.25, 2));
        let now = pose_at(&log.poses, 0.5);
        assert!(close(relative(now.as_ref(), tl.scan(&pair.a).pose.as_ref()).dz, -0.5, 2));
        assert!(close(relative(now.as_ref(), tl.scan(&pair.b).pose.as_ref()).dz, 1.5, 2));
    }

    #[test]
    fn projects_a_left_turn_and_interpolates_through_the_heading_wrap() {
        let mut log = recording(&[0.0, 1.0, 2.0]);
        let from = PoseSample::of(&log.poses[0]);
        let turn = PoseSample { heading: std::f64::consts::FRAC_PI_2, ..PoseSample::of(&log.poses[1]) };
        let Relative { dx, dz, c, s } = relative(Some(&from), Some(&turn));
        // Landmark five metres ahead, now four metres to the right.
        assert!(close(dx - 5.0 * s, 4.0, 2));
        assert!(close(dz - 5.0 * c, 0.0, 2));
        log.poses[0].heading = std::f32::consts::PI - 0.1;
        log.poses[1].heading = -std::f32::consts::PI + 0.1;
        assert!(close(pose_at(&log.poses, 0.1).unwrap().heading, std::f64::consts::PI, 2));
    }

    #[test]
    fn averages_a_bounded_set_of_stationary_scans_identically_after_appends() {
        let mut log = recording(&[0.0; 24]);
        let mut tl = Timeline::new(&log);
        let key = tl.brackets(&log, 1.0, None).unwrap().a;
        let mut avg = ScanAverages::new(false);
        assert_eq!(tl.window_for(&key).len(), 11);
        assert_eq!(average(&mut avg, ScanChannel::Pixels, &log, &tl, &key)[0], 5);
        assert_eq!(tl.brackets(&log, 4.0, None).unwrap().a.id, key.id);
        for (i, x) in [(24, 1.0), (25, 2.0), (26, 3.0)] {
            let t = i as f64 * 0.2;
            add_pose(&mut log.poses, t, 0, x, 0.0, 0.0);
            push_raster(&mut log, t + 0.16, &raster(i as u8, None), None);
        }
        tl.update(&log);
        let moving = tl.brackets(&log, 4.9, None).unwrap();
        assert!(moving.mix > 0.0);
        average(&mut avg, ScanChannel::Pixels, &log, &tl, &moving.b);
        assert_eq!(tl.brackets(&log, 2.0, None).unwrap().a.id, key.id);
        assert_eq!(average(&mut avg, ScanChannel::Pixels, &log, &tl, &key)[0], 5);
        let fresh = Timeline::new(&log);
        let shape = |t: &Timeline| t.keys.iter().map(|k| (k.time, k.end, k.first, k.last)).collect::<Vec<_>>();
        assert_eq!(shape(&tl), shape(&fresh));
        assert_eq!(tl.scans, fresh.scans);
    }

    #[test]
    fn does_not_freeze_creeping_motion_or_mix_across_gaps() {
        let mut log = recording(&[0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06]);
        log.poses[5].gap = true;
        let tl = Timeline::new(&log);
        assert!(tl.keys.len() > 2);
        let previous = tl.brackets(&log, 0.7, None).unwrap().a;
        assert!(tl.window_for(&previous).iter().all(|&(i, _)| tl.scans[i].time < 1.0));
        let mut split = Log { poses: log.poses.clone(), ..Log::default() };
        for i in [0, 4] {
            push_raster(&mut split, log.raster.time(i), &raster(i as u8, None), None);
        }
        let st = Timeline::new(&split);
        assert_eq!(st.window_for(&st.keys[0]).len(), 1);
        assert!(st.brackets(&split, 0.6, None).is_none());
        assert!(tl.brackets(&log, 10.0, None).is_none());
    }

    #[test]
    fn uses_one_unshifted_observation_without_poses_and_picks_the_paint_packet() {
        let mut log = recording(&[0.0, 1.0, 2.0]);
        log.poses.clear();
        points(&mut log, 0.15, None);
        points(&mut log, 0.163, Some(12));
        let tl = Timeline::new(&log);
        let key = tl.brackets(&log, 0.3, None).unwrap().a;
        assert_eq!(tl.scan(&key).points, Some(1));
        assert_eq!(key.time, 0.16);
        assert!(tl.scan(&key).pose.is_none());
        assert_eq!(tl.window_for(&key).len(), 1);
    }

    #[test]
    fn blends_a_slow_departure_by_distance() {
        let log = recording(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.05, 0.1, 0.2, 0.5, 1.0, 1.5, 2.0, 3.0]);
        let tl = Timeline::new(&log);
        let midway = tl.brackets(&log, 1.6, None).unwrap();
        assert_eq!((midway.a.first, midway.b.first), (0, 12));
        assert!(midway.mix < 0.15);
        assert!(close(tl.brackets(&log, 2.0, None).unwrap().mix, 0.5, 1));
    }

    #[test]
    fn refreshes_the_trailing_window_when_a_paint_packet_completes() {
        let mut log = recording(&[0.0, 1.0, 2.0]);
        let mut tl = Timeline::new(&log);
        let first = tl.keys[0];
        points(&mut log, 0.564, Some(10));
        tl.update(&log);
        assert_eq!(tl.scans.last().unwrap().points, Some(0));
        assert_ne!(tl.keys[0].id, first.id);
        assert_eq!(tl.scans.len(), 3);
    }

    #[test]
    fn blends_historical_road_by_distance_and_stops_at_scan_gaps() {
        let positions: Vec<f64> = (0..19).map(|i| i as f64 * 3.0).collect();
        let log = recording(&positions);
        let mut tl = Timeline::new(&log);
        let end = PoseSample::of(log.poses.last().unwrap());
        let pair = tl.rear_window(Some(&end)).unwrap();
        assert_eq!(pair.mix, 0.5);
        assert!(tl.scan(&pair.a).pose.unwrap().meters <= 12.0);
        assert!(tl.scan(&pair.b).pose.unwrap().meters <= 24.0);
        assert!(pair.a.time < pair.b.time);
        let i = tl.anchors[tl.anchors.len() - 2].first as usize;
        tl.scans[i].gap = true;
        assert!(tl.rear_window(Some(&end)).is_none());
    }

    #[test]
    fn aligns_the_area_channel_separately_skipping_missing_samples() {
        let base = recording(&[0.0, 0.0, 0.0]);
        let mut log = Log { poses: base.poses.clone(), ..Log::default() };
        for i in 0..3 {
            let area = raster(180, None);
            push_raster(&mut log, base.raster.time(i), &raster(i as u8, None), (i != 1).then_some(&area[..]));
        }
        let tl = Timeline::new(&log);
        let k = tl.keys[0];
        assert_eq!(average(&mut ScanAverages::new(false), ScanChannel::Area, &log, &tl, &k)[100], 180);
        assert_eq!(average(&mut ScanAverages::new(false), ScanChannel::Pixels, &log, &tl, &k)[100], 1);
    }

    #[test]
    fn live_rollover_cannot_read_a_previous_windows_surface() {
        let mut timeline = Timeline::default();
        let mut averages = ScanAverages::new(false);
        for value in [31, 170, 0] {
            let mut log = Log::default();
            push_raster(&mut log, 0.2, &raster(value, None), None);
            timeline.reset_history();
            timeline.update_at(&log, 0.4);
            let pixels = average(&mut averages, ScanChannel::Pixels, &log, &timeline, &timeline.keys[0]);
            assert_eq!(pixels[COUNT / 2], value);
        }
    }

    #[test]
    fn keeps_cached_scans_clean_and_refreshes_the_streaming_tail() {
        let mut log = recording(&[0.0, 1.0, 2.0]);
        let mut tl = Timeline::new(&log);
        let mut avg = ScanAverages::new(false);
        let key = tl.keys[1];
        let mut out = vec![0; COUNT];
        avg.read(ScanChannel::Pixels, &log, &tl, &key, &mut out).unwrap();
        let value = out[2000];
        out[2000] = 234;
        average(&mut avg, ScanChannel::Pixels, &log, &tl, &tl.keys[0].clone());
        assert_eq!(average(&mut avg, ScanChannel::Pixels, &log, &tl, &key)[2000], value);
        set_last_raster(&mut log, &raster(150, None));
        tl.update(&log);
        assert!(average(&mut avg, ScanChannel::Pixels, &log, &tl, &tl.keys[1].clone())[2000] > value);
    }

    #[test]
    fn decodes_an_unaveraged_anchor_in_fast_rendering() {
        let mut log = Log { poses: recording(&[0.0, 1.0, 2.0]).poses, ..Log::default() };
        for (i, v) in [0u8, 190, 2].into_iter().enumerate() {
            push_raster(&mut log, i as f64 * 0.2 + 0.16, &raster(v, None), None);
        }
        let tl = Timeline::new(&log);
        let mut direct = ScanAverages::new(true);
        let key = tl.keys[1];
        assert_eq!(average(&mut direct, ScanChannel::Pixels, &log, &tl, &key)[100], 190);
        assert!(direct.read(ScanChannel::Area, &log, &tl, &key, &mut vec![0; COUNT]).is_err());
        assert!(average(&mut ScanAverages::new(false), ScanChannel::Pixels, &log, &tl, &key)[100] < 190);
    }

    #[test]
    fn prefetches_the_same_bytes_and_isolates_a_late_result_from_the_tail() {
        let mut log = recording(&[0.0, 1.0, 2.0, 3.0, 4.0]);
        let mut tl = Timeline::new(&log);
        let key = tl.keys[3];
        let mut pixels = vec![0; COUNT];
        let mut cached = ScanAverages::new(false);
        cached.read(ScanChannel::Pixels, &log, &tl, &key, &mut pixels).unwrap();
        let fresh = average(&mut ScanAverages::new(false), ScanChannel::Pixels, &log, &tl, &key);
        assert_eq!(average(&mut cached, ScanChannel::Pixels, &log, &tl, &key), fresh);
        set_last_raster(&mut log, &raster(240, None));
        tl.update(&log);
        let replacement = tl.keys[3];
        assert!(!cached.has(ScanChannel::Pixels, &replacement));
        assert!(average(&mut cached, ScanChannel::Pixels, &log, &tl, &replacement)[100] > pixels[100]);
    }

    #[test]
    fn evicts_the_oldest_anchor_beyond_the_cache_bound() {
        let mut r = Recent::default();
        let bytes = vec![1; COUNT];
        for id in 0..CACHED_ANCHORS as u32 + 2 {
            r.store(id, &bytes);
        }
        assert_eq!(r.entries.len(), CACHED_ANCHORS);
        assert!(r.get(0).is_none() && r.get(1).is_none() && r.get(2).is_some());
    }
}
