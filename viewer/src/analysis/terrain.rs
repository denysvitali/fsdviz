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
//! let mut avg = average::ScanAverages::new(fast);    // one per renderer: filter + 3 × 24-anchor caches
//! avg.read(ScanChannel::Pixels, &log, &tl, &pair.a, &mut pixels)?;  // caller-owned COUNT bytes
//! ```
//!
//! A [`Key`] is a run of scans at (nearly) the same place; its `id` changes
//! whenever streaming can change its average, so caches and GPU slots key
//! on `id` (the TypeScript object identity). Raster blobs stay LZ4 in the
//! log and are expanded on demand into reused buffers.
use super::pose::{angle, crosses_pose_gap, drive_poses, pose_at, poses_at, relative, through, with_poses, PoseSample, Poses, Relative};
use super::route::{route_index, Pose, Timed};
use crate::log::{lz4, Blob, Log, Scan};
pub mod average;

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
/// A live scan starts to show this much later: a frame to average half of it.
const SCAN_LEAD: f64 = 0.02;
/// Without another scan for this long, the road no longer shows the last one.
const FRESH: f64 = 0.5;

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
            // Paint and raster travel in separate packets. Choose the closest
            // one by the scan deadline. Taking the last packet in that
            // interval can steal the next scan during a burst.
            let packets = &log.points.packets;
            let before = packets.index_at(received);
            let after = before.map_or(0, |g| g + 1);
            let points = before.into_iter().chain((after < packets.len()).then_some(after))
                .filter(|&g| (packets.time(g) - received).abs() <= SCAN_CLOSE)
                .min_by(|&a, &b| (packets.time(a) - received).abs().total_cmp(&(packets.time(b) - received).abs()))
                .map(|g| g as u32);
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
        let latest = self.keys[route_index(&self.keys, time)?];
        // A scan is a quarter of a second old when it first shows live. Count
        // from its receipt like any stream, or a late successor blanks the road.
        let since = if self.closed { log.raster.time(self.scans[latest.last as usize].raster as usize) } else { latest.end };
        if time - since >= FRESH { return None; }
        with_poses!(poses, route => self.brackets_on(route, latest, time, pose))
    }

    fn brackets_on<P: Pose>(&self, route: &[P], latest: Key, time: f64, pose: Option<&PoseSample>) -> Option<Brackets> {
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
        let age = time - (received + SCAN_CLOSE + SCAN_LEAD);
        let interval = received - log.raster.time(a.last as usize);
        let mix = smoothstep(age, 0., interval.clamp(0.04, 0.16));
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

#[cfg(test)]
pub(crate) mod tests;
