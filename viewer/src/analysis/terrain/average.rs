//! Averages registered scans and caches the results.
use super::{unpack_channel, Key, RasterError, ScanChannel, ScanSource, Timeline, COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use crate::analysis::pose::Relative;
use crate::log::{Blob, Log};
use std::collections::VecDeque;

/// Anchors cached per channel (three channels stay under 7 MiB).
pub const CACHED_ANCHORS: usize = 24;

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
    pub(in crate::analysis) fn prepare(&mut self, channel: ScanChannel, log: &Log, tl: &Timeline, key: &Key, out: &mut [u8]) {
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
mod tests;
