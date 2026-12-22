//! UISV loading and inspection share packet readers. Inspection writes to a temporary log.
mod navigation;
mod parking;
mod road;
mod traffic;

use std::collections::HashMap;

use super::block;
use super::ape::{self, BIRDSEYE, GEARS, MESSAGES};
use super::details::{Details, Put, Sink, Skip, Value};
use super::frame;
use super::lz4;
use super::model::*;
use super::table::{FieldSet, Table};
use crate::analysis::route::{add_fix, add_pose};

/// Loading-only indices. Tile placements and packet addresses stay separate
/// even when two observations carry the same image.
#[derive(Default)]
struct Frames {
    // Live feeds have no archive to re-read. Keep the surface JPEG for
    // paint, discard disabled voxel images, and budget only retained input.
    live: bool,
    discarded: u64,
    poses: HashMap<String, (f64, Transform)>,
    tiles: HashMap<u128, Blob>,
    rasters: HashMap<u128, Blob>,
}

fn image(index: &mut HashMap<u128, Blob>, bytes: &[u8], store: impl FnOnce() -> Blob) -> Blob {
    // Cap transient metadata even for a recording with all unique images.
    if index.len() >= 65_536 {
        index.clear();
    }
    *index.entry(xxhash_rust::xxh3::xxh3_128(bytes)).or_insert_with(store)
}

/// Decompressed payloads are at most 1 MiB, like the TypeScript codec.
const MAX_EXPANDED: usize = 1 << 20;

// The live windows overlap for roughly a second. Grounded objects need
// a longer history of observations and poses, without retaining the rest
// of those packets (tracks, images or any archive offsets).
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
impl Log {
    fn continue_ground(&mut self, old: &Log) {
        use crate::analysis::{barriers::EDGE_LIFETIME, landmark_hold::HOLD, pose::POSE_HALF_WINDOW};
        let cutoff = old.duration - HOLD;
        // Keep a bracketing sample for pose interpolation and smoothing.
        // Count limits also bound retention if timestamps stop advancing.
        fn first<T: Timed>(poses: &[T], from: f64) -> usize {
            let i = poses.partition_point(|p| p.time() < from).saturating_sub(1);
            i.max(poses.len().saturating_sub(2048))
        }
        let from = cutoff - POSE_HALF_WINDOW;
        self.poses.extend_from_slice(&old.poses[first(&old.poses, from)..]);
        // The first GPS fix defines the tangent plane for every later fix.
        let start = first(&old.route, from);
        if start > 0 {
            self.route.push(old.route[0]);
        }
        self.route.extend_from_slice(&old.route[start..]);
        if start > 1 {
            self.route[1].gap = true;
        }

        // Only copy complete packets. Empty packets matter for the
        // timing of the hold and for the latest observed signal state.
        fn recent<T: Copy>(stream: &Lists<T>, next: &mut Lists<T>, cutoff: f64, limit: usize) {
            let mut begin = stream.len();
            let mut room = Column::<T>::CAP;
            while begin > stream.len().saturating_sub(limit) {
                let i = begin - 1;
                let n = stream.items(i).len();
                if stream.time(i) < cutoff || n > room {
                    break;
                }
                begin = i;
                room -= n;
            }
            for i in begin..stream.len() {
                for &item in stream.items(i) {
                    next.stage(item).expect("previously decoded packet fits one chunk");
                }
                next.commit(stream.time(i), ());
            }
        }
        recent(&old.landmarks, &mut self.landmarks, cutoff, 1024);
        // Raised edges can be more than a second apart. The overlap
        // alone can lose a still-visible roadside until the next scan.
        recent(&old.edges, &mut self.edges, old.duration - EDGE_LIFETIME, 2);
    }
}

/// Incremental reader: see the module docs of [`super::model`].
#[derive(Default)]
pub struct LogBuilder {
    logical: u64,
    decoder: block::Decoder,
    started: bool,
    pending: Vec<u8>,
    cursor: usize,
    log: Log,
    frames: Frames,
    scratch: Vec<u8>,
    start: Option<i64>,
    received: u64,
    stopped: bool,
}

impl LogBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    /// The log decoded so far.
    pub fn log(&self) -> &Log {
        &self.log
    }

    /// Bytes pushed so far (progress against the file size).
    pub fn received(&self) -> u64 {
        self.received
    }

    /// Whether decoding stopped at damage (`log().warning` says why).
    pub fn stopped(&self) -> bool {
        self.stopped
    }

    fn stop(&mut self, why: &str, at: u64) {
        self.stopped = true;
        self.log.warning = format!("{why} at byte {at}. Replay ends here.");
    }

    /// Decodes every complete record in the bytes received so far.
    pub fn push(&mut self, bytes: &[u8]) {
        self.queue(bytes);
        while let Some((block, _)) = self.next_block() {
            self.consume(block, None);
        }
    }

    pub(crate) fn queue(&mut self, bytes: &[u8]) {
        self.received += bytes.len() as u64;
        if self.stopped {
            return;
        }
        if !self.started {
            let n = bytes.len().min(8 - self.pending.len());
            self.pending.extend_from_slice(&bytes[..n]);
            if self.pending.len() < 8 {
                return;
            }
            if self.pending != block::MAGIC {
                self.stop("Expected an .fsdv2 file", 0);
                return;
            }
            self.pending.clear();
            self.started = true;
            self.pending.extend_from_slice(&bytes[n..]);
            return;
        }
        self.pending.drain(..self.cursor);
        self.cursor = 0;
        self.pending.extend_from_slice(bytes);
    }

    /// The async reader can hand one complete frame to a worker. Keep
    /// the stored bytes until it returns, so even a failed worker can
    /// resume at exactly the same offset with the native decoder.
    pub(crate) fn next_block(&mut self) -> Option<(block::Block, &[u8])> {
        let data = &self.pending[self.cursor..];
        if self.stopped || !self.started || data.len() < block::HEADER {
            return None;
        }
        let at = self.received - data.len() as u64;
        match block::Block::parse(data, at + block::HEADER as u64, self.logical) {
            Ok(b) => Some((b, data.get(..block::HEADER + b.stored)?)),
            Err(e) => {
                self.stopped = true;
                self.log.warning = format!("{e} at byte {at}. Replay ends here.");
                None
            }
        }
    }

    pub(crate) fn consume(&mut self, block: block::Block, expanded: Option<Vec<u8>>) {
        let at = block.physical - block::HEADER as u64;
        let start = self.cursor + block::HEADER;
        self.cursor = start + block.stored;
        let data = match expanded {
            Some(data) => data,
            None => match block.expand_with(&self.pending[start..self.cursor], &mut self.decoder) {
                Ok(data) => data,
                Err(e) => return self.stop(e, at),
            }
        };
        self.log.blocks.borrow_mut().push(block);
        // V2 blocks never split records. Keep the worker buffer as the only copy.
        let mut rest = data.as_slice();
        while !rest.is_empty() {
            let r = match frame::parse_in_block(rest, self.logical) {
                Some(Ok(r)) => r,
                Some(Err(frame::Error::Size { offset })) => return self.stop("Invalid record length", offset),
                Some(Err(frame::Error::Checksum { offset })) => return self.stop("Checksum mismatch", offset),
                None => return self.stop("Incomplete record inside block", at),
            };
            if let Err(why) = record(&mut self.log, &mut self.frames, &mut self.scratch, &mut self.start, r, r.size()) {
                return self.stop(why, r.offset);
            }
            self.logical += r.size() as u64;
            rest = &rest[r.size()..];
        }
    }

    /// Begin a bounded successor without resetting session time, the
    /// chained pose frame, or odometry. The next record goes to both logs.
    #[cfg(any(test, target_arch = "wasm32", feature = "native"))]
    pub(crate) fn continue_live(&mut self, prior: &Self) {
        let old = &prior.log;
        self.start = prior.start;
        self.log.start_ms = old.start_ms;
        self.log.duration = old.duration;
        self.log.continue_ground(old);
        if let Some((time, &v)) = old.speed.last() {
            self.log.speed.push(time, v);
        }
        if let Some((time, &motion)) = old.motion.last() {
            self.log.motion.push(time, motion);
        }
        if let Some((time, &on)) = old.brakes.last() {
            self.log.brakes.push(time, on);
        }
        if let Some((time, &state)) = old.openings.last() {
            self.log.openings.push(time, state);
        }
        if let Some((time, &state)) = old.engaged.last() {
            self.log.engaged.push(time, state);
        }
        if let Some((time, &gear)) = old.gears.last() {
            self.log.gears.push(time, gear);
        }
        self.frames.poses.extend(prior.frames.poses.iter()
            .filter(|(_, (at, _))| old.duration - at <= 0.1)
            .map(|(k, &v)| (k.clone(), v)));
    }

    #[cfg(any(test, target_arch = "wasm32", feature = "native"))]
    pub(crate) fn live_bytes(&self) -> u64 {
        self.received.saturating_sub(self.frames.discarded)
    }

    #[cfg(any(test, target_arch = "wasm32", feature = "native"))]
    pub(crate) fn live_record(&mut self, mut r: frame::Record) -> Result<(), &'static str> {
        let size = r.size();
        self.frames.live = true;
        r.offset = self.received;
        self.received += size as u64;
        record(&mut self.log, &mut self.frames, &mut self.scratch, &mut self.start, r, size)
    }

    /// Ends the input. `Err` when nothing decodable arrived.
    pub fn finish(mut self) -> Result<Log, String> {
        if !self.stopped {
            let at = self.logical;
            if !self.started {
                self.stop("Expected an .fsdv2 file", at);
            } else if self.cursor != self.pending.len() {
                self.stop("Incomplete FSDLOG block", self.received - (self.pending.len() - self.cursor) as u64);
            }
        }
        if self.log.channels.is_empty() {
            return Err(if self.log.warning.is_empty() { "No UISV messages".into() } else { self.log.warning });
        }
        self.log.shrink();
        Ok(self.log)
    }
}

fn record(
    log: &mut Log,
    frames: &mut Frames,
    scratch: &mut Vec<u8>,
    start: &mut Option<i64>,
    r: frame::Record,
    size: usize,
) -> Result<(), &'static str> {
    let Ok(source) = std::str::from_utf8(r.source) else {
        return Err("Invalid source address");
    };
    if r.offset > MAX_OFFSET {
        return Err("File too large");
    }
    let first = *start.get_or_insert_with(|| {
        log.start_ms = r.time_ns / 1_000_000;
        r.time_ns
    });
    let time = log.duration.max(r.time_ns.wrapping_sub(first) as f64 / 1e9);
    let b = expand(r.payload, scratch).map_err(|_| "Invalid LZ4 block")?;
    let tags = Tags::parse(source);
    log.sequence.omit(tags.omit);
    message(log, frames, time, b, r.offset, size)?;
    if let Some(on) = tags.brake {
        log.brakes.push(time, on);
    }
    if let Some(state) = tags.state {
        log.openings.push(time, state & !PARK);
    }
    log.records += 1;
    log.duration = time;
    Ok(())
}

/// `Scene.state` park bit: the viewer derives it from the gear.
const PARK: u16 = 1 << 7;

/// Recorder tags after the sender in a record source:
/// `sender[;brake=0|1][;state=<u16>][;omit=<n>]`. Unknown keys and malformed values are
/// ignored, so older and newer recorders both stay readable.
#[derive(Debug, Default, PartialEq)]
pub(crate) struct Tags {
    pub brake: Option<bool>,
    pub state: Option<u16>,
    /// Packets the recorder left out on purpose since the last such tag.
    pub omit: u64,
}

impl Tags {
    pub(crate) fn parse(source: &str) -> Self {
        let mut tags = Self::default();
        for (key, value) in source.split(';').skip(1).filter_map(|t| t.split_once('=')) {
            match key {
                "brake" => match value {
                    "0" => tags.brake = Some(false),
                    "1" => tags.brake = Some(true),
                    _ => {}
                },
                "state" if value.bytes().all(|b| b.is_ascii_digit()) => {
                    if let Ok(v) = value.parse() {
                        tags.state = Some(v);
                    }
                }
                "omit" if value.bytes().all(|b| b.is_ascii_digit()) => tags.omit = value.parse().unwrap_or(0),
                _ => {}
            }
        }
        tags
    }
}

/// The UISV FlatBuffer in one record's bytes (header included), checked
/// again because the source may have changed since loading.
pub(crate) fn record_payload<'a>(record: &'a [u8], scratch: &'a mut Vec<u8>) -> Result<&'a [u8], String> {
    match frame::parse(record, 0) {
        Some(Ok(r)) if r.size() == record.len() => expand(r.payload, scratch),
        Some(Ok(_)) => Err("Record size mismatch".into()),
        Some(Err(e)) => Err(format!("{e:?}")),
        None => Err("Incomplete record".into()),
    }
}

/// The bytes of a [`Blob::Record`] from its record (read at `blob.record()`).
pub fn extract(blob: Blob, record: &[u8]) -> Result<Vec<u8>, String> {
    let Blob::Record { size, start, len, .. } = blob else { return Err("Blob is in memory".into()) };
    if record.len() != size as usize {
        return Err("Record size mismatch".into());
    }
    let mut scratch = vec![];
    let b = record_payload(record, &mut scratch)?;
    b.get(start as usize..start as usize + len as usize).map(<[u8]>::to_vec).ok_or_else(|| "Blob outside the record".into())
}

/// The UISV FlatBuffer of a payload, expanding `compdat\0` LZ4 records.
pub(crate) fn expand<'a>(payload: &'a [u8], scratch: &'a mut Vec<u8>) -> Result<&'a [u8], String> {
    match payload.strip_prefix(b"compdat\0") {
        None => Ok(payload),
        Some(block) => {
            scratch.resize(MAX_EXPANDED, 0);
            let n = lz4::unpack(block, scratch).ok_or("Invalid LZ4 block")?;
            Ok(&scratch[..n])
        }
    }
}

pub(crate) fn root(b: &[u8]) -> Result<(Table<'_>, Table<'_>, u8), &'static str> {
    if b.get(4..8) != Some(b"UISV") {
        return Err("Expected UISV payload");
    }
    let root = Table::root(b).ok_or("Expected UISV payload")?;
    let t = root.child(2).ok_or("Missing UISV offset")?;
    Ok((root, t, root.u8(1)))
}

/// Envelope sequence (field 0) and ticks (field 3).
pub(crate) fn envelope(b: &[u8]) -> (Option<u64>, Option<u64>) {
    match root(b) {
        Ok((r, _, _)) => (r.u64(0), r.u64(3)),
        Err(_) => (None, None),
    }
}

enum Mode<'a> {
    /// `record`: file offset and size of the record being decoded.
    Load { frames: &'a mut Frames, index: u32, record: (u64, u32) },
    /// The inspector, with the parking pose registered while loading.
    Inspect { pose: Option<[f64; 3]> },
}

fn message(log: &mut Log, frames: &mut Frames, time: f64, b: &[u8], offset: u64, size: usize) -> Result<(), &'static str> {
    let (envelope, t, id) = root(b)?;
    log.sequence.observe(envelope.u64(0));
    // Native Live has no packet inspector or diagnostic layers. Keep
    // validated record timing, source tags and rollover accounting even
    // when there is no scene data to extract. Forecast needs channel 23.
    if cfg!(feature = "native") && frames.live && !matches!(id, 1..=4 | 8 | 9 | 15 | 20 | 21 | 23 | 24 | 29) {
        return Ok(());
    }
    let channel = log.channel_index(id);
    let index = log.channels[channel].packets.len() as u32;
    let status = match t.field_set() {
        None => Status::Unsupported,
        Some(f) if f.is_empty() => {
            if id != 0 && (id as usize) < MESSAGES.len() {
                Status::Empty
            } else {
                Status::Unsupported
            }
        }
        Some(f) => match payload(log, &mut Mode::Load { frames, index, record: (offset, size as u32) }, time, b, &t, id, &f, &mut Skip) {
            Some(()) => Status::Read,
            None => Status::Unsupported,
        },
    };
    // A default-valued table can explicitly clear an alert. Keep the
    // inspector status, but never carry a warning across an empty packet.
    match id {
        2 if status == Status::Empty => log.tracks.commit(time, ()),
        4 if status == Status::Empty => log.lanes.packets.commit(time, ()),
        8 if status != Status::Read => log.lanes.set_support(time, [0; 2]),
        _ => {}
    }
    let c = &mut log.channels[channel];
    match status {
        Status::Empty => c.empty += 1,
        Status::Unsupported => c.unsupported += 1,
        Status::Read => {}
    }
    c.packets.push(Packet::new(time, offset, size, status));
    Ok(())
}

/// Details of a packet that loaded as [`Status::Read`].
pub(crate) fn details(b: &[u8], time: f64, pose: Option<[f64; 3]>) -> Option<Details> {
    let (_, t, id) = root(b).ok()?;
    let f = t.field_set()?;
    let mut out = Details::new();
    let mut scratch = Log::default();
    payload(&mut scratch, &mut Mode::Inspect { pose }, time, b, &t, id, &f, &mut out)?;
    Some(out)
}

fn f64s<const N: usize>(v: [f32; N]) -> [f64; N] {
    v.map(f64::from)
}

#[allow(clippy::too_many_arguments)]
fn payload<S: Sink>(
    log: &mut Log,
    mode: &mut Mode,
    time: f64,
    b: &[u8],
    t: &Table,
    id: u8,
    f: &FieldSet,
    s: &mut S,
) -> Option<()> {
    match id {
        1 => traffic::vehicle(log, time, t, f, s),
        2 => traffic::objects(log, time, t, s),
        3 => traffic::lights(log, time, b, t, s),
        4 => road::lanes(log, time, t, s),
        8 => {
            log.lanes.set_support(time, ape::lane_support(t, s)?);
            Some(())
        }
        9 => navigation::gps(log, time, b, t, s),
        14 => {
            let p = t.field(8).filter(|&p| p + 4 <= b.len())?;
            let degrees = t.f32_raw_at(p)?;
            if !(0.0..=360.0).contains(&degrees) {
                return None;
            }
            log.compass.push(time, degrees % 360.0);
            s.num("Compass (°)", degrees % 360.0);
            Some(())
        }
        15 => parking::contour(log, time, b, t, s),
        20 => road::observations(log, time, t, s, cfg!(feature = "native") && matches!(mode, Mode::Load { frames, .. } if frames.live)),
        21 => road::birdseye(log, mode, time, b, t, s),
        23 => road::bev_points(log, time, t, s),
        24 => {
            if !f.any(&[0, 2, 3, 6]) {
                return None;
            }
            parking::autopark(log, time, t, s)
        }
        27 => {
            let Some(head) = ape::volume(t, s, |w| log.volumes.stage(w)) else {
                log.volumes.rollback();
                return None;
            };
            log.volumes.commit(time, head);
            Some(())
        }
        29 => parking::tile(log, mode, time, b, t, s),
        42 => navigation::destination(log, time, t, s),
        _ => {
            if id == 31 && f.has(0) {
                log.interventions.change(time, t.u32(0));
            }
            if id == 41 {
                log.available.change(time, t.u8(0) as u32);
            }
            ape::auxiliary(id, t, f, s)
        }
    }
}

#[cfg(test)]
mod tests;
