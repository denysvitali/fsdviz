//! The decoded log: compact per-type columns.
//!
//! # API
//!
//! Reading: feed bytes as they arrive and read the partial log in between.
//!
//! ```ignore
//! let mut b = LogBuilder::new();
//! for chunk in chunks { b.push(chunk); draw(b.log()); }  // publishable partial state
//! let log: Log = b.finish()?;  // Err only when nothing decodable arrived
//! ```
//!
//! [`LogBuilder::push`] frames, checks and decodes every complete record and
//! keeps at most one incomplete record. A damaged record or non-UISV payload
//! stops decoding: the prefix stays playable and [`Log::warning`] says where.
//! [`Log::records`] grows with every record, so a UI can redraw when it
//! changes.
//!
//! Time is `f64` seconds from the first record, monotonic (a record never
//! goes back in time). Values that the payload carries as float32 stay `f32`.
//!
//! Containers, all append-only and growing in 1 MiB chunks ([`Column`]),
//! so a long drive never leaves a doubled reallocation behind in
//! WebAssembly memory:
//! - [`Stream<T>`]: one value per packet: `time(i)`, `value(i)`, `iter()`.
//! - [`Held<T>`]: a refreshed state; `sample(t)` holds it for 2.5 s.
//! - [`Series<H, T>`]: a header and a variable-length list per packet:
//!   `head(i)`, `items(i)` (a contiguous slice); no allocation per packet.
//! - [`Lanes`], [`BevPoints`]: a series of lanes / point groups whose
//!   points live in one more column (`lines(lane)`, `points(group)`).
//! - Small per-record tables ([`Log::route`], [`Log::poses`]) are `Vec`s.
//! - [`Blob`]: raw bytes, still compressed. Raster LZ4 blobs live in the
//!   [`Blobs`] arena ([`Log::blob`]); parking JPEGs stay in the file, where
//!   [`Blob::record`] says which record to re-read for
//!   [`extract`](super::decode::extract) (the browser decodes JPEGs
//!   asynchronously anyway, and they are most of a garage drive's bytes).
//!
//! Lookup by time on any container: `index_at(t)` (last packet at or before
//! `t`, the TypeScript `routeIndex`) and `sample(t)` (the same, unless it is
//! 0.5 s or more old, the TypeScript `sample`).
//!
//! APE inspector: [`Log::channels`] lists every packet per message type with
//! its time, status and location in the file, not its contents.
//! [`Log::inspect`] decodes one packet's `Details` (plus envelope sequence
//! and ticks) from the record bytes. Offsets refer to expanded records.
//! Use the block index for physical reads, or [`Log::inspect_file`] for a file in memory.
//!
//! Names, enums and landmark labels: `super::ape`. GPS/pose helpers
//! (`route_index`, `ahead`, `gpx`): `crate::analysis::route`.
//!
//! Memory: [`Log::heap`] reports the bytes held per column.
mod blob;
mod column;
mod scene;

pub use blob::*;
pub use column::{Column, Held, Lists, Series, Stream};
pub use scene::*;
pub use crate::analysis::route::{Fix, LocalPose, Timed};
use column::{cap, index_at, sample_at};

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// The payload reader understood the packet.
    Read,
    /// A table without fields.
    Empty,
    /// Unknown type or a layout the reader rejects.
    Unsupported,
}

/// An inspector index entry: time, status and the record's place in the file.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Packet {
    pub time: f64,
    /// offset (37 bits) · status (2) · size (25).
    loc: u64,
}

const SIZE_BITS: u32 = 25;

impl Packet {
    pub(crate) fn new(time: f64, offset: u64, size: usize, status: Status) -> Self {
        let s = match status {
            Status::Read => 0,
            Status::Empty => 1,
            Status::Unsupported => 2,
        };
        Packet { time, loc: offset << (SIZE_BITS + 2) | s << SIZE_BITS | size as u64 }
    }
    /// Byte offset of the record in the file.
    pub fn offset(&self) -> u64 {
        self.loc >> (SIZE_BITS + 2)
    }
    /// Record size including its 18-byte header and source.
    pub fn size(&self) -> usize {
        (self.loc & ((1 << SIZE_BITS) - 1)) as usize
    }
    pub fn status(&self) -> Status {
        match self.loc >> SIZE_BITS & 3 {
            0 => Status::Read,
            1 => Status::Empty,
            _ => Status::Unsupported,
        }
    }
}

/// Largest file offset a [`Packet`] can hold (128 GiB).
pub const MAX_OFFSET: u64 = (1 << 37) - 1;

#[derive(bincode::Encode, bincode::Decode, Clone, Debug, Default)]
pub struct Channel {
    /// UISV message type (`ape::MESSAGES`).
    pub id: u8,
    pub packets: Column<Packet>,
    pub empty: u32,
    pub unsupported: u32,
}

impl Channel {
    pub fn index_at(&self, t: f64) -> Option<usize> {
        self.packets.partition_point(|p| p.time <= t).checked_sub(1)
    }
}

/// Wired connection reported by the host, independent of the port door.
#[derive(Clone, Copy, Debug, PartialEq, Eq, bincode::Encode, bincode::Decode)]
pub enum Charger {
    Disconnected,
    Generic,
    Supercharger,
    Wall,
    /// Additional pedestals on either side, as seen from the driver seat.
    SuperchargerRow { left: u8, right: u8 },
}

#[derive(Clone, Debug, Default)]
pub struct Log {
    pub(crate) blocks: super::block::Index,
    /// Unix milliseconds of the first record.
    pub start_ms: i64,
    /// Time of the last record.
    pub duration: f64,
    pub records: u64,
    pub sequence: super::health::Sequence,
    /// Why decoding stopped early ("" when it didn't).
    pub warning: String,
    /// Per message type, sorted by id.
    pub channels: Vec<Channel>,

    /// Type 1: km/h.
    pub speed: Stream<f32>,
    pub motion: Stream<Motion>,
    pub brakes: Stream<bool>,
    /// Source `;state=` tag: `Scene.state` openings bits (park bit 7 clear).
    pub openings: Held<u16>,
    /// Source `;lights=` tag: exterior lights bitmask (ui/lights.rs, bits 0–5).
    pub lights: Held<u8>,
    /// Source `;weather=` tag.
    pub weather: Held<crate::analysis::weather::Reading>,
    pub charger: Held<Charger>,
    /// Type 1 field 11 poses chained across frame resets.
    pub poses: Vec<LocalPose>,
    /// Change-only: type 1 field 5 (FSD engaged), type 31 field 0
    /// (intervention counter), type 41 field 0 (FSD available).
    pub engaged: Stream<u32>,
    pub interventions: Stream<u32>,
    pub available: Stream<u32>,
    /// Change-only: type 1 field 0, an index into `ape::GEARS`.
    pub gears: Stream<u8>,
    /// Type 2.
    pub tracks: Lists<Track>,
    pub landmarks: Lists<Landmark>,
    /// Type 3.
    pub objects: Lists<Object>,
    pub signals: Lists<Signal>,
    /// Type 4.
    pub lanes: Lanes,
    /// Type 9: GPS route, estimated remaining route metres.
    pub route: Vec<Fix>,
    pub remaining: Stream<f32>,
    pub nav_states: Stream<NavState>,
    pub notices: Stream<String>,
    /// Type 14: degrees in [0, 360).
    pub compass: Stream<f32>,
    /// Type 15: 360 (forward, left) cm contour samples, interleaved.
    pub proximity: Stream<[i16; 720]>,
    /// The same packets' per-point clearance from the car's own body, cm;
    /// −1 where the point's flag is clear. The firmware draws those points
    /// transparent (libApVizGodot `colorFromRubberbandPoint`); recordings
    /// flag real obstacles behind the car that way too. Same times and
    /// indices as `proximity`.
    pub proximity_cm: Stream<[i16; 360]>,
    /// File-backed Type 15 contour record handles (`Blob::Record`), used on
    /// browser replay instead of holding all 360-point rings in WASM memory.
    pub(crate) proximity_records: Stream<Blob>,
    /// Type 20 observation layers.
    pub edges: Lists<ObsPoint>,
    pub line_points: Lists<PlanarPoint>,
    pub planner: Lists<PlanarPoint>,
    pub destination: Lists<ObsPoint>,
    /// Raw furniture classes, with the class code in color.
    pub furniture: Lists<ObsPoint>,
    pub lagu: Lists<PlanarPoint>,
    /// Type 21.
    pub raster: Stream<Scan>,
    /// Type 23.
    pub points: BevPoints,
    pub forecasts: Stream<Forecast>,
    /// Type 24: bays, with the status text index in `texts` as header.
    pub autopark: Series<u32, Bay>,
    pub texts: Vec<String>,
    /// Type 27.
    pub volumes: Series<VolumeHead, u16>,
    /// Type 29.
    pub parking: Stream<Parking>,
    /// Type 42: navigation destination.
    pub targets: Stream<LatLon>,
    /// The recorder's map replies (`super::map`): matched edges, and the
    /// edges described so far by ascending id.
    pub matches: Held<super::map::MapMatch>,
    pub map_edges: Vec<super::map::MapEdge>,

    pub blobs: Blobs,
    /// Transient bounded cache of file-backed Type 21 rasters (`Blob::Record`).
    pub(crate) raster_cache: RasterCache,
    /// Transient bounded cache of file-backed Type 15 contours (`Blob::Record`).
    pub(crate) contour_cache: ContourCache,
    /// Registered parking frame poses by type 29 packet index, for the
    /// inspector (the only details that depend on earlier packets).
    pub(crate) park_poses: Vec<(u32, [f64; 3])>,
}

impl Log {
    /// The bytes of a blob kept in memory (`None`: read it from the file).
    pub fn blob(&self, b: Blob) -> Option<&[u8]> {
        self.blobs.get(b)
    }

    /// Passes the bytes of `b` (from `Blobs` or the transient raster cache) to `f`.
    /// Records a cache miss for `Blob::Record` so the renderer can fetch its block.
    pub fn with_blob<R>(&self, b: Blob, f: impl FnOnce(&[u8]) -> R) -> Option<R> {
        match b {
            Blob::Memory { .. } => self.blobs.get(b).map(f),
            Blob::Record { offset, .. } => self.raster_cache.get_or_want(offset, |data| f(data)),
        }
    }

    /// When the contours in memory or in the file were recorded.
    fn proximity_times(&self) -> &Column<f64> {
        if self.proximity.is_empty() { &self.proximity_records.time } else { &self.proximity.time }
    }

    pub fn proximity_first_time(&self) -> Option<f64> {
        self.proximity_times().get(0).copied()
    }

    pub fn proximity_index_at(&self, t: f64) -> Option<usize> {
        index_at(self.proximity_times(), t)
    }

    pub fn proximity_time(&self, i: usize) -> f64 {
        self.proximity_times()[i]
    }

    /// Passes contour `i` (from memory or the transient contour cache) to `f`.
    /// Records a cache miss for file-backed contours so the renderer can fetch their block.
    pub fn with_proximity<R>(&self, i: usize, f: impl FnOnce(&[i16; 720], Option<&[i16; 360]>) -> R) -> Option<R> {
        if !self.proximity.is_empty() {
            let ring = self.proximity.value(i);
            let cm = (self.proximity_cm.len() == self.proximity.len()).then(|| self.proximity_cm.value(i));
            return Some(f(ring, cm));
        }
        match *self.proximity_records.value(i) {
            Blob::Record { offset, .. } => self.contour_cache.get_or_want(offset, |c| f(&c.0, Some(&c.1))),
            Blob::Memory { .. } => None,
        }
    }

    /// Passes the proximity contour at or before `t` (within 0.5 s) to `f`.
    pub fn with_proximity_sample<R>(&self, t: f64, f: impl FnOnce(&[i16; 720], Option<&[i16; 360]>) -> R) -> Option<R> {
        self.with_proximity(sample_at(self.proximity_times(), t)?, f)
    }

    /// Last reported gear at `t` (`ape::GEARS` index, 0 = Unknown).
    pub fn gear_at(&self, t: f64) -> u8 {
        self.gears.index_at(t).map_or(0, |i| *self.gears.value(i))
    }

    /// Whom the car follows in a type 2 packet: the one that sets its speed,
    /// else the closest one in its path.
    pub fn followed(&self, packet: usize) -> Option<&Track> {
        let tracks = self.tracks.items(packet);
        tracks.iter().find(|t| t.alert.state == 1).or_else(|| tracks.iter().find(|t| t.alert.lead))
    }

    pub fn channel(&self, id: u8) -> Option<&Channel> {
        self.channels.binary_search_by_key(&id, |c| c.id).ok().map(|i| &self.channels[i])
    }

    pub(crate) fn channel_index(&mut self, id: u8) -> usize {
        match self.channels.binary_search_by_key(&id, |c| c.id) {
            Ok(i) => i,
            Err(i) => {
                self.channels.insert(i, Channel { id, ..Channel::default() });
                i
            }
        }
    }

    pub fn text(&self, i: u32) -> &str {
        &self.texts[i as usize]
    }

    pub(crate) fn intern(&mut self, s: String) -> u32 {
        match self.texts.iter().position(|t| *t == s) {
            Some(i) => i as u32,
            None => {
                self.texts.push(s);
                self.texts.len() as u32 - 1
            }
        }
    }

    /// The minor object warning tests VehicleState.4 (indicator). A newer
    /// speed-only packet implicitly clears a previously reported indicator.
    pub fn signaling(&self, time: f64) -> bool {
        let Some(i) = self.motion.index_at(time) else { return false };
        time - self.motion.time(i) < 0.5 && self.motion.value(i).indicator.is_some()
            && self.speed.index_at(time).is_some_and(|j| self.speed.time(j) == self.motion.time(i))
    }

    /// Heap bytes per column (capacities), largest first.
    pub fn heap(&self) -> Vec<(&'static str, usize)> {
        let mut v = vec![
            ("channels", self.channels.iter().map(|c| c.packets.heap()).sum::<usize>() + cap(&self.channels)),
            ("speed", self.speed.heap()),
            ("navigation", self.nav_states.heap()),
            ("planner", self.planner.heap() + self.destination.heap()),
            ("furniture", self.furniture.heap()),
            ("notices", self.notices.heap() + self.notices.iter().map(|(_, s)| s.capacity()).sum::<usize>()),
            ("motion", self.motion.heap()),
            ("brakes", self.brakes.heap() + self.openings.heap() + self.lights.heap() + self.weather.heap() + self.charger.heap()),
            ("poses", cap(&self.poses)),
            ("autopilot", self.engaged.heap() + self.interventions.heap() + self.available.heap() + self.gears.heap()),
            ("tracks", self.tracks.heap()),
            ("landmarks", self.landmarks.heap()),
            ("objects", self.objects.heap()),
            ("signals", self.signals.heap()),
            ("lanes", self.lanes.packets.heap() + self.lanes.points.heap() + self.lanes.support.heap()),
            ("route", cap(&self.route) + self.remaining.heap() + self.compass.heap() + self.targets.heap()),
            ("proximity", self.proximity.heap() + self.proximity_cm.heap() + self.proximity_records.heap()),
            ("observations", self.edges.heap() + self.line_points.heap() + self.lagu.heap()),
            ("raster", self.raster.heap()),
            ("points", self.points.packets.heap() + self.points.points.heap()),
            ("forecasts", self.forecasts.heap()),
            ("autopark", self.autopark.heap() + self.texts.iter().map(|s| s.capacity()).sum::<usize>()),
            ("volumes", self.volumes.heap()),
            ("parking", self.parking.heap() + cap(&self.park_poses)),
            ("map", self.matches.heap() + cap(&self.map_edges) + self.map_edges.iter().map(|e| cap(&e.line)).sum::<usize>()),
            ("blobs", self.blobs.heap()),
        ];
        v.sort_by(|a, b| b.1.cmp(&a.1));
        v
    }

    /// Releases growth headroom once the log is complete.
    pub(crate) fn shrink(&mut self) {
        for c in &mut self.channels {
            c.packets.shrink();
        }
        self.speed.shrink();
        self.motion.shrink();
        self.brakes.shrink();
        self.openings.shrink();
        self.lights.shrink();
        self.charger.shrink();
        self.poses.shrink_to_fit();
        self.engaged.shrink();
        self.interventions.shrink();
        self.available.shrink();
        self.gears.shrink();
        self.tracks.shrink();
        self.landmarks.shrink();
        self.objects.shrink();
        self.signals.shrink();
        self.lanes.packets.shrink();
        self.lanes.points.shrink();
        self.lanes.support.shrink();
        self.route.shrink_to_fit();
        self.remaining.shrink();
        self.notices.shrink();
        self.compass.shrink();
        self.proximity.shrink();
        self.proximity_cm.shrink();
        self.proximity_records.shrink();
        self.edges.shrink();
        self.line_points.shrink();
        self.nav_states.shrink();
        self.planner.shrink();
        self.destination.shrink();
        self.furniture.shrink();
        self.lagu.shrink();
        self.raster.shrink();
        self.points.packets.shrink();
        self.points.points.shrink();
        self.forecasts.shrink();
        self.autopark.shrink();
        self.volumes.shrink();
        self.parking.shrink();
        self.targets.shrink();
        self.matches.shrink();
        self.map_edges.shrink_to_fit();
        self.park_poses.shrink_to_fit();
    }
}

#[cfg(test)]
mod tests;
