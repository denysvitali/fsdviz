//! The UI's view of a loaded drive: the decoded log (`crate::log`) and the
//! drive-level analysis (`crate::analysis`) behind the accessors the header,
//! timeline, panels and inspector read.
//!
//! [`Drive`] owns the [`LogBuilder`] while the file streams in and the
//! finished [`Log`] afterwards; the UI reads the growing log in between
//! pushes (single-threaded, never across an await). Drive-level analysis
//! (autopilot, highlights, light approaches) is cached per record count.
//!
//! Times are seconds from the first record, speeds km/h, distances metres.
use std::cell::{Ref, RefCell};

use super::events::{Events, Kind, Marker};
use super::timeline;
use crate::analysis::autopilot::{self, Autopilot, Span};
use crate::analysis::barriers::memory::Memory;
use crate::analysis::continuity::Continuity;
use crate::analysis::forecast::{self, ForecastPoint, RecordedPoint};
use crate::analysis::journey::{self, Chapter};
use crate::analysis::route::{self, Fix};
use crate::analysis::traffic_body::{following_gap, TrafficTurns};
use crate::analysis::velocity::velocity;
use crate::log::ape;
use crate::log::decode::LogBuilder;
use crate::log::model::{Indicator, Log, Motion, Packet, Status, Stream};

/// Tracks, lanes and traffic lights visible at a time (`None`: no data).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    pub tracks: Option<usize>,
    pub lanes: Option<usize>,
    pub has_raster: bool,
    pub signals: Option<usize>,
}

/// The current APE plan and, when compared, where the car really went.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Forecast {
    pub path: Vec<ForecastPoint>,
    /// Empty unless asked for (it walks the poses).
    pub recorded: Vec<RecordedPoint>,
}

/// A selected road user (`.rp-inspect`).
#[derive(Clone, Debug, PartialEq)]
pub struct TrackInfo {
    pub id: u32,
    /// Lower-case class name, e.g. "car".
    pub class: String,
    pub indicator: Option<Indicator>,
    pub status: Option<&'static str>,
    pub warning_duration: Option<f64>,
    pub lead: bool,
    pub lamp_flags: u8,
    /// Metres ahead and to the left of the car.
    pub x: f64,
    pub y: f64,
    /// Radians.
    pub yaw: f64,
    pub length: f64,
    pub width: f64,
    pub height: f64,
    /// Estimated ground speed, km/h.
    pub speed: Option<f64>,
    /// km/h, positive while the range decreases.
    pub closing: Option<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Autopark {
    pub bays: usize,
    pub status: Option<String>,
}

/// One APE message stream (`ApeInspector`).
#[derive(Clone, Debug, PartialEq)]
pub struct ChannelInfo {
    pub id: u8,
    pub name: &'static str,
    pub packets: usize,
    pub unsupported: usize,
    pub empty: usize,
}

enum Source {
    Building(Box<LogBuilder>),
    Done(Box<Log>),
}

#[derive(Default)]
struct Cache {
    /// `Log::records` the cache was computed for (`u64::MAX`: never).
    records: u64,
    autopilot: Autopilot,
    chapters: Vec<Chapter>,
    lights: timeline::Approaches,
    journey: journey::Journey,
    events: Events,
}

/// Indexed independently of chapters so live frames do constant work
/// between motion packets, even during a long signal.
#[derive(Default)]
struct TurnStarts {
    samples: usize,
    times: Vec<f64>,
}

impl TurnStarts {
    fn extend(&mut self, m: &Stream<Motion>) {
        for i in self.samples..m.len() {
            let signal = m.value(i).indicator;
            if signal.is_some() && (i == 0 || signal != m.value(i - 1).indicator || m.time(i) - m.time(i - 1) >= 0.5) {
                self.times.push(m.time(i));
            }
        }
        self.samples = m.len();
    }
}

/// A drive being read or fully read.
pub struct Drive {
    source: RefCell<Source>,
    cache: RefCell<Cache>,
    chart: RefCell<timeline::SpeedChart>,
    turns: RefCell<TurnStarts>,
    traffic_turns: RefCell<TrafficTurns>,
    /// Follows the log on demand (render/layers/barriers.rs).
    pub roadside: RefCell<Memory>,
    continuity: RefCell<Continuity>,
}

impl Default for Drive {
    fn default() -> Self {
        Self::new()
    }
}

/// What the car is about to do, for the reading that stays on the scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Intent {
    /// Its speed at the end of its plan, km/h, unless it stays about the same.
    pub next: Option<f64>,
    pub braking: bool,
    /// Metres to the bumper of the vehicle it follows, and the seconds it
    /// takes to get there unless it crawls.
    pub gap: Option<(f64, Option<f64>)>,
}

impl Drive {
    /// An empty drive, ready for [`Drive::push`].
    pub fn new() -> Self {
        Drive {
            turns: RefCell::default(),
            traffic_turns: RefCell::default(),
            roadside: RefCell::default(),
            continuity: RefCell::default(),
            source: RefCell::new(Source::Building(Box::default())),
            chart: RefCell::default(),
            cache: RefCell::new(Cache { records: u64::MAX, ..Cache::default() }),
        }
    }

    /// An empty drive backed by a random-access source file (Type 21 Pixels
    /// and Area rasters stay on disk behind `Log::raster_cache`).
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn file_backed() -> Self {
        Drive {
            turns: RefCell::default(),
            traffic_turns: RefCell::default(),
            roadside: RefCell::default(),
            continuity: RefCell::default(),
            source: RefCell::new(Source::Building(Box::new(LogBuilder::file_backed()))),
            chart: RefCell::default(),
            cache: RefCell::new(Cache { records: u64::MAX, ..Cache::default() }),
        }
    }

    /// A drive over a complete log (tests and offscreen benchmarks).
    pub fn from_log(log: Log) -> Self {
        let d = Drive::new();
        *d.source.borrow_mut() = Source::Done(Box::new(log));
        d
    }

    /// Decodes the next bytes of the file.
    pub fn push(&self, bytes: &[u8]) {
        if let Source::Building(b) = &mut *self.source.borrow_mut() {
            b.push(bytes);
        }
    }

    // No RefCell borrow can span the worker await: the growing log is
    // also read on every animation frame.
    #[cfg(any(test, target_arch = "wasm32", feature = "native"))]
    pub(super) fn reading<T>(&self, f: impl FnOnce(&mut crate::log::LogBuilder) -> T) -> T {
        match &mut *self.source.borrow_mut() {
            Source::Building(b) => f(b),
            Source::Done(_) => unreachable!("finished drive cannot receive bytes"),
        }
    }

    /// Bytes pushed so far.
    pub fn received(&self) -> u64 {
        match &*self.source.borrow() {
            Source::Building(b) => b.received(),
            Source::Done(_) => 0,
        }
    }

    /// Preserve the block index shared with the inspector and tile reader.
    pub fn restore_cache(&self, mut log: Log) {
        let blocks = self.log().blocks.clone();
        blocks.swap(&log.blocks);
        log.blocks = blocks;
        *self.cache.borrow_mut() = Cache { records: u64::MAX, ..Cache::default() };
        self.chart.take();
        *self.turns.borrow_mut() = TurnStarts::default();
        *self.traffic_turns.borrow_mut() = TrafficTurns::default();
        *self.roadside.borrow_mut() = Memory::default();
        *self.continuity.borrow_mut() = Continuity::default();
        *self.source.borrow_mut() = Source::Done(Box::new(log));
    }

    /// Ends the input (end of file or Stop): the decoded prefix stays.
    /// `Err` when nothing decodable arrived.
    pub fn finish(&self) -> Result<(), String> {
        let mut source = self.source.borrow_mut();
        if matches!(*source, Source::Done(_)) {
            return Ok(());
        }
        if let Source::Building(b) = std::mem::replace(&mut *source, Source::Done(Box::default())) {
            *source = Source::Done(Box::new(b.finish()?));
        }
        Ok(())
    }

    /// Non-panicking [`Self::finish`] for watchdog recovery.
    #[cfg(target_arch = "wasm32")]
    pub fn try_finish(&self) -> Result<(), String> {
        let Ok(mut source) = self.source.try_borrow_mut() else {
            return Err("Drive busy".into());
        };
        if matches!(*source, Source::Done(_)) {
            return Ok(());
        }
        if let Source::Building(b) = std::mem::replace(&mut *source, Source::Done(Box::default())) {
            *source = Source::Done(Box::new(b.finish()?));
        }
        Ok(())
    }

    /// The decoded log (growing while streaming).
    pub fn log(&self) -> Ref<'_, Log> {
        Ref::map(self.source.borrow(), |s| match s {
            Source::Building(b) => b.log(),
            Source::Done(l) => l,
        })
    }

    fn cache(&self) -> Ref<'_, Cache> {
        let records = self.log().records;
        if self.cache.borrow().records != records {
            let log = self.log();
            let mut c = self.cache.borrow_mut();
            c.records = records;
            c.events.extend(&log);
            c.autopilot = autopilot::autopilot(&log);
            let Cache { journey, chapters, autopilot, lights, .. } = &mut *c;
            journey.extend(&log);
            journey.chapters(autopilot, chapters);
            let s = &log.signals;
            lights.extend((lights.packets..s.len()).map(|i| {
                (s.time(i), s.items(i).iter().any(|o| o.x >= 0. && o.x < 60.))
            }));
        }
        self.cache.borrow()
    }

    /// Loaded duration; grows while streaming.
    pub fn duration(&self) -> f64 {
        self.log().duration
    }
    pub fn records(&self) -> u64 {
        self.log().records
    }
    /// Unix ms of the first record (Time Machine alignment, GPX file name).
    pub fn start_ms(&self) -> f64 {
        self.log().start_ms as f64
    }
    /// Where playback starts: once each recorded layer had a chance to
    /// arrive, at most 0.5 s in (Replay.tsx).
    pub fn first_time(&self) -> f64 {
        let l = self.log();
        let firsts = [
            (!l.speed.is_empty()).then(|| l.speed.time(0)),
            (!l.tracks.is_empty()).then(|| l.tracks.time(0)),
            (!l.signals.is_empty()).then(|| l.signals.time(0)),
            (!l.lanes.packets.is_empty()).then(|| l.lanes.packets.time(0)),
            (!l.points.packets.is_empty()).then(|| l.points.packets.time(0)),
            (!l.raster.is_empty()).then(|| l.raster.time(0)),
            (!l.edges.is_empty()).then(|| l.edges.time(0)),
            l.proximity_first_time(),
        ];
        firsts.into_iter().map(|t| t.unwrap_or(0.0)).fold(0.0, f64::max).min(0.5)
    }
    /// Decoder warning shown in `.rp-warning`.
    pub fn warning(&self) -> Option<String> {
        let l = self.log();
        (!l.warning.is_empty()).then(|| l.warning.clone())
    }

    pub fn speed_graph(&self) -> String {
        let log = self.log();
        self.chart.borrow_mut().graph(&log.speed, log.duration)
    }

    /// Signed speed (negative in reverse).
    pub fn speed(&self) -> Ref<'_, Stream<f32>> {
        Ref::map(self.log(), |l| &l.speed)
    }
    pub fn speed_at(&self, t: f64) -> Option<f32> {
        self.log().speed.sample(t).copied()
    }
    /// Selected gear at `t` ("P", "N", "D", "R"), `None` before the first
    /// report or when it reads Unknown. Change-only, so never stale.
    pub fn gear_at(&self, t: f64) -> Option<&'static str> {
        ["", "P", "N", "D", "R"].get(usize::from(self.log().gear_at(t))).copied().filter(|g| !g.is_empty())
    }

    /// At manoeuvring speeds the scene can show an estimated roadside
    /// even though the car supplies no usable proximity returns.
    pub fn clearance_unknown(&self, t: f64) -> bool {
        use crate::analysis::clearance::{Contour, FADE_KMH};
        use crate::log::ape::{DRIVE, REVERSE};
        let log = self.log();
        match log.gear_at(t) {
            DRIVE if log.speed.sample(t).is_some_and(|v| v.abs() <= FADE_KMH[0]) => {}
            REVERSE => {}
            _ => return false,
        }
        Contour::with_at(&log, t, |ring| {
            ring.is_none_or(|c| !c.segments().any(|(k, ..)| c.confirmed(k)))
        })
    }

    /// Only the warning states of the current packet. An inferred wall,
    /// a lead vehicle or a missing distance cannot declare a collision.
    pub fn traffic_warning(&self, t: f64) -> Option<&'static str> {
        let log = self.log();
        let tracks = log.tracks.items(log.tracks.sample(t)?);
        if tracks.iter().any(|v| v.alert.state == 4) {
            Some("Collision warning")
        } else if log.signaling(t) && tracks.iter().any(|v| v.alert.state == 7) {
            Some("Minor warning")
        } else {
            None
        }
    }

    pub fn motion_at(&self, t: f64) -> Option<Motion> {
        self.log().motion.sample(t).copied()
    }
    fn turn_starts(&self) -> Ref<'_, Vec<f64>> {
        self.turns.borrow_mut().extend(&self.log().motion);
        Ref::map(self.turns.borrow(), |index| &index.times)
    }

    /// What the live window before this one knew and can't be read again.
    #[cfg(any(test, target_arch = "wasm32", feature = "native"))]
    pub(super) fn inherit(&self, old: &Drive) {
        let mut roadside = old.roadside.take();
        roadside.follow(&old.log(), old.duration());
        *self.roadside.borrow_mut() = roadside;
        self.inherit_turns(old);
    }

    /// The first samples in the overlap can be mid-flash. Only inherit
    /// starts for lamps actually selected in those same observations.
    #[cfg(any(test, target_arch = "wasm32", feature = "native"))]
    fn inherit_turns(&self, old: &Drive) {
        let log = self.log();
        if !log.motion.is_empty() && log.motion.value(0).indicator.is_some() {
            let t = log.motion.time(0);
            if let Some((side, elapsed)) = old.turn_signal(t) {
                if Some(side) == log.motion.value(0).indicator {
                    let mut turns = self.turns.borrow_mut();
                    turns.extend(&log.motion);
                    turns.times[0] = t - elapsed;
                }
            }
        }
        self.traffic_turns.borrow_mut().inherit(&log.tracks, &old.traffic_turns());
    }

    /// Direction and elapsed time since activation. Never use a later
    /// sample to fill a gap, even when the whole recording is loaded.
    pub fn turn_signal(&self, t: f64) -> Option<(Indicator, f64)> {
        let direction = self.motion_at(t)?.indicator?;
        let starts = self.turn_starts();
        let i = starts.partition_point(|&start| start <= t).checked_sub(1)?;
        Some((direction, t - starts[i]))
    }

    /// Replay navigation only. Exclude the current instant so consecutive
    /// clicks can walk every activation even at low playback rates.
    pub fn adjacent_signals(&self, t: f64) -> [Option<f64>; 2] {
        let starts = self.turn_starts();
        let prev = starts.partition_point(|&at| at < t).checked_sub(1);
        let next = starts.partition_point(|&at| at <= t);
        [prev.map(|i| starts[i]), starts.get(next).copied()]
    }

    pub fn traffic_turns(&self) -> Ref<'_, TrafficTurns> {
        // Live draws only need the incremental index, never replay chapters.
        self.traffic_turns.borrow_mut().extend(&self.log().tracks);
        self.traffic_turns.borrow()
    }

    /// Replay only: it looks past the playhead.
    pub fn continuity(&self) -> Ref<'_, Continuity> {
        self.continuity.borrow_mut().extend(&self.log());
        self.continuity.borrow()
    }

    pub fn has_motion(&self) -> bool {
        !self.log().motion.is_empty()
    }
    /// Largest absolute longitudinal and lateral acceleration.
    pub fn motion_peak(&self) -> (f32, f32) {
        self.cache().journey.acceleration
    }
    /// Course over ground in degrees, clockwise from north.
    pub fn compass_at(&self, t: f64) -> Option<f32> {
        self.log().compass.sample(t).copied()
    }
    pub fn counts_at(&self, t: f64) -> Counts {
        let l = self.log();
        Counts {
            tracks: l.tracks.sample(t).map(|i| l.tracks.items(i).len()),
            has_raster: l.raster.sample(t).is_some(),
            lanes: l.lanes.packets.sample(t).map(|i| l.lanes.packets.items(i).len()),
            signals: l.signals.sample(t).map(|i| l.signals.items(i).len()),
        }
    }

    pub fn autopilot(&self) -> Ref<'_, Autopilot> {
        Ref::map(self.cache(), |c| &c.autopilot)
    }
    /// FSD could be engaged.
    pub fn available_at(&self, t: f64) -> bool {
        autopilot::available_at(&self.log(), t)
    }
    pub fn reports_engagement(&self, time: f64) -> bool {
        let log = self.log();
        log.engaged.index_at(time).is_some() || log.available.index_at(time).is_some()
    }
    /// Traffic-light approaches for the timeline.
    pub fn lights(&self) -> Ref<'_, [Span]> {
        Ref::map(self.cache(), |c| c.lights.merged.as_slice())
    }

    pub fn markers(&self) -> Ref<'_, [Marker]> {
        Ref::map(self.cache(), |c| c.events.markers.as_slice())
    }

    pub fn route(&self) -> Ref<'_, [Fix]> {
        Ref::map(self.log(), |l| l.route.as_slice())
    }
    /// Route-map highlights, sorted by time.
    pub fn chapters(&self) -> Ref<'_, [Chapter]> {
        Ref::map(self.cache(), |c| c.chapters.as_slice())
    }
    /// Inferred navigation target in route coordinates (east, north).
    pub fn target_at(&self, t: f64) -> Option<(f64, f64)> {
        let l = self.log();
        let (start, target) = (l.route.first()?, l.targets.sample(t)?);
        Some(route::local_position((start.lat, start.lon), (target.lat, target.lon)))
    }
    /// Estimated route distance remaining, metres.
    pub fn remaining_at(&self, t: f64) -> Option<f64> {
        self.log().remaining.sample(t).map(|&m| f64::from(m))
    }
    /// GPX document of the route decoded so far.
    pub fn gpx(&self) -> String {
        let l = self.log();
        route::gpx(&l.route, l.start_ms)
    }

    pub fn has_forecasts(&self) -> bool {
        !self.log().forecasts.is_empty()
    }
    /// The current APE plan; `compare` also fills `recorded`.
    pub fn forecast_at(&self, t: f64, compare: bool) -> Option<Forecast> {
        let l = self.log();
        let (plan_time, plan) = forecast::current_forecast(&l, t)?;
        let path = forecast::samples(plan);
        let recorded = if compare { forecast::recorded(&l, plan_time, &path) } else { Vec::new() };
        Some(Forecast { path, recorded })
    }

    /// What the car is about to do.
    pub fn intent_at(&self, t: f64) -> Intent {
        let l = self.log();
        let speed = l.speed.sample(t).map_or(0., |&v| f64::from(v));
        let target = forecast::current_forecast(&l, t).and_then(|(_, plan)| forecast::end_speed(plan));
        let braking = l.brakes.sample(t).copied()
            .unwrap_or_else(|| l.motion.sample(t).is_some_and(|m| m.longitudinal * (speed.signum() as f32) < -1.));
        let ahead = l.tracks.sample(t).and_then(|i| l.followed(i));
        Intent {
            next: target.map(f64::abs).filter(|v| (v - speed.abs()).abs() >= 3.),
            braking: braking && speed.abs() > 1.,
            gap: ahead.and_then(following_gap)
                .map(|gap| (gap, (speed > 10.).then(|| gap / (speed / 3.6)))),
        }
    }

    /// Sorted by id.
    pub fn channels(&self) -> Vec<ChannelInfo> {
        self.log()
            .channels
            .iter()
            .map(|c| ChannelInfo {
                id: c.id,
                name: ape::message_name(c.id).unwrap_or("Unknown"),
                packets: c.packets.len(),
                unsupported: c.unsupported as usize,
                empty: c.empty as usize,
            })
            .collect()
    }
    /// Last packet of `id` at or before `t`.
    pub fn packet_index(&self, id: u8, t: f64) -> Option<usize> {
        self.log().channel(id)?.index_at(t)
    }
    /// Where packet `index` of `id` is in the file (details: `Log::inspect`).
    pub fn packet(&self, id: u8, index: usize) -> Option<Packet> {
        self.log().channel(id)?.packets.get(index).copied()
    }
    pub fn first_unsupported(&self, id: u8) -> Option<f64> {
        let l = self.log();
        let time = l.channel(id)?.packets.iter().find(|p| p.status() == Status::Unsupported).map(|p| p.time);
        time
    }
    /// First change of the type 31 intervention counter.
    pub fn first_counter_change(&self) -> Option<f64> {
        let c = &self.log().interventions;
        (c.len() > 1).then(|| c.time(1))
    }

    pub fn track(&self, t: f64, id: u32) -> Option<TrackInfo> {
        let l = self.log();
        let i = l.tracks.sample(t)?;
        let o = l.tracks.items(i).iter().find(|o| u32::from(o.id) == id)?;
        let speed = l.speed.sample(t).map(|&v| f64::from(v));
        let yaw_rate = l.motion.sample(t).map(|m| f64::from(m.yaw_rate));
        let v = velocity(o, speed, yaw_rate);
        Some(TrackInfo {
            id,
            class: ape::OBJECTS
                .get(usize::from(o.kind))
                .map_or_else(|| o.kind.to_string(), |n| n.to_lowercase().replace('_', " ")),
            indicator: o.indicator,
            status: match o.alert.state {
                4 => Some("Collision warning"),
                7 if l.signaling(t) => Some("Minor warning"),
                1 => Some("Control target"),
                _ if o.alert.headway > 0 => Some("Headway tint"),
                _ => None,
            },
            warning_duration: if o.alert.state == 4 || (o.alert.state == 7 && l.signaling(t)) {
                self.markers().iter().rev().find_map(|m| {
                    let Kind::Warning { id, .. } = m.kind else { return None };
                    (id == o.id && m.start <= t && l.tracks.time(i) <= m.end && m.end > m.start)
                        .then_some(m.end - m.start)
                })
            } else {
                None
            },
            lead: o.alert.lead,
            lamp_flags: o.alert.lamp_flags,
            x: f64::from(o.x),
            y: f64::from(o.y),
            yaw: f64::from(o.yaw),
            length: f64::from(o.length),
            width: f64::from(o.width),
            height: f64::from(o.height),
            speed: v.speed,
            closing: v.closing,
        })
    }
    /// Where "Jump to parking scans" seeks: the first bay report within 2 s
    /// of the first scan, else the scan.
    pub fn parking(&self) -> Option<f64> {
        let l = self.log();
        let first = l.parking.iter().next()?.0;
        let a = &l.autopark;
        let bay = (0..a.len()).find(|&i| a.time(i) >= first && a.time(i) <= first + 2.0 && !a.items(i).is_empty());
        Some(bay.map_or(first, |i| a.time(i)))
    }
    pub fn autopark_at(&self, t: f64) -> Option<Autopark> {
        let l = self.log();
        let i = l.autopark.sample(t)?;
        let status = l.text(*l.autopark.head(i));
        Some(Autopark { bays: l.autopark.items(i).len(), status: (!status.is_empty()).then(|| status.to_string()) })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::test_stream;
    use crate::log::model::{Forecast, ObjectAlert, Track, FORECAST_POINTS, FORECAST_STRIDE};

    fn drive() -> Drive {
        let speed: Vec<_> = (0..50).map(|i| (f64::from(i) / 10.0, 30.0 + i as f32)).collect();
        let mut log = Log {
            duration: 4.9,
            records: 50,
            speed: test_stream(&speed),
            engaged: test_stream(&[(1.0, 1), (3.0, 0)]),
            interventions: test_stream(&[(0.0, 4), (3.02, 5)]),
            ..Log::default()
        };
        let track = Track {
            x: 20.0,
            y: 0.0,
            yaw: 0.0,
            width: 1.8,
            height: 1.5,
            length: 4.6,
            vx: -2.0,
            vy: 0.0,
            id: 7,
            kind: 1,
            alert: Default::default(), indicator: None,
        };
        for &(t, _) in &speed {
            log.tracks.stage(track).unwrap();
            log.tracks.commit(t, ());
        }
        Drive::from_log(log)
    }

    #[test]
    fn unknown_clearance_is_distinct_from_a_confirmed_return_or_a_warning() {
        let mut far = [0; 720];
        for p in far.chunks_exact_mut(2) { p[0] = 845; }
        let mut near = far;
        near[..4].copy_from_slice(&[420, 10, 420, 12]);
        let d = Drive::from_log(Log {
            duration: 3.,
            gears: test_stream(&[(0., ape::DRIVE), (2.5, ape::REVERSE)]),
            speed: test_stream(&[(0., 3.), (0.4, 5.), (0.8, 6.), (1.2, 7.), (1.6, 8.), (2., 11.)]),
            proximity: test_stream(&[(0.4, far), (0.8, near), (1.1, near)]),
            proximity_cm: test_stream(&[(0.4, [0; 360]), (0.8, [-1; 360]), (1.1, [30; 360])]),
            ..Log::default()
        });
        for t in [0., 0.4, 0.8, 1.6, 2.5] {
            assert!(d.clearance_unknown(t));
            assert_eq!(d.traffic_warning(t), None);
        }
        assert!(!d.clearance_unknown(1.3));
        assert!(!d.clearance_unknown(2.));
    }

    #[test]
    fn track_card_exposes_the_whole_recorded_warning() {
        let mut log = Log { duration: 0.4, ..Log::default() };
        let mut car = crate::analysis::velocity::test_track(14, 8, 10., 0., 0.);
        car.alert.lamp_flags = 3;
        car.alert.lead = true;
        for (t, state) in [(0., 4), (0.25, 4), (0.4, 1)] {
            car.alert.state = state;
            log.tracks.stage(car).unwrap();
            log.tracks.commit(t, ());
        }
        let d = Drive::from_log(log);
        assert_eq!(d.traffic_warning(0.1), Some("Collision warning"));
        assert_eq!(d.traffic_warning(0.4), None);
        let warning = d.track(0., 14).unwrap();
        assert_eq!(warning.status, Some("Collision warning"));
        assert_eq!(warning.warning_duration, Some(0.25));
        assert!(warning.lead);
        assert_eq!(warning.lamp_flags, 3);
        let target = d.track(0.4, 14).unwrap();
        assert_eq!(target.status, Some("Control target"));
        assert_eq!(target.warning_duration, None);
    }

    #[test]
    fn intent_tells_the_planned_speed_the_gap_and_the_brakes() {
        let mut log = Log { duration: 3., speed: test_stream(&[(0., 36.), (1., 36.), (2., 0.5)]), ..Log::default() };
        let mut data = [0; FORECAST_STRIDE * FORECAST_POINTS];
        for (i, p) in data.chunks_mut(FORECAST_STRIDE).enumerate() { p[3] = 1000 - 10 * i as i16; }
        log.forecasts = test_stream(&[(0., Forecast { data, duration: 3. }), (0.1, Forecast { data, duration: -1. })]);
        log.motion = test_stream(&[(0., Motion::default()), (1., Motion { longitudinal: -1.5, ..Motion::default() }), (2., Motion::default())]);
        log.brakes = test_stream(&[(2., true)]);
        let mut car = crate::analysis::velocity::test_track(3, 1, 26.1, 0., 0.);
        car.length = 4.6;
        for (t, state) in [(0., 0), (1., 1), (2., 1)] {
            for (id, x, lead) in [(3, 26.1, state == 1), (4, 16.1, false)] {
                log.tracks.stage(Track { id, x, alert: ObjectAlert { state: u8::from(lead), ..Default::default() }, ..car }).unwrap();
            }
            log.tracks.commit(t, ());
        }
        let d = Drive::from_log(log);
        // 6.1 m/s in the end. Nobody is followed yet.
        let start = d.intent_at(0.05);
        assert!((start.next.unwrap() - 21.96).abs() < 0.1 && !start.braking && start.gap.is_none());
        assert!(d.intent_at(0.12).next.is_none(), "no target from a path without timing");
        let later = d.intent_at(1.1);
        let (gap, seconds) = later.gap.unwrap();
        assert!(later.next.is_none() && later.braking && (gap - 20.).abs() < 1e-4 && (seconds.unwrap() - 2.).abs() < 1e-4);
        // It stands: holding the brake is no news.
        let still = d.intent_at(2.05);
        assert!(!still.braking && still.gap.is_some_and(|g| g.1.is_none()));
    }

    #[test]
    fn signals_restart_after_gaps_and_seek_by_activation() {
        use Indicator::{Both, Left, Right};
        let report = |time, indicator| (time, Motion { indicator, ..Motion::default() });
        let drive = Drive::from_log(Log {
            motion: test_stream(&[
                report(1., Some(Left)), report(1.25, Some(Left)), report(2., Some(Left)),
                report(2.25, Some(Right)), report(2.5, None), report(3., Some(Both)),
            ]),
            ..Log::default()
        });
        assert_eq!(drive.turn_signal(0.99), None);
        assert_eq!(drive.turn_signal(1.5), Some((Left, 0.5)));
        assert_eq!(drive.turn_signal(1.75), None);
        assert_eq!(drive.turn_signal(2.), Some((Left, 0.)));
        assert_eq!(drive.turn_signal(2.25), Some((Right, 0.)));
        assert_eq!(drive.turn_signal(2.5), None);
        assert_eq!(drive.turn_signal(3.25), Some((Both, 0.25)));
        assert_eq!(drive.adjacent_signals(1.), [None, Some(2.)]);
        assert_eq!(drive.adjacent_signals(2.), [Some(1.), Some(2.25)]);
        assert_eq!(drive.adjacent_signals(3.), [Some(2.25), None]);
    }

    #[test]
    fn live_rollover_preserves_each_blink_until_a_change_or_gap() {
        use crate::analysis::velocity::test_track;
        use Indicator::{Left, Right};
        let window = |first| {
            let mut log = Log::default();
            for i in first..=8 {
                let t = f64::from(i) * 0.25;
                let side = if i < 6 { Left } else { Right };
                log.motion.push(t, Motion { indicator: Some(side), ..Motion::default() });
                if i != 7 {
                    for (id, signal) in [(1, side), (2, Right)] {
                        let mut car = test_track(id, 1, 10., 0., 0.);
                        car.indicator = Some(signal);
                        log.tracks.stage(car).unwrap();
                    }
                    log.tracks.commit(t, ());
                }
            }
            Drive::from_log(log)
        };
        let (old, next) = (window(0), window(4));
        next.inherit_turns(&old);
        assert_eq!(next.turn_signal(1.25), Some((Left, 1.25)));
        assert_eq!(next.turn_signal(1.75), Some((Right, 0.25)));
        assert_eq!(next.traffic_turns().elapsed(1.25, 1, Left), 1.25);
        assert_eq!(next.traffic_turns().elapsed(1.50, 1, Right), 0.);
        assert_eq!(next.traffic_turns().elapsed(1.50, 2, Right), 1.5);
        assert_eq!(next.traffic_turns().elapsed(2., 2, Right), 0.);
        next.restore_cache(Log::default());
        assert_eq!(next.adjacent_signals(1.25), [None, None]);
        assert_eq!(next.traffic_turns().adjacent(1.25), [None, None]);
    }

    #[test]
    fn holds_the_last_reported_gear() {
        let d = Drive::from_log(Log { gears: test_stream(&[(1.0, 3), (5.0, 4), (9.0, 0)]), ..Log::default() });
        assert_eq!(d.gear_at(0.5), None);
        assert_eq!(d.gear_at(2.0), Some("D"));
        assert_eq!(d.gear_at(8.9), Some("R"));
        assert_eq!(d.gear_at(9.5), None);
    }

    #[test]
    fn reads_autopilot_counts_and_tracks() {
        let d = drive();
        assert!(d.autopilot().engaged_at(2.0) && !d.autopilot().engaged_at(3.0));
        assert!(d.reports_engagement(f64::INFINITY));
        assert_eq!(d.autopilot().takeover_at(4.0).unwrap().describe(), "Driver took over");
        assert_eq!(d.first_counter_change(), Some(3.02));
        let c = d.counts_at(2.0);
        assert_eq!((c.tracks, c.lanes, c.signals), (Some(1), None, None));
        let t = d.track(2.0, 7).unwrap();
        assert_eq!(t.closing, Some(7.2));
        assert!(t.class.chars().all(|c| !c.is_uppercase()));
        assert!(d.track(2.0, 8).is_none());
        assert_eq!(d.first_time(), 0.0);
        assert_eq!(d.speed_at(1.05), Some(40.0));
    }

    #[test]
    fn streams_and_keeps_the_prefix() {
        let d = Drive::new();
        d.push(b"not a log");
        assert_eq!(d.records(), 0);
        assert!(d.finish().is_err());
    }
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn benchmark_streaming_timeline() {
    use std::io::Read;
    use std::time::{Duration, Instant};

    let mut file = std::fs::File::open(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
    let drive = Drive::new();
    let mut bytes = vec![0; 256 << 10];
    let mut decode = Duration::ZERO;
    let mut index = Duration::ZERO;
    let mut graph = Duration::ZERO;
    let mut samples = 0;
    loop {
        let n = file.read(&mut bytes).unwrap();
        if n == 0 { break; }
        let before = drive.records();
        let start = Instant::now();
        drive.push(&bytes[..n]);
        decode += start.elapsed();
        if before == drive.records() { continue; }
        let start = Instant::now();
        std::hint::black_box(drive.chapters().len());
        std::hint::black_box(drive.lights().len());
        std::hint::black_box(drive.markers().len());
        index += start.elapsed();
        let start = Instant::now();
        std::hint::black_box(drive.speed_graph());
        graph += start.elapsed();
        samples += 1;
    }
    drive.finish().unwrap();
    assert!(drive.log().warning.is_empty());
    eprintln!("{samples} updates, {} records, decode {decode:?}, index {index:?}, graph {graph:?}", drive.records());

    let log = drive.log();
    let mut wheels = crate::analysis::velocity::WheelTravel::default();
    let start = Instant::now();
    for i in 0..log.tracks.len() {
        let t = log.tracks.time(i);
        let tracks = crate::analysis::track_motion::display_tracks(&log.tracks, &log.poses, t, None, crate::analysis::pose::Sampling::Hindsight, false);
        let speed = log.speed.sample(t).copied().map(f64::from);
        let yaw = log.motion.sample(t).map(|m| f64::from(m.yaw_rate));
        std::hint::black_box(wheels.update(&tracks, t, speed, yaw));
        std::hint::black_box(crate::analysis::traffic_body::traffic_bodies(&tracks, false));
    }
    eprintln!("{} traffic packets in {:?}", log.tracks.len(), start.elapsed());
}
