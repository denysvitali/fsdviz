//! Which scans make up the paint at a moment. That depends on the log and
//! the time alone, so playing, seeking and capturing agree, and a live view
//! never waits for or uses a later packet.
use super::memory::{Body, Place, Scan, REACH};
use crate::analysis::markings::line_style;
use crate::analysis::pose::{pose_at, relative, through, PoseSample, POSE_HALF_WINDOW};
use crate::analysis::road_paint::at_time;
use crate::analysis::terrain::{COUNT, LAG};
use crate::log::lz4;
use crate::log::model::{Blob, Log, Parking};
use glam::Vec2;
use std::sync::Arc;

/// Every scan is placed with the poses around it. They arrive this much later.
const SETTLE: f64 = POSE_HALF_WINDOW + 0.01;
/// Paint is out of sight after this much driving without a scan.
const APART: f64 = 25.;
/// A run forgets its beginning in steps, so that a long crawl costs no more
/// to rebuild than the last few dozen metres.
const STRETCH: usize = 100;
/// More scans than one every 40 cm, or every second, read no better.
const EVERY: f64 = 0.4;

const PEDESTRIAN: u8 = 7;

/// Bytes of the log. The live window drops its packets, so they are kept
/// here. Recordings read theirs again.
#[derive(Clone)]
pub struct Source {
    pub blob: Blob,
    pub bytes: Option<Arc<[u8]>>,
}

impl Source {
    fn new(log: &Log, blob: Blob) -> Self {
        Self { blob, bytes: log.blob(blob).map(Arc::from) }
    }
}

/// A scan with its place in the run's frame.
#[derive(Clone)]
pub struct Shot {
    pub time: f64,
    pub jpeg: Source,
    /// The latest kerb raster (channel 107), where it can tell cycle lanes.
    pub kerb: Option<Source>,
    kerb_place: Place,
    plane: Place,
    car: Place,
    bodies: Vec<Body>,
    colours: Vec<(Vec2, bool)>,
}

impl Shot {
    /// The decoded pixels, and the kerb raster as recorded.
    pub fn scan(&self, mask: Vec<u8>, kerb: Option<&[u8]>) -> Scan {
        let mut area = vec![0; COUNT];
        let kerb = kerb.filter(|k| lz4::unpack(k, &mut area) == Some(COUNT)).map(|_| (area, self.kerb_place));
        Scan { mask, plane: self.plane, car: self.car, bodies: self.bodies.clone(), colours: self.colours.clone(), kerb }
    }
}

/// The scans folded so far: the first and last, and how many.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(any(test, target_arch = "wasm32"), derive(serde::Serialize, serde::Deserialize))]
pub struct Folded {
    pub first: f64,
    pub last: f64,
    pub count: usize,
}

#[derive(Default)]
pub struct Feed {
    now: f64,
    /// The pose of the run's first scan. The memory keeps its frame.
    origin: Option<PoseSample>,
    shots: Vec<Shot>,
    kept: usize,
    /// Keyframe, time and distance driven at the newest packet looked at.
    last: Option<(u32, f64, f64)>,
    /// Time and distance at the newest different scan, folded or not.
    unlike: Option<(f64, f64)>,
    /// Time of the last kerb raster used.
    raster: f64,
}

fn meters(log: &Log, time: f64) -> Option<f64> {
    through(&log.poses, time).last().map(|p| p.meters)
}

fn torn(log: &Log, from: f64, to: f64) -> bool {
    through(&log.poses, to).iter().rev().take_while(|p| p.time > from).any(|p| p.gap)
}

/// The same scans in the same places, wherever their bytes are.
#[cfg(test)]
impl PartialEq for Feed {
    fn eq(&self, other: &Self) -> bool {
        self.origin == other.origin && self.shots.len() == other.shots.len() && self.shots.iter().zip(&other.shots).all(|(a, b)| {
            (a.time, a.plane, a.car, a.kerb_place) == (b.time, b.plane, b.car, b.kerb_place) && a.bodies == b.bodies && a.colours == b.colours
        })
    }
}

impl Feed {
    /// Bring the list up to `now`. A live window keeps its past here.
    pub fn follow(&mut self, log: &Log, now: f64, live: bool) {
        // A jump in a recording starts over from the log.
        if now < self.now || !live && now - self.now > 2. {
            *self = Self::default();
        }
        self.now = now;
        let Some(end) = log.parking.index_at(now - SETTLE).map(|i| i + 1) else { return };
        let mut i = match self.last {
            Some((_, time, _)) => log.parking.index_at(time).map_or(0, |i| i + 1),
            None => {
                let mut i = end - 1;
                while i > 0 && Self::joined(log, log.parking.time(i - 1), None, log.parking.time(i)) { i -= 1; }
                i
            }
        };
        while i < end {
            self.take(log, log.parking.time(i), log.parking.value(i));
            i += 1;
        }
    }

    /// Whether paint seen at `from` still places at `to`.
    fn joined(log: &Log, from: f64, driven: Option<f64>, to: f64) -> bool {
        let Some(start) = driven.or_else(|| meters(log, from)) else { return false };
        meters(log, to).is_some_and(|m| m - start < APART) && !torn(log, from, to)
    }

    fn take(&mut self, log: &Log, time: f64, frame: &Parking) {
        let old = self.last;
        if old.is_none_or(|(_, at, driven)| !Self::joined(log, at, Some(driven), time)) {
            *self = Self { now: self.now, ..Self::default() };
        }
        let driven = meters(log, time).unwrap_or(0.);
        let repeated = self.last.is_some_and(|(id, ..)| id == frame.id);
        self.last = Some((frame.id, time, driven));
        if repeated { return; }
        let steps = |(t, m): (f64, f64)| (t.floor(), (m / EVERY).floor());
        let before = self.unlike.replace((time, driven));
        if self.kept >= 8 && before.is_some_and(|b| steps(b) == steps((time, driven))) { return; }
        let Some(pose) = pose_at(through(&log.poses, time + SETTLE), time).filter(|p| p.heading.is_finite()) else { return };
        let origin = *self.origin.get_or_insert(pose);
        let car = Place::from(relative(Some(&pose), Some(&origin)));
        let key = Place::new(frame.pose.angle as f32, Vec2::new(-frame.pose.y as f32, -frame.pose.x as f32));
        let kerb = self.kerb(log, time);
        self.shots.push(Shot {
            time,
            jpeg: Source::new(log, frame.surface.jpeg),
            kerb_place: kerb.map_or_else(Place::default, |(_, at)| relative(Some(&at), Some(&origin)).into()),
            kerb: kerb.map(|(blob, _)| Source::new(log, blob)),
            plane: Scan::plane(Vec2::new(frame.surface.x, frame.surface.y), key, car),
            car,
            bodies: bodies(log, time),
            colours: colours(log, time, &pose),
        });
        self.kept += 1;
        if self.kept >= 2 * STRETCH && self.kept.is_multiple_of(STRETCH) { self.shots.drain(..STRETCH); }
    }

    /// Where cycle lanes are yellow, a kerb raster no scan has brought yet.
    fn kerb(&mut self, log: &Log, time: f64) -> Option<(Blob, PoseSample)> {
        let i = log.raster.index_at(time)?;
        let at = log.raster.time(i);
        if at <= self.raster || time - at > 1. || !at_time(&log.route, time).yellow_cycle_lanes { return None; }
        let blob = log.raster.value(i).area?;
        let pose = pose_at(through(&log.poses, at - LAG + SETTLE), at - LAG)?;
        self.raster = at;
        Some((blob, pose))
    }

    /// The scans to fold after `done`, and whether to start over.
    pub fn rest(&self, done: Folded) -> (bool, &[Shot]) {
        let same = done.count > 0 && self.shots.first().is_some_and(|s| s.time == done.first)
            && self.shots.get(done.count - 1).is_some_and(|s| s.time == done.last);
        (!same, &self.shots[if same { done.count } else { 0 }..])
    }

    /// Whether `done` belongs to this run, complete or not.
    pub fn owns(&self, done: Folded) -> bool {
        done.count > 0 && self.origin.is_some_and(|o| done.first >= o.time - SETTLE) && done.last <= self.now
    }

    /// The memory's frame, while the paint is still around the car.
    pub fn origin(&self, log: &Log) -> Option<PoseSample> {
        let (_, time, driven) = self.last?;
        let near = meters(log, self.now)? - driven < f64::from(REACH) && !torn(log, time, self.now);
        self.origin.filter(|_| near)
    }
}

/// Vehicles over the paint at the time of a scan.
fn bodies(log: &Log, time: f64) -> Vec<Body> {
    let Some(i) = log.tracks.sample(time) else { return vec![] };
    log.tracks.items(i).iter()
        .filter(|t| t.kind != PEDESTRIAN && t.length > 0. && t.width > 0. && t.length < 25. && t.x.abs() < 30. && t.y.abs() < 30.)
        .map(|t| Body { at: Vec2::new(-t.y, -t.x), along: Vec2::new(t.yaw.sin(), -t.yaw.cos()), half: Vec2::new(t.length, t.width) * 0.5 })
        .collect()
}

/// Reported line points near the car, moved to the time of a scan.
fn colours(log: &Log, time: f64, pose: &PoseSample) -> Vec<(Vec2, bool)> {
    let packets = &log.points.packets;
    let Some(i) = packets.sample(time) else { return vec![] };
    let from = pose_at(through(&log.poses, packets.time(i) + SETTLE), packets.time(i));
    let Some(from) = from else { return vec![] };
    let place = Place::from(relative(Some(&from), Some(pose)));
    packets.items(i).iter().filter(|g| g.color != 0 && line_style(g.kind).is_some())
        .flat_map(|g| log.points.points(g).iter().map(|p| (Vec2::new(-f32::from(p.y), -f32::from(p.x)) * 0.01, g.color == 2)))
        .filter(|(p, _)| p.abs().max_element() < 16.)
        .map(|(p, yellow)| (place.point(p), yellow))
        .collect()
}
