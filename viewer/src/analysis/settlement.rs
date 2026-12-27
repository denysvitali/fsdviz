//! Built-up or open country per second of the recording, for the
//! illustrative scenery only.
//!
//! No map data: the evidence is what APE saw. Crosswalk paint, signal heads
//! and people on foot or on bicycles mark a built-up street; sustained
//! speed above ~60 km/h or an 80 sign marks open road. Speed signs set a
//! weak regime until the next sign.
use super::terrain::{unpack_channel, ScanChannel, COUNT};
use crate::log::model::Log;

/// One second of evidence.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bucket {
    /// Summed km/h of moving samples.
    pub speed: f64,
    /// Moving speed samples (above 3 km/h).
    pub moving: u32,
    pub samples: u32,
    pub multiple_lanes: bool,
    /// Speed sign value seen in this second.
    pub sign: Option<u32>,
    /// A pedestrian / cyclist track within 40 m (only presence counts).
    pub people: bool,
    pub cyclists: bool,
    /// Most signal heads in one packet.
    pub lights: u32,
    /// Largest crosswalk mask area, m².
    pub crosswalk: f64,
}

/// One second's evidence, positive for built-up, and its weight.
/// Stationary seconds carry little weight so a long wait at a light cannot
/// outvote the approach.
pub fn score(b: &Bucket, regime: Option<u32>) -> (f64, f64) {
    let mut s = (b.crosswalk / 30.0).min(1.0);
    s += if b.people { 0.6 } else { 0.0 };
    s += if b.cyclists { 0.4 } else { 0.0 };
    s += if b.lights > 0 { 1.0 } else { 0.0 };
    let v = if b.moving > 0 { b.speed / b.moving as f64 } else { f64::NAN };
    if v > 3.0 {
        // Slow traffic on a multi-lane road is weak evidence of a town.
        s += ((55.0 - v) / 20.0).clamp(-1.0, if b.multiple_lanes { 0.0 } else { 0.3 });
    }
    if let Some(r) = regime {
        s += if r <= 50 {
            0.3
        } else if r <= 60 {
            -0.15
        } else if r < 80 {
            -0.6
        } else {
            -1.0
        };
    }
    let weight = if b.samples == 0 {
        0.0
    } else if b.moving as f64 > b.samples as f64 / 2.0 {
        1.0
    } else {
        0.3
    };
    (s, weight)
}

const WINDOW: i64 = 12;
const ENTER: f64 = 0.12;
const RAMP: i64 = 3;

/// Weighted centred mean, then hysteresis from open country: one state per
/// second (1 built-up, 0 open country).
pub fn classify(buckets: &[Bucket]) -> Vec<u8> {
    let n = buckets.len();
    // Float32Array in the TypeScript viewer: same rounding here.
    let mut values = vec![0f32; n];
    let mut weights = vec![0f32; n];
    let (mut regime, mut since) = (None, i64::MIN / 2);
    for (i, b) in buckets.iter().enumerate() {
        if b.sign.is_some() {
            regime = b.sign;
            since = i as i64;
        }
        // A sign governs until the next one, within ten minutes.
        let (value, weight) = score(b, if (i as i64) - since < 600 { regime } else { None });
        values[i] = (value * weight) as f32;
        weights[i] = weight as f32;
    }
    let mut states = vec![0u8; n];
    let (mut state, mut sum, mut total) = (0u8, 0f64, 0f64);
    for i in -WINDOW..n as i64 {
        let (add, drop) = (i + WINDOW, i - WINDOW - 1);
        if add < n as i64 {
            sum += values[add as usize] as f64;
            total += weights[add as usize] as f64;
        }
        if drop >= 0 {
            sum -= values[drop as usize] as f64;
            total -= weights[drop as usize] as f64;
        }
        if i < 0 {
            continue;
        }
        let mean = if total > 1.0 { sum / total } else { 0.0 };
        if state == 0 && mean > ENTER {
            state = 1;
        } else if state == 1 && mean < -ENTER {
            state = 0;
        }
        states[i as usize] = state;
    }
    states
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Cursor {
    speed: usize,
    landmarks: usize,
    signals: usize,
    tracks: usize,
    raster: usize,
}

/// Incremental classifier, cheap enough to rerun while streaming:
/// per-second evidence is gathered as packets arrive and classification
/// reruns over a few hundred buckets.
#[derive(Clone, Debug, Default)]
pub struct Settlement {
    cursor: Cursor,
    buckets: Vec<Bucket>,
    states: Vec<u8>,
    mask: Vec<u8>,
}

impl Settlement {
    fn at(&mut self, time: f64) -> &mut Bucket {
        let i = time.floor().max(0.0) as usize;
        if self.buckets.len() <= i {
            self.buckets.resize(i + 1, Bucket::default());
        }
        &mut self.buckets[i]
    }

    /// Catches up with a growing log; a log with fewer packets starts over.
    pub fn update(&mut self, log: &Log) {
        self.update_at(log, f64::INFINITY);
    }

    pub fn update_at(&mut self, log: &Log, time: f64) {
        let end = Cursor {
            speed: log.speed.index_at(time).map_or(0, |i| i + 1),
            landmarks: log.landmarks.index_at(time).map_or(0, |i| i + 1),
            signals: log.signals.index_at(time).map_or(0, |i| i + 1),
            tracks: log.tracks.index_at(time).map_or(0, |i| i + 1),
            // Allow half a second for crosswalk layers. Compare the
            // settled count on rewind, even when no other stream moved.
            raster: log.raster.index_at(time)
                .and_then(|i| log.raster.index_at(log.raster.time(i) - 0.5))
                .map_or(0, |i| i + 1),
        };
        let c = self.cursor;
        if end.speed < c.speed || end.tracks < c.tracks || end.raster < c.raster
            || end.signals < c.signals || end.landmarks < c.landmarks
        {
            *self = Self::default();
        }
        let before = self.cursor;
        while self.cursor.speed < end.speed {
            let i = self.cursor.speed;
            let (time, value) = (log.speed.time(i), *log.speed.value(i) as f64);
            let b = self.at(time);
            if b.samples == 0 {
                b.multiple_lanes = log.lanes.packets.sample(time).is_some_and(|i| log.lanes.packets.items(i).len() >= 3);
            }
            b.samples += 1;
            if value.abs() > 3.0 {
                b.moving += 1;
                b.speed += value.abs();
            }
            self.cursor.speed += 1;
        }
        while self.cursor.landmarks < end.landmarks {
            let i = self.cursor.landmarks;
            let time = log.landmarks.time(i);
            for o in log.landmarks.items(i) {
                if o.kind == 68 && (20..=130).contains(&o.value) {
                    self.at(time).sign = Some(o.value);
                }
            }
            self.cursor.landmarks += 1;
        }
        while self.cursor.signals < end.signals {
            let i = self.cursor.signals;
            let n = log.signals.items(i).len() as u32;
            let b = self.at(log.signals.time(i));
            b.lights = b.lights.max(n);
            self.cursor.signals += 1;
        }
        while self.cursor.tracks < end.tracks {
            let i = self.cursor.tracks;
            let b = self.at(log.tracks.time(i));
            for o in log.tracks.items(i) {
                if (o.x as f64).hypot(o.y as f64) > 40.0 {
                    continue;
                }
                match o.kind {
                    7 => b.people = true,
                    6 => b.cyclists = true,
                    _ => {}
                }
            }
            self.cursor.tracks += 1;
        }
        while self.cursor.raster < end.raster {
            let i = self.cursor.raster;
            let time = log.raster.time(i);
            self.cursor.raster += 1;
            if log.raster.value(i).feature.is_none() {
                continue;
            }
            let mut mask = std::mem::take(&mut self.mask);
            mask.resize(COUNT, 0);
            if unpack_channel(log, i, ScanChannel::Feature, &mut mask) == Ok(true) {
                let hits = mask.iter().step_by(2).filter(|&&m| m > 100).count();
                let b = self.at(time);
                b.crosswalk = b.crosswalk.max(hits as f64 * 2.0 / 9.0);
            }
            self.mask = mask;
        }
        if self.cursor != before {
            self.states = classify(&self.buckets);
        }
    }

    /// 0 open country, 1 built-up, with a ramp of a few seconds at changes.
    pub fn at_time(&self, time: f64) -> f64 {
        let n = self.states.len() as i64;
        if n == 0 || !time.is_finite() {
            return 0.0;
        }
        let sum: u32 = (-RAMP..=RAMP).map(|d| self.states[((time + d as f64).floor() as i64).clamp(0, n - 1) as usize] as u32).sum();
        sum as f64 / (2 * RAMP + 1) as f64
    }

    /// One state per second (1 built-up).
    pub fn states(&self) -> &[u8] {
        &self.states
    }

    /// Built-up intervals `[start, end)` in whole seconds.
    pub fn intervals(&self) -> Vec<(f64, f64)> {
        let mut out: Vec<(f64, f64)> = vec![];
        for (i, &s) in self.states.iter().enumerate() {
            if s == 0 {
                continue;
            }
            match out.last_mut() {
                Some(last) if last.1 == i as f64 => last.1 += 1.0,
                _ => out.push((i as f64, i as f64 + 1.0)),
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::test_stream;
    use crate::analysis::velocity::test_track;
    use crate::log::model::{Landmark, Signal};

    fn second(speed: f64) -> Bucket {
        Bucket { speed: speed * 10.0, moving: if speed > 3.0 { 10 } else { 0 }, samples: 10, ..Bucket::default() }
    }

    #[test]
    fn stays_open_country_without_evidence_and_on_fast_roads() {
        assert!(classify(&vec![second(55.0); 60]).iter().all(|&s| s == 0));
        assert!(classify(&vec![second(90.0); 60]).iter().all(|&s| s == 0));
    }

    #[test]
    fn finds_a_town_from_crossings_and_people_and_keeps_it_through_quiet_seconds() {
        let town: Vec<_> =
            (0..120).map(|i| if i % 10 < 4 { Bucket { crosswalk: 40.0, people: true, ..second(45.0) } } else { second(45.0) }).collect();
        assert!(classify(&town)[15..].iter().all(|&s| s == 1));
    }

    #[test]
    fn leaves_town_for_a_fast_stretch_behind_a_60_sign_and_returns_after_a_50_sign() {
        let mut drive: Vec<_> =
            (0..50).map(|i| if i % 5 != 0 { second(40.0) } else { Bucket { crosswalk: 50.0, lights: 2, ..second(40.0) } }).collect();
        drive.push(Bucket { sign: Some(60), ..second(57.0) });
        drive.extend(vec![second(58.0); 25]);
        drive.push(Bucket { sign: Some(50), ..second(48.0) });
        drive.extend((0..30).map(|i| if i % 4 != 0 { second(40.0) } else { Bucket { people: true, ..second(40.0) } }));
        let states = classify(&drive);
        assert_eq!((states[20], states[64], states[100]), (1, 0, 1));
    }

    #[test]
    fn does_not_let_a_long_stop_at_a_light_outvote_the_approach() {
        let mut drive = vec![Bucket { lights: 3, ..second(48.0) }; 30];
        drive.extend(vec![second(0.0); 90]);
        assert_eq!(classify(&drive)[100], 1);
    }

    #[test]
    fn rewind_discards_rasters_still_waiting_for_crosswalks() {
        let mut log = Log::default();
        let mut s = Settlement::default();
        for time in [1.0, 1.2, 1.6] {
            crate::analysis::terrain::tests::push_raster(&mut log, time, &[0], None);
        }
        s.update_at(&log, 1.6);
        assert_eq!(s.cursor.raster, 1);
        s.update_at(&log, 1.2);
        assert_eq!(s.cursor.raster, 0);
    }

    #[test]
    fn reads_speed_signs_people_and_lights_from_a_log_and_ramps_at_changes() {
        let speed: Vec<_> = (0..200).map(|i| (i as f64 * 0.5, if i < 100 { 45.0f32 } else { 95.0 })).collect();
        let mut log = Log { speed: test_stream(&speed), ..Log::default() };
        log.landmarks.stage(Landmark { dimensions: [0.; 3], x: 0.0, y: 0.0, height: 0.0, yaw: 0.0, value: 50, id: 0, kind: 68 }).unwrap();
        log.landmarks.commit(1.0, ());
        for i in 0..50 {
            log.signals.stage(Signal { x: 0.0, y: 0.0, height: 0.0, state: 0, right_arrow: false }).unwrap();
            log.signals.commit(i as f64, ());
            log.tracks.stage(test_track(i, 7, 5.0, 3.0, 0.0)).unwrap();
            log.tracks.commit(i as f64, ());
        }
        let mut s = Settlement::default();
        s.update(&log);
        assert_eq!(s.at_time(20.0), 1.0);
        assert_eq!(s.at_time(95.0), 0.0);
        assert!((0..30).map(|i| s.at_time(50.0 + i as f64)).any(|v| v > 0.0 && v < 1.0));
        assert_eq!(s.intervals().len(), 1);
    }
}
