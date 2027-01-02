//! Registered positions and the inferred zebra layer before GPU occlusion.
//! No map downloads, map-supplied crossings or parking surface paint.
use super::crossings::{mid, same_row, witness, Crossings};
use super::lane_fit::lines;
use super::manoeuvre::departure_weight;
use super::pose::{through, PoseSample, Sampling};
use super::terrain::{unpack_channel, ScanChannel, Timeline, COUNT};
use crate::log::Log;
use crate::render::layers::live_lanes::LiveLanes;
use crate::scenery::Scenery;
use serde::Serialize;

#[derive(Serialize)]
struct Point {
    lat: f64,
    lon: f64,
}

#[derive(Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct GeoSample {
    lat: Option<f64>,
    lon: Option<f64>,
    heading: Option<f64>,
    crossings: Vec<Point>,
    /// Two eligible, decodable masks. A held crossing can still appear
    /// during a dropout, but an empty frame then tells us nothing.
    crossing_coverage: bool,
}

pub struct AuditGeo {
    scenery: Scenery,
    timeline: Timeline,
    lanes: LiveLanes,
    crossings: Crossings,
    mask: Vec<u8>,
    /// Row centres in the pose plane, held between lane fits.
    shown: Vec<[f64; 2]>,
    coverage: bool,
}

impl Default for AuditGeo {
    fn default() -> Self {
        Self {
            scenery: Scenery::offline(),
            timeline: Timeline::default(),
            lanes: LiveLanes::default(),
            crossings: Crossings::default(),
            mask: vec![0; COUNT],
            shown: vec![],
            coverage: false,
        }
    }
}

impl AuditGeo {
    pub fn reset_history(&mut self) {
        self.scenery.reset_history();
        self.timeline.reset_history();
        self.lanes.reset_history();
    }

    /// Supply increasing times from one live window, resetting on rollover.
    pub fn frame(&mut self, log: &Log, time: f64) -> GeoSample {
        let (poses, pose) = Sampling::Live.frame(log, time, false);
        let Some(pose) = pose else { return GeoSample::default() };
        let paint = self.paint(log, time, &pose);
        let route = through(&log.route, time);
        if route.last().is_none_or(|fix| time - fix.time > 1.) { return GeoSample::default(); }
        let Some(geo) = self.scenery.geo(route, poses, Some(&pose), time).filter(|g| g.presence > 0.) else {
            return GeoSample::default();
        };
        let (lat, lon) = geo.car();
        let heading = (geo.quality > 0.5 && !pose.gap && time - pose.time <= 0.2)
            .then(|| pose.heading - geo.map_rotation())
            .or_else(|| super::celestial::heading(route, time))
            .map(|angle| (90. - angle.to_degrees()).rem_euclid(360.));
        let crossings = self.shown.iter().filter(|_| paint).map(|&[e, n]| {
            let (lat, lon) = geo.ground(e, n);
            Point { lat: lat.to_degrees(), lon: lon.to_degrees() }
        }).collect();
        GeoSample {
            lat: Some(lat.to_degrees()),
            lon: Some(lon.to_degrees()),
            heading,
            crossings,
            crossing_coverage: paint && self.coverage,
        }
    }

    fn paint(&mut self, log: &Log, time: f64, pose: &PoseSample) -> bool {
        let tl = &mut self.timeline;
        tl.update_at(log, time);
        let Some(pair) = tl.live_brackets(log, time, Some(pose)) else { return false };
        // As Road::live_paint, finishing the fit at each sample instead of
        // tying its work budget to the audit frame rate. Vote once per fit.
        let Some((fit, new)) = self.lanes.follow(log, tl, &pair.b, pose, time, false) else { return false };
        if !new {
            // An old fit can stay visible while packets are missing.
            self.coverage &= fit.key.is_some_and(|k| k.first == pair.b.first);
            return true;
        }
        self.shown.clear();
        self.coverage = false;
        let Some(key) = fit.key.filter(|_| departure_weight(log, time) == 0.) else { return false };
        let lines: Vec<_> = fit.curves.curves.iter()
            .flat_map(|c| lines(c).zip(c).filter(|(_, n)| n.alpha > 0.5).map(|(l, _)| l))
            .collect();
        let mut bars = self.crossings.live(log, tl, &key, &lines, &mut self.mask);
        self.crossings.add_beside(fit.origin, &mut bars);
        self.coverage = witness(tl, &key).is_some_and(|other| {
            [tl.scan(&key), other].iter().all(|s| {
                unpack_channel(log, s.raster as usize, ScanChannel::Feature, &mut self.mask) == Ok(true)
            })
        });
        // The bars belong to the scan, not to the current car position.
        let p = fit.origin;
        let (s, c) = p.heading.sin_cos();
        self.shown.extend(bars.chunk_by(same_row).map(|row| {
            let [x, z] = mid(row);
            [p.east + x * s - z * c, p.north - x * c - z * s]
        }));
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::route::{add_fix, geographic, local_position};
    use crate::analysis::terrain::{tests::{push_raster, raster}, ROW, SCALE, WIDTH};

    #[test]
    fn geolocates_one_row_only_after_both_masks_close() {
        let origin = (47.377_f64.to_radians(), 8.54_f64.to_radians());
        let mut log = Log::default();
        for i in 0..=70 {
            let (lat, lon) = geographic(origin, f64::from(i), 0.);
            add_fix(&mut log.route, f64::from(i) / 10., lat, lon, 0.);
        }
        // Two scans from 2 m apart see one zebra 74 m east of the origin.
        for (time, distance) in [(6., 14.), (6.2, 12.)] {
            let mut mask = raster(0, None);
            let start = mask.len() - COUNT;
            let row = (ROW - distance * SCALE) as usize;
            for y in row - 4..=row + 4 {
                let offset = start + y * WIDTH;
                mask[offset + 114..offset + 141].fill(255);
            }
            push_raster(&mut log, time, &raster(0, None), None);
            log.raster.last_mut().unwrap().1.feature = Some(log.blobs.add(&mask));
            log.points.packets.commit(time, ());
        }
        let mut audit = AuditGeo::default();
        let early = audit.frame(&log, 6.29);
        assert!(!early.crossing_coverage && early.crossings.is_empty());
        for t in [6.31, 6.5] {
            let sample = audit.frame(&log, t);
            assert!(sample.crossing_coverage);
            assert!((sample.heading.unwrap() - 90.).abs() < 0.01);
            let [p] = &sample.crossings[..] else { panic!("expected one crossing") };
            let (e, n) = local_position(origin, (p.lat.to_radians(), p.lon.to_radians()));
            assert!((e - 74.).abs() < 0.3 && n.abs() < 0.3, "{e} {n}");
            let car = (sample.lat.unwrap().to_radians(), sample.lon.unwrap().to_radians());
            assert!((local_position(origin, car).0 - (10. * t).floor()).abs() < 0.1);
        }
        let stale = audit.frame(&log, 6.8);
        assert!(stale.lat.is_some() && !stale.crossing_coverage && stale.crossings.is_empty());
        assert!(audit.frame(&log, 8.).lat.is_none());

        // A corrupt channel is unknown even if the scan metadata was present.
        log.raster.last_mut().unwrap().1.feature = Some(log.blobs.add(&[0]));
        let corrupt = AuditGeo::default().frame(&log, 6.31);
        assert!(corrupt.lat.is_some() && !corrupt.crossing_coverage && corrupt.crossings.is_empty());
    }
}
