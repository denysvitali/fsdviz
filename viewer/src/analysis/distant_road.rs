//! A one metre mosaic of channel 107 for the low-angle strip of road beyond
//! the active scan.
//! Only static surface observations are accumulated; traffic, signals and
//! paths still come from the current frame.
//!
//! The renderer uploads [`DistantRoad::asphalt`] (R8, [`MOSAIC`]², linear
//! filtering) after each [`DistantRoad::update`] and samples it at
//! `(world.xz · (1, −1) − origin + MOSAIC/2 + 0.5) / MOSAIC`, with
//! `origin` = [`DistantRoad::origin`] (scene x, z of the map centre).
use super::pose::PoseSample;
use super::terrain::{js_round, to_u8, unpack_channel, ScanChannel, Timeline, COL, COUNT, ROW, SCALE, WIDTH};
use super::terrain_window::{terrain_window, TerrainWindow};
use crate::log::Log;

/// Cells per side (metres).
pub const MOSAIC: usize = 512;
/// The useful patch of each scan fits in this square after rotation.
const RADIUS: f64 = 54.0;
const FAR: u16 = u16::MAX;

/// Paved coverage (0–255) per metre cell, each cell from the scan whose
/// forward reference point is nearest.
pub struct RoadMosaic {
    pub asphalt: Vec<u8>,
    nearest: Vec<u16>,
}

impl Default for RoadMosaic {
    fn default() -> Self {
        Self { asphalt: vec![0; MOSAIC * MOSAIC], nearest: vec![FAR; MOSAIC * MOSAIC] }
    }
}

impl RoadMosaic {
    pub fn clear(&mut self) {
        self.nearest.fill(FAR);
        self.asphalt.fill(0);
    }

    /// Recentres by whole metres, keeping the overlap.
    pub fn shift(&mut self, dx: f64, dz: f64) -> Option<TerrainWindow> {
        let keep = terrain_window(MOSAIC, dx, dz)?;
        keep.shift(&mut self.asphalt, 1);
        keep.shift(&mut self.nearest, 1);
        keep.clear_outside(&mut self.asphalt, MOSAIC, 0);
        keep.clear_outside(&mut self.nearest, MOSAIC, FAR);
        Some(keep)
    }

    /// Projects one expanded channel 107 scan taken at `pose` into the map
    /// centred on scene (`cx`, `cz`).
    pub fn stamp(&mut self, area: &[u8], pose: &PoseSample, cx: f64, cz: f64) {
        let half = (MOSAIC / 2) as f64;
        let (x0, z0) = (half + pose.east - cx, half - pose.north - cz);
        let (s, c) = pose.heading.sin_cos();
        let last = (MOSAIC - 1) as f64;
        let mut j = 0f64.max((z0 - RADIUS).ceil());
        while j <= last.min(z0 + RADIUS) {
            let z = j - z0;
            let mut i = 0f64.max((x0 - RADIUS).ceil());
            while i <= last.min(x0 + RADIUS) {
                let x = i - x0;
                let (side, ahead) = (x * s + z * c, x * c - z * s);
                i += 1.0;
                if side.abs() > 38.0 || !(-13.0..=48.0).contains(&ahead) {
                    continue;
                }
                // Favour a scan looking slightly forward over the same road
                // seen at the rear or at the edge of a more distant scan.
                let k = j as usize * MOSAIC + (i - 1.0) as usize;
                let d = (ahead - 7.0) * (ahead - 7.0) + side * side;
                if d >= self.nearest[k] as f64 {
                    continue;
                }
                let p = js_round(ROW - ahead * SCALE) as usize * WIDTH + js_round(COL + side * SCALE) as usize;
                let fade = 1f64.min((38.0 - side.abs()) / 9.0).min((48.0 - ahead) / 12.0).min((13.0 + ahead) / 6.0);
                self.asphalt[k] = to_u8((255.0 - area[p] as f64) * fade);
                self.nearest[k] = d as u16;
            }
            j += 1.0;
        }
    }
}

/// The mosaic for one uninterrupted drive section, following the car.
pub struct DistantRoad {
    pub mosaic: RoadMosaic,
    origin: (f64, f64),
    section: Option<f64>,
    anchors: usize,
    data: Vec<u8>,
}

impl Default for DistantRoad {
    fn default() -> Self {
        Self { mosaic: RoadMosaic::default(), origin: (0.0, 0.0), section: None, anchors: 0, data: vec![0; COUNT] }
    }
}

impl DistantRoad {
    pub fn asphalt(&self) -> &[u8] {
        &self.mosaic.asphalt
    }

    /// Scene x, z of the map centre.
    pub fn origin(&self) -> (f64, f64) {
        self.origin
    }

    /// Recentres on scene (`cx`, `cz`) (whole metres, e.g. 64 m steps) and
    /// stamps the anchors of the section `start..end` (capture times) not
    /// already covered. A new section or new anchors start over, so the
    /// same observations are chosen regardless of window or seek order.
    pub fn update(&mut self, log: &Log, tl: &Timeline, cx: f64, cz: f64, start: f64, end: f64) {
        let keep = if self.section == Some(start) && self.anchors == tl.anchors.len() {
            self.mosaic.shift(cx - self.origin.0, cz - self.origin.1)
        } else {
            None
        };
        if keep.is_none() {
            self.mosaic.clear();
        }
        self.section = Some(start);
        self.anchors = tl.anchors.len();
        self.origin = (cx, cz);
        let half = (MOSAIC / 2) as f64;
        let (lo, hi) = (-RADIUS, MOSAIC as f64 + RADIUS);
        let mut last: Option<PoseSample> = None;
        for key in &tl.anchors {
            let scan = tl.scan(key);
            let Some(p) = scan.pose else { continue };
            let raster = log.raster.value(scan.raster as usize);
            if scan.time < start || scan.time >= end || raster.area.is_none() {
                continue;
            }
            if last.is_some_and(|l| !scan.gap && (p.east - l.east).powi(2) + (p.north - l.north).powi(2) < 18.0 * 18.0) {
                continue;
            }
            last = Some(p);
            let (x, z) = (p.east - cx + half, -p.north - cz + half);
            if x < lo || x >= hi || z < lo || z >= hi {
                continue;
            }
            if let Some(k) = keep {
                if x - RADIUS >= k.left as f64
                    && x + RADIUS < k.right as f64
                    && z - RADIUS >= k.top as f64
                    && z + RADIUS < k.bottom as f64
                {
                    continue;
                }
            }
            // A missing tile leaves the background intact; retry once fetched.
            match unpack_channel(log, scan.raster as usize, ScanChannel::Area, &mut self.data) {
                Ok(true) => self.mosaic.stamp(&self.data, &p, cx, cz),
                Err(_) if log.raster_cache.has_wanted() => self.anchors = 0,
                _ => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stamps_paved_ground_ahead_and_keeps_it_across_a_step() {
        let mut m = RoadMosaic::default();
        let area = vec![0u8; COUNT];
        // Heading 0 looks east (+x); scan left is +z.
        let pose = PoseSample { time: 0.0, east: 0.0, north: 0.0, heading: 0.0, meters: 0.0, gap: false };
        m.stamp(&area, &pose, 0.0, 0.0);
        let at = |m: &RoadMosaic, x: usize, z: usize| m.asphalt[z * MOSAIC + x];
        assert_eq!(at(&m, 256 + 20, 256), 255);
        assert_eq!(at(&m, 256 - 20, 256), 0);
        assert_eq!(at(&m, 256 + 20, 256 + 45), 0);
        assert!(at(&m, 256 + 45, 256) < 255);
        m.shift(64.0, 0.0).unwrap();
        assert_eq!(at(&m, 256 + 20 - 64, 256), 255);
        assert_eq!(at(&m, MOSAIC - 1, 256), 0);
    }
}
