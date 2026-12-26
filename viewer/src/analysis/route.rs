//! GPS route and local poses.
//!
//! UISV type 9 positions and headings are in radians. A local tangent plane
//! centred on the first fix serves short drives; the original coordinates
//! stay for GPX. Type 1 poses live in rolling local frames that
//! [`add_pose`] chains into one right-handed plane (no geographic axes).
use std::fmt::Write;

pub const RADIUS: f64 = 6_371_000.0;

/// Anything stamped with seconds from the first record.
pub trait Timed {
    fn time(&self) -> f64;
}

/// A planar sample: GPS fixes and chained local poses.
pub trait Pose: Timed {
    /// Radians; NaN when the record had none.
    fn heading(&self) -> f64;
    fn east(&self) -> f64;
    fn north(&self) -> f64;
    /// Distance driven since the start, not counting jumps over gaps.
    fn meters(&self) -> f64;
    /// The sample doesn't continue the previous one (outage or jump).
    fn gap(&self) -> bool;
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct Fix {
    pub time: f64,
    /// Radians.
    pub lat: f64,
    pub lon: f64,
    /// Radians, NaN when absent.
    pub heading: f32,
    pub east: f64,
    pub north: f64,
    pub meters: f64,
    pub gap: bool,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct LocalPose {
    pub time: f64,
    /// Local frame ID; a change rebases on the previous position.
    pub frame: u32,
    pub east: f64,
    pub north: f64,
    /// Origin of the current frame in the chained plane.
    pub ox: f64,
    pub oy: f64,
    pub heading: f32,
    pub meters: f64,
    pub gap: bool,
}

macro_rules! pose {
    ($t:ty) => {
        impl $crate::analysis::route::Timed for $t {
            fn time(&self) -> f64 {
                self.time
            }
        }
        impl $crate::analysis::route::Pose for $t {
            fn heading(&self) -> f64 {
                self.heading.into()
            }
            fn east(&self) -> f64 {
                self.east
            }
            fn north(&self) -> f64 {
                self.north
            }
            fn meters(&self) -> f64 {
                self.meters
            }
            fn gap(&self) -> bool {
                self.gap
            }
        }
    };
}
pub(super) use pose;
pose!(Fix);
pose!(LocalPose);

/// East/north metres of `point` from `origin` (both radians).
pub fn local_position(origin: (f64, f64), point: (f64, f64)) -> (f64, f64) {
    let delta = point.1 - origin.1;
    (RADIUS * delta.sin().atan2(delta.cos()) * origin.0.cos(), RADIUS * (point.0 - origin.0))
}

/// Inverse of [`local_position`]: the (lat, lon) radians `east`/`north`
/// metres from `origin`.
pub fn geographic(origin: (f64, f64), east: f64, north: f64) -> (f64, f64) {
    let lon = origin.1 + east / (RADIUS * origin.0.cos());
    (origin.0 + north / RADIUS, lon.sin().atan2(lon.cos()))
}

/// Appends a fix unless the position is invalid or (0, 0).
pub fn add_fix(route: &mut Vec<Fix>, time: f64, lat: f64, lon: f64, heading: f32) {
    if !(lat.abs() <= std::f64::consts::FRAC_PI_2 && lon.abs() <= std::f64::consts::PI) || (lat == 0.0 && lon == 0.0) {
        return;
    }
    let origin = route.first().map_or((lat, lon), |f| (f.lat, f.lon));
    let (east, north) = local_position(origin, (lat, lon));
    let prev = route.last();
    let step = prev.map_or(0.0, |p| (east - p.east).hypot(north - p.north));
    let gap = prev.is_none_or(|p| time - p.time > 1.0 || step > 5.0 + 90.0 * (time - p.time));
    let meters = prev.map_or(0.0, |p| p.meters) + if gap { 0.0 } else { step };
    route.push(Fix { time, lat, lon, heading, east, north, meters, gap });
}

/// Appends a type 1 pose. At a frame reset the previous position becomes
/// the new origin; only a step to the next frame ID continues the trace.
pub fn add_pose(poses: &mut Vec<LocalPose>, time: f64, frame: u32, x: f32, y: f32, heading: f32) {
    if !(x as f64 + y as f64 + heading as f64).is_finite() || heading.abs() as f64 > std::f64::consts::PI + 0.01 {
        return;
    }
    let prev = poses.last();
    let reset = prev.is_some_and(|p| p.frame != frame);
    let (ox, oy) = match prev {
        Some(p) if reset => (p.east, p.north),
        Some(p) => (p.ox, p.oy),
        None => (0.0, 0.0),
    };
    let (east, north) = (x as f64 + ox, y as f64 + oy);
    let d = prev.map_or(0.0, |p| (east - p.east).hypot(north - p.north));
    let gap = prev.is_none_or(|p| {
        time - p.time > 0.5 || d > 2.0 + 80.0 * (time - p.time) || (reset && frame != p.frame.wrapping_add(1))
    });
    let meters = prev.map_or(0.0, |p| p.meters) + if gap { 0.0 } else { d };
    poses.push(LocalPose { time, frame, east, north, ox, oy, heading, gap, meters });
}

/// Index of the last item at or before `time` (TypeScript `routeIndex`,
/// which returns -1 where this returns `None`).
pub fn route_index<T: Timed>(items: &[T], time: f64) -> Option<usize> {
    items.partition_point(|i| i.time() <= time).checked_sub(1)
}

/// `YYYY-MM-DDTHH:MM:SS.mmmZ` for Unix milliseconds (JavaScript `toISOString`).
pub fn iso_time(ms: i64) -> String {
    let (days, ms) = (ms.div_euclid(86_400_000), ms.rem_euclid(86_400_000));
    // Howard Hinnant's civil_from_days.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}.{:03}Z",
        ms / 3_600_000,
        ms / 60_000 % 60,
        ms / 1000 % 60,
        ms % 1000
    )
}

/// GPX 1.1 track with one segment per continuous stretch. Exact positions
/// and UTC times: treat the output as private.
pub fn gpx(route: &[Fix], start_ms: i64) -> String {
    let mut out = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"FSD replay\" xmlns=\"http://www.topografix.com/GPX/1/1\"><trk><trkseg>",
    );
    for (i, p) in route.iter().enumerate() {
        if i > 0 && p.gap {
            out.push_str("\n</trkseg><trkseg>");
        }
        let time = iso_time(start_ms + (p.time * 1000.0).round() as i64);
        let _ = write!(
            out,
            "\n<trkpt lat=\"{:.7}\" lon=\"{:.7}\"><time>{time}</time></trkpt>",
            p.lat.to_degrees(),
            p.lon.to_degrees()
        );
    }
    out.push_str("\n</trkseg></trk></gpx>");
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const METER: f64 = 1.0 / RADIUS;

    #[test]
    fn measures_an_eastbound_drive_and_a_left_turn() {
        let mut route = vec![];
        add_fix(&mut route, 0.0, METER, 0.0, 0.0);
        add_fix(&mut route, 0.25, METER, 5.0 * METER, std::f32::consts::FRAC_PI_2);
        add_fix(&mut route, 0.5, 6.0 * METER, 5.0 * METER, std::f32::consts::FRAC_PI_2);
        assert_eq!(route_index(&route, -0.1), None);
        assert_eq!(route_index(&route, 0.4), Some(1));
        assert!((route[2].meters - 10.0).abs() < 1e-6);
        assert!((route[2].east - 5.0).abs() < 1e-6);
        assert!((route[2].north - 5.0).abs() < 1e-6);
    }

    #[test]
    fn geographic_inverts_local_position() {
        let origin = (47.0_f64.to_radians(), 179.99_f64.to_radians());
        let (lat, lon) = geographic(origin, 1500.0, -800.0);
        assert!(lon < 0.0, "wraps the antimeridian");
        let (e, n) = local_position(origin, (lat, lon));
        assert!((e - 1500.0).abs() < 1e-6 && (n + 800.0).abs() < 1e-6);
    }

    #[test]
    fn splits_gps_outages_and_discontinuities() {
        let mut route = vec![];
        for bad in [0.0, f64::NAN, 2.0] {
            add_fix(&mut route, 0.0, bad, 0.0, 0.0);
        }
        assert!(route.is_empty());
        let lat = std::f64::consts::FRAC_PI_4;
        add_fix(&mut route, 0.0, lat, 0.0, 0.0);
        add_fix(&mut route, 3.0, lat, METER, 0.0);
        add_fix(&mut route, 3.1, lat, 500.0 * METER, 0.0);
        assert!(route[1].gap && route[2].gap);
        assert_eq!(route[2].meters, 0.0);
        let xml = gpx(&route, 100);
        assert_eq!(xml.matches("<trkseg>").count(), 3);
        assert!(xml.contains("lat=\"45.0000000\""));
        assert!(xml.contains("1970-01-01T00:00:03.200Z"));
    }

    #[test]
    fn chains_local_frames_and_breaks_on_skipped_ids() {
        let mut poses = vec![];
        add_pose(&mut poses, 0.0, 7, 1.0, 2.0, 0.0);
        add_pose(&mut poses, 0.1, 7, 2.0, 2.0, 0.0);
        add_pose(&mut poses, 0.2, 8, 0.5, 0.0, 0.0);
        assert_eq!((poses[2].east, poses[2].north, poses[2].gap), (2.5, 2.0, false));
        assert!((poses[2].meters - 1.5).abs() < 1e-9);
        add_pose(&mut poses, 0.3, 10, 0.0, 0.0, 0.0);
        assert!(poses[3].gap);
        add_pose(&mut poses, 0.4, 10, f32::NAN, 0.0, 0.0);
        assert_eq!(poses.len(), 4);
    }

    #[test]
    fn formats_iso_times() {
        assert_eq!(iso_time(0), "1970-01-01T00:00:00.000Z");
        assert_eq!(iso_time(1_765_929_600_123), "2025-12-17T00:00:00.123Z");
        assert_eq!(iso_time(951_782_400_000), "2000-02-29T00:00:00.000Z");
    }
}
