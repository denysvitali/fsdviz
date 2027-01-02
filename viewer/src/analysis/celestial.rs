//! Where the sun and moon stood over a recording: its UTC clock and GPS
//! fix in, directions out. The Astronomical Almanac's low-precision
//! series, good to about 0.02° (sun) and 0.5° (moon) this century.
use crate::analysis::route::{route_index, Fix};
use std::f64::consts::{PI, TAU};

/// A direction in the sky: radians above the horizon, clockwise from north.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bearing {
    pub altitude: f64,
    pub azimuth: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sky {
    pub sun: Bearing,
    pub moon: Bearing,
    /// Illuminated share of the moon's disk, 0 new … 1 full.
    pub phase: f64,
}

/// Recorders start with a clock at 1970 until they get the time.
pub const CLOCK_SET: i64 = 1_420_070_400_000; // 2015-01-01

/// The sky over `lat`/`lon` (radians) at `ms` Unix milliseconds.
pub fn sky(ms: f64, lat: f64, lon: f64) -> Sky {
    let days = ms / 86_400_000. - 10_957.5; // since J2000.0
    let deg = |a: f64| a.rem_euclid(360.).to_radians();
    let tilt = (23.439 - 4e-7 * days).to_radians();
    let sidereal = (18.697_374_558 + 24.065_709_824_419_08 * days).rem_euclid(24.) * PI / 12. + lon;
    let bearing = |ecliptic_lon: f64, ecliptic_lat: f64| {
        let (sl, cl) = ecliptic_lon.sin_cos();
        let (sb, cb) = ecliptic_lat.sin_cos();
        let (st, ct) = tilt.sin_cos();
        let ascension = (sl * cb * ct - sb * st).atan2(cl * cb);
        let (sd, cd) = (sb * ct + cb * st * sl).clamp(-1., 1.).asin().sin_cos();
        let (sh, ch) = (sidereal - ascension).sin_cos();
        let (sp, cp) = lat.sin_cos();
        Bearing {
            altitude: (sp * sd + cp * cd * ch).clamp(-1., 1.).asin(),
            azimuth: (-sh * cd).atan2(sd * cp - cd * ch * sp).rem_euclid(TAU),
        }
    };
    let anomaly = deg(357.528 + 0.985_600_3 * days);
    let sun = deg(280.460 + 0.985_647_4 * days + 1.915 * anomaly.sin() + 0.020 * (2. * anomaly).sin());
    let moon_anomaly = deg(134.963 + 13.064_993 * days);
    let elongation = deg(297.850 + 12.190_749 * days);
    let moon = deg(218.316 + 13.176_396 * days + 6.289 * moon_anomaly.sin()
        + 1.274 * (2. * elongation - moon_anomaly).sin() + 0.658 * (2. * elongation).sin());
    let moon_lat = (5.128 * deg(93.272 + 13.229_350 * days).sin()).to_radians();
    Sky {
        sun: bearing(sun, 0.),
        moon: bearing(moon, moon_lat),
        phase: 0.5 * (1. - (moon - sun).cos() * moon_lat.cos()),
    }
}

/// The sky over a drive at replay `time`. None without a clock or a fix.
/// The first fix stands in before it arrives, so a drive never opens in
/// one light and jumps to another.
pub fn over(route: &[Fix], start_ms: i64, time: f64) -> Option<Sky> {
    let fix = &route[route_index(route, time).unwrap_or(0).min(route.len().checked_sub(1)?)];
    let placed = fix.lat.is_finite() && fix.lon.is_finite() && (fix.lat, fix.lon) != (0., 0.);
    (placed && start_ms > CLOCK_SET).then(|| sky(start_ms as f64 + time * 1000., fix.lat, fix.lon))
}

/// The car's compass heading, radians counterclockwise from east. Turns
/// ease between fixes. A stop or a dropout keeps the last known heading.
pub fn heading(route: &[Fix], time: f64) -> Option<f64> {
    let Some(now) = route_index(route, time) else {
        return route.iter().take(64).map(|f| f64::from(f.heading)).find(|h| h.is_finite());
    };
    let held = (now.saturating_sub(4096)..=now).rev().find(|&i| route[i].heading.is_finite())?;
    let from = f64::from(route[held].heading);
    let next = route.get(now + 1).filter(|n| held == now && !n.gap && n.heading.is_finite());
    Some(next.filter(|n| n.time - route[now].time < 2.).map_or(from, |n| {
        let t = ((time - route[now].time) / (n.time - route[now].time).max(1e-6)).clamp(0., 1.);
        from + crate::analysis::pose::angle(f64::from(n.heading) - from) * t
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    const ZURICH: (f64, f64) = (47.3769, 8.5417);

    fn at(ms: f64) -> Sky {
        sky(ms, ZURICH.0.to_radians(), ZURICH.1.to_radians())
    }

    /// 2026-12-21 00:00 UTC, the winter solstice.
    const SOLSTICE: f64 = 1_797_811_200_000.;
    const HOUR: f64 = 3_600_000.;

    #[test]
    fn solstice_noon_and_sunset_over_zurich() {
        // Solar noon near 12:24 local (11:24 UTC): due south, 90 − φ − ε.
        let noon = at(SOLSTICE + 11.4 * HOUR).sun;
        assert!((noon.altitude.to_degrees() - 19.19).abs() < 0.1, "{}", noon.altitude.to_degrees());
        assert!((noon.azimuth.to_degrees() - 180.).abs() < 1., "{}", noon.azimuth.to_degrees());
        // Almanac sunset 16:37 local: the upper limb at −0.83°, southwest.
        let set = at(SOLSTICE + (15. + 37. / 60.) * HOUR).sun;
        assert!((set.altitude.to_degrees() + 0.83).abs() < 0.35, "{}", set.altitude.to_degrees());
        assert!((set.azimuth.to_degrees() - 235.).abs() < 2.5, "{}", set.azimuth.to_degrees());
        assert!(at(SOLSTICE + 23.4 * HOUR).sun.altitude.to_degrees() < -65.);
    }

    #[test]
    fn moon_follows_the_almanac_phases() {
        // Full moon 2026-12-24 01:28 UTC, new moon 2026-12-09 00:52 UTC.
        assert!(at(SOLSTICE + (72. + 1.5) * HOUR).phase > 0.99);
        assert!(at(SOLSTICE - (12. * 24. - 0.9) * HOUR).phase < 0.01);
        // First quarter on the 17th, waxing: high in the evening sky.
        let quarter = at(SOLSTICE - (4. * 24. - 17.) * HOUR);
        assert!((0.45..0.65).contains(&quarter.phase), "{}", quarter.phase);
        assert!(quarter.moon.altitude > 0.4);
    }

    #[test]
    fn needs_a_clock_and_a_fix_but_never_waits_for_the_first_one() {
        let fix = Fix { time: 4., lat: ZURICH.0.to_radians(), lon: ZURICH.1.to_radians(), ..Fix::default() };
        let start = SOLSTICE as i64;
        assert!(over(&[], start, 4.).is_none());
        assert!(over(&[fix], 0, 4.).is_none());
        assert!(over(&[Fix { lat: 0., lon: 0., ..fix }], start, 4.).is_none());
        assert!(over(&[fix], start, 0.).is_some());
        assert_eq!(over(&[fix], start, 7200.), Some(at(SOLSTICE + 2. * HOUR)));
    }

    #[test]
    fn heading_eases_through_the_wrap_and_holds_at_a_stop() {
        let fix = Fix { time: 4., heading: 3.1, ..Fix::default() };
        let next = Fix { time: 4.2, heading: -3.1, ..fix };
        assert!((heading(&[fix, next], 4.1).unwrap().abs() - PI).abs() < 1e-5);
        assert!((heading(&[fix, Fix { gap: true, ..next }], 4.1).unwrap() - 3.1).abs() < 1e-5);
        let stopped = Fix { time: 5., heading: f32::NAN, ..fix };
        assert!((heading(&[fix, stopped], 60.).unwrap() - 3.1).abs() < 1e-5);
        assert!((heading(&[fix], 0.).unwrap() - 3.1).abs() < 1e-5);
        assert!(heading(&[stopped], 6.).is_none());
    }
}
