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
        vy: 0.0, yaw_rate: 0.,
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
