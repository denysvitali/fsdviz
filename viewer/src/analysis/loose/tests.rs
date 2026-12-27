use super::*;
use crate::analysis::route::add_pose;
use crate::log::model::{Forecast, ObsPoint, Scan, FORECAST_POINTS};

const ORANGE: u32 = 0xffa500;
const SPEED: f64 = 5.;

/// North at `SPEED`, on a road that ends 6 m to the right. Every 1.2 s the
/// returns off what stands within 25 m, `(east, north, height)`.
fn drive(seconds: f64, returns: &[(f64, f64, f32)], also: impl FnMut(&mut Log, f64)) -> Log {
    drive_lit(seconds, returns, 2., also)
}

/// One literal run is a valid block.
fn pack(raster: impl Iterator<Item = u8>) -> Vec<u8> {
    let mut packed = vec![0xf0];
    packed.extend(vec![255; (COUNT - 15) / 255]);
    packed.push(((COUNT - 15) % 255) as u8);
    packed.extend(raster);
    packed
}

/// The dense edge raster shows only what is more than `lit` metres right.
fn drive_lit(seconds: f64, returns: &[(f64, f64, f32)], lit: f64, mut also: impl FnMut(&mut Log, f64)) -> Log {
    let mut log = Log::default();
    let from = |right: f64, value: u8| pack((0..COUNT).map(move |i| if (i % WIDTH) as f64 > COL + right * SCALE { value } else { 0 }));
    let (dense, area) = (from(lit, 200), from(6., 240));
    for i in 0..(seconds * 50.) as usize {
        let t = i as f64 * 0.02;
        let north = SPEED * t;
        add_pose(&mut log.poses, t, 1, 0., north as f32, std::f32::consts::FRAC_PI_2);
        if i % 10 == 5 {
            let (value, area) = (log.blobs.add(&dense), log.blobs.add(&area));
            log.raster.push(t, Scan { frame: 0, value, area: Some(area), feature: None });
        }
        if i % 60 == 20 {
            also(&mut log, t);
            for &(x, y, z) in returns.iter().filter(|r| r.0.hypot(r.1 - north) < 25.) {
                // Another spot of it each time.
                let jitter = 0.08 * (i as f64 + 7. * z as f64).sin();
                log.edges.stage(ObsPoint { x: (y - north + jitter) as f32, y: (jitter - x) as f32, z, color: ORANGE }).unwrap();
            }
            log.edges.commit(t, ());
        }
        log.duration = t;
    }
    log
}

fn post(x: f64, y: f64) -> Vec<(f64, f64, f32)> {
    [0.3, 0.6, 0.9, 1.1].into_iter().flat_map(|z| [(x - 0.1, y, z), (x + 0.1, y, z)]).collect()
}

fn car(log: &Log, time: f64) -> PoseSample {
    pose_at(&log.poses, time).unwrap()
}

fn seen(log: &Log, time: f64) -> Vec<Thing> {
    Loose::default().around(log, time, &car(log, time))
}

#[test]
fn a_row_of_posts_stands_where_it_was_seen() {
    let row: Vec<_> = [16., 20., 24.].into_iter().flat_map(|y| post(2.2, y)).collect();
    let log = drive(8., &row, |_, _| {});
    // One packet will do if the raster has it all along.
    assert!(seen(&log, 0.4).is_empty());
    assert_eq!(seen(&log, 0.6).len(), 3);
    let things = seen(&log, 3.);
    assert_eq!(things.len(), 3);
    for (t, north) in things.iter().zip([16., 20., 24.]) {
        assert!(t.centre.distance(DVec2::new(north - 15., -2.2)) < 0.15, "{t:?}");
        assert!(t.size[0] < 0.6 && (0.9..1.2).contains(&t.size[2]), "{t:?}");
    }
}

#[test]
fn what_only_some_rasters_show_takes_two_packets() {
    let row = post(2.2, 31.);
    let mut log = drive(5., &row, |_, _| {});
    let mut scans = Log::default().raster;
    let blank = log.blobs.add(&pack((0..COUNT).map(|_| 0)));
    for j in 0..log.raster.len() {
        let scan = *log.raster.value(j);
        scans.push(log.raster.time(j), Scan { value: if j % 3 == 0 { blank } else { scan.value }, ..scan });
    }
    log.raster = scans;
    assert!(seen(&log, 2.7).is_empty());
    assert_eq!(seen(&log, 3.).len(), 1);
}

#[test]
fn what_the_dense_raster_never_shows_is_nothing() {
    let row = post(2.2, 16.);
    assert_eq!(seen(&drive_lit(4., &row, 1., |_, _| {}), 3.).len(), 1);
    assert!(seen(&drive_lit(4., &row, 4., |_, _| {}), 3.).is_empty());
}

#[test]
fn what_scatters_from_afar_joins_no_row_of_posts() {
    let row: Vec<_> = (0..4).flat_map(|i| post(2.2, 30. + 2.5 * f64::from(i))).collect();
    // Smeared along the road until the car is near.
    let log = drive(7., &row, |log, t| for i in 0..60 {
        let ahead = 27. + 0.25 * f64::from(i) - SPEED * t;
        if (14.5..25.).contains(&ahead) { log.edges.stage(ObsPoint { x: ahead as f32, y: -2.2, z: 0.8, color: ORANGE }).unwrap(); }
    });
    let things = seen(&log, 5.6);
    assert_eq!(things.len(), 4, "{things:?}");
    assert!(things.iter().all(|t| t.size[0] < 0.6));
}

#[test]
fn nothing_stands_beside_the_road_or_in_the_colour_of_a_wall() {
    let log = drive(6., &post(7., 18.), |_, _| {});
    assert!(seen(&log, 5.).is_empty());
    let wall = post(2.2, 18.);
    let log = drive(6., &[], |log, t| for &(x, y, z) in &wall {
        log.edges.stage(ObsPoint { x: (y - SPEED * t) as f32, y: -x as f32, z, color: 0xffe4c4 }).unwrap();
    });
    assert!(seen(&log, 5.).is_empty());
}

#[test]
fn older_software_without_a_drivable_area_derives_nothing() {
    let mut log = drive(6., &post(2.2, 18.), |_, _| {});
    assert_eq!(seen(&log, 5.).len(), 1);
    log.raster = Default::default();
    assert!(seen(&log, 5.).is_empty());
}

#[test]
fn a_vehicle_tracked_now_and_then_is_no_thing() {
    let side: Vec<_> = (0..10).flat_map(|i| post(2.4, 16. + 0.4 * f64::from(i))).collect();
    let track = |log: &mut Log, t: f64, on: bool| {
        if on {
            log.tracks.stage(Track {
                x: (18. - SPEED * t) as f32, y: -3.3, yaw: 0., width: 1.8, height: 1.5, length: 4.5, vx: 0., vy: 0., yaw_rate: 0.,
                id: 1, alert: Default::default(), kind: 1, indicator: None,
            }).unwrap();
        }
        log.tracks.commit(t, ());
    };
    assert!(!seen(&drive(6., &side, |log, t| track(log, t, false)), 5.).is_empty());
    assert!(seen(&drive(6., &side, |log, t| track(log, t, t < 1.)), 5.).is_empty());
}

#[test]
fn the_way_the_car_plans_to_go_is_clear() {
    let plan = |left: f64| {
        let mut data = [0; FORECAST_STRIDE * FORECAST_POINTS];
        for (i, p) in data.chunks_exact_mut(FORECAST_STRIDE).enumerate() {
            (p[0], p[1]) = (i as i16 * 60, (left * 100.) as i16);
        }
        Forecast { duration: 5., data }
    };
    let mut log = drive_lit(9., &post(0., 26.), -2., |_, _| {});
    log.forecasts.push(3.95, plan(2.5));
    assert_eq!(seen(&log, 4.).len(), 1);
    log.forecasts.push(3.97, plan(0.));
    assert!(seen(&log, 4.).is_empty());
    // Nor once it was there, without a plan.
    for t in [5., 5.5, 6.3, 6.6, 8.] { assert!(seen(&log, t).is_empty(), "{t}"); }
}

#[test]
fn a_corner_is_two_boards_and_a_long_fence_none() {
    let mut corner: Vec<_> = (0..10).flat_map(|i| post(2.2, 16. + 0.4 * f64::from(i))).collect();
    corner.extend((0..8).flat_map(|i| post(2.2 + 0.4 * f64::from(i), 16.)));
    let things = seen(&drive(6., &corner, |_, _| {}), 4.);
    assert!(things.len() > 1);
    // Nothing covers the empty inside.
    let inside = DVec2::new(18.5 - 20., -4.2);
    assert!(things.iter().all(|t| !t.near(inside, 0.2)), "{things:?}");
    let fence: Vec<_> = (0..25).flat_map(|i| post(2.2, 14. + 0.4 * f64::from(i))).collect();
    assert!(seen(&drive(6., &fence, |_, _| {}), 5.).is_empty());
}

#[test]
fn playing_seeking_and_a_new_window_agree() {
    let row: Vec<_> = (0..12).flat_map(|i| post(2.2, 8. * f64::from(i))).collect();
    let log = drive(20., &row, |_, _| {});
    let mut played = Loose::default();
    let mut most = 0;
    for i in 0..196 {
        let t = f64::from(i) * 0.1;
        let things = played.around(&log, t, &car(&log, t));
        assert_eq!(things, seen(&log, t), "{t}");
        most = most.max(things.len());
    }
    assert!(most > 4);
    // A live window that starts over keeps what the last one showed.
    let mut next = Log::default();
    next.poses.extend(log.poses.iter().filter(|p| p.time > 17.));
    assert_eq!(played.around(&next, 19.5, &car(&log, 19.5)), seen(&log, 19.5));
    // Back in time it starts over.
    assert_eq!(played.around(&log, 6., &car(&log, 6.)), seen(&log, 6.));
}

#[test]
fn a_break_in_the_poses_forgets() {
    let mut log = drive(6., &post(2.2, 18.), |_, _| {});
    let i = log.poses.partition_point(|p| p.time < 3.);
    log.poses[i].gap = true;
    assert_eq!(seen(&log, 2.99).len(), 1);
    assert!(seen(&log, 4.).is_empty());
}
