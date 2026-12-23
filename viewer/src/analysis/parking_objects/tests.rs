use super::*;
use crate::analysis::{route::add_pose, traffic_body::traffic_bodies, velocity::test_track};
use crate::log::ape::OBJECTS;

fn scene(nearby: &[Track], edges: &[([i16; 2], [i16; 2])]) -> Log {
    let mut log = Log::default();
    for i in 0..=3 {
        let at = f64::from(i) * 0.1;
        let travel = f32::from(i) * 0.1;
        add_pose(&mut log.poses, at, 1, travel, 0., 0.);
        if i < 3 {
            for t in nearby {
                // IDs get reused, headings flip, the car creeps forward.
                let yaw = t.yaw + if i == 1 { std::f32::consts::PI } else { 0. };
                log.tracks.stage(Track { id: i, x: t.x + 0.3 - travel, yaw, ..*t }).unwrap();
            }
        }
        log.tracks.commit(at, ());
    }
    let mut ring = [0; 720];
    let mut flags = [-1; 360];
    for (j, &(a, b)) in edges.iter().enumerate() {
        for i in 0..=40 {
            let k = 50 * j + i;
            for d in 0..2 {
                ring[k * 2 + d] = a[d] + (b[d] - a[d]) * i as i16 / 40;
            }
        }
        flags[50 * j + 20] = 86;
    }
    log.proximity.push(0.3, ring);
    log.proximity_cm.push(0.3, flags);
    log.speed.push(0.3, 3.6);
    log
}

fn draw(log: &Log, tracks: &[Track]) -> Vec<Body> {
    let mut bodies = traffic_bodies(tracks, false);
    reconstruct(log, 0.31, &PoseSample::of(log.poses.last().unwrap()), &mut bodies);
    bodies
}

#[test]
fn every_tracked_class_can_survive_a_dropout() {
    for kind in 0..OBJECTS.len() as u8 {
        let mut t = model_box(&test_track(0, kind, 0., 0., 0.));
        t.x = 5. + t.length / 2.;
        let half = (50. * t.width) as i16;
        let log = scene(&[t], &[([500, -half], [500, half])]);
        let bodies = draw(&log, &[]);
        assert_eq!(bodies.len(), 1, "{}", OBJECTS[kind as usize]);
        assert_eq!((bodies[0].source, bodies[0].track.kind), (Source::Stationary, kind));
        assert!((bodies[0].track.x - t.x).abs() < 0.01);
    }
}

#[test]
fn recovers_multiple_independent_objects_on_different_sides() {
    let rear = test_track(1, 1, -4.4, 0., 0.);
    let side = Track { length: 1., width: 1., ..test_track(1, 20, 1., 3., 0.) };
    let log = scene(&[rear, side], &[([-200, -90], [-200, 90]), ([50, 250], [150, 250])]);
    let bodies = draw(&log, &[]);
    assert_eq!(bodies.len(), 2);
    assert!(bodies.iter().any(|b| near(&b.track, &side)));
    assert!(bodies.iter().any(|b| near(&b.track, &rear)));
    // A nearby current box has priority over an overlapping old estimate.
    let shifted = Track { x: -5.6, ..rear };
    let bodies = draw(&log, &[shifted]);
    assert_eq!(bodies.len(), 2);
    assert_eq!(bodies[0].track.x, shifted.x);
}

fn approach(kind: u8) -> Log {
    scene(&[test_track(1, kind, 6., -0.4, 0.)], &[([440, -140], [460, 60])])
}

#[test]
fn fits_the_observed_edge_and_resolves_overlapping_reports() {
    for kind in [5, 6] {
        let log = approach(kind);
        let car = test_track(8, 1, 5.7, -0.4, 0.);
        let duplicate = test_track(9, kind, 5.6, -0.5, 0.);
        let bodies = draw(&log, &[car, duplicate]);
        assert_eq!(bodies.len(), 1);
        let t = bodies[0].track;
        assert_eq!(t.kind, kind);
        assert!((t.x - 4.92).abs() < 0.05 && (t.y + 0.44).abs() < 0.05, "{t:?}");
        assert!((t.yaw - std::f32::consts::FRAC_PI_2 - 0.1).abs() < 0.02);
        assert_eq!(draw(&log, &[])[0].track.x, t.x);
    }
}

#[test]
fn bridges_only_flags_on_a_still_visible_recent_face() {
    let mut log = approach(6);
    let ring = *log.proximity.value(0);
    log.proximity.push(0.31, ring);
    log.proximity_cm.push(0.31, [-1; 360]);
    assert_eq!(draw(&log, &[]).len(), 1);
    assert!(!Contour::at(&log, 0.31).unwrap().confirmed(20));
    log.proximity.last_mut().unwrap().1.fill(0);
    assert!(draw(&log, &[]).is_empty());
}

#[test]
fn rejects_gaps_narrow_returns_unconfirmed_and_active_vehicles() {
    let mut l = approach(5);
    let mut car = test_track(1, 1, 6., -0.4, 0.);
    car.alert.state = 4;
    assert_eq!(draw(&l, &[car])[0].track.alert.state, 4);
    car.alert.state = 0;
    car.vx = 3.;
    l.motion.push(0.3, Default::default());
    assert_eq!(draw(&l, &[car])[0].source, Source::Reported);
    l.poses[2].gap = true;
    assert!(draw(&l, &[]).is_empty());
    l.poses[2].gap = false;
    l.proximity_cm.last_mut().unwrap().1.fill(-1);
    assert!(draw(&l, &[]).is_empty());
    l.proximity_cm.last_mut().unwrap().1[20] = 85;
    let ring = l.proximity.last_mut().unwrap().1;
    ring[..30].fill(0);
    ring[52..].fill(0);
    assert!(draw(&l, &[]).is_empty());
}

#[test]
fn current_evidence_wins_and_seeks_do_not_borrow_future_sightings() {
    let mut log = approach(6);
    let smaller = Track { length: 3., ..test_track(42, 1, 6., -0.4, 0.) };
    let live = draw(&log, &[smaller]);
    assert_eq!(live.len(), 1);
    assert_eq!((live[0].track.id, live[0].source), (42, Source::Reported));

    let mut bodies = vec![];
    reconstruct(&log, 0.1, &PoseSample::of(&log.poses[1]), &mut bodies);
    assert!(bodies.is_empty());
    log.speed.push(0.31, 15.);
    assert!(draw(&log, &[]).is_empty());
    log.speed.push(1., 0.);
    log.tracks.commit(1., ());
    reconstruct(&log, 1., &PoseSample::of(log.poses.last().unwrap()), &mut bodies);
    assert!(bodies.is_empty());
}

/// A car driving straight at 5 m/s past `reports` (seconds, ground x, y and
/// ID) for ten seconds, with a packet every 100 ms.
fn street(reports: impl Fn(f64) -> Vec<(u16, f32, f32)>) -> Log {
    let mut log = Log::default();
    for i in 0..=100 {
        let (at, travel) = (f64::from(i) * 0.1, i as f32 * 0.5);
        add_pose(&mut log.poses, at, 1, travel, 0., 0.);
        for (id, x, y) in reports(at) {
            // Nothing moves over the ground: rates mirror our own speed.
            log.tracks.stage(Track { vx: -5., vy: 0., ..test_track(id, 1, x - travel, y, 0.) }).unwrap();
        }
        log.tracks.commit(at, ());
        log.speed.push(at, 18.);
    }
    log
}

fn kept(log: &Log, time: f64) -> Vec<[f32; 2]> {
    let now = interpolate(&log.poses, time).unwrap();
    let tracks = log.tracks.items(log.tracks.sample(time).unwrap());
    parked(log, time, &now, tracks).iter().map(|t| [t.x + time as f32 * 5., t.y].map(|v| (v * 10.).round() / 10.)).collect()
}

#[test]
fn a_parked_car_outlasts_a_dropout_but_not_for_ever() {
    let log = street(|t| if t < 2.95 { vec![(3, 30., 5.)] } else { vec![] });
    assert!(kept(&log, 2.9).is_empty(), "still reported");
    for t in [3.1, 4.33, 7.5] { assert_eq!(kept(&log, t), [[30., 5.]], "{t}"); }
    assert!(kept(&log, 8.2).is_empty());
    // A glimpse is no parked car, and a queue ahead moves on.
    assert!(kept(&street(|t| if (2. ..2.85).contains(&t) { vec![(3, 30., 5.)] } else { vec![] }), 3.1).is_empty());
    assert!(kept(&street(|t| if t < 2.95 { vec![(3, 30., 0.4)] } else { vec![] }), 3.1).is_empty());
}

#[test]
fn a_car_seen_elsewhere_or_replaced_is_gone() {
    // Pulls out under its own ID, then drops out as well.
    let left = street(|t| if t < 2. { vec![(3, 30., 5.)] } else if t < 3. { vec![(3, 30. + (t as f32 - 1.6) * 9., 2.5)] } else { vec![] });
    assert!([2.5, 3.5].iter().all(|&t| kept(&left, t).is_empty()));
    let replaced = street(|t| if t < 2. { vec![(3, 30., 5.)] } else { vec![(8, 31.5, 5.2)] });
    assert!(kept(&replaced, 3.).is_empty());
    let mut gap = street(|t| if t < 2. { vec![(3, 30., 5.)] } else { vec![] });
    gap.poses[25].gap = true;
    assert!(kept(&gap, 3.).is_empty());
}
