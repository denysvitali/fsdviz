use super::super::tests::{drive, expected, truth, ORIGIN};
use super::*;
use crate::analysis::pose::pose_at;
use glam::Vec2;

fn frame(d: &Drive, poses: &[LocalPose], route: &[Fix], t: f64) -> GeoFrame {
    d.at(route, &pose_at(poses, t).unwrap(), t).unwrap()
}

/// Metres between where `t` places a landmark near the car and the truth.
fn miss(d: &Drive, poses: &[LocalPose], route: &[Fix], t: f64) -> f32 {
    let mark = (truth(t).0 + 60., truth(t).1 + 40.);
    let (lat, lon) = geographic(ORIGIN, mark.0, mark.1);
    frame(d, poses, route, t).to_scene(lat, lon).distance(expected(t, mark))
}

/// The driven road's centreline, `right` metres beside the truth, as
/// lines around the tile's centre.
fn road(right: f64, times: std::ops::Range<i32>) -> Vec<Line> {
    let at = |i: i32| {
        let (e, n, h) = truth(f64::from(i));
        let (lat, lon) = geographic(ORIGIN, e + right * h.sin(), n - right * h.cos());
        let p = local_position(tile().center(), (lat, lon));
        Vec2::new(p.0 as f32, p.1 as f32)
    };
    times.map(|i| Line { ends: [at(i), at(i + 1)], oneway: false, raised: false, residential: false }).collect()
}

/// A drive whose tile sits at its origin.
fn tile() -> TileId {
    TileId::containing(ORIGIN.0, ORIGIN.1, 14)
}

#[test]
fn a_recording_is_registered_from_its_first_frame_and_across_a_gap() {
    let (mut poses, route) = drive(80., 1.);
    // The chained plane jumps at t = 50 (a frame reset).
    let at = poses.partition_point(|p| p.time < 50.);
    poses[at..].iter_mut().for_each(|p| p.east += 40.);
    poses[at].gap = true;
    let d = Drive::new(&route, &poses);
    for t in [0., 0.4, 12., 49.9, 50.1, 79.9] {
        assert!(miss(&d, &poses, &route, t) < 2., "t={t}: {}", miss(&d, &poses, &route, t));
        assert!(frame(&d, &poses, &route, t).quality > 0.7);
    }
}

#[test]
fn the_map_holds_still_between_noisy_fixes() {
    let (poses, route) = drive(60., 2.);
    let d = Drive::new(&route, &poses);
    let mark = geographic(ORIGIN, 400., 300.);
    let mut last: Option<(f64, f64)> = None;
    let mut speed = 0f64;
    for i in 0..6000 {
        let p = frame(&d, &poses, &route, f64::from(i) * 0.01).plane(mark.0, mark.1);
        if let Some(q) = last.replace(p) {
            let step = (p.0 - q.0).hypot(p.1 - q.1);
            assert!(step < 0.01, "i={i} jumped {step}");
            speed = speed.max(step / 0.01);
        }
    }
    assert!(speed < 0.6, "{speed} m/s");
}

#[test]
fn learns_the_odometer_scale() {
    let (mut poses, route) = drive(80., 1.);
    for p in &mut poses {
        (p.east, p.north, p.meters) = (p.east * 1.01, p.north * 1.01, p.meters * 1.01);
    }
    let d = Drive::new(&route, &poses);
    assert!((d.segments[0].scale - 1. / 1.01).abs() < 0.002, "{}", d.segments[0].scale);
    assert!([1., 40., 79.].iter().all(|&t| miss(&d, &poses, &route, t) < 2.));
}

/// GPS 3 m off all along: only the road can tell.
#[test]
fn a_mapped_road_corrects_a_lasting_gps_error_ahead_and_behind() {
    let (poses, mut route) = drive(60., 0.5);
    for f in &mut route {
        (f.lat, f.lon) = geographic((f.lat, f.lon), 3. * truth(f.time).2.sin(), -3. * truth(f.time).2.cos());
    }
    let mut d = Drive::new(&route, &poses);
    assert!(miss(&d, &poses, &route, 30.) > 2.);
    let centre = [[-1.9, -1.7], [-0.1, 0.1]];
    // The tile covers part of the drive.
    let lines = road(-1.8, 15..45);
    d.survey(tile(), &lines, |_| Some(centre), |_| None);
    assert!(d.solve() && !d.solve());
    for t in [20., 30., 37.] {
        assert!(miss(&d, &poses, &route, t) < 0.7, "t={t}: {}", miss(&d, &poses, &route, t));
    }
    assert!(d.held(&pose_at(&poses, 30.).unwrap(), 30.) && !d.held(&pose_at(&poses, 5.).unwrap(), 5.));
    // Without lanes, or between two roads alike, GPS decides.
    for (lines, lanes) in [(lines.clone(), None), ([road(2.7, 15..45), road(-0.3, 15..45)].concat(), Some(centre))] {
        let mut d = Drive::new(&route, &poses);
        d.survey(tile(), &lines, |_| lanes, |_| None);
        d.solve();
        assert!(!d.held(&pose_at(&poses, 30.).unwrap(), 30.));
    }
}

/// GPS 3 m off, where a street beside our viaduct fits better.
#[test]
fn the_cars_own_map_puts_it_on_the_viaduct() {
    use crate::log::LatLon;
    let beside = |from: (f64, f64), t: f64, right: f64| geographic(from, right * truth(t).2.sin(), -right * truth(t).2.cos());
    let (poses, mut route) = drive(60., 0.5);
    for f in &mut route {
        (f.lat, f.lon) = beside((f.lat, f.lon), f.time, 3.);
    }
    let mut lines = road(-1.8, 15..45);
    lines.iter_mut().for_each(|l| l.raised = true);
    lines.extend(road(1.7, 15..45));
    // The other map draws it 2 m further left.
    let line: Vec<_> = (15..=45).map(f64::from).map(|t| beside(geographic(ORIGIN, truth(t).0, truth(t).1), t, -3.8)).map(|(lat, lon)| LatLon { lat, lon }).collect();
    let solve = |raised: Option<Option<bool>>| {
        let mut d = Drive::new(&route, &poses);
        d.survey(tile(), &lines, |_| Some([[-1.9, -1.7], [-0.1, 0.1]]), |_| raised.map(|raised| MapRoad { line: line.as_slice().into(), raised }));
        d.solve();
        [20., 30., 37.].map(|t| miss(&d, &poses, &route, t))
    };
    assert!(solve(None).iter().all(|&m| m > 3.), "{:?}", solve(None));
    let bridge = solve(Some(Some(true)));
    assert!(bridge.iter().all(|&m| m < 0.7), "{bridge:?}");
    // Traced only, it could be either.
    assert_eq!(solve(Some(None)), solve(None));
}

#[test]
fn the_order_of_the_tiles_makes_no_difference() {
    let (poses, mut route) = drive(60., 0.5);
    for f in &mut route {
        (f.lat, f.lon) = geographic((f.lat, f.lon), 3. * truth(f.time).2.sin(), -3. * truth(f.time).2.cos());
    }
    // Next door a parallel street lies where GPS puts the car.
    let next = TileId { x: tile().x + 1, ..tile() };
    let by = local_position(next.center(), tile().center());
    let by = Vec2::new(by.0 as f32, by.1 as f32);
    let rival = road(3.5, 10..50).into_iter().map(|l| Line { ends: l.ends.map(|p| p + by), ..l }).collect::<Vec<_>>();
    let tiles = [(tile(), road(-1.8, 15..45)), (next, rival)];
    let solved = |order: [usize; 2]| {
        let mut d = Drive::new(&route, &poses);
        for k in order {
            d.survey(tiles[k].0, &tiles[k].1, |_| Some([[-1.9, -1.7], [-0.1, 0.1]]), |_| None);
            d.solve();
        }
        [5., 20., 30., 40., 55.].map(|t| frame(&d, &poses, &route, t).car())
    };
    for (a, b) in solved([0, 1]).into_iter().zip(solved([1, 0])) {
        let (e, n) = local_position(a, b);
        assert!(e.hypot(n) < 1e-6, "{e} {n}");
    }
}

#[test]
fn a_misdrawn_stretch_does_not_bend_the_drive() {
    let (poses, route) = drive(80., 0.5);
    let mut d = Drive::new(&route, &poses);
    let lines = [road(0., 0..30), road(6., 32..38), road(0., 40..80)].concat();
    d.survey(tile(), &lines, |_| Some([[-0.1, 0.1]; 2]), |_| None);
    d.solve();
    assert!(miss(&d, &poses, &route, 35.) < 0.8, "{}", miss(&d, &poses, &route, 35.));
}

/// Two sharp bends in town: the tyres slip, the gyro reads 2% too much
/// and GPS is 5 m off in between. The road is right all along.
#[test]
fn a_road_that_disagrees_for_long_wins() {
    let (mut poses, mut route, mut lines, mut path) = (vec![], vec![], vec![], vec![]);
    let (mut real, mut odometry) = (DVec3::ZERO, DVec3::ZERO);
    for i in 0..=6000 {
        let t = f64::from(i) * 0.01;
        let turn = if (20. ..24.).contains(&t) { 0.4 } else if (36. ..40.).contains(&t) { -0.4 } else { 0. };
        let slip = DVec2::new(0.1, -0.012 * turn);
        real += turned(slip, real.z).extend(turn * 0.01);
        odometry += turned(DVec2::new(0.1, 0.), odometry.z).extend(turn * 0.01 * 1.02);
        crate::analysis::route::add_pose(&mut poses, t, 1, odometry.x as f32, odometry.y as f32, angle(odometry.z) as f32);
        if i % 10 == 0 {
            let off = turned(DVec2::new(0., 5. * smoothstep(t, 20., 24.) * (1. - smoothstep(t, 36., 40.))), real.z);
            let (lat, lon) = geographic(ORIGIN, real.x + off.x, real.y + off.y);
            crate::analysis::route::add_fix(&mut route, t, lat, lon, real.z as f32);
        }
        if i % 100 == 0 {
            let (lat, lon) = geographic(ORIGIN, real.x, real.y);
            let p = local_position(tile().center(), (lat, lon));
            lines.push(Vec2::new(p.0 as f32, p.1 as f32));
            path.push(real);
        }
    }
    let lines: Vec<_> = lines.windows(2).map(|w| Line { ends: [w[0], w[1]], oneway: false, raised: false, residential: false }).collect();
    let mut d = Drive::new(&route, &poses);
    d.survey(tile(), &lines, |_| Some([[-0.1, 0.1]; 2]), |_| None);
    d.solve();
    for (t, real) in path.iter().enumerate().skip(5).take(51) {
        let car = DVec2::from(local_position(ORIGIN, frame(&d, &poses, &route, t as f64).car()));
        // Nothing tells how far along the road we are.
        let aside = turned(car - real.truncate(), -real.z).y;
        assert!(aside.abs() < 1.4, "t={t}: {aside}");
    }
}

#[test]
fn a_car_that_never_moved_uses_its_heading() {
    let (mut poses, mut route) = (vec![], vec![]);
    for i in 0..200 {
        let t = f64::from(i) * 0.1;
        crate::analysis::route::add_pose(&mut poses, t, 1, 0., 0., 0.);
        crate::analysis::route::add_fix(&mut route, t, ORIGIN.0, ORIGIN.1, 0.6);
    }
    let d = Drive::new(&route, &poses);
    let geo = frame(&d, &poses, &route, 15.);
    assert!(geo.presence > 0.9 && geo.quality < 0.1, "{geo:?}");
    let (lat, lon) = geographic(ORIGIN, 100. * 0.6_f64.cos(), 100. * 0.6_f64.sin());
    assert!(geo.to_scene(lat, lon).distance(glam::Vec3::new(0., 0., -100.)) < 1.);
    assert!(Drive::new(&[], &poses).at(&[], &pose_at(&poses, 5.).unwrap(), 5.).is_none());
}
