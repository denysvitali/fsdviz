use super::*;
use crate::analysis::pose::pose_at;
use crate::analysis::route::{add_fix, add_pose};

pub(super) const ORIGIN: (f64, f64) = (0.826_878, 0.149_051); // ≈ 47.377° N, 8.540° E
const THETA: f64 = 0.7;
const OFFSET: (f64, f64) = (5.0, -3.0);

struct Rng(u64);
impl Rng {
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn normal(&mut self) -> f64 {
        (-2.0 * self.uniform().max(1e-12).ln()).sqrt() * (std::f64::consts::TAU * self.uniform()).cos()
    }
}

/// Truth east/north/heading in the geographic tangent plane at ORIGIN.
pub(super) fn truth(t: f64) -> (f64, f64, f64) {
    // 15 m/s on a slowly tightening left curve, integrated finely.
    let (mut e, mut n, mut h) = (0.0_f64, 0.0_f64, 0.3_f64);
    let steps = (t / 0.01).round() as usize;
    for _ in 0..steps {
        e += 15.0 * h.cos() * 0.01;
        n += 15.0 * h.sin() * 0.01;
        h += 0.02 * 0.01;
    }
    (e, n, h)
}

pub(super) fn to_local((e, n): (f64, f64)) -> (f64, f64) {
    let (s, c) = THETA.sin_cos();
    (c * e - s * n + OFFSET.0, s * e + c * n + OFFSET.1)
}

/// 50 Hz local poses (rotated, offset) and 10 Hz noisy GPS with jumps,
/// ahead of the rear axle as in a car.
pub(super) fn drive(seconds: f64, noise: f64) -> (Vec<LocalPose>, Vec<Fix>) {
    let (mut poses, mut route, mut rng) = (vec![], vec![], Rng(0x9e37_79b9_7f4a_7c15));
    let mut path = (0.0_f64, 0.0_f64, 0.3_f64);
    for i in 0..=(seconds * 100.0) as usize {
        let t = i as f64 * 0.01;
        if i > 0 {
            path.0 += 15.0 * path.2.cos() * 0.01;
            path.1 += 15.0 * path.2.sin() * 0.01;
            path.2 += 0.02 * 0.01;
        }
        if i % 2 == 0 {
            let (x, y) = to_local((path.0, path.1));
            add_pose(&mut poses, t, 1, x as f32, y as f32, angle(path.2 + THETA) as f32);
        }
        if i % 10 == 0 {
            let jump = if i % 370 == 0 && i > 0 { 60.0 } else { 0.0 };
            let ahead = AHEAD + LEAD * 15.;
            let (e, n) = (path.0 + ahead * path.2.cos() + noise * rng.normal() + jump, path.1 + ahead * path.2.sin() + noise * rng.normal());
            let (lat, lon) = geographic(ORIGIN, e, n);
            add_fix(&mut route, t, lat, lon, (path.2 + 0.02 * rng.normal()) as f32);
        }
    }
    (poses, route)
}

fn frame(reg: &mut Registration, poses: &[LocalPose], route: &[Fix], t: f64) -> Option<GeoFrame> {
    let pose = pose_at(poses, t);
    reg.at(route, Poses::Local(poses), pose.as_ref(), t)
}

/// Where a geographic truth point should appear in the scene at `t`.
pub(super) fn expected(t: f64, point: (f64, f64)) -> Vec3 {
    let (e, n, h) = truth(t);
    let (de, dn) = (point.0 - e, point.1 - n);
    let (s, c) = h.sin_cos();
    Vec3::new((de * s - dn * c) as f32, 0.0, (-de * c - dn * s) as f32)
}

#[test]
fn learns_odometry_scale_without_resizing_the_map() {
    let mut poses = vec![];
    let mut route = vec![];
    for i in 0..=3000 {
        let t = i as f64 / 50.;
        let (lat, lon) = geographic(ORIGIN, (i / 5) as f64 * 2. + AHEAD + LEAD * 20., 0.);
        add_pose(&mut poses, t, 1, (t * 20.2) as f32, 0., 0.);
        add_fix(&mut route, t, lat, lon, 0.);
    }
    let local = Poses::Local(&poses);
    let k = knot(&route, local, 60.).unwrap();
    assert!((k.scale - 1. / 1.01).abs() < 0.0005);
    let geo = frame(&mut Registration::default(), &poses, &route, 60.).unwrap();
    let at = |x| {
        let (lat, lon) = geographic(ORIGIN, x, 0.);
        geo.to_scene(lat, lon)
    };
    assert!(at(1200.).length() < 0.1);
    assert!((at(1300.).distance(at(1200.)) - 100.).abs() < 0.001);
    route.dedup_by(|a, b| a.lon == b.lon);
    assert_eq!(knot(&route, local, 60.), Some(k));
}

/// Around blocks with stops. The fixes run ahead of the car, whichever
/// way it drives: an offset in the map could not absorb that.
#[test]
fn the_car_stands_behind_its_fixes_live_and_in_a_recording() {
    let (mut poses, mut route, mut cars) = (vec![], vec![], vec![]);
    let (mut e, mut n, mut h) = (0_f64, 0_f64, 0.3_f64);
    for i in 0..=6000 {
        let t = f64::from(i) * 0.02;
        let (speed, turn) = match t % 30. { p if p < 16. => (12., 0.), p if p < 22. => (5., 0.2618), p if p < 26. => (0., 0.), _ => (8., 0.) };
        h += turn * 0.02;
        (e, n) = (e + speed * 0.02 * h.cos(), n + speed * 0.02 * h.sin());
        let (x, y) = to_local((e, n));
        add_pose(&mut poses, t, 1, x as f32, y as f32, angle(h + THETA) as f32);
        if i % 5 == 0 {
            let ahead = AHEAD + LEAD * speed;
            let (lat, lon) = geographic(ORIGIN, e + ahead * h.cos(), n + ahead * h.sin());
            add_fix(&mut route, t, lat, lon, angle(h) as f32);
        }
        cars.push((e, n));
    }
    let solved = drive::Drive::new(&route, &poses);
    for t in [40., 57., 71., 90., 110.] {
        let live = frame(&mut Registration::default(), &poses, &route, t).unwrap();
        let replay = solved.at(&route, &pose_at(&poses, t).unwrap(), t).unwrap();
        for geo in [live, replay] {
            let (x, y) = local_position(ORIGIN, geo.car());
            let car = cars[(t * 50.) as usize];
            assert!((x - car.0).hypot(y - car.1) < 0.2, "t={t}: {:.2} {:.2}", x - car.0, y - car.1);
        }
    }
}

#[test]
fn a_delayed_course_does_not_delay_positions_or_turn_the_map() {
    // Start straight, then turn through the GPS heading wrap. Over a
    // short arc the headings have more leverage than the positions.
    for lag in [0., 0.58] {
        let course = |t: f64| 2.95 + 0.36 * (t - 1.5).max(0.);
        let (mut poses, mut route) = (vec![], vec![]);
        let (mut e, mut n) = (0., 0.);
        for i in 0..=200 {
            let t = f64::from(i) / 50.;
            let (s, c) = course(t).sin_cos();
            if i > 0 {
                e += 0.08 * c;
                n += 0.08 * s;
            }
            let (x, y) = to_local((e, n));
            add_pose(&mut poses, t, 1, x as f32, y as f32, angle(course(t) + THETA) as f32);
            if i >= 50 && i % 5 == 0 {
                let ahead = AHEAD + LEAD * 4.;
                let (lat, lon) = geographic(ORIGIN, e + ahead * c, n + ahead * s);
                add_fix(&mut route, t, lat, lon, angle(course(t - lag)) as f32);
            }
        }
        let p = interpolate(&poses, 4.).unwrap();
        let live = Registration::default().at(&route, Poses::Local(&poses), Some(&p), 4.).unwrap();
        let solved = drive::Drive::new(&route, &poses).at(&route, &p, 4.).unwrap();
        for geo in [live, solved] {
            assert!((geo.map_rotation() - THETA).abs() < 0.001, "{lag}: {geo:?}");
            let (x, y) = local_position(ORIGIN, geo.car());
            assert!((x - e).hypot(y - n) < 0.01, "{lag}: {geo:?}");
        }
    }
}

#[test]
fn a_short_burst_of_biased_headings_cannot_turn_a_slow_street() {
    let mut pairs: Vec<_> = (0..600).map(|i| {
        let t = -f64::from(i) / 10.;
        Pair {
            a: (2.2 * t, 0.), b: (2.2 * t, 0.),
            heading: Some([if t > -2. { -0.22 } else { 0. }; 2]),
            moving: true, weight: (t / TAU).exp(),
        }
    }).collect();
    let now = track(&mut pairs).unwrap();
    assert!(now.theta.abs().to_degrees() < 0.25, "{now:?}");
    assert!(now.t.0.hypot(now.t.1) < 0.15);
}

#[test]
fn sustained_motion_can_outvote_an_old_position_offset() {
    let mut pairs: Vec<_> = (0..600).map(|i| {
        let age = f64::from(i) / 10.;
        let x = -6. * age;
        Pair {
            a: (x - if age > 8. { 20. } else { 0. }, 0.), b: (x, 0.),
            heading: Some([0.; 2]), moving: true, weight: (-age / TAU).exp(),
        }
    }).collect();
    let long = fit(&pairs, None).unwrap();
    assert!(long.t.0 > 10.);
    let now = track(&mut pairs).unwrap();
    assert!(now.t.0.abs() < 5., "{now:?}");
    assert_eq!(now.scale, long.scale);
}

#[test]
fn a_gps_jump_cannot_supply_its_own_motion_or_confirmation() {
    let mut pairs: Vec<_> = (0..21).map(|i| {
        let x = -f64::from(i);
        Pair { a: (x, 0.), b: (x, 0.), heading: Some([0.; 2]), moving: true, weight: 1. }
    }).collect();
    let recent = fit(&pairs, Some(1.)).unwrap();
    let old = Fit { t: (12., 0.), ..recent };
    let vote = |p: &[Pair]| recovery(p, &old, &recent);
    assert!((vote(&pairs) - 2. / 3.).abs() < 1e-6);
    assert_eq!(vote(&[pairs[0], pairs[10], pairs[20]]), 0.);
    pairs[0].a.0 += 25.;
    assert_eq!(vote(&pairs), 0.);
    for p in &mut pairs { p.a.0 = 0.; p.b.0 = 0.; }
    assert_eq!(vote(&pairs), 0.);
}

#[test]
fn recent_motion_tracks_accumulating_heading_error() {
    let mut pairs = vec![];
    // Straight GPS track, local heading drifts by 0.05° per second.
    let rate = 0.05_f64.to_radians();
    let radius = 20. / rate;
    for i in 0..600 {
        let t = -(i as f64) / 10.;
        let (s, c) = (t * rate).sin_cos();
        pairs.push(Pair {
            a: (20. * t, 0.),
            b: (radius * s, radius * (1. - c)),
            heading: Some([t * rate; 2]),
            moving: true,
            weight: (t / TAU).exp(),
        });
    }
    let long = fit(&pairs, None).unwrap();
    let now = track(&mut pairs).unwrap();
    assert!(now.theta.abs() < long.theta.abs() * 0.5);
    assert!(now.t.0.hypot(now.t.1) < 0.5);
}

#[test]
fn registers_noisy_gps_with_jumps_to_the_local_track() {
    let (poses, route) = drive(90.0, 2.0);
    let mut reg = Registration::default();
    for t in [20.0, 45.5, 89.9] {
        let geo = frame(&mut reg, &poses, &route, t).unwrap();
        let (e, n, _) = truth(t);
        // A landmark 150 m ahead-left of the car's true position.
        let mark = (e + 100.0, n + 110.0);
        let (lat, lon) = geographic(ORIGIN, mark.0, mark.1);
        let got = geo.to_scene(lat, lon);
        let want = expected(t, mark);
        assert!(got.distance(want) < 2.0, "t={t}: {got} vs {want}");
        assert!(geo.quality > 0.7, "t={t}: quality {}", geo.quality);
        let (clat, clon) = geo.car();
        let (ce, cn) = local_position(ORIGIN, (clat, clon));
        assert!((ce - e).hypot(cn - n) < 1.5);
        // The ENU matrix agrees with point mapping.
        let m = geo.enu_to_scene((lat, lon));
        let (lat2, lon2) = geographic((lat, lon), 30.0, -40.0);
        let p = m.transform_point3(Vec3::new(30.0, -40.0, 5.0));
        assert!((p - geo.to_scene(lat2, lon2)).distance(Vec3::Y * 5.0) < 0.05);
    }
}

#[test]
fn replay_holds_the_map_at_rest_then_recovers_by_distance() {
    let (poses, route) = drive(30., 0.);
    let first = frame(&mut Registration::default(), &poses, &route, 29.).unwrap();
    let (sin, cos) = (first.map_rotation() + 0.025).sin_cos();
    let mark = geographic(first.car(), 120., 50.);
    let anchor = geographic(first.car(), 15., -10.);
    let (x, y) = first.plane(anchor.0, anchor.1);
    let mut fit = GeoFrame { anchor, sin, cos, tx: x + 1., ty: y - 0.2, quality: 0.6, ..first };
    let mut shown = first;
    for _ in 0..300 {
        shown = fit.follow(shown, 1. / 60., 0., true);
        assert_eq!(shown.to_scene(mark.0, mark.1), first.to_scene(mark.0, mark.1));
        assert_eq!(shown.quality, 0.6);
    }
    // Creep while the fit is unreliable. Even a distant point should
    // stay fixed relative to local odometry until quality recovers.
    let mut creep = GeoFrame { quality: 0., ..fit };
    for i in 1..=100 {
        creep.car.0 = first.car.0 + f64::from(i) * 0.01;
        let held = creep.follow(shown, 1. / 60., 0.6, true);
        assert_eq!(held.car, creep.car);
        assert_eq!(held.plane(mark.0, mark.1), first.plane(mark.0, mark.1));
        assert_eq!(held.map_rotation(), first.map_rotation());
        shown = held;
    }
    fit.car = creep.car;
    for i in 1..=300 {
        let travel: f64 = if i <= 60 { 0.02 } else { 0.12 };
        fit.car.0 += travel;
        let next = fit.follow(shown, 1. / 60., travel * 60., true);
        let budget = travel.min(0.1) * f64::from(fit.quality);
        // Compare at the same point under the current GPS fix. The
        // displayed car position also changes as the map turns.
        let (lat, lon) = fit.car();
        let (x, y) = shown.plane(lat, lon);
        let (u, v) = next.plane(lat, lon);
        assert!((x - u).hypot(y - v) <= budget * 0.09 + 1e-6);
        assert!((shown.map_rotation() - next.map_rotation()).abs() <= budget * 0.002 + 1e-9);
        shown = next;
    }
    assert_eq!(shown, fit);
    assert_eq!(first.follow(GeoFrame { presence: 0., ..fit }, 0.1, 0., true), first);
}

#[test]
fn a_large_gps_recovery_catches_up_once_clear_of_parking_speed() {
    let (poses, route) = drive(30., 0.);
    let first = frame(&mut Registration::default(), &poses, &route, 29.).unwrap();
    let mut fit = GeoFrame { quality: 1., ..first.moved(0., 12.) };
    let mut shown = first;
    for i in 0..140 {
        let speed = if i < 10 { 1. } else { 10. };
        fit.car.0 += speed * 0.1;
        let next = fit.follow(shown, 0.1, speed, true);
        let (lat, lon) = fit.car();
        let (x, y) = shown.plane(lat, lon);
        let (u, v) = next.plane(lat, lon);
        let limit = if i < 10 { 0.009 } else { 0.162 };
        assert!((x - u).hypot(y - v) <= limit + 1e-6);
        shown = next;
    }
    assert_eq!(shown, fit);
}

#[test]
fn a_large_new_correction_is_paced_even_at_road_speed() {
    let (poses, route) = drive(30., 0.);
    let first = frame(&mut Registration::default(), &poses, &route, 29.).unwrap();
    let mut fit = GeoFrame { quality: 1., ..first };
    fit.car.0 += 1.;
    // An ordinary refinement while driving still passes straight through.
    let small = fit.moved(0., 0.1);
    assert_eq!(small.follow(first, 0.1, 10., false), small);
    let large = fit.moved(0., 10.);
    let next = large.follow(first, 0.1, 10., false);
    let (x, y, _) = next.relative(&fit);
    assert!((0.16..=0.162_001).contains(&x.hypot(y)));
    assert_ne!(next, large);
}

#[test]
fn a_correction_turns_about_the_car_then_shifts() {
    let (poses, route) = drive(30.0, 0.5);
    let geo = frame(&mut Registration::default(), &poses, &route, 29.0).unwrap();
    let (e, n, h) = truth(29.0);
    // A point 100 m straight ahead of the car.
    let (lat, lon) = geographic(ORIGIN, e + 100.0 * h.cos(), n + 100.0 * h.sin());
    let p = geo.to_scene(lat, lon);
    let yaw = 0.01;
    let q = geo.corrected(2.0, 0.5, yaw).to_scene(lat, lon);
    // Counterclockwise from above: ahead moves left by yaw × distance.
    assert!((q.x - (p.x - 100.0 * yaw as f32 + 2.0)).abs() < 0.05, "{p} → {q}");
    assert!((q.z - (p.z - 0.5)).abs() < 0.05, "{p} → {q}");
    assert_eq!(geo.corrected(0.0, 0.0, 0.0).to_scene(lat, lon), p);
    // And back: what lies 100 m ahead of the car in the pose plane.
    let geo = geo.corrected(2.0, 0.5, yaw);
    let ahead = geo.ground(geo.car.0 + 100.0 * geo.heading.1, geo.car.1 + 100.0 * geo.heading.0);
    assert!(geo.to_scene(ahead.0, ahead.1).distance(Vec3::new(0.0, 0.0, -100.0)) < 1e-3);
}

#[test]
fn transform_is_continuous_and_seek_independent() {
    let (poses, route) = drive(60.0, 2.0);
    let mark = geographic(ORIGIN, 400.0, 300.0);
    let mut playing = Registration::default();
    let mut last: Option<(f64, f64)> = None;
    for i in 2000..4000 {
        let t = i as f64 * 0.01;
        let geo = frame(&mut playing, &poses, &route, t).unwrap();
        // The landmark in the pose plane moves only with the fit.
        let p = geo.plane(mark.0, mark.1);
        if let Some(q) = last {
            assert!((p.0 - q.0).hypot(p.1 - q.1) < 0.05, "t={t} jumped");
        }
        last = Some(p);
        if i % 397 == 0 {
            let mut fresh = Registration::default();
            assert_eq!(frame(&mut fresh, &poses, &route, t), Some(geo));
        }
    }
}

#[test]
fn a_rolling_window_matches_the_full_recording() {
    let (poses, route) = drive(40.0, 1.0);
    let t = 33.37;
    // The display pose comes from the caller: the same for both.
    let pose = pose_at(&poses, t);
    let at = |reg: &mut Registration, p: &[LocalPose], r: &[Fix]| reg.at(r, Poses::Local(p), pose.as_ref(), t);
    let a = at(&mut Registration::default(), &poses, &route).unwrap();
    let (p, r) = (&poses[..poses.partition_point(|p| p.time <= t)], &route[..route.partition_point(|f| f.time <= t)]);
    assert_eq!(at(&mut Registration::default(), p, r), Some(a));
    // Growing data invalidates a knot computed from a shorter window.
    let mut growing = Registration::default();
    let early = &route[..route.partition_point(|f| f.time <= 32.5)];
    let _ = at(&mut growing, p, early);
    assert_eq!(at(&mut growing, p, r), Some(a));
}

#[test]
fn gps_only_drives_map_fixes_onto_their_own_poses() {
    let (_, route) = drive(30.0, 0.0);
    let mut reg = Registration::default();
    let t = 25.05;
    let pose = pose_at(&route, t);
    let geo = reg.at(&route, Poses::Gps(&route), pose.as_ref(), t).unwrap();
    let f = &route[200];
    let rel = crate::analysis::pose::relative(Some(f), pose.as_ref());
    let got = geo.to_scene(f.lat, f.lon);
    assert!((got.x as f64 - rel.dx).abs() < 0.01 && (got.z as f64 - rel.dz).abs() < 0.01);
    assert!(geo.quality > 0.9);
}

#[test]
fn never_fits_across_a_pose_gap_and_fades_without_gps() {
    let (mut poses, route) = drive(60.0, 1.0);
    // The chained plane jumps 40 m at t = 30 (a frame reset).
    let at = poses.partition_point(|p| p.time < 30.0);
    for p in &mut poses[at..] {
        p.east += 40.0;
    }
    poses[at].gap = true;
    // Neither the speed nor a delayed heading may look behind the reset.
    assert_eq!(knot(&route, Poses::Local(&poses), 31.), knot(&route, Poses::Local(&poses[at..]), 31.));
    let mut reg = Registration::default();
    let t = 40.0;
    let geo = frame(&mut reg, &poses, &route, t).unwrap();
    let mark = (truth(t).0 + 50.0, truth(t).1);
    let (lat, lon) = geographic(ORIGIN, mark.0, mark.1);
    assert!(geo.to_scene(lat, lon).distance(expected(t, mark)) < 2.0);
    // Right after the gap: too little evidence, faded out.
    assert!(frame(&mut reg, &poses, &route, 30.3).is_none_or(|g| g.quality < 0.2));
    // GPS lost after 45 s: odometry holds, then fades.
    let cut = &route[..route.partition_point(|f| f.time <= 45.0)];
    assert!(frame(&mut reg, &poses, cut, 50.0).unwrap().quality > 0.7);
    assert!(frame(&mut reg, &poses, cut, 59.0).unwrap().quality < frame(&mut reg, &poses, cut, 50.0).unwrap().quality);
    assert_eq!(frame(&mut reg, &poses, &[], 50.0), None);
}

#[test]
fn a_car_that_never_moved_has_no_orientation() {
    let mut route = vec![];
    let mut poses = vec![];
    for i in 0..200 {
        let t = i as f64 * 0.1;
        add_pose(&mut poses, t, 1, 0.0, 0.0, 0.0);
        add_fix(&mut route, t, ORIGIN.0, ORIGIN.1, f32::NAN);
    }
    let mut reg = Registration::default();
    assert_eq!(frame(&mut reg, &poses, &route, 15.0), None);
    // Its own heading is enough for a map, not for a photo.
    for f in &mut route {
        f.heading = 0.6;
    }
    let geo = frame(&mut Registration::default(), &poses, &route, 15.0).unwrap();
    assert!(geo.presence > 0.9 && geo.quality < 0.1, "{geo:?}");
    let (lat, lon) = geographic(ORIGIN, 100. * 0.6_f64.cos(), 100. * 0.6_f64.sin());
    assert!(geo.to_scene(lat, lon).distance(Vec3::new(0., 0., -100.)) < 1.);
}
