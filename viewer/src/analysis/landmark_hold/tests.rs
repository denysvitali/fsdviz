use super::*;
use crate::analysis::pose::test_pose;

fn cone(x: f32, y: f32) -> Landmark {
    Landmark { dimensions: [0.; 3], x, y, height: 0.0, yaw: 0.0, value: 0, id: 0, kind: 34 }
}

/// The car drives north at 10 m/s past a cone 30 m ahead of the
/// start, reported every 20 ms while more than 25 m ahead.
fn drive(gap_at: Option<f64>) -> (Lists<Landmark>, Vec<PoseSample>) {
    let mut stream = Lists::default();
    let mut route = vec![];
    for k in 0..450 {
        let t = k as f64 * 0.02;
        let travelled = 10.0 * t;
        route.push(test_pose(t, 0.0, travelled, std::f64::consts::FRAC_PI_2, gap_at.is_some_and(|g| (t - g).abs() < 0.01)));
        let ahead = 30.0 - travelled as f32;
        if ahead > 25.0 {
            stream.stage(cone(ahead, 1.0)).unwrap();
            stream.stage(Landmark { kind: 5, ..cone(ahead, 1.0) }).unwrap();
        }
        stream.commit(t, ());
    }
    (stream, route)
}

fn held(stream: &Lists<Landmark>, route: &[PoseSample], t: f64, now: Option<&PoseSample>, keep: fn(u8) -> bool) -> Vec<Landmark> {
    Held::new(keep).along(stream, route, t, now).into_iter().map(|s| s.0).collect()
}

fn at(stream: &Lists<Landmark>, route: &[PoseSample], t: f64) -> Vec<Landmark> {
    held(stream, route, t, pose_at(route, t).as_ref(), |k| k == 34)
}

#[test]
fn playing_shows_what_a_seek_does() {
    for gap in [None, Some(4.)] {
        let (stream, route) = drive(gap);
        let (mut playing, fresh) = (Held::new(|k| k == 34), || Held::new(|k| k == 34));
        for k in 0..540 {
            let t = f64::from(k) / 60.;
            let now = pose_at(&route, t);
            assert_eq!(playing.along(&stream, &route, t, now.as_ref()), fresh().along(&stream, &route, t, now.as_ref()), "{t}");
        }
    }
}

#[test]
fn keeps_a_cone_on_the_ground_after_its_last_report() {
    let (stream, route) = drive(None);
    // 2 s in: the cone stopped being reported at 0.5 s; it is now
    // 10 m ahead, not where it was last listed.
    let got = at(&stream, &route, 2.0);
    assert_eq!(got.len(), 1, "{got:?}");
    assert!((got[0].x - 10.0).abs() < 0.3 && (got[0].y - 1.0).abs() < 0.1, "{got:?}");
    // Passed and more than 30 m behind: gone.
    assert!(at(&stream, &route, 7.0).is_empty());
}

#[test]
fn a_new_cone_fades_in_and_one_far_behind_out() {
    let mut stream = Lists::default();
    let mut route = vec![];
    // Two cones, the second one first reported after 2 s.
    for k in 0..450 {
        let (t, travelled) = (f64::from(k) * 0.02, 0.2 * k as f32);
        route.push(test_pose(t, 0.0, f64::from(travelled), std::f64::consts::FRAC_PI_2, false));
        for (from, at) in [(0., 30.), (2., 45.)] {
            if t >= from && at - travelled > 5. { stream.stage(cone(at - travelled, 1.)).unwrap(); }
        }
        stream.commit(t, ());
    }
    // From the nearest on.
    let shown = |t: f64| {
        let mut all = Held::new(|k| k == 34).along(&stream, &route, t, pose_at(&route, t).as_ref());
        all.sort_by(|a, b| a.0.x.total_cmp(&b.0.x));
        all.iter().map(|s| (100. * s.1).round()).collect::<Vec<_>>()
    };
    assert_eq!(shown(0.), [100.]);
    assert_eq!(shown(1.9), [100.]);
    let rise: Vec<_> = (0..36).map(|i| shown(2.02 + f64::from(i) * 0.02)[1]).collect();
    assert!(rise[0] < 2. && rise.is_sorted() && rise[35] == 100. && rise.windows(2).all(|w| w[1] - w[0] < 8.), "{rise:?}");
    assert_eq!(shown(5.3), [100.; 2]);
    // 27 m behind: half gone.
    assert_eq!(shown(5.7), [50., 100.]);
}

#[test]
fn never_holds_across_a_pose_gap_or_a_heading_change_wrongly() {
    let (stream, route) = drive(Some(1.0));
    assert!(at(&stream, &route, 2.0).is_empty());
    // A quarter turn maps forward onto the left.
    let r = relative(Some(&test_pose(0.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2, false)), Some(&test_pose(0.0, 0.0, 0.0, 0.0, false)));
    let p = project(&cone(10.0, 0.0), &r, r.s.atan2(r.c));
    assert!(p.x.abs() < 1e-4 && (p.y.abs() - 10.0).abs() < 1e-4 && (p.yaw.abs() - std::f32::consts::FRAC_PI_2).abs() < 1e-4, "{p:?}");
}

#[test]
fn far_reports_confirm_instead_of_spawning_ghosts() {
    // Parked car; a sign 50 m ahead earlier reported 4 m too far, and a
    // second sign 3 m beside it.
    let mut stream = Lists::default();
    let route: Vec<PoseSample> = (0..100).map(|k| test_pose(k as f64 * 0.02, 0.0, 0.0, 0.0, false)).collect();
    for k in 0..100 {
        let near = k >= 50;
        let x = if near { 50.0 } else { 54.0 };
        stream.stage(Landmark { kind: 1, ..cone(x, 0.0) }).unwrap();
        if near {
            stream.stage(Landmark { kind: 1, ..cone(50.0, 3.0) }).unwrap();
        }
        if k < 99 {
            stream.commit(k as f64 * 0.02, ());
        }
    }
    stream.commit(1.98, ());
    let now = pose_at(&route, 1.98);
    let mut got: Vec<_> = held(&stream, &route, 1.98, now.as_ref(), |k| k == 1).iter().map(|l| (l.x, l.y)).collect();
    got.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert_eq!(got, [(50.0, 0.0), (50.0, 3.0)]);
}

#[test]
fn keeps_every_cone_of_a_row_whose_near_end_drops_out_first() {
    // Driving north at 10 m/s along cones every 1.5 m, 30–45 m ahead
    // of the start; each is reported only while more than 25 m ahead.
    let mut stream = Lists::default();
    let mut route = vec![];
    for k in 0..100 {
        let t = k as f64 * 0.02;
        route.push(test_pose(t, 0.0, 10.0 * t, std::f64::consts::FRAC_PI_2, false));
        for c in 0..10 {
            let ahead = 30.0 + 1.5 * c as f32 - 10.0 * t as f32;
            if ahead > 25.0 {
                stream.stage(cone(ahead, 2.0)).unwrap();
            }
        }
        stream.commit(t, ());
    }
    let now = pose_at(&route, 1.98);
    assert_eq!(held(&stream, &route, 1.98, now.as_ref(), |k| k == 34).len(), 10);
}

#[test]
fn pairs_as_if_every_distance_were_sorted() {
    let mut seed = 1u32;
    let mut random = |n: u32| {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (seed >> 16) % n
    };
    let mut claims = vec![];
    for _ in 0..500 {
        // On a coarse grid, where many are equally far apart.
        let mut some = |n: u32| -> Vec<Landmark> {
            (0..random(n)).map(|_| {
                let (x, y) = (random(24) as f32, random(8) as f32);
                Landmark { kind: [34, 45, 41, 36, 49, 66][random(6) as usize], id: random(9) as u16, yaw: random(3) as f32, ..cone(x, y) }
            }).collect()
        };
        let (objects, listed) = (some(30), some(20));
        let reports: Vec<Report> = listed.iter().map(|item| Report { item, x: item.x, y: item.y, reach: 9. }).collect();
        let mut found = Found::default();
        for item in objects { found.push(Seen::new(item, (item, PoseSample { time: 1., ..Default::default() }), false)); }
        for (b, p) in reports.iter().enumerate().filter(|&(b, _)| b % 3 == 0 && b < found.seen.len()).collect::<Vec<_>>() {
            found.follow(b, p, 0.);
        }
        let mut pairs = vec![];
        for (a, p) in reports.iter().enumerate() {
            pairs.extend(found.seen.iter().enumerate().filter_map(|(b, s)| Some((s.apart(p)?, a, b))));
        }
        pairs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mut nearest = vec![NONE; found.seen.len()];
        for (_, a, b) in pairs {
            if nearest[b] == NONE && !nearest.contains(&a) { nearest[b] = a; }
        }
        // Good and bad guesses alike.
        let last: Vec<usize> = (0..found.seen.len()).rev().collect();
        for last in [&[][..], &last] {
            found.pair(&reports, last, &mut claims);
            assert_eq!(claims.iter().map(|c| c.1).collect::<Vec<_>>(), nearest);
        }
    }
}

#[test]
fn empty_updates_do_not_resample_the_last_sightings() {
    let mut stream = Lists::default();
    let mut route = vec![];
    for k in 0..80 {
        let t = f64::from(k) * 0.02;
        route.push(test_pose(t, 0., 0., 0., false));
        // Three reports at the same phase of different 100 ms
        // intervals, then only an unrelated pole.
        if matches!(k, 2 | 7 | 12) {
            stream.stage(cone(15., 1.)).unwrap();
        }
        stream.stage(Landmark { kind: 45, ..cone(18., 5.) }).unwrap();
        stream.commit(t, ());
    }
    for p in &route[15..] {
        let items = held(&stream, &route, p.time, Some(p), |k| matches!(k, 34 | 45));
        assert_eq!(items.iter().filter(|item| item.kind == 34).count(), 1, "at {:.2}", p.time);
    }
}

#[test]
fn corrected_marker_class_wins_without_erasing_a_neighbour() {
    let mut stream = Lists::default();
    let mut route = vec![];
    let post = |x| Landmark { kind: 45, ..cone(x, 1.) };
    for (t, marker) in [(0., cone(8., 1.)), (0.2, cone(8., 1.)), (0.4, cone(10., 1.)), (0.6, post(12.))] {
        route.push(test_pose(t, 0., 0., 0., false));
        stream.stage(marker).unwrap();
        stream.commit(t, ());
    }
    let markers = |stream: &Lists<Landmark>, t| {
        held(stream, &route, t, pose_at(&route, t).as_ref(), |k| matches!(k, 34 | 45))
    };
    // The estimate moved gradually while changing from cone to post.
    assert_eq!(markers(&stream, 0.6), [post(12.)]);
    // Two markers reported together remain distinct, even close by.
    stream.stage(post(12.)).unwrap();
    stream.stage(cone(12.6, 1.)).unwrap();
    stream.commit(0.7, ());
    assert_eq!(markers(&stream, 0.7), [post(12.), cone(12.6, 1.)]);
}

/// A cone is a post until we are 15 m away, and one flash of a bin.
/// Then its ID goes to a post.
#[test]
fn an_upright_object_keeps_one_class_under_its_id() {
    let mut stream = Lists::default();
    let mut route = vec![];
    for k in 0..=800 {
        let t = f64::from(k) * 0.02;
        let came = 10. * t as f32;
        route.push(test_pose(t, 0., f64::from(came), std::f64::consts::FRAC_PI_2, false));
        for (kind, ahead) in [(if k == 210 { 41 } else if came < 35. { 45 } else { 34 }, 50. - came), (45, 200. - came)] {
            if ahead > -20. && (kind != 45 || ahead < 60.) { stream.stage(Landmark { kind, id: 7, ..cone(ahead, 1.) }).unwrap(); }
        }
        stream.commit(t, ());
    }
    let kinds = |stream: &Lists<Landmark>, t: f64| -> Vec<u8> {
        held(stream, &route, t, pose_at(&route, t).as_ref(), |k| UPRIGHT.contains(&k)).iter().map(|l| l.kind).collect()
    };
    for t in [0.5, 2., 3.4, 3.6, 4.2, 6.] { assert_eq!(kinds(&stream, t), [34], "at {t}"); }
    assert_eq!(kinds(&stream, 15.), [45]);
    // Live knows only the past, and turns once.
    let mut live = Lists::default();
    let mut shown = vec![];
    for i in 0..350 {
        for &it in stream.items(i) { live.stage(it).unwrap(); }
        live.commit(stream.time(i), ());
        shown.extend(kinds(&live, stream.time(i)));
    }
    shown.dedup();
    assert_eq!(shown, [45, 34]);
}

#[test]
fn straddling_a_sample_boundary_does_not_confirm_a_single_flash() {
    let mut stream = Lists::default();
    let mut route = vec![];
    for t in [0.09, 0.11, 0.13] {
        route.push(test_pose(t, 0., 0., 0., false));
        if t < 0.13 {
            stream.stage(cone(15., 1.)).unwrap();
        }
        stream.commit(t, ());
    }
    assert_eq!(at(&stream, &route, 0.11).len(), 1);
    assert!(at(&stream, &route, 0.13).is_empty());
}

/// A STOP or arrow in our lane, `x` metres ahead.
fn paint(kind: u8, x: f32, y: f32) -> Landmark {
    Landmark { kind, ..cone(x, y) }
}

/// Creeping up at 2 m/s until `end`. `reports` gets the time and how far
/// we came. Returns what lies on the road at the end, from the start.
fn creep(end: f64, reports: impl Fn(f32, f32) -> Vec<Landmark>) -> Vec<(u8, f32)> {
    let mut stream = Lists::default();
    let mut route = vec![];
    for k in 0..=(end * 50.) as i32 {
        let (t, came) = (k as f32 * 0.02, k as f32 * 0.04);
        route.push(test_pose(f64::from(t), 0., f64::from(came), std::f64::consts::FRAC_PI_2, false));
        for item in reports(t, came) { stream.stage(item).unwrap(); }
        stream.commit(f64::from(t), ());
    }
    let now = pose_at(&route, end);
    held(&stream, &route, end, now.as_ref(), is_marking).iter().map(|l| (l.kind, (f64::from(l.x) + 2. * end).round() as f32)).collect()
}

#[test]
fn paint_whose_place_is_corrected_while_we_creep_up_stays_one_symbol() {
    // One STOP slides from 10 to 22 m, and for a while both its old and
    // its new place are listed. The next lane has its own.
    let place = |t: f32| 10. + 4. * t.floor();
    let stops = |end| creep(end, |t, came| {
        let mut all = vec![paint(66, place(t) - came, 0.), paint(66, 20. - came, -3.3)];
        if t % 1. < 0.3 && t > 1. { all.insert(0, paint(66, place(t) - 4. - came, 0.)); }
        all
    });
    for end in [3.2, 3.9] { assert_eq!(stops(end), [(66, 22.), (66, 20.)], "{end}"); }
    // An arrow only tells where it points once it is near, and may be
    // out of sight right after.
    for gone in [9., 2.1] {
        let arrow = creep(3.9, |t, came| if t < gone { vec![paint(if t < 2. { 47 } else { 48 }, place(t) - came, 0.)] } else { vec![] });
        assert_eq!(arrow, [(48, if gone < 3. { 18. } else { 22. })]);
    }
}

#[test]
fn arrows_in_a_row_stay_apart() {
    // Listed up to 15 m ahead and 5 m behind, 14 m apart in one lane.
    let seen = |came: f32| [4., 18., 32.].map(|x| x - came).into_iter().filter(|x| (-5. ..15.).contains(x));
    let mut row = creep(3.9, |_, came| seen(came).map(|x| paint(49, x, 0.)).collect());
    row.sort_by(|a, b| a.1.total_cmp(&b.1));
    assert_eq!(row, [(49, 4.), (49, 18.)]);
}

#[test]
fn without_poses_only_the_latest_packet_counts() {
    let (stream, _) = drive(None);
    let route: Vec<PoseSample> = vec![];
    assert_eq!(held(&stream, &route, 0.1, None, |k| k == 34).len(), 1);
    assert!(held(&stream, &route, 2.0, None, |k| k == 34).is_empty());
}
