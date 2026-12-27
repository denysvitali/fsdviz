use super::course::Course;
use super::*;
use crate::analysis::signs::BICYCLE;
use crate::analysis::terrain::tests::recording;
use crate::log::{BevPoint, PointGroup};

/// 200 m at 13 m/s between two lines whose trace wanders by a few
/// centimetres and stops short in every other scan.
pub(super) fn drive() -> Log {
    drive_past(|_| 180)
}

/// The same with the left line where each scan puts it, in centimetres.
fn drive_past(left: impl Fn(i32) -> i16) -> Log {
    drive_for(78, left)
}

fn drive_for(scans: i32, left: impl Fn(i32) -> i16) -> Log {
    let mut log = recording(&(0..scans).map(|i| f64::from(i) * 2.6).collect::<Vec<_>>());
    for i in 0..scans {
        // Now and then the right one reads as short dashes.
        for (y, kind) in [(left(i), 12), (-180, if i % 5 == 0 { 11 } else { 12 })] {
            let start = log.points.points.len() as u32;
            let n = if i % 2 == 0 { 150 } else { 60 };
            for k in 0..n {
                log.points.points.push(BevPoint { x: k * 33 - 1000, y: y + (i % 3 - 1) as i16 * 4, direction: 0, score: 0 });
            }
            log.points.packets.stage(PointGroup { kind, color: 1, start, len: n as u32 }).unwrap();
        }
        log.points.packets.commit(f64::from(i) * 0.2 + 0.16, ());
    }
    log
}

/// All of the road around `pose`, made at once.
pub(super) fn whole(log: &Log, pose: &PoseSample) -> Course {
    let (mut laid, mut course) = (Laid::default(), Course::default());
    while laid.advance(log, pose, PaintRules::default()) == Some(true) {}
    while course.follow(&laid, pose).unwrap() {}
    course
}

pub(super) fn at(log: &Log, time: f64) -> PoseSample {
    all_poses!(log, route => crate::analysis::pose::pose_at(route, time)).unwrap()
}

#[test]
fn the_road_by_the_car_moves_with_the_map_only_as_street_details_come() {
    use crate::render::layers::street_map::raster::Segment;
    let log = drive();
    let pose = at(&log, 5.);
    let now = (pose.meters / BAND).floor() as i64;
    let (mut laid, mut version) = (Laid::default(), 0);
    // Metres to the kerb beside the car and far ahead.
    let mut wide = |half: f32, coarse: usize, guess: bool| {
        version += 1;
        let road = Segment { a: [0., 60.].into(), b: [0., -60.].into(), half, ends: [true; 2], structure: false, class: crate::scenery::details::Class::Residential };
        let map = Map { version, streets: &|_| Some(streets::Mapped { roads: vec![road], coarse, ..Default::default() }), guess, ..Map::NONE };
        while laid.step(&log, &pose, PaintRules::default(), true, &map) == Some(true) {}
        [now, now + 10].map(|k| laid.band(k).unwrap().streets.as_ref().unwrap().width[0][1].round() as i32)
    };
    assert_eq!([wide(4., 2, true), wide(5., 2, true), wide(6., 2, false)], [[4, 4], [4, 5], [4, 6]]);
    assert_eq!([wide(7., 1, false), wide(8., 0, false)], [[7, 7], [8, 8]], "with the details of each tile");
    assert_eq!([wide(9., 0, false), wide(10., 1, true)], [[8, 9], [8, 10]], "and never again");
}

#[test]
fn a_mapped_traffic_island_rises_out_of_the_road() {
    use crate::render::layers::street_map::raster::Segment;
    let log = drive();
    let pose = at(&log, 5.);
    let past = |east: f32| {
        let map = Map { version: 1, streets: &|of| {
            // Twenty metres ahead of the car, wherever the map is asked for.
            let ahead = (pose.meters + 20. - of.meters) as f32;
            let road = Segment { a: [0., 60.].into(), b: [0., -60.].into(), half: 7., ends: [true; 2], structure: false, class: crate::scenery::details::Class::Residential };
            Some(streets::Mapped { roads: vec![road], refuges: vec![[[east, -ahead].into(), [east, -ahead - 2.].into()]], ..Default::default() })
        }, ..Map::NONE };
        let (mut laid, mut course) = (Laid::default(), Course::default());
        while laid.step(&log, &pose, PaintRules::default(), true, &map) == Some(true) {}
        while course.follow(&laid, &pose).unwrap() {}
        [0., 2.].map(|by| course.past(to_plane(&pose, [f64::from(east) + by, -21.])))
    };
    // Its middle is land and beside it one can drive.
    let [middle, beside] = past(3.4);
    assert!(middle > 0.6 && beside < -0.8, "{middle} {beside}");
    // Not on our line, nor in our way.
    assert!(past(0.4)[0] < -1.);
}

/// The ground a line covers: its ends in the pose plane.
fn ground(laid: &Laid, pose: &PoseSample) -> Vec<[f64; 4]> {
    let (origin, strokes, _) = laid.paint(pose).unwrap();
    let mut out: Vec<_> = strokes.iter().map(|s| {
        let ([a, b], [c, d]) = (to_plane(&origin, s.a), to_plane(&origin, s.b));
        [a, b, c, d]
    }).filter(|s| {
        let [x, z] = pose.to_scene([s[0], s[1]]);
        x.hypot(z) < 60.0 && z < 30.0
    }).collect();
    out.sort_by(|a, b| a.partial_cmp(b).unwrap());
    out
}

#[test]
fn late_kerbs_repaint_one_band_per_frame_without_refitting_the_road() {
    use crate::analysis::terrain::{tests::raster, COL, SCALE, WIDTH};
    use crate::log::model::Blob;
    let mut log = drive();
    let mut area = raster(0, None);
    let start = area.len() - COUNT;
    for row in area[start..].chunks_mut(WIDTH) {
        row[(COL + 3. * SCALE) as usize..].fill(200);
    }
    for (time, scan) in std::mem::take(&mut log.raster).iter() {
        let len = area.len() as u32;
        let blob = Blob::Record { offset: 7, size: len, start: 0, len };
        log.raster.push(time, crate::log::model::Scan { area: Some(blob), ..*scan });
    }
    let pose = at(&log, 5.);
    let rules = PaintRules { yellow_cycle_lanes: true, ..Default::default() };
    let mut laid = Laid::default();
    while laid.advance(&log, &pose, rules) == Some(true) {}
    assert_eq!(log.raster_cache.take_wanted(), [7]);
    let painted = laid.painted(&pose);
    let fits: Vec<_> = laid.bands.iter().map(|b| (b.index, b.fit.clone())).collect();
    let yellow = |l: &Laid| l.bands.iter().filter_map(|b| b.laid.as_ref())
        .filter(|b| b.strokes.iter().any(|s| s.paint == crate::analysis::markings::Paint::Yellow)).count();
    assert_eq!(yellow(&laid), 0);
    log.raster_cache.insert(7, &area);
    assert_eq!(laid.advance(&log, &pose, rules), Some(true));
    assert_ne!(laid.painted(&pose), painted);
    assert_eq!(yellow(&laid), 1);
    while laid.advance(&log, &pose, rules) == Some(true) {}
    assert!(yellow(&laid) > 1);
    // Those further ahead waited for the whole of their scans.
    assert!(fits.len() == NEAR.count() && laid.bands.len() > fits.len());
    assert!(fits.iter().all(|(k, fit)| Rc::ptr_eq(&laid.band(*k).unwrap().fit, fit)));
}

/// Every scan of `log` with these channels: drivable up to `right`
/// metres, and a crosswalk around `at` metres along the drive.
pub(super) fn channels(log: &mut Log, right: impl Fn(f64) -> f64, at: f64) {
    use crate::analysis::terrain::{tests::raster, COL, ROW, SCALE, WIDTH};
    let poses: Vec<_> = log.poses.iter().map(|p| p.meters()).collect();
    for (i, (time, scan)) in std::mem::take(&mut log.raster).iter().enumerate() {
        let mut planes = [raster(0, None), raster(0, None)];
        let start = planes[0].len() - COUNT;
        for n in 0..COUNT {
            let (x, z) = (((n % WIDTH) as f64 - COL) / SCALE, ((n / WIDTH) as f64 - ROW) / SCALE);
            let m = poses[i] - z;
            planes[0][start + n] = if x < -2.5 || x > right(m) { 200 } else { 0 };
            planes[1][start + n] = if x.abs() < 3.5 && (m - at).abs() < 1.9 { 200 } else { 0 };
        }
        let [area, feature] = planes.map(|p| Some(log.blobs.add(&p)));
        log.raster.push(time, crate::log::model::Scan { area, feature, ..*scan });
    }
}

/// Adds a line of points to every packet, in metres along and left of
/// the drive.
pub(super) fn line(log: &mut Log, from: [f64; 2], to: [f64; 2]) {
    let old = std::mem::take(&mut log.points);
    for i in 0..old.packets.len() {
        let mut stage = |points: &[BevPoint], kind| {
            let start = log.points.points.len() as u32;
            for p in points { log.points.points.push(*p); }
            log.points.packets.stage(PointGroup { kind, color: 1, start, len: points.len() as u32 }).unwrap();
        };
        for g in old.packets.items(i) { stage(old.points(g), g.kind); }
        let n = ((to[0] - from[0]).hypot(to[1] - from[1]) / 0.33) as usize;
        let at = |k: usize, d: usize| from[d] + (to[d] - from[d]) * k as f64 / n as f64;
        let ahead = |m: f64| m - i as f64 * 2.6;
        let direction = ((to[1] - from[1]).atan2(to[0] - from[0]) * 1000.) as i16;
        let points: Vec<_> = (0..=n).filter(|&k| ahead(at(k, 0)).abs() < 40.)
            .map(|k| BevPoint { x: (ahead(at(k, 0)) * 100.) as i16, y: (at(k, 1) * 100.) as i16, direction, score: 0 }).collect();
        if points.len() > 2 { stage(&points, 12); }
        log.points.packets.commit(old.packets.time(i), ());
    }
}

#[test]
fn a_bay_the_car_could_drive_into_is_paved_to_its_line() {
    let mut log = drive();
    // Eight metres long, too short for a lane.
    line(&mut log, [80., -5.], [88., -5.]);
    let pose = at(&log, 5.);
    let width = |log: &Log| {
        let road = whole(log, &pose);
        (0..90).map(|i| f64::from(i) * 0.1).take_while(|&x| road.past([84., -x]) < 0.).last().unwrap()
    };
    channels(&mut log, |m| if (79.0..89.0).contains(&m) { 5.4 } else { 2.5 }, -500.);
    assert!((5.2..6.2).contains(&width(&log)), "{}", width(&log));
    // Beyond a kerb the line belongs to something else.
    channels(&mut log, |_| 2.5, -500.);
    assert!(width(&log) < 3.5, "{}", width(&log));
}

#[test]
fn a_line_seen_forty_centimetres_off_leans_over_gently() {
    let log = drive_past(|scan| if scan < 32 { 180 } else { 220 });
    let pose = at(&log, 6.);
    let mut laid = Laid::default();
    while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
    let mut left: Vec<_> = ground(&laid, &pose).into_iter().filter(|s| s[1] > 0.).collect();
    left.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let ends = [left[0][1], left[left.len() - 1][1]];
    assert!((ends[0] - 1.8).abs() < 0.1 && (ends[1] - 2.2).abs() < 0.1, "{ends:?}");
    for s in &left { assert!(((s[3] - s[1]) / (s[2] - s[0])).abs() < 0.09, "{s:?}"); }
    // One line all along: pieces that overlap agree.
    for w in left.windows(2) { assert!((w[1][1] - w[0][1]).abs() < 0.12, "{w:?}"); }
}

#[test]
fn a_painted_bicycle_colours_the_line_between_it_and_the_traffic() {
    use crate::analysis::markings::Paint;
    // Yellow lines, by their distance to the left, with a bicycle
    // painted there halfway.
    let yellow = |bicycle: f32, extra: Option<f64>| {
        let mut log = drive();
        if let Some(left) = extra { line(&mut log, [70., left], [150., left]); }
        for i in 0..log.poses.len() {
            let (time, x) = (log.poses[i].time(), 100. - log.poses[i].meters() as f32);
            log.landmarks.stage(crate::log::Landmark { kind: BICYCLE, x, y: bicycle, dimensions: [0.; 3], height: 0., yaw: 0., value: 0, id: 0 }).unwrap();
            log.landmarks.commit(time, ());
        }
        let pose = at(&log, 6.);
        let mut laid = Laid::default();
        let rules = PaintRules { yellow_cycle_lanes: true, ..Default::default() };
        while laid.advance(&log, &pose, rules) == Some(true) {}
        let (origin, strokes, _) = laid.paint(&pose).unwrap();
        let mut at: Vec<_> = strokes.iter().filter(|s| s.paint == Paint::Yellow && s.alpha[0] > 0.5)
            .map(|s| (to_plane(&origin, s.a)[1] * 10.).round() / 10.).collect();
        at.sort_by(f64::total_cmp);
        at.dedup();
        at
    };
    assert_eq!(yellow(-2.8, None), [-1.8]);
    // Beyond the centre line, which stays white.
    assert_eq!(yellow(3., Some(4.2)), [4.2]);
    // With nothing beyond it, the line before it is the cycle lane's.
    assert_eq!(yellow(3., None), [1.8]);
    // In the middle of a lane it is for everyone.
    assert!(yellow(3.5, None).is_empty());
    assert!(yellow(12., None).is_empty());
}

#[test]
fn a_crossing_framed_by_lines_replaces_them_once() {
    let mut log = drive();
    for m in [82.2, 85.8] { line(&mut log, [m, 3.4], [m, -3.4]); }
    let pose = at(&log, 5.);
    let laid = |log: &Log| {
        let mut laid = Laid::default();
        while laid.advance(log, &pose, PaintRules::default()) == Some(true) {}
        laid.paint(&pose).unwrap()
    };
    let across = |strokes: &[Stroke]| strokes.iter().filter(|s| (s.a[0] - s.b[0]).abs() > (s.a[1] - s.b[1]).abs() && s.alpha[0] > 0.3).count();
    channels(&mut log, |_| 4., -500.);
    let (_, strokes, stripes) = laid(&log);
    assert!(across(&strokes) >= 10 && stripes[0].is_empty());
    channels(&mut log, |_| 4., 84.);
    let (origin, strokes, stripes) = laid(&log);
    assert_eq!(across(&strokes), 0);
    assert!((6..=8).contains(&stripes[0].len()) && stripes[1].is_empty(), "{stripes:?}");
    for s in &stripes[0] {
        let [e, _] = to_plane(&origin, [s.x, s.z]);
        assert!((e - 84.).abs() < 0.3 && (s.span - 3.6).abs() < 0.3, "{s:?}");
    }
}

#[test]
fn paint_stays_on_its_spot_while_the_car_drives_past() {
    let log = drive();
    let mut laid = Laid::default();
    let rules = PaintRules::default();
    let mut last: Vec<[f64; 4]> = vec![];
    for i in 0..240 {
        let pose = at(&log, 5.0 + f64::from(i) / 60.0);
        assert!(laid.advance(&log, &pose, rules).is_some());
        let now = ground(&laid, &pose);
        // Everything drawn a frame ago and still in range is unchanged.
        let kept = last.iter().filter(|s| {
            let [x, z] = pose.to_scene([s[0], s[1]]);
            x.hypot(z) < 59.0 && z < 29.0
        });
        for s in kept {
            assert!(now.iter().any(|q| (0..4).all(|k| (q[k] - s[k]).abs() < 1e-6)), "{i} {s:?}");
        }
        last = now;
    }
    // A seek straight there draws the same road.
    let pose = at(&log, 5.0 + 239.0 / 60.0);
    let mut fresh = Laid::default();
    fresh.advance(&log, &pose, rules);
    assert!(ground(&fresh, &pose).iter().all(|q| last.iter().any(|s| (0..4).all(|k| (q[k] - s[k]).abs() < 1e-6))));
    assert!((0..200).any(|_| fresh.advance(&log, &pose, rules) == Some(false)));
}

#[test]
fn a_crossing_vehicle_does_not_pave_a_side_street() {
    let has_apron = |movement: f32| {
        let mut log = drive();
        for (i, y) in [(24, 5.), (25, 5. - movement)] {
            let p = &log.poses[i];
            let t = crate::analysis::velocity::test_track(1, 9, 84. - p.meters() as f32, y, std::f32::consts::FRAC_PI_2);
            log.tracks.stage(crate::log::Track { length: 10., width: 2.5, ..t }).unwrap();
            log.tracks.commit(p.time(), ());
        }
        let mut laid = Laid::default();
        laid.advance(&log, &at(&log, 5.), PaintRules::default());
        laid.bands.iter().any(|b| !b.bays.is_empty())
    };
    assert!(!has_apron(0.));
    assert!(!has_apron(2.));
    assert!(!has_apron(10.));
}

#[test]
fn a_parked_car_has_pavement_only_at_its_footprint() {
    let mut log = drive();
    for p in &log.poses {
        let t = crate::analysis::velocity::test_track(1, 1, 84. - p.meters() as f32, 3.6, 0.);
        log.tracks.stage(crate::log::Track { length: 4., width: 1.8, ..t }).unwrap();
        log.tracks.commit(p.time(), ());
    }
    let pose = at(&log, 5.);
    let road = whole(&log, &pose);
    let coverage = |m: f64| road.texel([m, 3.6])[2];
    assert!(coverage(84.) > 200);
    // Up to 176 is outside.
    assert!([coverage(78.), coverage(90.)].iter().all(|c| *c < 150));
}

/// Metres to either side where the kerb is, `m` along the drive.
pub(super) fn kerb(road: &Course, m: f64) -> [f64; 2] {
    [1., -1.].map(|side| (0..160).map(|i| f64::from(i) * 0.05).find(|w| road.past([m, side * w]) > 0.).unwrap_or(8.))
}

/// The whole promise of a laid road: its kerb is there before anyone can
/// look closely, and stays where it is.
#[test]
fn no_kerb_moves_as_the_car_drives_up_to_it_and_past() {
    // It gets wider, a row of cars stands along it and a line wanders.
    let mut log = drive_for(400, |scan| if scan < 200 { 180 } else { 420 + (scan % 7) as i16 * 3 });
    for p in &log.poses {
        for (k, along) in (0..7).map(|k| (k, 420. + 9. * f64::from(k))) {
            let t = crate::analysis::velocity::test_track(k, 1, (along - p.meters()) as f32, -4., 0.);
            log.tracks.stage(crate::log::Track { length: 4.5, width: 1.8, ..t }).unwrap();
        }
        log.tracks.commit(p.time(), ());
    }
    let (mut laid, mut road) = (Laid::default(), Course::default());
    let marks: Vec<f64> = (0..30).map(|i| 400. + 10. * f64::from(i)).collect();
    let mut seen: Vec<Option<[f64; 2]>> = vec![None; marks.len()];
    let mut widths = [f64::INFINITY, 0.];
    // 26 frames a second at twice the speed.
    let mut pose = at(&log, 1.);
    for i in 0..840 {
        pose = at(&log, 1. + f64::from(i) / 13.);
        laid.advance(&log, &pose, PaintRules::default()).unwrap();
        road.follow(&laid, &pose).unwrap();
        for (seen, &m) in seen.iter_mut().zip(&marks).filter(|(_, m)| (-150. ..250.).contains(&(*m - pose.meters))) {
            let now = kerb(&road, m);
            widths = [widths[0].min(now[0]), widths[1].max(now[0])];
            assert!(*seen.get_or_insert(now) == now, "{m} from {:.0}: {seen:?} {now:?}", pose.meters);
        }
    }
    assert!(widths[0] < 3. && widths[1] > 4., "{widths:?}");
    // It is the same road as after a seek.
    let (played, sought) = (road, whole(&log, &pose));
    for m in (0..56).map(|i| pose.meters - 100. + 5. * f64::from(i)) { assert_eq!(kerb(&played, m), kerb(&sought, m), "{m}"); }
    // Behind, the shader filters the last of it with more of the same road.
    let texel = |m: f64| sought.texel([m, 0.]);
    let end = (1..700).map(|i| pose.meters - 0.5 * f64::from(i)).find(|&m| texel(m)[1] == 0).unwrap();
    assert!(end < pose.meters - 200. && texel(end)[0].abs_diff(texel(end + 0.5)[0]) < 3 && texel(end - 3.) == [0; 4], "{end} {:?}", texel(end));
}

#[test]
fn a_path_of_one_point_has_a_place() {
    assert_eq!(Track::new(vec![([3., 4.], 7.)]).place(9.), ([3., 4.], [1., 0.]));
}

#[test]
fn the_nearest_point_of_the_path_is_found_through_the_circles() {
    // A roundabout driven once and a bit, then left.
    let points: Vec<_> = (0..200).map(|i| {
        let (m, turn) = (f64::from(i) * 1.5, (f64::from(i) * 1.5 / 20.0).min(7.0));
        let out = m - turn * 20.0;
        ([20.0 * turn.sin() + out * turn.cos(), 20.0 - 20.0 * turn.cos() + out * turn.sin()], m)
    }).collect();
    let near = Track::new(points.clone());
    let all = Track { circles: vec![([0.0; 2], 1e6)], points };
    let runs = |t: &Track, p: [f64; 2]| t.points.windows(2).map(|w| {
        let one = Track::new(w.to_vec()).locate(p);
        one.off
    }).fold(f64::INFINITY, f64::min);
    for i in 0..900 {
        let p = [f64::from(i % 30) * 5.0 - 60.0, f64::from(i / 30) * 5.0 - 60.0];
        let place = near.locate(p);
        assert!(place.off <= runs(&all, p) + 1.0 + 1e-9, "{p:?} {}", place.off);
    }
}

#[test]
fn wider_pairing_rejects_a_fork_a_second_line_and_a_change_of_colour() {
    let line = |x: f64, slope: f64, yellow| (-5..=5).map(|z| Node {
        p: [x + f64::from(z) * slope, f64::from(z)], dir: [0., 1.], alpha: 1.,
        look: Look { style: Style { dash: 0., gap: 0., width: 0.13 }, yellow },
    }).collect::<Curve>();
    let normal = line(0., 0., false);
    let n = normal[5];
    let one = Fitted::new(vec![normal.clone()]);
    let two = Fitted::new(vec![normal, line(1.2, 0., false)]);
    let other = |slope, yellow| Fitted::new(vec![line(1.2, slope, yellow)]);
    let r = crate::analysis::pose::Relative::default();
    assert_eq!(parallel(&one, &other(0., false), &r, &n), Some(1.2));
    assert_eq!(parallel(&one, &other(0.25, false), &r, &n), None);
    assert_eq!(parallel(&one, &other(0., true), &r, &n), None);
    assert_eq!(parallel(&two, &other(0., false), &r, &n), None);
    // Closer, being each other's nearest is enough.
    let near = Fitted::new(vec![line(0.6, 0.05, true)]);
    assert!((parallel(&one, &near, &r, &n).unwrap() - 0.6).abs() < 0.02);
    let double = Fitted::new(vec![line(0., 0., false), line(0.6, 0., false)]);
    assert_eq!(parallel(&double, &near, &r, &n), None);
}

#[test]
fn a_short_tail_needs_corroboration_but_real_splits_survive() {
    let line = |x: f64, n: i32| (0..n).map(|i| Node {
        p: [x, -f64::from(i)], dir: [0., -1.], alpha: 1.,
        look: Look { style: Style { dash: 0., gap: 0., width: 0.13 }, yellow: false },
    }).collect::<Curve>();
    let main = line(1.3, 14);
    let tail = line(2.4, 7);
    let one = Fitted::new(vec![main.clone()]);
    let two = Fitted::new(vec![main.clone(), tail.clone()]);
    let r = crate::analysis::pose::Relative::default();
    let alone = [(&one, &r); 2];
    assert!(spur(&tail, &[&main], alone));
    let mut faded = main.clone();
    for n in &mut faded[..2] { n.alpha = 0.; }
    assert!(spur(&line(2.4, 8), &[&faded], alone));
    assert!(!spur(&line(2.4, 5), &[&faded], alone));
    assert!(!spur(&tail, &[&main], [(&one, &r), (&two, &r)]));
    assert!(!spur(&line(1.6, 7), &[&main], alone));
    let mut fork = tail;
    for n in &mut fork { n.p[0] -= n.p[1] * 0.15; }
    assert!(!spur(&fork, &[&main], alone));
}

#[test]
fn a_line_reported_twice_is_drawn_once() {
    let line = |x: [f64; 2], n: i32, dash: f64| (0..n).map(|i| Node {
        p: [x[0] + (x[1] - x[0]) * f64::from(i), -f64::from(i)], dir: [0., -1.], alpha: 1.,
        look: Look { style: Style { dash, gap: dash, width: 0.13 }, yellow: false },
    }).collect::<Curve>();
    let shown = |c: &Curve| c.iter().filter(|n| n.alpha > 0.).count();
    // Dashes on a solid line, the other line of a double one, and one
    // that leaves the first after two metres.
    let mut all = [line([1.35, 1.35], 8, 1.), line([1.3, 1.3], 14, 0.), line([1.55, 1.55], 13, 0.), line([1.3, 1.25], 10, 0.)];
    thin(&mut all);
    assert_eq!(all.each_ref().map(shown), [0, 14, 13, 7]);
}

#[test]
fn a_line_never_runs_beside_itself() {
    // Neighbouring scans disagree on its place.
    let log = drive_past(|scan| 180 + 12 * (scan / 5 % 2) as i16);
    let mut laid = Laid::default();
    let pose = at(&log, 7.);
    while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
    let left: Vec<_> = ground(&laid, &pose).into_iter().filter(|s| s[1] > 0.).collect();
    let covered = |x: f64| left.iter().filter(|s| s[0].min(s[2]) < x && x < s[0].max(s[2])).count();
    let (mut twice, mut all) = (0, 0);
    for x in (400..1000).map(|x| f64::from(x) * 0.1) {
        all += usize::from(covered(x) > 0);
        twice += usize::from(covered(x) > 1);
    }
    assert!(all > 350 && twice < 8, "{twice} of {all}");
}

#[test]
fn bands_join_without_holes() {
    let log = drive();
    let mut laid = Laid::default();
    let pose = at(&log, 7.0);
    while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
    let (_, strokes, _) = laid.paint(&pose).unwrap();
    for side in [-1.8, 1.8] {
        for z in -50..20 {
            let z = f64::from(z) + 0.5;
            let on = strokes.iter().any(|s| {
                let near = |v: f64| (v - side).abs() < 0.1;
                s.a[1].min(s.b[1]) <= z && s.a[1].max(s.b[1]) >= z && near(s.a[0]) && near(s.b[0]) && s.alpha[0].max(s.alpha[1]) > 0.9
            });
            assert!(on, "{side} {z}");
        }
    }
}

/// Run in release: `FSDVIZ_FSDLOG=clip cargo test --release --lib laid_cost
/// -- --ignored --nocapture`.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn laid_cost() {
    let (_, log) = crate::log::parity::recording();
    println!("{} scans, {} poses, {} fixes, {} points, {:.0} s", log.raster.len(), log.poses.len(), log.route.len(), log.points.packets.len(), log.duration);
    // Seconds of the recording per frame: double speed on a slow phone.
    let step = std::env::var("FSDVIZ_STEP").map_or(2. / 26., |v| v.parse().unwrap());
    // The same work every time, so the quickest of a few runs is what a
    // frame takes on an idle machine.
    let mut frames: Vec<(f64, bool, usize)> = vec![];
    let mut ahead = vec![];
    for run in 0..3 {
        let (mut laid, mut road, mut n) = (Laid::default(), Course::default(), 0);
        for i in 0..(log.duration / step) as usize {
            let Some(pose) = all_poses!(log, route => crate::analysis::pose::pose_at(route, i as f64 * step)) else { continue };
            let started = std::time::Instant::now();
            let Some(worked) = laid.advance(&log, &pose, PaintRules::default()) else { continue };
            road.follow(&laid, &pose);
            let ms = started.elapsed().as_secs_f64() * 1e3;
            if run == 0 {
                frames.push((ms, worked, i));
                ahead.push(road.ahead(&laid, &pose));
            } else { frames[n].0 = frames[n].0.min(ms); }
            n += 1;
        }
    }
    println!("first frame {:.2} ms", frames[0].0);
    frames.drain(..60);
    println!("on average {:.3} ms", frames.iter().map(|f| f.0).sum::<f64>() / frames.len() as f64);
    frames.sort_by(|a, b| a.0.total_cmp(&b.0));
    let at = |q: f64| frames[(q * (frames.len() - 1) as f64) as usize].0;
    println!("median {:.2} p99 {:.2} p99.9 {:.2} worst {:.2} ms", at(0.5), at(0.99), at(0.999), at(1.0));
    println!("worst (ms, on a band, frame): {:.2?}", &frames[frames.len() - 6..]);
    println!("frames until the road reaches the haze: {:?}", ahead.iter().position(|&m| m > 300.));
    ahead.drain(..600.min(ahead.len()));
    ahead.sort_by(f64::total_cmp);
    println!("metres of road ahead: least {:.0} p1 {:.0} p10 {:.0} median {:.0}", ahead[0], ahead[ahead.len() / 100], ahead[ahead.len() / 10], ahead[ahead.len() / 2]);
}

/// What the road of a recording looks like around every second, as text to
/// plot over a map: `FSDVIZ_FSDLOG=drive FSDVIZ_OUT=/tmp/x cargo test
/// --release --features native --lib laid_dump -- --ignored`.
///
/// - `P time east north heading metres`: the pose.
/// - `B time band widths least`: metres paved left and right.
/// - `S time band start end opacities area around off at right paint`: a
///   stroke in the pose plane, channel 107 under it (999: unknown) and the
///   least within 0.8 m, and its place beside the path.
/// - `Z` and `D`, time and corners: bars of a crossing, sure or in doubt.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn laid_dump() {
    use crate::analysis::terrain::{COL, HEIGHT, ROW, SCALE, WIDTH};
    use std::fmt::Write;
    let (_, log) = crate::log::parity::recording();
    let (mut laid, mut out, mut area) = (Laid::default(), String::new(), vec![0; COUNT]);
    for t in (1..log.duration as usize).map(|t| t as f64) {
        let Some(pose) = all_poses!(log, route => crate::analysis::pose::pose_at(route, t)) else { continue };
        let rules = crate::analysis::road_paint::at_time(&log.route, t);
        while laid.advance(&log, &pose, rules) == Some(true) {}
        for band in &laid.bands {
            let Some(l) = &band.laid else { continue };
            let plane = |p| to_plane(&band.origin, p);
            writeln!(out, "B {t} {} {:?} {:?}", band.index, band.width, l.width).unwrap();
            for (s, kind) in l.stripes.iter().map(|s| (s, "Z")).chain(l.doubtful.iter().map(|s| (s, "D"))) {
                let c = s.corners().map(plane);
                writeln!(out, "{kind} {t} {:.2?} {:.2?} {:.2?} {:.2?}", c[0], c[1], c[3], c[2]).unwrap();
            }
            let known = band.from.scan.is_some_and(|s| unpack_channel(&log, laid.timeline.scan(&laid.key(s)).raster as usize, ScanChannel::Area, &mut area) == Ok(true));
            let at = |x: f64, z: f64| {
                let (u, v) = ((COL + x * SCALE).round() as usize, (ROW + z * SCALE).round() as usize);
                if known && u < WIDTH && v < HEIGHT { u16::from(area[v * WIDTH + u]) } else { 999 }
            };
            for s in &l.strokes {
                let [x, z] = [0, 1].map(|k| (s.a[k] + s.b[k]) / 2.);
                let around = (0..8).map(|k| (f64::from(k) * 0.785).sin_cos()).map(|(c, d)| at(x + 0.8 * c, z + 0.8 * d)).min().unwrap();
                let Place { off, at: station, right, .. } = band.track.locate(plane([x, z]));
                let kind = if s.width > 0.5 { "H" } else { "S" };
                writeln!(out, "{kind} {t} {} {:.2?} {:.2?} {:.2?} {} {around} {off:.2} {station:.1} {} {:?}", band.index, plane(s.a), plane(s.b), s.alpha, at(x, z), u8::from(right), s.paint).unwrap();
            }
        }
        writeln!(out, "P {t} {:.2} {:.2} {:.4} {:.1}", pose.east, pose.north, pose.heading, pose.meters).unwrap();
    }
    std::fs::write(std::env::var("FSDVIZ_OUT").unwrap(), out).unwrap();
}
