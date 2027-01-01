use super::mask::{ego_lane, path, simplify};
use super::*;
use crate::analysis::pose::{test_pose, PoseSample, Poses};

const ZURICH: (f64, f64) = (0.826_885, 0.149_081); // 47.377° N, 8.5417° E

/// The phone's Car view: 6 m behind, 2.5 m up, 62° over 1624 px.
const CAR: View = View { height: 2.5, offset: 6.0, per_metre: 0.000_74 };

fn disjoint(p: &Plan) -> bool {
    p.leaves.iter().enumerate().all(|(i, a)| p.leaves[i + 1..].iter().all(|b| a != b && a.ancestor(a.z.min(b.z)) != b.ancestor(a.z.min(b.z))))
}

#[test]
fn a_tile_right_at_the_radius_has_no_nearer_children() {
    // Rounding can place all four children just past a radius that
    // still reaches their parent.
    let view = View { height: 2.0, offset: 0.0, per_metre: 0.0001 };
    for i in 0..4000 {
        let (lat, lon) = (ZURICH.0 + f64::from(i) * 2.4e-7, ZURICH.1 + f64::from(i) * 3.7e-7);
        for base in crate::scenery::tile::around(lat, lon, REACH, BASE_ZOOM, 16) {
            let radius = distance(lat, lon, base);
            plan(lat, lon, radius, MAX_ZOOM, Google::Off, view, MAX_LEAVES);
        }
    }
}

#[test]
fn plan_follows_screen_density_and_never_overlaps() {
    let (lat, lon) = ZURICH;
    let p = plan(lat, lon, 700.0, MAX_ZOOM, Google::Off, CAR, 128);
    assert!(!p.bases.is_empty() && p.bases.iter().all(|t| t.z == BASE_ZOOM));
    assert!(p.leaves.len() <= 128 && p.leaves.len() >= 10, "{}", p.leaves.len());
    // SWISSIMAGE's finest under the car, coarser further out.
    assert_eq!(p.leaves[0], TileId::containing(lat, lon, MAX_ZOOM));
    for t in &p.leaves {
        let d = distance(lat, lon, *t);
        assert!(d <= REACH, "{t:?} at {d}");
        if d < 20.0 {
            assert_eq!(t.z, MAX_ZOOM, "{t:?} at {d} m");
        }
        if d > 250.0 {
            assert!(t.z <= 18, "{t:?} at {d} m");
        }
    }
    assert!(disjoint(&p));
    let distances: Vec<f64> = p.leaves.iter().map(|t| distance(lat, lon, *t)).collect();
    assert!(distances.windows(2).all(|w| w[0] <= w[1]));
    // Fast and a high top-down camera stay coarser.
    let fast = plan(lat, lon, 700.0, FAST_ZOOM, Google::Off, CAR, 128);
    assert!(fast.leaves.iter().all(|t| t.z <= FAST_ZOOM) && fast.leaves.len() < p.leaves.len());
    let high = plan(lat, lon, 700.0, MAX_ZOOM, Google::Off, View { height: 400.0, offset: 0.0, per_metre: 0.0015 }, 128);
    assert!(high.leaves.iter().all(|t| t.z <= 18), "{:?}", high.leaves[0]);
    assert_eq!(plan(lat, lon, 0.0, MAX_ZOOM, Google::Off, CAR, 128), Plan::default());
}

#[test]
fn a_small_budget_keeps_the_finest_tiles_near_the_car() {
    let (lat, lon) = ZURICH;
    let p = plan(lat, lon, 320.0, MAX_ZOOM, Google::Off, CAR, 24);
    assert!(p.leaves.len() <= 24 && disjoint(&p));
    assert!(p.leaves[0].z >= 19, "{:?}", p.leaves[0]);
    // Outside Switzerland Esri stops at z19.
    let paris = (48.8566_f64.to_radians(), 2.3522_f64.to_radians());
    let q = plan(paris.0, paris.1, 320.0, MAX_ZOOM, Google::Off, CAR, 128);
    assert!(q.leaves.iter().all(|t| t.z <= 19) && q.leaves[0].z == 19);
    // Google goes one finer.
    let g = plan(paris.0, paris.1, 320.0, MAX_ZOOM, Google::On, CAR, 128);
    assert_eq!(g.leaves[0].z, 20);
}

#[test]
fn fallback_uv_selects_the_quadrant() {
    let t = TileId { z: 18, x: 4 * 100 + 3, y: 4 * 50 + 1 };
    assert_eq!(uv_in(t, t.ancestor(16)), [0.75, 0.25, 1.0, 0.5]);
    assert_eq!(uv_in(t, t), [0.0, 0.0, 1.0, 1.0]);
}

#[test]
fn our_asphalt_blends_into_the_photo() {
    let f = feather(0.0);
    // The whole lane stays clear, even at the bridge ahead.
    assert_eq!(surface(0.0, 100.0, f), 1.0);
    assert_eq!(surface(-1.0, 10.0, f), 1.0);
    // Past the feather or far ahead: the photo alone, never a gap.
    assert_eq!(surface(f, 10.0, f), 0.0);
    assert_eq!(surface(-1.0, SURFACE_FADE[1], f), 0.0);
    let mid = surface(f / 2.0, 10.0, f);
    assert!(mid > 0.3 && mid < 0.7, "{mid}");
    // Registration error widens the feather, but boundedly.
    assert!(feather(4.0) > f && feather(100.0) == feather(8.0) && feather(8.0) <= FEATHER + 2.0);
    let mask = RoadMask { points: vec![[0.0, 10.0], [0.0, -100.0]], half: [8.0, 2.0] };
    assert_eq!(mask.beyond(-10.0, 0.0), 2.0); // left of travel (−Z)
    assert_eq!(mask.beyond(10.0, 0.0), 8.0);
    assert!(mask.beyond(0.0, -50.0) < 0.0);
}

#[test]
fn the_roof_photo_places_tiles_and_maps_the_scene() {
    let level = RoofLevel { zoom: 17, tiles: 3 };
    let block = level.block(47.3769_f64.to_radians(), 8.5417_f64.to_radians());
    assert_eq!(block, TileId::containing(47.3769_f64.to_radians(), 8.5417_f64.to_radians(), 17));
    // The block itself spans the middle third, its corner tiles the corners.
    let [x0, y0, x1, y1] = level.rect(block, block);
    assert!((x0 + 1.0 / 3.0).abs() < 1e-6 && (x1 - 1.0 / 3.0).abs() < 1e-6 && (y0 - 1.0 / 3.0).abs() < 1e-6 && (y1 + 1.0 / 3.0).abs() < 1e-6);
    let nw = TileId { x: block.x - 1, y: block.y - 1, ..block };
    assert_eq!(&level.rect(block, nw)[..2], &[-1.0, 1.0]);
    // A finer leaf is a quarter of its parent; a coarser one twice as wide.
    let child = TileId { z: 18, x: block.x * 2 + 1, y: block.y * 2 };
    let r = level.rect(block, child);
    assert!((r[2] - r[0] - 1.0 / 3.0).abs() < 1e-6 && (r[0] - 0.0).abs() < 1e-6);
    let parent = block.ancestor(16);
    let p = level.rect(block, parent);
    assert!((p[2] - p[0] - 4.0 / 3.0).abs() < 1e-6);
    // Five wide: the block tile is the middle fifth.
    let five = RoofLevel { zoom: 17, tiles: 5 };
    let m = five.rect(block, block);
    assert!((m[0] + 0.2).abs() < 1e-6 && (m[2] - 0.2).abs() < 1e-6);
    // Corners: north-west first, east and south of it.
    let [o, e, s] = level.corners(block);
    assert!(e.1 > o.1 && (e.0 - o.0).abs() < 1e-9 && s.0 < o.0 && (s.1 - o.1).abs() < 1e-9);
    let [o5, e5, _] = five.corners(block);
    assert!(((e5.1 - o5.1) / (e.1 - o.1) - 5.0 / 3.0).abs() < 1e-9);
    // A square rotated 90° and shifted: corners map to uv corners.
    let (origin, m, uv0) = uv_affine([10.0, 0.0], [10.0, -4.0], [14.0, 0.0], [0.0, 0.0, 1.0, 1.0]).unwrap();
    let uv = |x: f64, z: f64| (uv0[0] + m[0] * (x - origin[0]) + m[1] * (z - origin[1]), uv0[1] + m[2] * (x - origin[0]) + m[3] * (z - origin[1]));
    assert_eq!(uv(10.0, 0.0), (0.0, 0.0));
    assert_eq!(uv(10.0, -4.0), (1.0, 0.0));
    assert_eq!(uv(14.0, 0.0), (0.0, 1.0));
    assert_eq!(uv(12.0, -2.0), (0.5, 0.5));
    assert!(uv_affine([0.0; 2], [1.0, 0.0], [2.0, 0.0], [0.0, 0.0, 1.0, 1.0]).is_none());
}

#[test]
fn photo_confidence_requires_alignment_when_paint_is_visible() {
    // Good registration, imagery drawn, no markings to check: sure.
    assert_eq!(trust(1.0, 1.0, 0.0, 0.0), 1.0);
    // Poor registration or no imagery yet: our asphalt.
    assert_eq!(trust(0.4, 1.0, 0.0, 0.0), 0.0);
    assert_eq!(trust(1.0, 0.0, 0.0, 0.0), 0.0);
    // Markings in the photo: only once the snap locked on.
    assert_eq!(trust(1.0, 1.0, 1.0, 0.0), 0.0);
    assert_eq!(trust(1.0, 1.0, 1.0, 0.5), 1.0);
    assert!(trust(1.0, 1.0, 0.5, 0.0) > 0.4 && trust(1.0, 1.0, 0.5, 0.0) < 0.6);
}

#[test]
fn photo_confidence_eases_without_popping() {
    let mut e = Ease::default();
    assert!(!e.step(0.0, 0.0));
    assert!(e.step(1.0, 16.0));
    // One frame moves a little; a second most of the way.
    assert!(e.value > 0.0 && e.value < 0.05, "{e:?}");
    let mut now = 16.0;
    while now < 1000.0 {
        now += 16.0;
        e.step(1.0, now);
    }
    assert!(e.value > 0.75 && e.value < 1.0, "{e:?}");
    // A long stall moves at most half a second's worth.
    let mut f = Ease::default();
    f.step(0.0, 0.0);
    f.step(1.0, 60_000.0);
    assert!(f.value < 0.6, "{f:?}");
    while now < 10_000.0 {
        now += 16.0;
        e.step(1.0, now);
    }
    assert!(!e.step(1.0, now + 16.0) && e.value == 1.0);
}

#[test]
fn imagery_fades_out_well_before_its_reach() {
    assert_eq!(distance_fade(0.0, REACH), 1.0);
    assert_eq!(distance_fade(REACH * 0.5, REACH), 1.0);
    assert!(distance_fade(REACH * 0.7, REACH) > 0.3 && distance_fade(REACH * 0.7, REACH) < 0.7);
    assert_eq!(distance_fade(REACH * 0.9, REACH), 0.0);
    assert_eq!(distance_fade(REACH, REACH), 0.0);
}

#[test]
fn the_path_splits_at_the_car_even_without_lanes() {
    let mask = |points| RoadMask { points, half: [0.; 2] };
    assert!(mask(vec![]).split().iter().all(Vec::is_empty));
    let [ahead, behind] = mask(vec![[0., 20.], [0., 0.], [0., -20.]]).split();
    assert_eq!(ahead, [[0., 0.], [0., -20.]]);
    assert_eq!(behind, [[0., 0.], [0., 20.]]);
}

#[test]
fn mask_follows_past_and_future_poses_within_reach() {
    // Driving east at 10 m/s for 60 s.
    let poses: Vec<PoseSample> = (0..600).map(|i| test_pose(i as f64 * 0.1, i as f64, 0.0, 0.0, false)).collect();
    let car = poses[300];
    let log = Log::default();
    // No lane or speed evidence: leave parking areas alone.
    let mask = RoadMask::at(&log, Poses::Gps(&[]), &car, car.time);
    assert!(mask.points.is_empty() && mask.beyond(0.0, 0.0) == f64::INFINITY);
    let path_ahead = path(&poses, &car, 1, PATH);
    let path_behind = path(&poses, &car, -1, PATH);
    assert!(path_ahead.iter().all(|p| p[0].abs() < 1e-3 && p[1] < 0.0));
    assert!(path_behind.iter().all(|p| p[1] >= 0.0));
    assert!(-path_ahead.last().unwrap()[1] <= PATH as f32 + 0.5 && -path_ahead.last().unwrap()[1] > 200.0);
    let simplified = simplify(path_behind.into_iter().rev().chain(path_ahead).collect());
    assert_eq!(simplified.len(), 2, "a straight road is two points");
    assert_eq!(half_widths(&log, 0.0), None);
    let mut moving = log;
    moving.speed.push(car.time, 100.0);
    let mask = RoadMask::at(&moving, Poses::Gps(&[]), &car, car.time);
    assert_eq!(mask.half, [DRIVEN_HALF_WIDTH; 2]);
    assert!(mask.beyond(0.0, 0.0) < 0.0);
}

#[test]
fn a_buffered_car_does_not_double_back_at_the_playhead() {
    use crate::analysis::route::add_pose;
    let mut log = Log::default();
    for i in 0..=100 {
        add_pose(&mut log.poses, i as f64 / 50., 1, i as f32 * 0.09, 0., 0.);
    }
    let poses = Poses::Local(&log.poses);
    for travelled in [8.59, 8.75, 8.84] {
        let car = test_pose(1.944, travelled, 0., 0., false);
        let path = RoadMask::route(&log, poses, &car, 2.);
        assert!(path.windows(2).all(|p| p[0][1] > p[1][1]), "{path:?}");
        assert!((path.last().unwrap()[1] + (9. - travelled) as f32).abs() < 1e-5);
    }
}

#[test]
fn both_arms_use_the_same_tip_on_a_real_reversal() {
    let tip = -0.1937;
    let road = RoadMask { points: vec![[0., 12.41], [0., tip], [0., 0.]], half: [1.5, 3.] };
    for z in (1..200).map(|i| -(i as f32) / 5.) {
        let d = f64::from((z - tip).hypot(2.));
        assert!((road.beyond(2., z) - (d - 3.)).abs() < 1e-5);
        assert!((road.beyond(-2., z) - (d - 1.5)).abs() < 1e-5);
    }
}

#[test]
fn parking_keeps_the_same_pad_when_guessed_lanes_drop_out() {
    let path = vec![[0., 12.], [0., 0.]];
    let mut seen = RoadMask { points: path.clone(), half: [3.5, 5.] };
    let mut gap = RoadMask { points: vec![], half: [0.; 2] };
    seen.settle(1., || panic!("already have the path"));
    gap.settle(1., || path);
    assert_eq!(seen, gap);
    assert!(gap.beyond(0., 1.) < 0.);
    assert!(gap.beyond(4., 1.) > 0.);
}

#[test]
fn a_short_lane_dropout_preserves_the_bend_in_the_new_pose_only_within_a_run() {
    use crate::log::{Lane, LanePoint};
    let mut log = Log::default();
    for (x, y) in [(0., 0.), (20., 4.)] {
        log.lanes.points.push(LanePoint { x, y, dx: 20., dy: 0. });
    }
    log.lanes.packets.stage(Lane { ego: true, start: 0, len: [2, 0, 0], styles: [0; 2] }).unwrap();
    log.lanes.packets.commit(0., ());
    log.lanes.packets.commit(0.2, ());
    let mut poses = [test_pose(0., 0., 0., 0., false), test_pose(0.2, 3., 1., 0., false)];
    let curve = ego_lane(&log, &poses, &poses[1], 0.2).unwrap();
    assert_eq!(curve.last(), Some(&[-3., -17.]));
    assert!(curve.len() > 2);
    assert!(ego_lane(&log, &poses, &poses[1], 0.45).is_none());
    poses[1].gap = true;
    assert!(ego_lane(&log, &poses, &poses[1], 0.2).is_none());
}

#[test]
fn a_lane_dropout_cannot_pull_the_kerb_across_an_adjacent_lane() {
    use crate::log::Lane;
    let mut log = Log::default();
    let ego = Lane { ego: true, styles: [4; 2], start: 0, len: [0; 3] };
    for (t, lanes) in [(0., 1), (0.1, 0), (0.2, 2), (0.3, 1), (0.7, 1)] {
        for i in 0..lanes {
            log.lanes.packets.stage(Lane { ego: i == 0, ..ego }).unwrap();
        }
        log.lanes.packets.commit(t, ());
    }
    assert!(single_lane(&log, 0.1));
    assert!(!single_lane(&log, 0.16));
    assert!(!single_lane(&log, 0.2));
    assert!(!single_lane(&log, 0.3));
    assert!(single_lane(&log, 0.7));
}

#[test]
fn only_moving_oncoming_traffic_can_restore_a_recently_dropped_lane() {
    use crate::analysis::velocity::test_track;
    use crate::log::{Motion, Track};
    let half = [4.7, 2.25];
    let mut log = Log::default();
    for (t, x) in [(0., 4.), (0.5, -5.)] {
        log.speed.push(t, 36.);
        log.motion.push(t, Motion::default());
        for (y, vx) in [(6., -18.), (-6., -10.)] {
            let car = test_track(1, 1, x, y, std::f32::consts::PI);
            log.tracks.stage(Track { vx, ..car }).unwrap();
        }
        log.tracks.commit(t, ());
    }
    for t in [0., 2., 6.] {
        log.lanes.packets.stage(crate::log::Lane { ego: true, styles: [4; 2], start: 0, len: [0; 3] }).unwrap();
        log.lanes.packets.commit(t, ());
    }
    assert!(single_lane(&log, 0.));
    assert!(!single_lane(&log, 2.));
    assert!(single_lane(&log, 6.));
    assert_eq!(recent_traffic(&log, 0., half), half);
    assert_eq!(recent_traffic(&log, 2., half), [7.55, 2.25]);
    assert_eq!(recent_traffic(&log, 6., half), half);
}

#[test]
fn photo_stripes_yield_to_reported_paint_including_dash_gaps() {
    use crate::log::{Lane, LanePoint};
    let mut log = Log::default();
    for (y, styles) in [([2., -1.8], [3, 6]), ([-1.9, -5.4], [6, 5])] {
        let start = log.lanes.points.len() as u32;
        for y in y {
            log.lanes.points.push(LanePoint { x: 0., y, dx: 1., dy: 0. });
        }
        log.lanes.packets.stage(Lane { ego: start == 0, start, len: [0, 1, 1], styles }).unwrap();
    }
    log.lanes.packets.commit(0.0, ());
    assert_eq!(painted_offsets(&log, 0.)[0], [1.8, 5.4, 1000., 1000.]);
    assert_eq!(shared_divider(&log, 0.), None);
    for (start, styles) in [(0, [3, 3]), (2, [3, 4])] {
        log.lanes.packets.stage(Lane { ego: start == 0, start, len: [0, 1, 1], styles }).unwrap();
    }
    log.lanes.packets.commit(0.2, ());
    assert!((shared_divider(&log, 0.2).unwrap() - 1.85).abs() < 0.01);
}

#[test]
fn match_a_wholly_shaded_road_without_using_black_or_missing_tiles() {
    struct Street(f64);
    impl crate::scenery::snap::photo::Field for Street {
        fn luma(&self, _: f64, z: f64) -> Option<f64> {
            Some(if z < -20. { 156. } else { self.0 })
        }
    }
    let mask = RoadMask { points: vec![[0., 20.], [0., -30.]], half: [6., 2.] };
    assert!((0.026..0.04).contains(&mask.asphalt(&Street(48.)).unwrap()));
    assert_eq!(mask.asphalt(&Street(0.)), None);
}

#[test]
fn moving_into_shade_does_not_switch_the_whole_road_at_once() {
    struct Edge(i32);
    impl crate::scenery::snap::photo::Field for Edge {
        fn luma(&self, _: f64, z: f64) -> Option<f64> {
            Some(if z < f64::from(self.0) { 48. } else { 128. })
        }
    }
    let mask = RoadMask { points: vec![[0., 20.], [0., -30.]], half: [6., 2.] };
    let tint: Vec<_> = (-24..=17).map(|row| mask.asphalt(&Edge(row)).unwrap()).collect();
    assert!(tint[0] > 0.21 && tint[41] < 0.04);
    assert!(tint.windows(2).all(|t| (0.0..0.025).contains(&(t[0] - t[1]))));
}

#[test]
fn asphalt_matches_the_street_without_sampling_bright_cars_or_the_verge() {
    struct Road;
    impl crate::scenery::snap::photo::Field for Road {
        fn luma(&self, x: f64, z: f64) -> Option<f64> {
            assert!((-6.0..2.0).contains(&x));
            Some(if z < -12. { 240. } else if z > 7. { 20. } else if x < -4. { 80. } else { 128. })
        }
    }
    let mut mask = RoadMask { points: vec![[0., 20.], [0., -30.]], half: [6., 2.] };
    assert!((mask.asphalt(&Road).unwrap() - 0.216).abs() < 0.001);
    mask.points.truncate(1);
    assert_eq!(mask.asphalt(&Road), None);
}

#[test]
fn street_mask_extends_to_last_supported_section_and_keeps_parking_local() {
    use crate::analysis::velocity::test_track;
    use crate::scenery::section::Section;
    use crate::scenery::street::{Line, Survey};
    use glam::{Mat4, Vec2, Vec3};
    let mut survey = Survey::default();
    let model = Mat4::from_cols(Vec3::X.extend(0.), (-Vec3::Z).extend(0.), Vec3::Y.extend(0.), Vec3::ZERO.extend(1.));
    let a = Vec2::new(-5., -25.);
    let b = Vec2::new(-5., 54.);
    let lines = [[a, b], [b, Vec2::new(-17., 61.)]].map(|ends| Line { ends, oneway: false, raised: false, residential: false });
    survey.add(lines.iter(), model);
    let section = Section::of([(true, [-1.8, 1.8])].into_iter()).unwrap();
    let street = survey.finish(section, [8., 2.25], &[[0., 25.], [0., -40.]], 0.).unwrap();
    assert_eq!(street.straight, 50.);
    let mut mask = RoadMask { points: vec![[0., 0.], [0., -38.]], half: [4.7, 2.25] };
    mask.follow_street(street);
    assert_eq!(mask.points.last(), Some(&[0., -50.]));
    assert!(mask.beyond(-6.5, -42.) < 0.);
    let car = |x, y, yaw| test_track(1, 1, x, y, yaw);
    let rows = mask.frontage(&[car(28., -5., 0.8), car(34., -5., 0.8), car(10., 6., std::f32::consts::PI)]);
    assert_eq!(rows[13][2], rows[13][0]);
    assert!(rows[13][3] > 7. && rows[15][3] > 7. && rows[6][3] == rows[6][1]);
    assert_eq!(mask.half, [8., 2.25]);
    mask.points = vec![[0., 0.], [4., -30.]];
    mask.follow_street(street);
    assert_eq!(mask.points.len(), 2);
}

#[test]
fn simplify_caps_a_wiggly_path() {
    let wiggle: Vec<[f32; 2]> = (0..2000).map(|i| [((i as f32) * 0.7).sin() * 30.0, -(i as f32)]).collect();
    let s = simplify(wiggle.clone());
    assert!(s.len() <= MAX_POINTS && s.len() >= 2);
    assert_eq!(s.first(), wiggle.first());
}

#[test]
fn pool_evicts_oldest_unpinned_and_holds_its_cap() {
    let tile = texture_bytes(256, 256);
    assert_eq!(tile, 349_525);
    let mut pool: Pool<u32, ()> = Pool::new(3 * tile);
    for k in 0..3 {
        assert!(pool.insert(k, (), tile));
    }
    // All three are pinned this frame: a fourth doesn't fit.
    assert!(!pool.insert(3, (), tile));
    pool.next_frame();
    pool.get(&0);
    assert!(pool.insert(3, (), tile));
    assert!(pool.contains(&0) && pool.contains(&3) && pool.contains(&1) != pool.contains(&2));
    assert!(pool.bytes() <= 3 * tile && pool.len() == 3);
    for k in 10..100 {
        pool.next_frame();
        pool.insert(k, (), tile);
        assert!(pool.bytes() <= 3 * tile);
    }
    pool.clear();
    assert_eq!((pool.len(), pool.bytes()), (0, 0));
    assert!(POOL_BYTES / tile >= 2 * MAX_LEAVES / 3);
}

#[test]
fn credit_spells_every_letter() {
    for c in ESRI_CREDIT.chars().filter(|c| *c != ' ') {
        assert!(super::super::lettering::glyph(c).is_some(), "{c}");
    }
    let (tris, width) = credit_triangles("ESRI", 10.0);
    assert!(tris.len() % 3 == 0 && tris.len() > 30);
    assert!(width > 20.0 && width < 40.0, "{width}");
    assert!(tris.iter().all(|p| p[1] >= -1.0 && p[1] <= 11.0));
}

#[test]
fn a_bend_does_not_widen_the_road_along_it() {
    use crate::log::{Lane, LanePoint};
    // Two lanes of 3.4 m about a curve of 50 m radius to the right. The car
    // is 0.3 m left of the middle of its own.
    let radius = 50f32;
    let widths = |bend: f32| {
        let mut log = Log::default();
        let line = |off: f32| (0..=12).map(move |i| {
            let (s, c) = (i as f32 * 5. / radius).sin_cos();
            let r = radius + off;
            if bend > 0. { LanePoint { x: r * s, y: r * c - radius - 0.3, dx: c, dy: -s } } else { LanePoint { x: i as f32 * 5., y: off - 0.3, dx: 1., dy: 0. } }
        });
        for (ego, middle) in [(true, 0.), (false, 3.4)] {
            let start = log.lanes.points.len() as u32;
            for off in [0., 1.7, -1.7] {
                for p in line(middle + off) { log.lanes.points.push(p); }
            }
            log.lanes.packets.stage(Lane { ego, styles: [0; 2], start, len: [13; 3] }).unwrap();
        }
        log.lanes.packets.commit(0., ());
        half_widths(&log, 0.).unwrap()
    };
    let (straight, bend) = (widths(0.), widths(1.));
    assert!((straight[0] - 4.8).abs() < 0.01 && straight[1] == DRIVEN_HALF_WIDTH, "{straight:?}");
    for side in 0..2 { assert!((straight[side] - bend[side]).abs() < 0.1, "{straight:?} {bend:?}"); }
}
