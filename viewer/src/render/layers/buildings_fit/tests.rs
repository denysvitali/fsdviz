use super::{cover::Cover, *};
use crate::analysis::route::add_pose;
use crate::scenery::TileId;
use crate::scenery::mvt::{Buildings, Footprint};

const TILE: TileId = TileId { z: 14, x: 8549, y: 5810 };

/// A plan with axis-aligned boxes given in tile metres (min, max, min_height).
fn plan(boxes: &[([f32; 2], [f32; 2], f32)]) -> Plan {
    let w = TILE.width_m() as f32;
    let mut b = Buildings::default();
    for &(lo, hi, base) in boxes {
        // East/north metres → tile units (v down), clockwise from above.
        let uv = |e: f32, n: f32| [0.5 + e / w, 0.5 - n / w];
        let at = b.points.len();
        b.points.extend_from_slice(&[uv(lo[0], hi[1]), uv(hi[0], hi[1]), uv(hi[0], lo[1]), uv(lo[0], lo[1])]);
        b.rings.push(at..at + 4);
        b.footprints.push(Footprint { rings: b.rings.len() - 1..b.rings.len(), height: 10.0, min_height: base, colour: None, design: Default::default() });
    }
    Plan::new(TILE, &b)
}

fn drive(log: &mut Log, seconds: usize) {
    // East along north = 0 at 10 m/s.
    for i in 0..=seconds * 10 {
        add_pose(&mut log.poses, i as f64 * 0.1, 0, i as f32, 0.0, 0.0);
    }
}

/// Pose plane = tile metres, `north` metres off.
fn off(north: f64) -> Affine2 {
    Affine2::from_points([0., north], [1., north], [0., 1. + north])
}

fn followed(fit: &mut TileFit, plan: &Plan, at: &Affine2, log: &Log, time: f64) {
    let pose = pose_at(&log.poses, time).unwrap();
    fit.follow(plan, at, Poses::Local(crate::analysis::pose::through(&log.poses, time)), &pose);
}

/// Where each part stands: metres north, NaN when gone.
fn north(fit: &TileFit, parts: usize) -> Vec<f32> {
    (0..parts as u32).map(|i| fit.stands.get(&i).map_or(0., |s| if s.away() { f32::NAN } else { s.target().y })).collect()
}

#[test]
fn a_parked_vehicle_remains_visible_without_moving_the_building() {
    let plan = plan(&[
        ([10., 4.], [25., 14.], 0.),
        ([10., 4.], [25., 14.], 6.), // an upper storey
        ([10., -8.], [25., 3.], 0.), // other side of the yard
    ]);
    let mut fit = TileFit::default();
    let car = |y| Body {
        id: 7, centre: Disc { at: [16., y], along: [1., 0.], radius: 1. },
        half: Vec3::new(2., 0.8, 1.), ground: 0., slack: 0.,
    };
    fit.reveal(&plan, &off(0.), &[car(5.)], 2., None);
    fit.ease(None);
    assert!(fit.fading().eq([0]) && !fit.shifted() && fit.moved().next().is_none());
    assert_eq!(fit.openings.len(), 1);
    assert_eq!(fit.openings[0].weight, 1.);
    let mut texels = [0; 12];
    fit.texels(&mut texels);
    assert_eq!(texels[2], 255); // the house and its shadow are whole
    for i in 0..=120 {
        let t = 2. + f64::from(i) / 60.;
        fit.reveal(&plan, &off(0.), &[], t, Some(1. / 60.));
        fit.ease(Some(1. / 60.));
        assert_eq!(fit.openings[0].weight, 1.);
        let mut next = [0; 12];
        fit.texels(&mut next);
        assert_eq!(texels, next);
    }
    fit.reveal(&plan, &off(0.), &[], 2.1 + KEEP_BAY, Some(0.1));
    assert!((0.8..0.9).contains(&fit.openings[0].weight));
    fit.reveal(&plan, &off(0.), &[], 2.8 + KEEP_BAY, None);
    fit.ease(None);
    assert!(fit.fading().next().is_none());
    fit.restart();
    fit.reveal(&plan, &off(0.), &[car(14.9)], 0., None);
    assert!(fit.openings.is_empty());
    fit.reveal(&plan, &off(0.), &[car(6.), car(6.)], 0.1, None);
    assert_eq!(fit.openings.len(), 1);
    fit.restart();
    assert!(fit.openings.is_empty());
}

#[test]
fn a_distant_box_has_room_to_settle_without_cutting_a_second_door() {
    use crate::analysis::velocity::test_track;
    let plan = plan(&[([18., 4.], [36., 15.], 0.)]);
    let mut fit = TileFit::default();
    let body = |east, x| {
        let pose = PoseSample { east, ..Default::default() };
        let car = test_track(3, 1, x, 5., std::f32::consts::FRAC_PI_2);
        occupied(&pose, [&car].into_iter(), |_| 0.)
    };
    fit.reveal(&plan, &off(0.), &body(0., 29.), 0., None);
    let bay = fit.openings[0];
    fit.reveal(&plan, &off(0.), &body(20., 6.8), 6., Some(0.1));
    assert_eq!(fit.openings.len(), 1);
    assert_eq!(fit.openings[0].centre, bay.centre);
    assert_eq!(fit.openings[0].size, bay.size);
    assert!((3.25..3.7).contains(&bay.size.z));
}

#[test]
fn a_bay_stays_in_the_building_when_the_reports_drift_or_change_id() {
    let mut plan = plan(&[
        ([-3., -3.], [3., 3.], 0.),
        ([-3., 7.], [3., 13.], 0.),
    ]);
    plan.parts[0].height = 3.5;
    let mut fit = TileFit::default();
    let car = |id, y| Body {
        id, centre: Disc { at: [0., y], along: [1., 0.], radius: 1. },
        half: Vec3::new(2., 0.8, 1.), ground: 0., slack: 0.,
    };
    fit.ease(None);
    for i in 1..=180 {
        let time = f64::from(i) / 60.;
        let wobble = 0.5 * time.sin();
        let id = if time < 1. { 3 } else { 11 };
        let vehicles = [car(5, wobble), car(id, 10. + wobble)];
        fit.reveal(&plan, &off(-0.1 * time), &vehicles, time, Some(1. / 60.));
        assert_eq!(fit.openings.len(), 2);
        for (index, o) in fit.openings.iter().enumerate() {
            assert_eq!(o.canopy, index == 0);
            assert!(o.centre.distance(Vec2::Y * (10. * index as f32)) < 0.01);
            assert!((o.weight - (time as f32 / FADE).min(1.)).abs() < 1e-5);
        }
    }
}

#[test]
fn a_wall_moves_aside_just_enough_and_only_what_was_driven_through_goes() {
    let plan = plan(&[
        ([20., 0.5], [30., 12.], 0.),    // over the lane by GPS error
        ([40., 1.5], [50., 15.], 0.),    // beside the car: stays
        ([60., -20.], [70., 20.], 0.),   // right across the road
        ([80., -20.], [90., 20.], 6.),   // a skyway
        ([200., -4.], [210., 4.], 0.),   // not reached live
    ]);
    let mut log = Log::default();
    drive(&mut log, 10);
    let mut fit = TileFit::default();
    for i in 0..=100 {
        followed(&mut fit, &plan, &off(0.), &log, f64::from(i) * 0.1);
        if i == 0 {
            assert!(fit.fresh());
            fit.ease(None);
        }
    }
    let at = north(&fit, 5);
    assert!((at[0] - 0.8).abs() < 0.02 && fit.stands[&0].shift.x.abs() < 0.01, "{at:?}");
    assert!(at[1] == 0. && at[2].is_nan() && at[3] == 0. && at[4] == 0.);
    // It then fades, it doesn't pop, and stays away.
    fit.ease(Some(0.1));
    assert!(fit.fading().eq([2]) && fit.changed && (0.1..0.3).contains(&fit.stands[&2].faded));
    for _ in 0..30 { fit.ease(Some(0.1)); }
    fit.changed = false;
    fit.ease(Some(0.1));
    let mut texels = [0; 20];
    fit.texels(&mut texels);
    assert!(!fit.changed && !fit.fresh() && fit.fading().next().is_none());
    assert_eq!(texels[..4], [128, 160, 255, 0]);
    assert_eq!((texels[10], &texels[12..16]), (0, &STANDING[..]));
}

/// A paused replay at `time` of a drive east along a street that crosses
/// from [`TILE`] into the next, with GPS 5 m too far north and local
/// poses that bend 5 m aside. Only the next tile maps the street. Each
/// arrives some seconds after the seek. Returns where the houses of
/// both stand, and how far north of the truth the map is drawn.
fn loaded(arrival: [f64; 2], time: f64) -> ([Vec<f32>; 2], f64) {
    use crate::analysis::route::{add_fix, geographic};
    use crate::scenery::{snap::{Clock, Observation}, street::Line, Scenery};
    let east = TileId { x: TILE.x + 1, ..TILE };
    // The street runs along north = 0 of the first tile.
    let ground = |e: f64, n: f64| geographic(TILE.center(), 550. + e, n);
    let mut log = Log::default();
    for i in 0..=600 {
        let (e, bend) = (i as f32, 2.8e-5);
        add_pose(&mut log.poses, f64::from(i) * 0.1, 0, e, 0.5 * bend * e * e, bend * e);
        let (lat, lon) = ground(f64::from(i), 5.);
        add_fix(&mut log.route, f64::from(i) * 0.1, lat, lon, 0.);
    }
    let tiles = [(TILE, 550.), (east, 550. - local_position(TILE.center(), east.center()).0)].map(|(id, from)| {
        let from = from as f32;
        // Beside the street and over it by a metre in the first tile,
        // beside it and right across it in the next.
        let houses = [([40., 2.], [60., 12.], 0.), ([90., 0.3], [110., 12.], 0.), ([450., 2.], [470., 12.], 0.), ([500., -9.], [510., 9.], 0.)];
        let houses = houses.map(|(a, b, h): ([f32; 2], [f32; 2], f32)| ([from + a[0], a[1]], [from + b[0], b[1]], h));
        let mut plan = plan(&houses);
        plan.tile = id;
        let at = |e: usize| Vec2::new(from + e as f32, 0.);
        (id, plan, (0..if id == TILE { 0 } else { 60 }).map(|i| Line { ends: [at(i * 10), at(i * 10 + 10)], oneway: false, raised: false, residential: false }).collect::<Vec<_>>())
    });
    let pose = pose_at(&log.poses, time).unwrap();
    let poses = Poses::Local(crate::analysis::pose::through(&log.poses, time));
    let (mut scenery, mut driven, mut fits) = (Scenery::offline(), Driven::default(), [TileFit::default(), TileFit::default()]);
    for i in 0..500 {
        let now = f64::from(i) * 0.04;
        scenery.look_ahead(&log, time);
        scenery.begin_replay(time, now * 1000., true);
        let geo = scenery.geo(&log.route, poses, Some(&pose), time).unwrap();
        for (_, (id, _, lines)) in arrival.iter().zip(&tiles).filter(|(t, _)| now >= **t) { scenery.survey(*id, lines, &log, |_| Some([[-0.1, 0.1]; 2])); }
        scenery.settle(&log.route, &pose, time, None);
        driven.follow(&log, Some((scenery.solutions(), Nudge::default())), &geo, &pose, |p| scenery.at_rest(&log.route, p));
        for (k, fit) in fits.iter_mut().enumerate().filter(|(k, _)| now >= arrival[*k]) { fit.settle(&tiles[k].1, &driven, true); }
        scenery.step_snap(time, now * 1000., 1., Observation::measured(None, scenery.road), Clock::Replay);
    }
    let geo = scenery.geo(&log.route, poses, Some(&pose), time).unwrap();
    let shown = local_position(TILE.center(), geo.ground(pose.east, pose.north));
    (fits.map(|f| north(&f, 2)), shown.1)
}

#[test]
fn a_paused_recording_ends_alike_whatever_order_its_tiles_arrive_in() {
    for time in [5., 45.] {
        let (at_once, shown) = loaded([0., 0.], time);
        assert!(shown.abs() < 0.5, "{time}: drawn {shown} m off");
        let [near, far] = &at_once;
        assert!(near[0] == 0. && (near[1] - 1.).abs() < 0.3 && far[0] == 0. && far[1].is_nan(), "{at_once:?}");
        // Long after the map may still glide into place, too.
        for arrival in [[0., 2.], [2., 0.], [0., 12.], [12., 0.], [12., 12.]] {
            let (stands, drawn) = loaded(arrival, time);
            assert!((drawn - shown).abs() < 0.01, "{time} {arrival:?}: drawn {:.2} m elsewhere", drawn - shown);
            let alike = |a: &f32, b: &f32| (a - b).abs() < 1e-3 || a.is_nan() && b.is_nan();
            assert!(stands.iter().flatten().zip(at_once.iter().flatten()).all(|(a, b)| alike(a, b)), "{time} {arrival:?}: {stands:?} {at_once:?}");
        }
    }
}

#[test]
fn by_gps_alone_a_playing_recording_keeps_what_it_learned() {
    use crate::analysis::route::{add_fix, geographic};
    let plan = plan(&[([20., 0.3], [30., 15.], 0.)]);
    let mut log = Log::default();
    for i in 0..=100 {
        let (lat, lon) = geographic(TILE.center(), f64::from(i), 0.);
        add_fix(&mut log.route, f64::from(i) * 0.1, lat, lon, 0.);
    }
    let pose = PoseSample::of(&log.route[50]);
    let geo = crate::scenery::Scenery::offline().geo(&log.route, Poses::Gps(&log.route), Some(&pose), 5.).unwrap();
    let (mut fit, mut driven) = (TileFit::default(), Driven::default());
    let mut stand = |right: f64, cut: bool| {
        driven.follow(&log, None, &geo.corrected(right, 0., 0.), &pose, |_| None);
        fit.settle(&plan, &driven, cut);
        north(&fit, 1)[0]
    };
    let first = stand(0., false);
    assert!((first - 1.).abs() < 0.05, "{first}");
    // The map moves left of the car, so the car drives further right.
    assert_eq!(stand(-0.3, false), first);
    assert_eq!(stand(-1., false), first);
    assert_eq!(stand(-1.6, true), 0.);
}

#[test]
fn walls_never_return_when_the_registration_or_the_live_window_moves() {
    let plan = plan(&[([20., 2.], [30., 15.], 0.)]);
    let mut log = Log::default();
    drive(&mut log, 5);
    let mut fit = TileFit::default();
    // The first registration has the road 2 m further north.
    followed(&mut fit, &plan, &off(2.), &log, 4.);
    let moved = north(&fit, 1)[0];
    assert!((moved - 1.3).abs() < 0.02);
    followed(&mut fit, &plan, &off(0.), &log, 4.2);
    fit.renew();
    followed(&mut fit, &plan, &off(0.), &log, 4.4);
    assert_eq!(north(&fit, 1), [moved]);
    followed(&mut fit, &plan, &off(2.5), &log, 4.6);
    assert!((north(&fit, 1)[0] - 1.8).abs() < 0.02);
}

#[test]
fn a_pose_gap_hides_the_poses_before_it() {
    let plan = plan(&[([20., -2.], [30., 0.5], 0.)]);
    let mut log = Log::default();
    drive(&mut log, 5);
    log.poses[40].gap = true;
    let mut fit = TileFit::default();
    followed(&mut fit, &plan, &off(0.), &log, 5.);
    assert_eq!(north(&fit, 1), [0.]);
}

#[test]
fn only_traffic_that_keeps_passing_moves_a_wall() {
    use crate::analysis::velocity::test_track;
    let plan = plan(&[([12., 4.], [24., 12.], 0.), ([12., -20.], [24., -4.6], 0.)]);
    let pose = PoseSample::default();
    let after = |seconds: f64, kmh: f32, y: f32| {
        let mut log = Log::default();
        for i in 0..=(seconds * 10.) as usize {
            log.speed.push(i as f64 * 0.1, kmh);
            log.motion.push(i as f64 * 0.1, Default::default());
        }
        let car = [Track { vx: 0., vy: 0., ..test_track(1, 1, 18., y, 0.) }];
        let mut fit = TileFit::default();
        for i in 1..=(seconds * 10.) as usize {
            let time = i as f64 * 0.1;
            fit.traffic(&plan, &off(0.), &traffic(&log, &pose, &car, time), time, 0.1);
        }
        north(&fit, 2)
    };
    // Its side reaches 0.9 m into the first wall.
    assert_eq!(after(0.5, 30., 4.), [0.; 2]);
    assert!((after(2., 30., 4.)[0] - 1.2).abs() < 0.15);
    assert_eq!(after(2., 30., 8.), [0.; 2]);
    assert!(after(6., 30., 8.)[0].is_nan());
    // A parked one is in the drive, a carport or a garage.
    assert_eq!([after(6., 0., 4.), after(6., 0., 8.)], [[0.; 2]; 2]);
}

#[test]
fn lanes_guessed_in_a_turn_move_nothing() {
    use crate::log::LanePoint;
    let plan = plan(&[([12., 4.], [40., 30.], 0.)]);
    let mut log = Log::default();
    drive(&mut log, 1);
    for y in [5., 6.75, 3.25] {
        for x in [0., 14.] { log.lanes.points.push(LanePoint { x, y, dx: 14., dy: 0. }); }
    }
    log.lanes.packets.stage(crate::log::Lane { ego: true, start: 0, len: [2; 3], styles: [4, 6] }).unwrap();
    log.lanes.packets.commit(1., ());
    let mut fit = TileFit::default();
    followed(&mut fit, &plan, &off(0.), &log, 1.);
    assert!(fit.stands.is_empty());
}

#[test]
fn an_engaged_plan_moves_a_wall_but_never_removes_it() {
    use crate::log::{Forecast, FORECAST_POINTS, FORECAST_STRIDE};
    let mut log = Log::default();
    drive(&mut log, 1);
    let mut data = [0; FORECAST_POINTS * FORECAST_STRIDE];
    for (i, row) in data.chunks_exact_mut(FORECAST_STRIDE).enumerate() { row[0] = i as i16 * 100; }
    log.forecasts.push(1., Forecast { duration: 4., data });
    let plan = plan(&[([16., 0.5], [20., 9.], 0.), ([13., -9.], [15., 9.], 0.), ([27., 0.], [35., 7.], 0.)]);
    let after = |time| {
        let mut fit = TileFit::default();
        fit.plan(&plan, &off(0.), &planned(&log, Poses::Local(&log.poses), time, None, |_| false));
        north(&fit, 3)
    };
    let at = after(1.);
    assert!((at[0] - 0.8).abs() < 0.05 && at[1] == 0. && at[2] == 0., "{at:?}");
    assert_eq!(after(1.2), [0.; 3]);
}

#[test]
fn a_forward_plan_clears_the_full_bumper_sweep_without_rewriting_the_drive() {
    use crate::analysis::clearance::Footprint as BodySize;
    use crate::log::{ape::DRIVE, Forecast, FORECAST_POINTS, FORECAST_STRIDE};
    let mut log = Log::default();
    drive(&mut log, 1);
    log.gears.push(1., DRIVE);
    let mut data = [0; FORECAST_POINTS * FORECAST_STRIDE];
    for (i, row) in data.chunks_exact_mut(FORECAST_STRIDE).enumerate() {
        row[0] = (i * 2300 / (FORECAST_POINTS - 1)) as i16;
    }
    log.forecasts.push(1., Forecast { duration: 3., data });
    let body = BodySize { front: -4., rear: 1., half_width: 1.1, wheelbase: 3., mirrors: [0.; 2] };
    let ahead = planned(&log, Poses::Local(&log.poses), 1., Some(body), |_| false);
    let plan = plan(&[
        ([25., -1.], [29., 9.], 0.), // beyond 12 m and over the centreline
        ([37., 0.4], [38., 9.], 0.), // only the bumper reaches it
        ([25., -1.], [29., 9.], 6.), // skyway
        ([46., -1.], [48., 9.], 0.), // beyond the plan
    ]);
    let mut fit = TileFit::default();
    fit.plan(&plan, &off(0.), &ahead);
    fit.ease(None);
    let at = north(&fit, 4);
    assert!((at[0] - 2.4).abs() < 0.02 && (at[1] - 1.).abs() < 0.02, "{at:?}");
    assert_eq!(&at[2..], &[0., 0.]);
    assert!(fit.shifted());
    fit.drive(&plan, Vec2::new(27., 0.), Vec2::Y);
    fit.plan(&plan, &off(0.), &Ahead::default());
    fit.ease(None);
    let at = north(&fit, 4);
    assert!((at[0] - 2.3).abs() < 0.02 && at[1] == 0., "{at:?}");
}

#[test]
fn only_parallel_painted_edges_bracketing_the_plan_widen_it() {
    use crate::log::{Lane, LanePoint};
    let plan = plan(&[([24., -8.], [30., -0.5], 0.)]);
    let after = |styles, offset: f32, slope: f32, stamp, stripes: [bool; 2]| {
        let mut log = Log::default();
        drive(&mut log, 1);
        for y in [2.4, -2.6] {
            for x in [0., 30.] {
                log.lanes.points.push(LanePoint { x, y: y + offset + (x - 15.) * slope, dx: 30., dy: slope * 30. });
            }
        }
        log.lanes.packets.stage(Lane { ego: true, start: 0, len: [0, 2, 2], styles }).unwrap();
        log.lanes.packets.commit(stamp, ());
        let mut ahead = Ahead { sweep: vec![Disc { at: [25., 0.], along: [1., 0.], radius: HALF }], ..Default::default() };
        painted_lane(&log, Poses::Local(&log.poses), 1., &mut ahead, |p| stripes[usize::from(p[1] < 0.)]);
        let mut fit = TileFit::default();
        fit.plan(&plan, &off(0.), &ahead);
        north(&fit, 1)[0]
    };
    assert!((after([4, 4], 0., 0., 1., [false; 2]) + 2.4).abs() < 0.02);
    assert!((after([4, 6], 0., 0., 1., [false; 2]) + 2.4).abs() < 0.02);
    assert!((after([4, 0], 0., 0., 1., [true; 2]) + 2.4).abs() < 0.02);
    for shifted in [after([4, 0], 0., 0., 1., [true, false]), after([4, 0], 0., 0., 1., [false; 2]), after([4, 4], 2., 0., 1., [false; 2]),
                    after([4, 4], 0., 0.5, 1., [false; 2]), after([4, 4], 0., 0., 0.7, [false; 2])] {
        assert!((shifted + 0.8).abs() < 0.02);
    }
}

#[test]
fn only_a_matching_street_extends_clearance_past_the_bumper() {
    use crate::scenery::street::Line;
    let mut plan = plan(&[([30., -8.], [34., -1.], 0.)]);
    let disc = |x| Disc { at: [x, 0.], along: [1., 0.], radius: 2.5 };
    let ahead = Ahead { sweep: vec![disc(25.)], further: vec![disc(30.), disc(31.)] };
    let mut shifted = |a: [f32; 2], b: [f32; 2], raised| {
        plan.streets = vec![Line { ends: [a.into(), b.into()], raised, residential: true, oneway: false }];
        let mut fit = TileFit::default();
        fit.plan(&plan, &off(0.), &ahead);
        north(&fit, 1)[0]
    };
    assert!((shifted([0., 1.], [40., 1.], false) + 1.8).abs() < 0.02);
    assert_eq!(shifted([0., 1.], [40., 1.], true), 0.);
    assert_eq!(shifted([31., -8.], [31., 8.], false), 0.);
    assert_eq!(shifted([0., 5.], [40., 5.], false), 0.);
}

#[test]
fn a_canopy_over_the_road_goes_and_a_house_beside_it_stays() {
    use crate::analysis::open_road::{tests::scans, OpenRoad};
    // Road from 4 m left to 10 m right of the car, driving east.
    let log = scans(6., |right, ahead| (-4.0..10.).contains(&right) && ahead > -20.);
    let plan = plan(&[
        ([50., -14.], [62., -4.], 0.),  // a canopy, road under half of it
        ([50., 2.], [62., 16.], 0.),    // a house 2 m into it by a poor registration
        ([70., -20.], [82., -4.], 6.),  // a skyway
    ]);
    let mut fit = TileFit::default();
    let mut open = OpenRoad::default();
    let mut went = None;
    for i in 0..=60 {
        let time = f64::from(i) * 0.1;
        let car = pose_at(&log.poses, time).unwrap();
        open.each(&log, time, |scan| fit.under(&plan, &off(0.), [car.east, car.north], false, |p| scan.at(p)));
        if north(&fit, 3)[0].is_nan() { went.get_or_insert(time); }
        assert!(north(&fit, 3)[1..] == [0.; 2], "{time}");
    }
    // Within reach from 1.5 s on, and then eight scans.
    assert!((2.8..3.4).contains(&went.unwrap()), "{went:?}");
    let mut settled = TileFit::default();
    settled.under(&plan, &off(0.), [30., 0.], true, |p| Some(p[1] > -10.));
    assert!(north(&settled, 3)[0].is_nan());
    // The map calls this one a roof: the car drives under it.
    let mut plan = plan;
    plan.parts[0].design.usage = crate::scenery::mvt::overture::Use::Canopy;
    let mut fit = TileFit::default();
    fit.under(&plan, &off(0.), [30., 0.], true, |p| Some(p[1] > -10.));
    assert!(north(&fit, 3)[0] == 0. && fit.outline(&plan, 0).is_none());
}

#[test]
fn affine_round_trips() {
    let a = Affine2::from_points([3.0, 4.0], [3.0, 5.0], [2.0, 4.0]);
    assert_eq!(a.apply([1.0, 0.0]), [3.0, 5.0]);
    let inv = a.inverse().unwrap();
    let p = inv.apply(a.apply([7.0, -2.0]));
    assert!((p[0] - 7.0).abs() < 1e-9 && (p[1] + 2.0).abs() < 1e-9);
    assert!(Affine2::from_points([0.0; 2], [0.0; 2], [1.0, 1.0]).inverse().is_none());
}

#[test]
fn angled_wall_uses_disc_tangency_and_both_endpoints() {
    let (a, b) = (Vec2::new(1., -2.), Vec2::new(5., 2.));
    assert!((contact(a, b, 0., 1.) - (3. - 2_f32.sqrt())).abs() < 1e-5);
    assert_eq!(contact(b, a, -2., 1.), 0.);
    assert_eq!(contact(a, b, 3., 1.), 5.);
    assert!(contact(a, b, 4., 1.).is_infinite());
    assert_eq!(contact(a, Vec2::new(3., -2.), -2., 0.5), 0.5);
}

#[test]
fn cover_follows_settled_tiles() {
    let bounds = super::super::buildings_mesh::tile_bounds(TILE);
    assert!(bounds.0[0] < -500.0 && bounds.1[1] > 500.0);
    let mut cover = Cover::default();
    // Tile centre at pose (1000, 0).
    let at = |e: f64| Affine2::from_points([-e, 0.0], [1.0 - e, 0.0], [-e, 1.0]);
    cover.set(vec![(TILE, at(1000.0), bounds)]);
    assert!(cover.covers(1000.0, 0.0) && !cover.covers(-1000.0, 0.0));
    let v = cover.version;
    cover.set(vec![(TILE, at(1000.5), bounds)]);
    assert_eq!(cover.version, v);
    cover.set(vec![(TILE, at(1010.0), bounds)]);
    cover.set(vec![]);
    assert_eq!(cover.version, v + 2);
    assert!(!cover.covers(1000.0, 0.0));
}

#[test]
fn a_lane_correction_survives_passing_the_corner_but_not_a_seek() {
    let plan = plan(&[([20., -9.], [30., -0.5], 0.)]);
    let mut fit = TileFit::default();
    let at = |x, radius| Ahead {
        sweep: vec![Disc { at: [x, 0.], along: [1., 0.], radius }],
        ..Default::default()
    };
    fit.plan(&plan, &off(0.), &at(25., 2.5));
    let clear = north(&fit, 1);
    assert!((clear[0] + 2.3).abs() < 0.02);
    // Only the distant end of the forecast is close to the house.
    let mut brief_gap = at(0., HALF);
    brief_gap.sweep.extend(at(23., HALF).sweep);
    fit.plan(&plan, &off(0.), &brief_gap);
    assert_eq!(north(&fit, 1), clear);
    fit.plan(&plan, &off(0.), &at(31., HALF));
    assert_eq!(north(&fit, 1), clear);
    fit.plan(&plan, &off(0.), &at(45., HALF));
    assert_eq!(north(&fit, 1), [0.]);
    fit.plan(&plan, &off(0.), &at(25., 2.5));
    fit.version = 1;
    fit.restart();
    assert_eq!(north(&fit, 1), [0.]);
}

#[test]
fn tunnel_clears_a_corner_between_sections_before_the_first_draw() {
    let plan = plan(&[
        ([1.9, 3.8], [2.1, 8.], 0.), // outside both end discs
        ([1.9, -8.], [2.1, -4.1], 0.), // clear of the lining
        ([-3., -3.], [0., 3.], 0.),
    ]);
    let tube = Tube { half: 4., line: vec![[0., 0.], [4., 0.]] };
    let mut fit = TileFit::default();
    fit.bury(&plan, &off(0.), 1, &[tube]);
    fit.ease(Some(1. / 60.));
    let mut texels = [0; 12];
    fit.texels(&mut texels);
    assert_eq!([texels[2], texels[6], texels[10]], [0, 255, 0]);
}
