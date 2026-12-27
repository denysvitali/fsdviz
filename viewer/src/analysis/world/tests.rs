use super::lanes::{crossing, register};
use super::*;
use crate::analysis::pose::relative;
use crate::analysis::route::add_pose;
use crate::analysis::velocity::test_track;
use crate::log::{Lane, LanePoint, Motion, ObsPoint};

fn packet(log: &mut Log, t: f64, shift: f32) {
    let start = log.lanes.points.len() as u32;
    for y in [0., 2., -2.] {
        for x in [-15., 40.] {
            log.lanes.points.push(LanePoint { x, y: y + shift, dx: 55., dy: 0. });
        }
    }
    log.lanes.packets.stage(Lane { ego: true, start, len: [2; 3], styles: [4, 6] }).unwrap();
    log.lanes.packets.commit(t, ());
}

fn drive(log: &mut Log, range: std::ops::Range<usize>) {
    for i in range {
        let t = i as f64 * 0.1;
        add_pose(&mut log.poses, t, 0, i as f32, 0., 0.);
        if !(35..43).contains(&i) {
            packet(log, t, if i == 28 { 4. } else { 0. });
        }
    }
}

fn at(log: &Log, w: &mut World, i: usize) -> Section {
    let mut out = None;
    assert!(w.section(log, log.poses[i].time, &mut out));
    out.unwrap()
}

#[test]
fn preparing_replay_never_shows_later_observations_or_changes_a_seek() {
    let mut log = Log::default();
    drive(&mut log, 0..80);
    let mut world = World::default();
    let mut shown = None;
    for tick in (10..62).chain([17, 18, 45, 24, 25, 70]) {
        let time = tick as f64 * 0.1 + 0.01;
        world.section(&log, time, &mut shown);
        let mut fresh = None;
        World::default().section(&log, time, &mut fresh);
        let expected = fresh.unwrap();
        let current = shown.as_ref().unwrap();
        // Exercise partial, completed and discarded preparation.
        for _ in 0..tick % 7 { world.prepare(&log, time, current); }
        assert_eq!(current.origin, expected.origin);
        assert_eq!(current.samples, expected.samples);
        assert_eq!(current.branches, expected.branches);
    }
}

#[test]
fn a_section_approached_in_steps_is_the_same() {
    let mut log = Log::default();
    drive(&mut log, 0..80);
    let mut world = World::default();
    let mut shown = None;
    world.section(&log, 0.5, &mut shown);
    // The one shown before last is still there.
    for (time, steps) in [(3.01, 3 + LANE_STEPS), (6.01, 3 + LANE_STEPS), (3.01, 0), (7.01, 3 + LANE_STEPS)] {
        assert_eq!((0..20).take_while(|_| !world.approach(&log, time, &shown)).count(), steps, "{time}");
        world.section(&log, time, &mut shown);
        let mut fresh = None;
        World::default().section(&log, time, &mut fresh);
        assert_eq!(shown.as_ref().unwrap().samples, fresh.unwrap().samples);
    }
    // A log that keeps growing isn't started over with every block.
    assert!(!world.approach(&log, 5.01, &shown));
    log.records += 1;
    assert!(world.approach(&log, 5.01, &shown));
}

#[test]
fn a_passed_station_stays_put_through_repeated_poses_and_heading_wrap() {
    let mut route = vec![];
    for (i, d) in [0., 0.5, 1., 1.5, 1.5, 2.5, 2.5, 2.5, 3., 4.].into_iter().enumerate() {
        add_pose(&mut route, i as f64 * 0.02, 1, -d, 0., if i < 5 { 3.1 } else { -3.1 });
    }
    let station = station_pose(&route[..6], 2.);
    assert_eq!(station, station_pose(&route, 2.));
    assert_eq!((station.east, station.meters), (-2., 2.));
    assert!((station.time - 0.09).abs() < 1e-10);
    assert!((station.heading - std::f64::consts::PI).abs() < 1e-8);
}

#[test]
fn dropping_old_poses_preserves_the_road_grid_on_a_bend() {
    let mut log = Log::default();
    for i in 0..=40 {
        let a = i as f32 * 0.01;
        add_pose(&mut log.poses, i as f64 * 0.1, 0, 100. * a.sin(), 100. * (1. - a.cos()), a);
    }
    let full = at(&log, &mut World::default(), 40);
    log.poses.drain(..11);
    let trimmed = at(&log, &mut World::default(), 29);
    assert!(trimmed.samples.iter().any(|s| s.driven));
    for (a, b) in full.samples.iter().zip(&trimmed.samples) {
        assert_eq!(a.pose.meters, b.pose.meters);
        if b.driven {
            assert_eq!(a.pose, b.pose);
            assert!(b.pose.meters >= log.poses[0].meters);
        }
    }
}

#[test]
fn temporal_consensus_suppresses_outliers_and_bridges_occlusion() {
    let mut log = Log::default();
    drive(&mut log, 0..100);
    let mut w = World::default();
    let s = at(&log, &mut w, 32);
    for p in s.samples.iter().filter(|s| (26.0..=42.).contains(&s.pose.meters)) {
        assert_eq!(p.lines.len(), 3);
        assert!(p.lines.iter().all(|l| l.x.abs() <= 2.01 && l.confidence > 0.5));
    }
    let mut cache = Some(s);
    assert!(!w.section(&log, log.poses[32].time, &mut cache));
    assert!(w.section(&log, log.poses[38].time, &mut cache));
}

#[test]
fn streaming_seeking_and_cache_eviction_preserve_anchoring() {
    let mut log = Log::default();
    let mut w = World::default();
    drive(&mut log, 0..25);
    let mut shown = Some(at(&log, &mut w, 24));
    drive(&mut log, 25..1700);
    assert!(!w.section(&log, log.poses[24].time, &mut shown));
    let before = shown.take().unwrap();
    assert!(before.samples.iter().all(|p| !p.driven || p.pose.meters <= 24.));
    for i in (30..1680).step_by(100) {
        assert!(w.section(&log, log.poses[i].time, &mut shown));
        assert!(w.recent.len() <= CACHE);
    }
    for after in [at(&log, &mut w, 24), at(&log, &mut World::default(), 24)] {
        assert_eq!(after.origin, before.origin);
        assert_eq!(after.samples, before.samples);
        assert_eq!(after.branches, before.branches);
    }
}

#[test]
fn far_track_requires_two_unambiguous_observations_and_survives_rewind() {
    let mut log = Log::default();
    for (time, x) in [(0., 109.), (0.2, 105.), (0.28, 103.4), (0.4, 101.)] {
        add_pose(&mut log.poses, time, 0, 0., 0., 0.);
        log.speed.push(time, 0.);
        log.motion.push(time, Motion { steering: 0., longitudinal: 0., lateral: 0., yaw_rate: 0., indicator: None });
        let mut car = test_track(7, 1, x, 12., std::f32::consts::PI);
        car.vx = -20.;
        log.tracks.stage(car).unwrap();
        if time == 0.4 {
            log.tracks.stage(car).unwrap();
        }
        log.tracks.commit(time, ());
    }
    let mut w = World::default();
    let mut shown = None;
    assert!(w.section(&log, 0., &mut shown));
    assert!(shown.as_ref().unwrap().branches.is_empty());
    // The packet at 0.28 is inside the usual decimation interval.
    assert!(w.section(&log, 0.31, &mut shown));
    let legs = shown.as_ref().unwrap().branches.clone();
    assert_eq!(legs.len(), 2);
    assert!(legs.iter().all(|leg| leg.a[1].min(leg.b[1]) - leg.radius > 9.));
    assert!(w.section(&log, 0.4, &mut shown));
    assert_eq!(shown.as_ref().unwrap().branches, legs);
    assert!(w.section(&log, 0., &mut shown));
    assert!(shown.as_ref().unwrap().branches.is_empty());
    assert!(w.section(&log, 0.31, &mut shown));
    assert_eq!(shown.unwrap().branches, legs);
}

#[test]
fn projection_matches_the_pose_transform_on_curves() {
    let axes: Vec<_> = (0..STATIONS).map(|i| {
        let a = i as f64 * 0.04;
        Axes::new(PoseSample { heading: a, east: 50. * a.sin(), north: -50. * a.cos(), meters: i as f64 * STEP, ..Default::default() })
    }).collect();
    let p = axes[50].pose;
    let table = transforms(&axes, &p);
    for (i, &(actual, d)) in table.iter().enumerate() {
        let q = axes[i].pose;
        let expected = relative(Some(&p), Some(&q));
        assert_eq!((actual.dx, actual.dz), (expected.dx, expected.dz));
        assert!((actual.c - expected.c).abs() < 1e-12);
        assert!((actual.s - expected.s).abs() < 1e-12);
        assert_eq!(d, q.meters - p.meters);
    }
}

#[test]
fn lane_intersection_handles_curvature_and_flat_endpoint_tangents() {
    let knots = [
        LanePoint { x: -1., dx: 0., y: 2., dy: 0. },
        LanePoint { x: 9., dx: 0., y: 7., dy: 0. },
    ];
    for z in [-9., -8.99, -3., 0., 1.] {
        let x = crossing(&knots, Relative::default(), z).unwrap();
        assert!((x + 2. + (1. - z) * 0.5).abs() < 0.001);
    }
    assert_eq!(crossing(&knots, Relative::default(), -10.), None);
}

#[test]
fn poses_split_evidence_even_at_identical_world_coordinates() {
    let mut log = Log::default();
    drive(&mut log, 0..30);
    for i in 0..30 {
        add_pose(&mut log.poses, 4. + i as f64 * 0.1, 0, i as f32, 0., 0.);
    }
    let mut w = World::default();
    let s = at(&log, &mut w, 35);
    assert!(s.samples.iter().all(|p| p.lines.is_empty()));
    assert!(s.samples.iter().any(|p| p.driven));
    assert!(log.raster.is_empty() && log.points.packets.is_empty());
}

#[test]
fn traffic_accepts_speed_arriving_after_a_packet_at_the_same_time() {
    let mut log = Log::default();
    let mut world = World::default();
    drive(&mut log, 0..3);
    log.duration = 0.2;
    log.tracks.stage(test_track(1, 1, 14., 0., 0.)).unwrap();
    log.tracks.stage(test_track(2, 1, 8., -3.6, 0.)).unwrap();
    log.tracks.commit(0.2, ());
    at(&log, &mut world, 2);
    assert!(world.traffic.is_empty());

    log.speed.push(0.2, 0.);
    drive(&mut log, 3..5);
    log.duration = 0.4;
    let after = at(&log, &mut world, 4);
    assert!(world.traffic[&0].queue.is_some());
    assert_eq!(after.samples, at(&log, &mut World::default(), 4).samples);
}

#[test]
fn stopped_queue_connects_vehicles_without_inventing_lane_lines() {
    let mut log = Log::default();
    for i in 0..20 {
        let t = i as f64 * 0.1;
        add_pose(&mut log.poses, t, 0, 0., 0., 0.);
        log.speed.push(t, 0.);
        log.tracks.stage(test_track(1, 1, 14., 0., 0.)).unwrap();
        log.tracks.stage(test_track(2, 1, 8., -3.6, 0.)).unwrap();
        log.tracks.stage(test_track(3, 1, 10., 8., std::f32::consts::PI)).unwrap();
        log.tracks.commit(t, ());
    }
    let section = at(&log, &mut World::default(), 10);
    let stations: Vec<_> = section.samples.iter().filter(|s| (0.0..=14.0).contains(&s.pose.meters)).collect();
    assert_eq!(stations.len(), 8);
    for s in stations {
        assert!(s.lines.is_empty());
        assert!(s.extent[1] > 5.0 && s.extent[0] >= -2.25);
    }
}

#[test]
fn distant_rail_and_parallel_traffic_do_not_pave_a_second_carriageway() {
    let mut s = Station {
        driven: true,
        lines: vec![Line { kind: Kind::Solid, x: 7., confidence: 0.9 }],
        ..Default::default()
    };
    let mut votes = Votes::default();
    votes.parallel[1].extend([10.8, 10.9, 11., 11.1]);
    votes.rail[1].push((14.2, 0.8));
    resolve(&mut s, &mut votes);
    assert_eq!(s.extent[1], 7.5);
    assert!(s.rail[1].is_some());

    // With no solid edge, traffic may still establish the next lane.
    s.lines[0].kind = Kind::Broken;
    resolve(&mut s, &mut votes);
    assert_eq!(s.extent[1], 11.1);
}

#[test]
fn an_outer_dashed_line_can_have_a_lane_before_the_rail() {
    let mut s = Station {
        driven: true,
        lines: [-3.8, 0., 3.7].map(|x| Line { x, kind: Kind::Centre, confidence: 1. }).to_vec(),
        ..Default::default()
    };
    s.lines.push(Line { kind: Kind::Broken, x: -5.7, confidence: 0.9 });
    s.lines.push(Line { kind: Kind::Solid, x: 5.5, confidence: 0.9 });
    let mut votes = Votes::default();
    votes.rail[0].push((-10.3, 0.8));
    resolve(&mut s, &mut votes);
    assert_eq!(s.extent, [-6.2, 6.]);

    // Repeated tracks beyond the dashed divider, but no widening
    // across a solid edge, even with the same traffic on both sides.
    votes.parallel = [vec![9.1; 6], vec![9.1; 6]];
    resolve(&mut s, &mut votes);
    assert_eq!(s.extent, [-9.1, 6.]);

    votes.parallel[0].fill(10.6);
    resolve(&mut s, &mut votes);
    assert!(s.extent[0] > -10.3);
}

#[test]
fn weak_kerb_returns_cannot_move_a_boundary_without_support() {
    let mut s = Station { driven: true, ..Default::default() };
    let mut votes = Votes::default();
    votes.edges[1].extend([2.8, 2.87, 2.91, 3.7]);
    resolve(&mut s, &mut votes);
    assert_eq!(s.extent, [-2.25, 2.25]);
    votes.edges[1].push(2.86);
    resolve(&mut s, &mut votes);
    assert!((2.5..2.9).contains(&s.extent[1]));
}

#[test]
fn lateral_registration_is_bounded_and_preserves_odometry() {
    let mut log = Log::default();
    drive(&mut log, 0..7);
    let mut frames: Vec<_> = log.poses.iter().enumerate().map(|(i, p)| Frame { axes: Axes::new(PoseSample::of(p)), packet: i }).collect();
    frames[3].axes = Axes::new(PoseSample { north: 0.4, heading: 0.01, ..frames[3].axes.pose });
    register(&log, &mut frames);
    let pose = frames[3].axes.pose;
    assert!((0.05..0.35).contains(&pose.north));
    assert!(pose.heading.abs() < 0.01);
    assert_eq!(log.poses[3].north, 0.);
}

#[test]
fn swept_paths_reject_jitter_teleports_and_lateral_sliding() {
    let t = test_track(7, 1, 0., 0., 0.);
    let leg = |b| Branch::sweep(&t, 0., [0., 0.], b, 2.);
    for b in [[0.1, 0.], [10., 0.], [0., 2.], [-2., 0.]] {
        assert!(leg(b).is_none());
    }
    let path = leg([2., 0.]).unwrap();
    assert!(path.a[0] < -1. && path.b[0] > 3. && path.radius > 1.);
}

#[test]
fn wide_queue_needs_repeated_signal_evidence_on_a_multilane_road() {
    let mut s = Station {
        driven: true,
        lines: [-3.5, 0.0].map(|x| Line { x, kind: Kind::Centre, confidence: 1. }).to_vec(),
        ..Default::default()
    };
    let mut votes = Votes { queue: vec![[-5.5, 5.5]; 10], signalled: 1, ..Default::default() };
    resolve(&mut s, &mut votes);
    assert_eq!(s.extent[1], 2.25);
    votes.signalled = 10;
    resolve(&mut s, &mut votes);
    assert_eq!(s.extent[1], 5.5);
}

#[test]
fn parallel_tracks_preserve_a_divided_road_even_with_a_crossing() {
    let mut log = Log::default();
    for i in 0..9 {
        let t = i as f64 * 0.2;
        add_pose(&mut log.poses, t, 0, 5. * i as f32, 0., 0.);
        log.speed.push(t, 90.);
        log.motion.push(t, Motion { steering: 0., longitudinal: 0., lateral: 0., yaw_rate: 0., indicator: None });
        let mut crossing = test_track(1, 1, 25. - 5. * i as f32, 5. - i as f32, std::f32::consts::FRAC_PI_2);
        crossing.vx = -25.;
        crossing.vy = -5.;
        let mut parallel = test_track(2, 1, 3., 12., 0.);
        parallel.vx = 0.;
        log.tracks.stage(crossing).unwrap();
        log.tracks.stage(parallel).unwrap();
        log.tracks.commit(t, ());
    }
    let section = at(&log, &mut World::default(), log.poses.len() - 1);
    assert!(section.branches.len() >= 4);
    let parallel: Vec<_> = section.branches.iter().filter(|b| (b.a[0] - b.b[0]).abs() > 0.01).collect();
    assert!(!parallel.is_empty());
    assert!(parallel.iter().all(|b| b.a[1].min(b.b[1]) - b.radius > 9.));
    assert!(section.samples.iter().all(|s| s.extent[0] > -5.));
}

#[test]
fn repeated_crossings_do_not_crowd_out_a_later_turn() {
    let mut log = Log::default();
    for i in 0..440 {
        let t = i as f64 * 0.2;
        add_pose(&mut log.poses, t, 0, 0., 0., 0.);
        log.speed.push(t, 0.);
        log.motion.push(t, Motion { steering: 0., longitudinal: 0., lateral: 0., yaw_rate: 0., indicator: None });
        let x = if i < 420 { 10. } else { 26. };
        let mut car = test_track(7, 1, x, 10. - (i % 20) as f32, std::f32::consts::FRAC_PI_2);
        car.vx = 0.;
        car.vy = -5.;
        log.tracks.stage(car).unwrap();
        log.tracks.commit(t, ());
    }
    let mut world = World::default();
    let early = at(&log, &mut world, 300);
    assert!(!early.branches.is_empty());
    assert!(early.branches.iter().all(|b| (b.a[0] - 10.).abs() < 0.01));
    let section = at(&log, &mut world, log.poses.len() - 1);
    assert_eq!(at(&log, &mut world, 300).branches, early.branches);
    assert!(at(&log, &mut world, 0).branches.is_empty());
    assert!(section.branches.len() <= 40);
    for x in [10., 26.] {
        assert!(section.branches.iter().any(|b| (b.a[0] - x).abs() < 0.01));
    }
}

#[test]
fn persistent_rails_and_moving_cross_traffic_need_real_support() {
    let mut log = Log::default();
    drive(&mut log, 0..90);
    for f in 0..24 {
        for _ in 0..4 {
            log.edges.stage(ObsPoint { x: f as f32, y: -4., z: 0.72, color: 0 }).unwrap();
        }
    }
    log.edges.commit(0., ());
    for i in 0..12 {
        let t = i as f64 * 0.2;
        log.speed.push(t, 36.);
        log.motion.push(t, Motion { steering: 0., longitudinal: 0., lateral: 0., yaw_rate: 0., indicator: None });
        let mut cross = test_track(6, 1, 20. - 2. * i as f32, 5. - i as f32, std::f32::consts::FRAC_PI_2);
        cross.vx = -10.;
        cross.vy = -5.;
        let mut opposite = test_track(7, 1, 44. - 6. * i as f32, 10., std::f32::consts::PI);
        opposite.vx = -30.;
        log.tracks.stage(cross).unwrap();
        log.tracks.stage(opposite).unwrap();
        log.tracks.commit(t, ());
    }
    let s = at(&log, &mut World::default(), 30);
    assert!(s.samples.iter().filter(|p| p.rail[1].is_some()).count() >= 10);
    assert!(s.samples.iter().any(|p| p.opposing[0].is_some_and(|[l, r]| l <= -10. && r < -5.)));
    assert!(s.branches.len() >= 8);
}

#[test]
fn double_dividers_need_both_sides_and_repeated_observations() {
    let classify = |count: usize, style: u8| {
        let mut log = Log::default();
        let mut frames = vec![];
        for packet in 0..count {
            for side in 0..2 {
                let start = log.lanes.points.len() as u32;
                for x in [-10., 10.] {
                    log.lanes.points.push(LanePoint { x, y: 1.8, dx: 20., dy: 0. });
                }
                let (len, styles) = if side == 0 { ([0, 2, 0], [5, 0]) } else { ([0, 0, 2], [0, style]) };
                log.lanes.packets.stage(Lane { ego: side == 0, start, len, styles }).unwrap();
            }
            log.lanes.packets.commit(packet as f64 * 0.1, ());
            frames.push(Frame { packet, axes: Axes::new(PoseSample::default()) });
        }
        let mut station = Station::default();
        lane_votes(&log, &frames, &frames[0].axes, &mut station, &mut Votes::default());
        assert_eq!(station.lines.len(), 1);
        station.lines[0].kind
    };
    assert_eq!(classify(2, 5), Kind::Solid);
    assert_eq!(classify(4, 4), Kind::Solid);
    assert_eq!(classify(4, 5), Kind::Double);
}

#[test]
fn shared_divider_draws_two_separate_strokes_in_both_road_views() {
    use crate::render::layers::lane_road;
    let samples = (0..4).map(|i| Station {
        pose: PoseSample { east: i as f64 * 2., meters: i as f64 * 2., ..Default::default() },
        lines: vec![Line { x: 1.8, kind: Kind::Double, confidence: 1. }],
        ..Default::default()
    }).collect();
    let section = Section { samples, origin: PoseSample::default(), branches: vec![], revision: 0, through: 0 };
    let mut segments = vec![];
    lane_road::markings(&section, |a, b, _| segments.push((a, b)));
    assert_eq!(segments.len(), 6);
    let chains = lane_road::lines(&section);
    assert_eq!(chains.len(), 2);
    for (i, chain) in chains.iter().enumerate() {
        assert_eq!(chain.len(), 4);
        for (j, w) in chain.windows(2).enumerate() {
            assert_eq!((w[0].0, w[1].0), segments[2 * j + i]);
        }
    }
    assert!((chains[1][0].0[0] - chains[0][0].0[0] - 0.3).abs() < 1e-6);
}
