use super::*;

#[test]
fn seek_discards_the_last_location_and_bounds_the_wait_for_tiles() {
    let mut s = Snap::default();
    let fix = Estimate { right: 4., yaw: 0.02, confidence: 1. };
    s.step(10., 0., 1., Observation::Street(fix), Clock::Replay);
    s.begin_replay(18., 200., true);
    assert_eq!((s.right, s.yaw), (0., 0.));
    s.step(18., 200., 1., Observation::Between, Clock::Replay);
    assert!(s.preparing());
    // Shown by GPS from here. A late fix glides in, then holds still.
    s.begin_replay(18., 200. + PREPARE_MS, true);
    assert!(!s.preparing() && s.acquiring());
    s.step(18., 600., 1., Observation::Street(fix), Clock::Replay);
    assert!(s.right > 0. && s.right < 3.);
    for i in 0..40 {
        s.begin_replay(18., 620. + 50. * f64::from(i), true);
        s.step(18., 620. + 50. * f64::from(i), 1., Observation::Between, Clock::Replay);
    }
    assert!((s.right - 4.).abs() < 0.03 && !s.acquiring());
    s.begin_replay(5., 3700., true);
    s.step(5., 3800., 1., Observation::Street(fix), Clock::Replay);
    assert!(!s.preparing());
    assert_eq!(s.right, 4.);
    s.begin_replay(12., 3900., true);
    s.begin_replay(12.01, 3910., false);
    assert!(!s.acquiring());
    s.begin_replay(30., 4000., true);
    s.begin_replay(30., 4000. + ACQUIRE_MS, true);
    assert!(!s.acquiring(), "without tiles the wait ends");
}

#[test]
fn a_paused_seek_waits_for_nearby_streets_but_never_blocks_playback() {
    let mut s = Snap::default();
    let fix = Estimate { right: 1., yaw: 0., confidence: 1. };
    s.begin_replay(10., 0., true);
    s.waiting_for_map = true;
    s.step(10., 100., 1., Observation::Street(fix), Clock::Replay);
    s.begin_replay(10., PREPARE_MS + 10., true);
    assert!(s.preparing());
    s.waiting_for_map = false;
    s.begin_replay(10., 600., true);
    assert!(!s.preparing());
    s.begin_replay(30., 1000., true);
    s.waiting_for_map = true;
    s.begin_replay(30., 1000. + MAP_MS, true);
    assert!(!s.preparing());
    s.begin_replay(50., 4000., true);
    s.waiting_for_map = true;
    s.begin_replay(50.01, 4010., false);
    assert!(!s.preparing());
}

#[test]
fn a_paused_map_comes_to_rest() {
    for street in [Some(Estimate { right: 0., yaw: 0., confidence: 0.75 }), None] {
        let mut s = Snap { solved: true, ..Snap::default() };
        let seen = || street.map_or(Observation::Between, Observation::Street);
        s.step(10., 0., 1., seen(), Clock::Replay);
        s.step(10.1, 100., 1., seen(), Clock::Replay);
        s.rebase(3., -1.5, 0.02);
        for i in 0..480 {
            s.step(10.1, 100. + f64::from(i) * 1000. / 60., 1., seen(), Clock::Replay);
        }
        assert_eq!((s.right, s.forward, s.yaw), (0., 0., 0.), "{street:?}");
    }
}

#[test]
fn a_late_match_uses_the_same_ground_at_rest_and_at_any_refresh_rate() {
    let road = Estimate { right: 3., yaw: 0.04, confidence: 1. };
    let follow = |hz: i32| {
        let mut s = Snap::default();
        s.advance(0., 12.);
        s.step(0., 0., 1., Observation::Between, Clock::Replay);
        for i in 1..=4 * hz {
            let t = f64::from(i) / f64::from(hz);
            s.advance(0., 12. + (t - 2.).max(0.));
            s.step(t, t * 1000., 1., Observation::Street(road), Clock::Replay);
            if t <= 2. { assert_eq!((s.right, s.yaw), (0., 0.)); }
        }
        (s.right, s.yaw)
    };
    let (right, yaw) = follow(10);
    assert!(right > 0. && right <= 0.58 && yaw > 0. && yaw <= 0.00451);
    for hz in [30, 60, 120] {
        let (x, angle) = follow(hz);
        // The pace follows what is left, so the step matters by a hair.
        assert!((x - right).abs() < 0.01 && (angle - yaw).abs() < 1e-6);
    }
}

#[test]
fn a_turn_keeps_the_correction_on_the_ground() {
    let mut s = Snap::default();
    let fix = Estimate { right: 3., yaw: 0., confidence: 1. };
    s.turn(0.4);
    s.step(1., 0., 1., Observation::Street(fix), Clock::Replay);
    // Left by 90°: what was on our right is now behind.
    for i in 1..=90 {
        s.turn(0.4 + f64::from(i).to_radians());
    }
    assert!(s.right.abs() < 1e-9 && (s.forward + 3.).abs() < 1e-9);
    assert!(matches!(s.tracking, Tracking::Locked(e, _) if e.right.abs() < 1e-9));
    // The new street measures across, and keeps what lies along it.
    s.step(1.5, 100., 1., Observation::Street(Estimate { right: 1., ..fix }), Clock::Replay);
    assert!(s.right > 0.1 && s.forward < -2.9);
}

#[test]
fn map_places_once_then_moves_only_with_replay_time() {
    let mut s = Snap::default();
    let road = Estimate { right: 2., yaw: 0.04, confidence: 1. };
    let turn = Estimate { right: 3.4, yaw: -0.04, ..road };
    s.step(1., 0., 1., Observation::Between, Clock::Replay);
    s.step(1., 500., 1., Observation::Street(road), Clock::Replay);
    s.step(1., 900., 1., Observation::Street(turn), Clock::Replay);
    s.step(1., 5000., 1., Observation::Between, Clock::Replay);
    assert_eq!((s.right, s.yaw), (road.right, road.yaw));
    s.step(1.1, 6000., 1., Observation::Between, Clock::Replay);
    assert!((2.0..2.071).contains(&s.right) && (0.039..0.04).contains(&s.yaw));
    s.step(20., 6500., 1., Observation::Street(turn), Clock::Replay);
    assert_eq!((s.right, s.yaw), (turn.right, turn.yaw));

    let mut moving = Snap::default();
    moving.step(1., 0., 1., Observation::Between, Clock::Replay);
    moving.step(1.1, 100., 1., Observation::Street(road), Clock::Replay);
    assert!((0.0..0.08).contains(&moving.right));
    assert!((0.0..0.001).contains(&moving.yaw));
}

#[test]
fn a_street_that_keeps_saying_so_moves_the_map_within_seconds() {
    let (held, drifted) = (Estimate { right: 0., yaw: 0., confidence: 0.75 }, Estimate { right: 3., yaw: 0., confidence: 0.75 });
    let mut s = Snap::default();
    let mut look = |t: f64, e| { s.step(t, t * 1000., 1., Observation::Street(e), Clock::Replay); s.right };
    for i in 0..8 { look(f64::from(i) * 0.25, held); }
    for i in 0..3 { assert_eq!(look(2. + f64::from(i) * 0.25, drifted), 0., "could be another lane"); }
    assert!(look(2.75, drifted) > 0.);
    let mut before = 0.;
    for i in 1..=14 {
        let right = look(2.75 + f64::from(i) * 0.25, drifted);
        assert!(right - before < 1.4 * 0.25 + 1e-9 || i == 1, "no jump");
        before = right;
    }
    assert!(before > 2., "{before}");
}

#[test]
fn street_tracks_a_bend_independently_of_near_or_far_photo_paint() {
    let mut snap = Snap::default();
    let road = Estimate { right: 3., yaw: -0.02, confidence: 0.75 };
    let alias = Estimate { right: -0.2, ..road };
    snap.step(0., 0., 1., Observation::measured(Some(alias), Some(road)), Clock::Wall);
    assert_eq!(snap.tracking, Tracking::Locked(road, None));
    let paint = Estimate { right: 3.2, yaw: 0.01, confidence: 0.8 };
    let turn = Estimate { yaw: 0., ..road };
    snap.step(0.25, 250., 1., Observation::measured(Some(paint), Some(turn)), Clock::Wall);
    assert_eq!(snap.tracking, Tracking::Locked(turn, None));
    snap.step(0.5, 500., 1., Observation::measured(None, Some(alias)), Clock::Wall);
    assert_eq!(snap.tracking, Tracking::Locked(turn, Some((alias, 1))));
}

#[test]
fn snap_settles_holds_and_starts_over_after_a_seek() {
    let mut s = Snap::default();
    let e = Estimate { right: -2.0, yaw: 0.01, confidence: 1.0 };
    s.step(10.0, 0.0, 1.0, Observation::Sample(None), Clock::Wall);
    let mut now = 0.0;
    for k in 0..200 {
        now += 16.0;
        let sample = if k % 16 == 0 { Observation::Sample(Some(e)) } else { Observation::Between };
        s.step(10.0, now, 1.0, sample, Clock::Wall);
        if k == 47 {
            assert_eq!(s.right, 0.0, "three looks don't lock");
        }
        if k == 56 {
            assert!(s.right < -0.4 && s.right > -1.0, "moves smoothly between measurements");
        }
    }
    assert!((s.right + 2.0).abs() < 0.05 && (s.yaw - 0.01).abs() < 0.001 && s.confidence > 0.9, "{s:?}");
    // Without estimates: held, confidence fading.
    let before = s.right;
    s.step(10.5, now + 500.0, 1.0, Observation::Sample(None), Clock::Wall);
    assert!(s.right.abs() > before.abs() * 0.95 && s.confidence < 0.95);
    assert!(s.seen < 1.0 && s.seen > 0.8);
    // A seek or a lost registration starts over.
    s.step(60.0, now + 600.0, 1.0, Observation::Sample(None), Clock::Wall);
    assert_eq!((s.right, s.yaw, s.confidence), (0.0, 0.0, 0.0));
    // Nothing moves until LOCK estimates agree.
    for k in 1..LOCK {
        s.step(60.0 + 0.1 * f64::from(k), now + 600.0 + 100.0 * f64::from(k), 1.0, Observation::Sample(Some(e)), Clock::Wall);
        assert_eq!(s.right, 0.0);
    }
    s.step(60.4, now + 1000.0, 1.0, Observation::Sample(Some(e)), Clock::Wall);
    assert!(s.right < 0.0);
    let mut lone = Snap::default();
    lone.step(1.0, 0.0, 1.0, Observation::Sample(None), Clock::Wall);
    for (k, right) in [3.0, -3.0, 3.0, -3.0].into_iter().enumerate() {
        lone.step(1.0, 100.0 * (k + 1) as f64, 1.0, Observation::Sample(Some(Estimate { right, ..e })), Clock::Wall);
    }
    assert_eq!(lone.right, 0.0, "disagreeing estimates never move it");
    assert!(lone.seen == 1.0 && lone.confidence == 0.0, "markings seen, not locked: {lone:?}");
    s.step(60.5, now + 1100.0, 0.1, Observation::Sample(Some(e)), Clock::Wall);
    assert_eq!(s.right, 0.0);
}

#[test]
fn a_lock_resists_a_lane_over_and_resumes_after_a_miss() {
    let e = Estimate { right: -2.0, yaw: 0.0, confidence: 1.0 };
    let other = Estimate { right: 1.5, ..e };
    let mut s = Snap::default();
    let mut now = 0.0;
    let mut look = |s: &mut Snap, found: Option<Estimate>| {
        now += 250.0;
        s.step(5.0, now, 1.0, Observation::Sample(found), Clock::Wall);
    };
    for _ in 0..20 {
        look(&mut s, Some(e));
    }
    assert!((s.right + 2.0).abs() < 0.05, "{s:?}");
    for _ in 1..SWITCH {
        look(&mut s, Some(other));
    }
    assert!((s.right + 2.0).abs() < 0.05, "a brief rival is ignored: {s:?}");
    look(&mut s, None);
    look(&mut s, Some(e));
    assert!(matches!(s.tracking, Tracking::Locked(..)), "one agreeing look resumes: {s:?}");
    for _ in 0..SWITCH + 8 {
        look(&mut s, Some(other));
    }
    assert!((s.right - 1.5).abs() < 0.05, "a lasting one wins: {s:?}");
}

#[test]
fn stored_nudges_round_trip_bounded() {
    let n = Nudge { right: 1.5, forward: -0.25, yaw: 0.01 };
    assert_eq!(Nudge::parse(&n.to_string()), Some(n));
    assert_eq!(Nudge::parse("100,0,1"), Some(Nudge { right: NUDGE_SHIFT, forward: 0.0, yaw: NUDGE_TURN }));
    for bad in ["1,2", "x,y,z", "NaN,0,0", "1,2,3,4", ""] {
        assert_eq!(Nudge::parse(bad), None, "{bad}");
    }
}
