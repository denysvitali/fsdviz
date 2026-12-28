use super::*;

/// Drives along `line`, as GPS that is off by `off` saw it, in the right lane.
fn drive(line: &[DVec2], lane: f64, off: DVec2, lost: impl Fn(DVec2) -> bool) -> Vec<Place> {
    let mut out = vec![];
    let mut left = 0.;
    for w in line.windows(2) {
        let (length, along) = (w[0].distance(w[1]), (w[1] - w[0]).normalize());
        while left < length {
            let at = w[0] + along * left + DVec2::new(along.y, -along.x) * lane;
            out.push(Place { at: at - off, along, fix: !lost(at), seen: [0; 2] });
            left += STEP;
        }
        left -= length;
    }
    out
}

fn way(line: &[(f64, f64)], half: f64, oneway: bool, kind: Kind) -> Way {
    Way { line: line.iter().map(|p| DVec2::new(p.0, p.1)).collect(), half, lanes: if oneway { [1, 0] } else { [1, 1] }, kind }
}

/// Heights along the way, and whether the storey is right at every place.
fn heights(ways: &[Way], places: &[Place], surfaces: impl Fn(DVec2) -> Option<[f64; 2]> + Copy) -> Vec<f64> {
    (8..places.len()).map(|n| {
        let seen = &places[n.saturating_sub((BACK / STEP) as usize)..n];
        let roads = Roads::new(ways, seen);
        let by = roads.astray(seen, None).expect("on a road");
        roads.storey(seen, by, surfaces).expect("ground").height
    }).collect()
}

/// Down a ramp, below railway tracks 5.5 m up from x 120 to 150, and up again.
fn underpass(p: DVec2) -> Option<[f64; 2]> {
    let ramp = if p.y.abs() < 4.5 { -5.5 * (1. - ((p.x - 135.).abs() - 20.).max(0.) / 55.).max(0.) } else { 0. };
    Some(if (120. ..150.).contains(&p.x) { [ramp, 0.] } else { [ramp, ramp] })
}

#[test]
fn stays_below_the_tracks() {
    for kind in [Kind::Tunnel, Kind::Ground] {
        let ways = [way(&[(-100., 0.), (118., 0.)], 3.5, false, Kind::Ground), way(&[(118., 0.), (152., 0.)], 3.5, false, kind), way(&[(152., 0.), (400., 0.)], 3.5, false, Kind::Ground)];
        for off in [DVec2::ZERO, DVec2::new(3., 4.), DVec2::new(-2., -4.5)] {
            let places = drive(&[DVec2::new(-90., 0.), DVec2::new(300., 0.)], 1.75, off, |p| (115. ..155.).contains(&p.x));
            for (h, p) in heights(&ways, &places, underpass).iter().zip(&places[7..]) {
                let x = p.at.x + off.x;
                let want = underpass(DVec2::new(x, 0.)).unwrap()[0];
                assert!((h - want).abs() < 1., "{kind:?} {off}: {h:.1} instead of {want:.1} at {x:.0}");
            }
        }
    }
}

#[test]
fn a_jump_into_the_middle_finds_the_storey_from_the_way_there() {
    let ways = [way(&[(-100., 0.), (400., 0.)], 3.5, false, Kind::Ground)];
    let places = drive(&[DVec2::new(20., 0.), DVec2::new(136., 0.)], 1.75, DVec2::new(0., 3.), |_| false);
    assert_eq!(heights(&ways, &places, underpass).last().map(|h| h.round()), Some(-6.));
}

#[test]
fn keeps_to_the_bridge_it_drove_onto() {
    // A street 6 m below, from y −4 to 4, passes under ours along y.
    let ground = |p: DVec2| Some(if p.y.abs() < 12. { [if p.y.abs() < 4. { -6. } else { -5. }, 0.] } else { [0., 0.] });
    for kind in [Kind::Bridge, Kind::Ground] {
        let ways = [way(&[(0., -200.), (0., -12.)], 3.5, false, Kind::Ground), way(&[(0., -12.), (0., 12.)], 3.5, false, kind), way(&[(0., 12.), (0., 200.)], 3.5, false, Kind::Ground), way(&[(-200., 0.), (200., 0.)], 3.5, false, Kind::Ground)];
        let places = drive(&[DVec2::new(0., -150.), DVec2::new(0., 150.)], 1.75, DVec2::new(-4., 2.), |_| false);
        assert!(heights(&ways, &places, ground).iter().all(|h| h.abs() < 0.1), "{kind:?}");
    }
}

#[test]
fn takes_the_ramp_beside_the_street_only_when_it_drove_there() {
    // From x 60 on a ramp falls to 5 m, 9 m beside the level street.
    let surface = |p: DVec2| { let h = if p.y < -5. { -5. * ((p.x - 60.) / 80.).clamp(0., 1.) } else { 0. }; Some([h, h]) };
    let ways = [way(&[(-200., 0.), (400., 0.)], 3.5, false, Kind::Ground), way(&[(20., 0.), (55., -9.), (400., -9.)], 2.5, true, Kind::Ground)];
    let off = DVec2::new(1.5, 3.);
    let street = drive(&[DVec2::new(-100., 0.), DVec2::new(250., 0.)], 1.75, off, |_| false);
    assert!(heights(&ways, &street, surface).iter().all(|h| h.abs() < 0.3));
    let ramp = drive(&[DVec2::new(-100., 0.), DVec2::new(20., 0.), DVec2::new(55., -9.), DVec2::new(250., -9.)], 0.3, off, |_| false);
    assert!(heights(&ways, &ramp, surface).last().unwrap() < &-4.);
}

#[test]
fn finds_how_far_gps_is_off_on_roads_with_bends() {
    let circle: Vec<(f64, f64)> = (0..=24).map(|i| { let a = f64::from(i) * std::f64::consts::TAU / 24.; (100. + 14. * a.cos(), 14. * a.sin()) }).collect();
    let ways = [way(&[(-200., 0.), (86., 0.)], 2.6, false, Kind::Ground), way(&circle, 3.2, true, Kind::Ground), way(&[(100., 14.), (100., 200.)], 2.6, false, Kind::Ground)];
    // Into a roundabout, around it and out to the north.
    let mut line = vec![DVec2::new(-120., 0.), DVec2::new(86., 0.)];
    line.extend((13..=30).map(|i| { let a = f64::from(i) * std::f64::consts::TAU / 24.; DVec2::new(100. + 14. * a.cos(), 14. * a.sin()) }));
    line.push(DVec2::new(100., 120.));
    for off in [DVec2::new(3., -3.), DVec2::new(-4., 2.5), DVec2::new(0.5, 4.8)] {
        let places = drive(&line, 1.2, off, |_| false);
        let roads = Roads::new(&ways, &places);
        let by = roads.astray(&places, None).unwrap();
        // Not better than the room a car has in its lane.
        assert!(by.distance(off) < 1.6, "{off}: {by}");
        // And the same from there, step by step.
        assert!(roads.astray(&places, Some(by)).unwrap().distance(by) < 0.3);
    }
}

#[test]
fn off_the_map_nothing_moves() {
    let ways = [way(&[(0., 300.), (400., 300.)], 3.5, false, Kind::Ground)];
    let places = drive(&[DVec2::ZERO, DVec2::new(200., 0.)], 0., DVec2::ZERO, |_| false);
    assert_eq!(Roads::new(&ways, &places).astray(&places, None), None);
    assert_eq!(Roads::new(&ways, &places).storey(&places, DVec2::ZERO, |_| Some([4., 4.])), Some(Storey { height: 4., torn: 0, tunnel: false, inset: DVec2::ZERO }));
}

#[test]
fn stands_in_a_lane_of_a_wide_road_not_at_its_kerb() {
    // Three lanes one way, GPS some metres towards the kerb or away from it.
    let ways = [Way { lanes: [3, 0], ..way(&[(-300., 0.), (400., 0.)], 5.1, true, Kind::Ground) }];
    let lanes = [3.4, 0., -3.4];
    for (lane, off) in [(0, 1.2), (0, -1.4), (1, 1.4), (1, -1.3), (2, 1.3), (2, -1.4)] {
        let places = drive(&[DVec2::new(-200., 0.), DVec2::new(100., 0.)], lanes[lane], DVec2::new(0., off), |_| false);
        let by = Roads::new(&ways, &places).astray(&places, None).unwrap();
        assert!((by.y - off).abs() < 0.25, "{by} instead of {off}");
    }
    // Farther off it takes what the car sees: a lane to either side.
    for off in [3., -3.] {
        let mut places = drive(&[DVec2::new(-200., 0.), DVec2::new(100., 0.)], 0., DVec2::new(0., off), |_| false);
        places.iter_mut().for_each(|p| p.seen = [1, 1]);
        let by = Roads::new(&ways, &places).astray(&places, None).unwrap();
        assert!((by.y - off).abs() < 0.3, "{by} instead of {off}");
    }
}

#[test]
fn no_car_climbs_the_hill_above_its_tunnel() {
    // Underground the wheels stray sideways, by a metre every 40, out of the
    // tube and past what GPS is ever off.
    let ways = [way(&[(0., 0.), (150., 0.)], 3.5, false, Kind::Ground), way(&[(150., 0.), (900., 0.)], 3.5, false, Kind::Tunnel)];
    let ground = |p: DVec2| Some(if p.x < 150. { [0.; 2] } else { [if p.y.abs() < 4. { 0. } else { 60. }, 60.] });
    let mut places = drive(&[DVec2::ZERO, DVec2::new(700., 0.)], 1.6, DVec2::ZERO, |p| p.x > 150.);
    for p in &mut places { p.at.y += (p.at.x - 150.).max(0.) / 40.; }
    let mut off = None;
    let mut was = vec![DVec2::ZERO; places.len()];
    for n in 40..=places.len() {
        // The older ones where the car was found then (world.rs).
        let seen: Vec<Place> = (n.saturating_sub((BACK / STEP) as usize)..n).map(|i| Place { at: places[i].at + was[i.min(n - 2)] - was[n - 2], ..places[i] }).collect();
        let seen = &seen[..];
        let roads = Roads::new(&ways, seen);
        off = roads.astray(seen, off);
        was[n - 1] = off.unwrap();
        let Storey { height: level, torn, .. } = roads.storey(seen, off.unwrap(), ground).unwrap();
        assert!(level.abs() < 0.1 && torn == 0, "{level} at {}", seen.last().unwrap().at);
    }
    assert!((off.unwrap().y + 13.7).abs() < 2., "{off:?}");
    // Where nobody dug the tube, it is nowhere, and not on top.
    let filled = |p: DVec2| Some(if p.x < 150. { [0.; 2] } else { [60.; 2] });
    let seen = &places[..70];
    let Storey { height: level, torn, .. } = Roads::new(&ways, seen).storey(seen, DVec2::ZERO, filled).unwrap();
    assert!(level.abs() < 0.1 && torn > 10, "{level} {torn}");
}

#[test]
fn steering_on_a_long_piece_does_not_change_the_lane_or_storey() {
    for sign in [-1., 1.] {
        let ways = [way(&[(-300., 0.), (300., 0.)], 3.5, false, Kind::Tunnel)];
        let place = Place { at: DVec2::new(0., -1.75 * sign), along: DVec2::from_angle(0.04) * sign, fix: false, seen: [0; 2] };
        let roads = Roads::new(&ways, &[place]);
        let mut spots = vec![];
        roads.spots(place.at, place.along, place.seen, &mut spots);
        assert_eq!(spots[0].at, place.at);
        assert!(roads.storey(&[place], DVec2::ZERO, |_| Some([-6., 0.])).unwrap().tunnel);
    }
}

#[test]
fn a_seek_can_start_ten_metres_beside_a_tunnel() {
    let ways = [way(&[(-200., 0.), (200., 0.)], 2., true, Kind::Tunnel)];
    let drift = DVec2::new(0., 10.);
    let places = drive(&ways[0].line, 0., drift, |_| true);
    let by = Roads::new(&ways, &places).astray(&places, None).unwrap();
    assert!(by.distance(drift) < 0.5, "{by}");
}

#[test]
fn only_the_outer_edges_of_a_tunnel_limit_sideways_drift() {
    let ways = [Way { lanes: [2, 0], ..way(&[(-100., 0.), (100., 0.)], 3.5, true, Kind::Tunnel) }];
    for y in [-3.6_f64, -1.75, 0., 1.75, 3.6] {
        let p = Place { at: DVec2::new(0., y), along: DVec2::X, fix: false, seen: [0; 2] };
        let roads = Roads::new(&ways, &[p]);
        let on = roads.storey(&[p], DVec2::ZERO, |_| Some([0., 6.])).unwrap();
        assert_eq!(p.at + on.inset, DVec2::new(0., y.clamp(-2., 2.)));
    }
}
