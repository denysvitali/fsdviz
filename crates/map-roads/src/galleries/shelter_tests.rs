use super::tests::{plan, site};
use super::*;
use map_core::Polygon;

const OPEN: &str = "tunnel=avalanche_protector avalanche_protector:left=open";

fn footprint(a: P, b: P) -> map_core::Shape {
    let normal = (b - a).normalize().perp() * 0.2;
    Polygon::quad([a + normal, b + normal, b - normal, a - normal]).into()
}

#[test]
fn reversed_surface_roads_keep_the_mapped_side_and_clear_the_shoulders() {
    for reverse in [false, true] {
        let tags = format!("{OPEN} maxheight=5.6 oneway={}", if reverse { "-1" } else { "yes" });
        let (inputs, roads, ground) = site(&[(&tags, -60, 60, 0)], 0.);
        let g = Galleries::new(&inputs, &roads, &ground);
        let [run] = g.shelters() else { panic!("a continuous roof") };
        assert_eq!(roads.roads[run.road].structure, Structure::Ground);
        assert_eq!(run.open_left, !reverse);
        assert!(run.sections.first().unwrap().station < 0.1 && run.sections.last().unwrap().station > 119.9);
        for pair in run.sections.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            assert!(a.open.y > 4.25 && a.wall.y < -4.25);
            assert!(a.station < b.station && a.ceiling >= 405.6);
            assert_eq!((a.open_z, a.wall_z), (400., 400.));
            assert!(footprint(a.open, b.open).and(&roads.asphalt).is_empty());
            assert!(footprint(a.wall, b.wall).and(&roads.asphalt).is_empty());
        }
    }
}

#[test]
fn only_positive_evidence_can_put_a_roof_on_a_surface_road() {
    for (tags, slope, expected) in [
        ("avalanche_protector:left=open", 0., true),
        ("tunnel=avalanche_protector", 0.15, true),
        ("tunnel=avalanche_protector", 0., false),
        ("tunnel=avalanche_protector avalanche_protector:left=closed", 0.15, false),
        ("tunnel=avalanche_protector avalanche_protector:left=open avalanche_protector:right=open", 0.15, false),
        ("tunnel=building_passage avalanche_protector:left=open", 0., false),
        ("tunnel=no avalanche_protector:left=open", 0., false),
        ("tunnel=yes avalanche_protector:left=open", 0., false),
        ("tunnel=avalanche_protector covered=no", 0.15, false),
        ("tunnel=avalanche_protector avalanche_protector=closed", 0.15, false),
        ("tunnel=avalanche_protector avalanche_protector:both=open", 0.15, false),
        ("covered=yes name=Galerie", 0.15, false),
        ("bridge=yes layer=1", 0.15, false),
    ] {
        let (inputs, roads, ground) = site(&[(tags, -60, 60, 0)], slope);
        let g = Galleries::new(&inputs, &roads, &ground);
        assert_eq!(!g.shelters().is_empty(), expected, "{tags}");
        if expected { assert_eq!(g.shelters()[0].open_left, slope == 0.); }
    }
}

#[test]
fn a_roofed_bridge_lands_on_its_own_aprons_above_the_cross_street() {
    let mut inputs = plan(&[
        ("", &[[-120, 0], [-10, 0]]),
        ("tunnel=yes layer=-1 avalanche_protector:left=open", &[[-10, 0], [10, 0]]),
        ("", &[[10, 0], [120, 0]]),
        ("bridge=yes layer=1", &[[10, 10], [-10, 10]]),
        ("highway=tertiary", &[[0, -120], [0, 120]]),
    ]);
    inputs.terrain.heights.fill(400.);
    let (roads, ground) = crate::build(&inputs);
    let g = Galleries::new(&inputs, &roads, &ground);
    let [run] = g.shelters() else { panic!("just the signed carriageway") };
    let d = roads.decks.iter().find(|d| d.roads.contains(&run.road)).unwrap();
    assert_eq!(d.structure, Structure::Bridge);
    assert!(run.open_left && !g.open(d, P::new(0., 4.)));
    assert!(run.sections.first().unwrap().station < 0.1 && run.sections.last().unwrap().station > 19.9);
    for pair in run.sections.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        assert_eq!((a.open_z, a.wall_z), (d.height(a.open), d.height(a.wall)));
        assert!(a.ceiling >= d.height(a.open) + 5.1);
        for strip in [footprint(a.open, b.open), footprint(a.wall, b.wall)] {
            assert!(strip.and(&d.asphalt).is_empty() && strip.minus(&d.outline).is_empty());
        }
    }
}

#[test]
fn a_lower_cross_street_leaves_the_gallery_connected_at_the_bridgehead() {
    let mut inputs = plan(&[
        (OPEN, &[[-100, 0], [-8, 0]]),
        ("bridge=yes layer=1 avalanche_protector:left=open", &[[-8, 0], [8, 0]]),
        ("", &[[8, 0], [100, 0]]),
        ("highway=tertiary width=6 sidewalk=both", &[[0, -100], [0, 100]]),
    ]);
    inputs.terrain.heights.fill(400.);
    let (roads, ground) = crate::build(&inputs);
    let g = Galleries::new(&inputs, &roads, &ground);
    let [approach, bridge] = g.shelters() else { panic!("two linked roofs") };
    let end = approach.sections.last().unwrap();
    let start = bridge.sections.first().unwrap();
    assert!((end.open.x - start.open.x).abs() < 0.1);
    assert!((end.wall.x - start.wall.x).abs() < 0.1);
    assert!(end.open_z - ground.floor(P::ZERO) > 4.);
}

#[test]
fn a_reversed_open_span_does_not_roof_the_rest_of_a_bridge() {
    let bridge = "bridge=yes layer=1";
    let middle = format!("{bridge} {OPEN} oneway=-1 maxheight=5.6");
    let (inputs, roads, ground) = site(&[(bridge, -80, -20, 0), (&middle, -20, 20, 0), (bridge, 20, 80, 0)], 0.);
    let g = Galleries::new(&inputs, &roads, &ground);
    let [run] = g.shelters() else { panic!("one roofed span") };
    assert_eq!(roads.decks.len(), 1);
    assert_eq!(roads.decks[0].structure, Structure::Bridge);
    assert!(!run.open_left);
    assert!(run.sections.first().unwrap().open.x > 19.9 && run.sections.last().unwrap().open.x < -19.9);
    assert!(run.sections.iter().all(|s| s.open.x.abs() < 20. && s.open.y > 0. && s.ceiling >= 405.6));
}

#[test]
fn a_cross_street_or_overpass_interrupts_the_roof() {
    for other in ["highway=secondary", "highway=secondary bridge=yes layer=1"] {
        let inputs = plan(&[(OPEN, &[[-100, 0], [100, 0]]), (other, &[[0, -80], [0, 80]])]);
        let (roads, ground) = crate::build(&inputs);
        let g = Galleries::new(&inputs, &roads, &ground);
        let [before, after] = g.shelters() else { panic!("split at {other}") };
        assert!(before.sections.last().unwrap().open.x < -3.);
        assert!(after.sections[0].open.x > 3.);
    }
}

#[test]
fn a_shallow_fork_at_a_tunnel_mouth_is_still_an_intersection() {
    let road = "highway=primary width=6.4 sidewalk=no shoulder=no";
    let mut inputs = plan(&[
        (&format!("{road} {OPEN}"), &[[-60, 0], [0, 0]]),
        (&format!("{road} tunnel=yes"), &[[0, 0], [70, 6]]),
        ("highway=tertiary width=5.6 sidewalk=no", &[[70, -21], [0, 0]]),
    ]);
    inputs.terrain.heights.fill(400.);
    let (roads, ground) = crate::build(&inputs);
    let g = Galleries::new(&inputs, &roads, &ground);
    let [roof] = g.shelters() else { panic!("one approach") };
    let end = roof.sections.last().unwrap();
    assert!(end.open.x < -3. && end.wall.x < -3., "{end:?}");
}

#[test]
fn a_curving_bridge_clears_its_own_approaches() {
    let road = "highway=secondary width=7.2 sidewalk=both shoulder=no";
    let mut inputs = plan(&[
        (road, &[[-60, 0], [0, 0]]),
        (&format!("{road} bridge=yes avalanche_protector:right=open"), &[[0, 0], [8, 0], [15, 5]]),
        (road, &[[15, 5], [65, 40]]),
    ]);
    inputs.terrain.heights.fill(400.);
    let (roads, ground) = crate::build(&inputs);
    let g = Galleries::new(&inputs, &roads, &ground);
    let [roof] = g.shelters() else { panic!("one bridge roof") };
    let r = &roads.roads[roof.road];
    assert_eq!(r.structure, Structure::Bridge);
    assert!(roof.sections[0].station < 0.1);
    assert!(roof.sections.last().unwrap().station > geom::length(&r.line) - 0.1);
}

#[test]
fn ground_supports_follow_each_triangle_and_stop_at_a_drop() {
    let (inputs, roads, mut ground) = site(&[(OPEN, -80, 80, 1)], 0.);
    for i in 0..ground.heights.len() {
        let p = ground.node(i);
        ground.heights[i] += (p.x * 0.44 + p.y * 0.25).sin();
    }
    let g = Galleries::new(&inputs, &roads, &ground);
    let [run] = g.shelters() else { panic!("a continuous slope") };
    for pair in run.sections.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        for (p, q, za, zb) in [(a.open, b.open, a.open_z, b.open_z), (a.wall, b.wall, a.wall_z, b.wall_z)] {
            assert!((ground.floor((p + q) / 2.) - (za + zb) / 2.).abs() < 1e-5);
        }
    }
    let bank = Polygon::rectangle([P::new(-10., -12.), P::new(10., -3.)]);
    let low = (0..ground.heights.len()).map(|i| (i, 392.)).collect();
    ground.cuts.push(map_core::Cut::new(0, bank.into(), low));
    let g = Galleries::new(&inputs, &roads, &ground);
    let [a, b] = g.shelters() else { panic!("no wall in the cut") };
    assert!(a.sections.last().unwrap().wall.x < -10. && b.sections[0].wall.x > 10.);
}

#[test]
fn the_rim_of_a_cut_is_not_a_footing() {
    for (y, height) in [(2., 400.4), (-9., 399.)] {
        let (inputs, roads, mut ground) = site(&[(OPEN, -60, 60, 0)], 0.);
        // This cut ends at the road cap. The first ray is inside the
        // entrance tolerance, but the actual sheet stops 3 cm short.
        let bank = Polygon::rectangle([P::new(-64., y), P::new(-60., y + 7.)]);
        let bed = (0..ground.heights.len()).map(|i| (i, height)).collect();
        ground.cuts.push(map_core::Cut::new(0, bank.into(), bed));
        let g = Galleries::new(&inputs, &roads, &ground);
        let [run] = g.shelters() else { panic!("keep the rest of the roof") };
        assert!(run.sections[0].station > 0.05);
        assert!(run.sections.iter().all(|s| (s.open_z - 400.).abs() < 1e-6 && (s.wall_z - 400.).abs() < 1e-6));
    }
}

#[test]
fn a_support_edge_meets_a_steep_diagonal_after_its_centre() {
    let tags = format!("{OPEN} width=7.5 shoulder=both");
    let (inputs, roads, mut ground) = site(&[(&tags, -60, 60, 1)], 0.);
    // The inside edge reaches the rising triangle 20 cm after the
    // centre. Interpolating its feet across the crease leaves a gap.
    for i in 0..ground.heights.len() {
        if ground.node(i).distance(P::Y * ground.step) < 0.1 { ground.heights[i] += 3.75; }
    }
    let g = Galleries::new(&inputs, &roads, &ground);
    let inside = |s: &ShelterSection| s.open - P::Y * 0.2;
    let distance = |s: &ShelterSection| inside(s).dot(P::ONE);
    let span = g.shelters().iter().flat_map(|r| r.sections.windows(2))
        .find(|w| distance(&w[0]) <= 0. && distance(&w[1]) > 0.).unwrap();
    let (a, b) = (&span[0], &span[1]);
    let t = -distance(a) / (distance(b) - distance(a));
    let z = |s: &ShelterSection| ground.floor(inside(s));
    assert!(z(a) + t * (z(b) - z(a)) <= ground.floor(inside(a).lerp(inside(b), t)) + 0.08);
}

#[test]
fn a_crest_between_stations_clears_the_sign_and_a_low_footing_breaks_the_wall() {
    let tags = format!("{OPEN} width=7.5 shoulder=both maxheight=5.6");
    // Odd number of spans. Neither end of the central one sees the crest.
    let (inputs, roads, mut ground) = site(&[(&tags, -59, 59, 0)], 0.);
    for i in 0..ground.heights.len() {
        if ground.node(i).x.abs() < 0.1 { ground.heights[i] += 1.4; }
    }
    let g = Galleries::new(&inputs, &roads, &ground);
    let [run] = g.shelters() else { panic!("a continuous signed roof") };
    let top = run.sections.iter().find(|s| s.open.x.abs() < 1e-5).unwrap();
    assert!(top.ceiling >= ground.floor(P::ZERO) + 5.6);
    for i in 0..ground.heights.len() {
        let p = ground.node(i);
        ground.heights[i] = if p.distance(-P::Y * ground.step) < 0.1 { 398.2 } else { 400. };
    }
    let g = Galleries::new(&inputs, &roads, &ground);
    let [a, b] = g.shelters() else { panic!("keep the wall off the low corner") };
    assert!(a.sections.last().unwrap().wall.x < -1. && b.sections[0].wall.x > 1.);
}

#[test]
fn even_a_small_patch_wholly_inside_a_support_interrupts_the_wall() {
    let tags = format!("{OPEN} width=7.5 shoulder=both");
    for lowered in [false, true] {
        let (inputs, mut roads, mut ground) = site(&[(&tags, -59, 59, 0)], 0.);
        let patch = Polygon::rectangle([P::new(0.5, -6.59), P::new(0.9, -6.41)]);
        if lowered {
            let low = (0..ground.heights.len()).map(|i| (i, 392.)).collect();
            ground.cuts.push(map_core::Cut::new(0, patch.into(), low));
        } else { roads.asphalt.0.push(patch); }
        let g = Galleries::new(&inputs, &roads, &ground);
        let [a, b] = g.shelters() else { panic!("leave the patch free") };
        assert!(a.sections.last().unwrap().wall.x < 0.5 && b.sections[0].wall.x > 0.9);
    }
}

#[test]
fn merged_asphalt_does_not_put_columns_in_the_next_carriageway() {
    let (inputs, roads, ground) = site(&[(OPEN, -60, 60, 0), ("", 60, -60, 8)], 0.);
    assert!(Galleries::new(&inputs, &roads, &ground).shelters().is_empty());
}

#[test]
fn a_median_must_fit_both_rows_of_supports_including_the_shoulders() {
    for (width, shoulder, y, expected) in [(7.25, "no", 8, 0), (7.25, "both", 9, 0), (7., "both", 9, 2)] {
        let tags = format!("{OPEN} width={width} shoulder={shoulder}");
        let (inputs, roads, ground) = site(&[(&tags, -60, 60, 0), (&tags, 60, -60, y)], 0.);
        let g = Galleries::new(&inputs, &roads, &ground);
        assert_eq!(g.shelters().len(), expected);
    }
}

#[test]
fn a_wide_bridge_above_and_a_shallow_tunnel_below_leave_no_room() {
    let (inputs, roads, ground) = site(&[(OPEN, -60, 60, 0), ("bridge=yes lanes=9 width=36", 80, -80, 20)], 0.);
    assert!(roads.roads.iter().any(|r| r.width > 35.));
    assert!(Galleries::new(&inputs, &roads, &ground).shelters().is_empty());

    let (inputs, mut roads, ground) = site(&[(OPEN, -60, 60, 0), ("tunnel=yes", 80, -80, 5)], 0.);
    roads.decks[0].heights.fill(395.2);
    assert!(Galleries::new(&inputs, &roads, &ground).shelters().is_empty());
    roads.decks[0].heights.fill(390.);
    assert_eq!(Galleries::new(&inputs, &roads, &ground).shelters().len(), 1);
}

#[test]
fn a_solid_bank_beyond_the_columns_leaves_the_mapped_side_closed() {
    let (inputs, roads, mut ground) = site(&[(OPEN, -60, 60, -5)], 0.);
    for i in 0..ground.heights.len() {
        if ground.node(i).y > 4. { ground.heights[i] = 420.; }
    }
    assert_eq!(ground.floor(P::new(0., -0.5)), 400.);
    assert!(Galleries::new(&inputs, &roads, &ground).shelters().is_empty());
}

#[test]
fn a_shared_node_does_not_excuse_overlapping_carriageways() {
    let (inputs, roads, ground) = site(&[(OPEN, -60, 60, 0), (OPEN, 60, -58, 0)], 0.);
    assert_eq!(roads.roads.len(), 2);
    assert!(Galleries::new(&inputs, &roads, &ground).shelters().is_empty());
}

#[test]
fn consecutive_gallery_ways_share_the_angle_of_a_bend_in_either_direction() {
    let tags = "highway=primary width=7.5 sidewalk=separate tunnel=avalanche_protector";
    for reverse in [false, true] {
        let right = format!("{tags} avalanche_protector:right=open");
        let left = format!("{tags} avalanche_protector:left=open");
        let next = if reverse { [[60, 9], [0, 0]] } else { [[0, 0], [60, 9]] };
        let mut inputs = plan(&[(&right, &[[-12, 0], [0, 0]]), (if reverse { &left } else { &right }, &next)]);
        inputs.terrain.heights.fill(400.);
        let (roads, ground) = crate::build(&inputs);
        let g = Galleries::new(&inputs, &roads, &ground);
        let [first, second] = g.shelters() else { panic!("two adjoining roofs") };
        let a = first.sections.last().unwrap();
        let b = if reverse { second.sections.last() } else { second.sections.first() }.unwrap();
        let axis = (a.open - a.wall).normalize().perp();
        for (p, q) in [(a.open, b.open), (a.wall, b.wall)] {
            assert!(p.distance(q) < 0.1 && (q - p).dot(axis) > 0.05);
        }
    }
}

#[test]
fn a_curved_approach_stops_at_the_face_of_the_next_deck() {
    for deck in ["tunnel=yes", "bridge=yes"] {
        let road = "highway=primary width=7.5 shoulder=no sidewalk=separate";
        let mut inputs = plan(&[
            (&format!("{road} {OPEN}"), &[[-12, 0], [0, 0]]),
            (&format!("{road} {deck}"), &[[0, 0], [60, 9]]),
        ]);
        inputs.terrain.heights.fill(400.);
        let (roads, ground) = crate::build(&inputs);
        let g = Galleries::new(&inputs, &roads, &ground);
        let [run] = g.shelters() else { panic!("one approach to {deck}") };
        let next = &roads.decks[0];
        let end = run.sections.last().unwrap();
        let along = (next.line[1] - next.line[0]).normalize();
        assert!((end.open - end.wall).dot(along).abs() < 1e-5, "{deck}");
        for pair in run.sections.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            let [u, v] = [a, b].map(|s| (s.open - s.wall).normalize() * 0.2);
            let span: map_core::Shape = Polygon::quad([a.open + u, b.open + v, b.wall - v, a.wall - u]).into();
            assert!(span.and(&next.outline).is_empty(), "{deck}");
        }
    }
}

#[test]
fn the_highest_lane_sets_the_soffit_even_after_a_direction_change() {
    let tags = format!("{OPEN} oneway=-1 maxheight=4.1 maxheight:lanes:backward=4.1|5.8");
    let (inputs, roads, ground) = site(&[(&tags, -60, 60, 0)], 0.);
    let g = Galleries::new(&inputs, &roads, &ground);
    let [run] = g.shelters() else { panic!("one signed roof") };
    assert!(run.sections.iter().all(|s| s.ceiling >= 405.8));
}

#[test]
fn a_long_roof_agrees_across_the_unit_edge_and_ignores_remote_terrain() {
    let mut template = plan(&[(OPEN, &[[0, -90], [0, 90]])]);
    template.terrain.heights.fill(400.);
    let south = template.frame;
    let mut tile = south.tile;
    tile.y -= 1;
    let north = map_core::Frame::new(tile);
    let edge = P::new(0., south.side * 0.5);
    let ends = [-300., 300.].map(|d| south.unproject(edge + P::Y * d));
    let [a, b] = [south, north].map(|frame| {
        let mut inputs = template.clone();
        inputs.frame = frame;
        let map_core::Geometry::Line(points) = &mut inputs.features[0].geometry else { unreachable!() };
        for (node, (lat, lon)) in points.iter_mut().zip(ends) { node.1 = frame.project(lat, lon); }
        let (roads, ground) = crate::build(&inputs);
        let g = Galleries::new(&inputs, &roads, &ground);
        let [run] = g.shelters() else { panic!("one continuous roof") };
        assert!(run.sections.iter().all(|s| s.open.y.abs() < frame.side * 0.5 + 30.));
        let y = frame.side * if frame == south { 0.5 } else { -0.5 };
        let pair = run.sections.windows(2).find(|s| s[0].open.y <= y && y < s[1].open.y).unwrap();
        let (a, b) = (pair[0], pair[1]);
        let t = (y - a.open.y) / (b.open.y - a.open.y);
        let p = a.open.lerp(b.open, t);
        [p.x, a.wall.lerp(b.wall, t).x, a.station + (b.station - a.station) * t].map(|d| d / frame.metre(p))
    });
    assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < 0.002), "{a:?} {b:?}");
}
