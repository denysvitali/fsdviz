//! Relative coordinates in the synthetic Zurich unit.
use map_core::geom::{overlaps, stroke, Cap};
use map_core::{fixture, Environment, Evidence, Feature, Geometry, Ground, Id, Inputs, Kind, Material, Platform, Polygon, Shape, P};

fn feature(id: Id, tags: &[(&str, &str)], geometry: Geometry) -> Feature {
    Feature {
        id, source: 0, evidence: Evidence::Mapped, geometry,
        tags: tags.iter().map(|&(k, v)| (k.to_owned(), v.to_owned())).collect(),
    }
}

/// One booth on a way boundary. An offset, oblique bank catches assumptions
/// about node order and the axes of the unit.
fn plaza() -> Inputs {
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(410.);
    let tags = [("highway", "motorway_link"), ("oneway", "yes"), ("lanes", "4"), ("maxspeed", "50"), ("toll", "yes")];
    inputs.features = vec![
        feature(Id::new(Kind::OsmNode, 2), &[("barrier", "toll_booth")], Geometry::Point(at(0., 0.))),
        feature(Id::new(Kind::OsmWay, 4), &tags, Geometry::Line(vec![(1, at(-45., 0.)), (2, at(0., 0.))])),
        feature(Id::new(Kind::OsmWay, 5), &tags, Geometry::Line(vec![(2, at(0., 0.)), (3, at(45., 0.))])),
    ];
    inputs
}

fn at(x: f64, y: f64) -> P {
    P::new(42., -65.) + P::new(0.8, 0.6) * x + P::new(-0.6, 0.8) * y
}

fn roof(inputs: &mut Inputs, tags: &[(&str, &str)], half: f64) {
    let top = Polygon::quad([at(-8., -half), at(9., -half), at(9., half), at(-8., half)]);
    let mut roof = feature(Id::new(Kind::OsmWay, 6), tags, Geometry::Area(top));
    roof.tags.insert("building".into(), "roof".into());
    inputs.features.push(roof);
}

fn compile(inputs: &Inputs) -> (Ground, Environment) {
    let (roads, mut ground) = map_roads::build(inputs);
    let env = crate::build(inputs, &roads, &mut ground);
    (ground, env)
}

fn islands(env: &Environment) -> Vec<&Platform> {
    env.platforms.iter().filter(|p| p.bottom < 410.).collect()
}

fn clear_lanes(env: &Environment, lanes: u32, width: f64) {
    for lane in 0..lanes {
        let y = width * (0.5 - (f64::from(lane) + 0.5) / f64::from(lanes));
        let passage = stroke(&[at(-12., y), at(12., y)], 3., Cap::Butt);
        for p in env.platforms.iter().filter(|p| p.bottom < 414.5) {
            assert!(passage.and(&Shape::from(p.polygon.clone())).is_empty(), "lane {lane}: {p:?}");
        }
    }
}

#[test]
fn measured_island_ends_respect_side_roads_and_need_a_row_of_triangles() {
    let mut inputs = plaza();
    roof(&mut inputs, &[], 12.);
    let mut paint = vec![];
    for (x, sign) in [(-22., -1.), (18., 1.)] {
        for y in [-5., 0., 5.] {
            paint.push(map_core::Paint {
                // Ring winding and the first corner are immaterial.
                polygon: Polygon::new(vec![vec![at(x + 8. * sign, y), at(x, y + 0.8), at(x, y - 0.8)]]),
                kind: map_core::Marking::Hatch, rgb: 0, deck: None, confidence: 0.95,
                evidence: Evidence::Detected, material: Material::PaintWhite,
            });
        }
    }
    for w in &mut inputs.features[1..=2] { w.tags.insert("width".into(), "20".into()); }
    let render = |inputs: &Inputs, n| {
        let (roads, mut ground) = map_roads::build(inputs);
        crate::build_with_paint(inputs, &roads, &mut ground, &paint[..n])
    };
    let ends = |env: &Environment, x| islands(env).iter().filter(|p| [-5., 0., 5.].iter().any(|&y| p.polygon.contains(at(x, y)))).count();
    let env = render(&inputs, 6);
    assert_eq!(ends(&env, -21.), 3);
    assert_eq!(ends(&env, 17.), 3);
    assert_eq!(ends(&env, 19.), 0);
    assert_eq!(ends(&render(&inputs, 5), 12.), 0);
    for y in [-7.5, -2.5, 2.5, 7.5] {
        let path = stroke(&[at(-25., y), at(25., y)], 3., Cap::Butt);
        for p in islands(&env) { assert!(path.and(&Shape::from(p.polygon.clone())).is_empty()); }
    }
    inputs.features.push(feature(Id::new(Kind::OsmWay, 8), &[("highway", "service")],
        Geometry::Line(vec![(15, at(-15., -25.)), (16, at(-15., 25.))])));
    let env = render(&inputs, 6);
    assert_eq!(ends(&env, -15.), 0);
    assert_eq!(ends(&env, 17.), 3);
}

#[test]
fn only_confirmed_rows_of_white_chevrons_extend_the_payment_islands() {
    let mut inputs = plaza();
    roof(&mut inputs, &[], 12.);
    for w in &mut inputs.features[1..=2] { w.tags.insert("width".into(), "20".into()); }
    let mut paint = vec![];
    for y in [-5., 0., 5.] {
        for x in [-27., -22., -24.5, 20., 22.5, 25.] {
            paint.push(map_core::Paint {
                polygon: Polygon::new(vec![vec![
                    at(x - 0.3, y), at(x + 0.5, y + 1.), at(x + 1.1, y + 1.),
                    at(x + 0.3, y), at(x + 1.1, y - 1.), at(x + 0.5, y - 1.),
                ]]),
                kind: map_core::Marking::Hatch, deck: None, rgb: 0, confidence: 0.85,
                evidence: Evidence::Detected, material: Material::PaintWhite,
            });
        }
    }
    let measure = |paint: &[map_core::Paint]| {
        let (roads, mut ground) = map_roads::build(&inputs);
        let env = crate::build_with_paint(&inputs, &roads, &mut ground, paint);
        clear_lanes(&env, 4, 20.);
        [-19., -20., 17., 18.].map(|x| islands(&env).iter().filter(|p|
            [-5., 0., 5.].iter().any(|&y| p.polygon.contains(at(x, y)))).count())
    };
    assert_eq!(measure(&paint), [3, 0, 3, 0]);
    // One tinted arrow on the entry, one missing V on the exit.
    // Neither side has three confirmed dividers anymore.
    paint[0].rgb = 0x248abc;
    paint.pop();
    assert_eq!(measure(&paint), [0; 4]);
}

#[test]
fn one_mapped_roof_spans_the_split_link_and_all_four_lanes_stay_clear() {
    let mut inputs = plaza();
    roof(&mut inputs, &[], 12.);
    let (ground, env) = compile(&inputs);
    assert_eq!(env.buildings.len(), 1);
    let canopy = &env.buildings[0];
    let foot = canopy.polygon.rings[0].iter().map(|&p| ground.at(p)).fold(f64::INFINITY, f64::min);
    assert!(canopy.height - canopy.min_height >= 0.6 && canopy.min_height >= 5.);
    assert_eq!(canopy.height_evidence, Evidence::Inferred);
    assert_eq!(islands(&env).len(), 4);
    clear_lanes(&env, 4, 15.);
    for island in islands(&env) {
        assert!(island.polygon.rings[0].len() >= 8, "missing tapers");
        let parts = || env.platforms.iter().filter(|p| island.polygon.contains(p.polygon.centroid()));
        assert!(parts().any(|p| p.material == Material::Metal && p.top - p.bottom > 3.));
        assert!(parts().any(|p| (p.top - foot - canopy.min_height).abs() < 0.001));
    }
    separate_parts(&env);
}

fn separate_parts(env: &Environment) {
    // Touching is intentional. Two volumes occupying the same space is not.
    for (i, a) in env.platforms.iter().enumerate() {
        assert!(a.top > a.bottom && a.polygon.area() > 0.);
        for b in &env.platforms[..i] {
            if a.top <= b.bottom || b.top <= a.bottom || !overlaps(a.polygon.bounds(), b.polygon.bounds()) { continue; }
            let intersection = Shape::from(a.polygon.clone()).and(&Shape::from(b.polygon.clone()));
            assert!(intersection.area() < 0.001, "{a:?} overlaps {b:?}");
        }
    }
}

#[test]
fn a_bank_needs_a_cover_and_continuous_lanes_through_the_booth() {
    let mut inputs = plaza();
    assert_eq!(islands(&compile(&inputs).1).len(), 1);
    inputs.features[2].tags.insert("covered".into(), "yes".into());
    assert_eq!(islands(&compile(&inputs).1).len(), 4);
    inputs.features[2].tags.insert("lanes".into(), "2".into());
    assert!(islands(&compile(&inputs).1).len() <= 1);
    inputs.features[2].tags.insert("lanes".into(), "4".into());
    let fork = Geometry::Line(vec![(2, at(0., 0.)), (7, at(30., 40.))]);
    inputs.features.push(feature(Id::new(Kind::OsmWay, 8), &[("highway", "motorway_link")], fork));
    assert!(islands(&compile(&inputs).1).len() <= 1);
}

#[test]
fn a_speed_limit_change_at_the_booth_keeps_the_slow_approach() {
    let mut inputs = plaza();
    for way in &mut inputs.features[1..] {
        way.tags.insert("highway".into(), "motorway".into());
        way.tags.insert("lanes".into(), "13".into());
    }
    roof(&mut inputs, &[], 38.);
    inputs.features[2].tags.insert("maxspeed".into(), "110".into());
    for _ in 0..2 {
        let (_, env) = compile(&inputs);
        assert_eq!(islands(&env).len(), 13);
        clear_lanes(&env, 13, 13. * 3.75);
        // Either way can win the nearest-road tie at a shared node.
        inputs.features.swap(1, 2);
        (inputs.features[1].id, inputs.features[2].id) = (Id::new(Kind::OsmWay, 4), Id::new(Kind::OsmWay, 5));
    }
    inputs.features[1].tags.insert("maxspeed".into(), "110".into());
    assert!(islands(&compile(&inputs).1).len() <= 1);
    inputs.features[2].tags.insert("maxspeed".into(), "50".into());
    assert!(islands(&compile(&inputs).1).len() <= 1);
}

#[test]
fn the_road_stage_can_supply_a_bank_over_a_hundred_metres_wide() {
    let mut inputs = plaza();
    for way in &mut inputs.features[1..] {
        for (key, value) in [("lanes", "22"), ("width", "110"), ("covered", "yes"), ("layer", "-1")] {
            way.tags.insert(key.into(), value.into());
        }
    }
    roof(&mut inputs, &[("height", "8"), ("min_height", "6.5")], 59.);
    let (_, env) = compile(&inputs);
    assert_eq!(islands(&env).len(), 22);
    clear_lanes(&env, 22, 110.);
    let b = &env.buildings[0];
    assert_eq!((b.height, b.min_height, b.height_evidence), (8., 6.5, Evidence::Mapped));

    // The stop itself can be in the next unit. The outside islands are
    // clipped here and still need their supports.
    let edge = inputs.frame.side / 2.;
    let shift = P::X * (edge + 25. - at(0., 0.).x);
    for f in &mut inputs.features {
        match &mut f.geometry {
            Geometry::Point(p) => *p += shift,
            Geometry::Line(nodes) => nodes.iter_mut().for_each(|(_, p)| *p += shift),
            Geometry::Area(poly) => poly.rings.iter_mut().flatten().for_each(|p| *p += shift),
        }
    }
    let (_, env) = compile(&inputs);
    assert!(islands(&env).iter().any(|p| p.polygon.centroid().x < edge));
    assert!(env.platforms.iter().any(|p| p.polygon.centroid().x < edge && p.top - p.bottom > 3.));
}

#[test]
fn a_narrow_service_road_keeps_both_paths_and_any_walks_clear() {
    let mut inputs = plaza();
    for way in &mut inputs.features[1..] {
        way.tags.insert("highway".into(), "service".into());
        way.tags.insert("lanes".into(), "2".into());
        way.tags.insert("width".into(), "5".into());
    }
    roof(&mut inputs, &[("building:levels", "3")], 9.);
    let (_, env) = compile(&inputs);
    assert_eq!(islands(&env).len(), 1);
    clear_lanes(&env, 2, 5.);
    let b = &env.buildings[0];
    assert!((b.height - 9.4).abs() < 0.001 && b.height - b.min_height > 2.);

    let (mut roads, mut ground) = map_roads::build(&inputs);
    roads.sidewalk = stroke(&[at(-30., 0.), at(30., 0.)], 10., Cap::Butt).minus(&roads.asphalt);
    let env = crate::build(&inputs, &roads, &mut ground);
    assert!(islands(&env).is_empty());
}

#[test]
fn fascia_stops_at_the_office_and_a_tagged_clearance_is_not_a_storey_count() {
    let mut inputs = plaza();
    roof(&mut inputs, &[("min_height", "6.4"), ("building:colour", "#447788"), ("roof:height", "0.8")], 12.);
    let wall = Polygon::quad([at(-8., -19.), at(9., -19.), at(9., -12.), at(-8., -12.)]);
    inputs.features.push(feature(Id::new(Kind::OsmWay, 7), &[("building", "office"), ("height", "12")], Geometry::Area(wall.clone())));
    let (_, env) = compile(&inputs);
    let b = env.buildings.iter().find(|b| b.usage == "roof").unwrap();
    assert!((b.height - 7.2).abs() < 1e-6 && b.min_height == 6.4);
    assert_eq!(b.wall_rgb, 0x447788);
    let office = Shape::from(wall);
    assert!(env.platforms.iter().any(|p| p.id == b.id));
    for p in env.platforms.iter().filter(|p| p.id == b.id) {
        assert!(p.bottom >= 410. + b.min_height - 0.001 && p.top <= 410. + b.height + 0.001);
        assert!(office.and(&Shape::from(p.polygon.clone())).is_empty());
    }
}

#[test]
fn the_edge_of_another_wide_bank_can_reach_a_divider() {
    let mut inputs = plaza();
    let other = Geometry::Line(vec![(8, at(45., 13.5)), (9, at(-45., 13.5))]);
    inputs.features.push(feature(Id::new(Kind::OsmWay, 8), &[
        ("highway", "motorway"), ("oneway", "yes"), ("lanes", "5"), ("width", "20"), ("maxspeed", "40")
    ], other));
    roof(&mut inputs, &[], 26.);
    inputs.features.sort_by_key(|f| f.id);
    let (_, env) = compile(&inputs);
    let bank = stroke(&[at(-45., 13.5), at(45., 13.5)], 20., Cap::Butt);
    let placed = islands(&env);
    assert_eq!(placed.len(), 3);
    for island in placed { assert!(bank.and(&Shape::from(island.polygon.clone())).is_empty()); }
}

#[test]
fn a_partial_roof_does_not_prove_a_whole_bank() {
    let mut inputs = plaza();
    roof(&mut inputs, &[], 2.);
    let (_, env) = compile(&inputs);
    // The driver's verge and the one divider under the roof.
    assert_eq!(islands(&env).len(), 2);
    let roof = &env.buildings[0];
    for part in env.platforms.iter().filter(|p| p.top > 413. && p.id != roof.id) {
        assert!(Shape::from(part.polygon.clone()).minus(&Shape::from(roof.polygon.clone())).is_empty());
    }
    inputs.features[0].tags.insert("access".into(), "no".into());
    let (_, env) = compile(&inputs);
    assert!(env.platforms.is_empty());
    assert_eq!(env.buildings[0].height, 3.2);
}

#[test]
fn a_short_two_way_bank_uses_both_neighbours_and_faces_each_approach() {
    let mut inputs = plaza();
    inputs.features.truncate(1);
    let tags = [("highway", "motorway_link"), ("oneway", "no"), ("lanes", "10"),
        ("lanes:forward", "4"), ("lanes:backward", "6"), ("maxspeed", "30")];
    let ways = [
        vec![(1, at(-55., -0.7)), (7, at(-1.6, 0.))],
        vec![(7, at(-1.6, 0.)), (2, at(0., 0.)), (8, at(1.6, 0.))],
        vec![(8, at(1.6, 0.)), (3, at(55., 0.6))],
    ];
    for (k, nodes) in ways.into_iter().enumerate() {
        inputs.features.push(feature(Id::new(Kind::OsmWay, 3 + k as u64), &tags, Geometry::Line(nodes)));
    }
    let narrow = Polygon::quad([at(-1.6, -22.), at(1.6, -22.), at(1.6, 22.), at(-1.6, 22.)]);
    let rid = Id::new(Kind::OsmWay, 6);
    inputs.features.push(feature(rid, &[("building", "roof")], Geometry::Area(narrow)));
    let (roads, mut ground) = map_roads::build(&inputs);
    let env = crate::build(&inputs, &roads, &mut ground);
    assert_eq!(islands(&env).len(), 10);
    let roof = &env.buildings[0];
    let floor = 410. + roof.min_height;
    for r in &roads.roads {
        for lane in 0..r.lanes {
            let offset = r.width * (0.5 - (f64::from(lane) + 0.5) / f64::from(r.lanes));
            let path = stroke(&map_core::geom::offset(&r.line, offset), 3., Cap::Butt);
            for p in env.platforms.iter().filter(|p| p.id != rid) {
                assert!(path.and(&Shape::from(p.polygon.clone())).is_empty());
            }
        }
    }
    for island in islands(&env) {
        assert!(env.platforms.iter().any(|p| p.id != rid && (p.top - floor).abs() < 0.001
            && island.polygon.contains(p.polygon.centroid())));
    }
    for lane in 0..10 {
        let y = 3.75 * (4.5 - f64::from(lane));
        let entry = if lane < 6 { 1.75 } else { -1.75 };
        let mounted = |x| env.platforms.iter().any(|p| p.id == rid && p.polygon.contains(at(x, y)));
        assert!(mounted(entry) && !mounted(-entry), "housing on wrong eave for lane {lane}");
    }
    for way in &mut inputs.features[1..4] {
        way.tags.remove("lanes:forward");
        way.tags.remove("lanes:backward");
    }
    let (_, env) = compile(&inputs);
    assert_eq!(islands(&env).len(), 10);
    assert!(env.platforms.iter().filter(|p| p.id == rid).all(|p| p.top - p.bottom <= 0.15));
}

#[test]
fn unequal_tagged_lane_widths_do_not_get_evenly_spaced_obstructions() {
    let mut inputs = plaza();
    for way in &mut inputs.features[1..] {
        way.tags.insert("width:lanes".into(), "3|3.5|4.5|4".into());
    }
    roof(&mut inputs, &[], 12.);
    let (_, env) = compile(&inputs);
    assert_eq!(islands(&env).len(), 1);
    assert!(islands(&env)[0].polygon.centroid().distance(at(0., 0.)) > 7.5);
}

#[test]
fn an_eave_return_can_pass_between_the_corners_of_a_housing() {
    let mut inputs = plaza();
    let rim = Polygon::new(vec![vec![
        at(-8., -12.), at(9., -12.), at(9., 12.), at(-8., 12.),
        at(-8., 6.2), at(-9., 6.2), at(-9., 5.9), at(-8., 5.9),
    ]]);
    let id = Id::new(Kind::OsmWay, 6);
    inputs.features.push(feature(id, &[("building", "roof")], Geometry::Area(rim)));
    let (_, env) = compile(&inputs);
    let footprint = Shape::from(env.buildings[0].polygon.clone());
    let mut mounted = false;
    for p in env.platforms.iter().filter(|p| p.id == id) {
        assert!(footprint.and(&Shape::from(p.polygon.clone())).area() < 0.001);
        mounted |= p.polygon.contains(at(-8.1, 1.875));
        assert!(!p.polygon.contains(at(-8.1, 5.625)));
    }
    assert!(mounted);
}

#[test]
fn only_the_approach_with_repeated_chevrons_gets_a_coloured_frame() {
    let mut inputs = plaza();
    roof(&mut inputs, &[], 12.);
    let (roads, mut ground) = map_roads::build(&inputs);
    let mut paint = vec![];
    for (y, reverse) in [(5.625, false), (1.875, true), (-1.875, false), (-5.625, false)] {
        for mut x in [-20., -26., -32.] {
            if reverse { x = -x; }
            if y < -4. { x = -26.; }
            let rgb = if y == -1.875 && x == -26. { 0 } else { 0x248abc };
            paint.push(map_core::Paint {
                polygon: Polygon::quad([at(x - 1., y - 1.), at(x + 1., y - 1.), at(x + 1., y + 1.), at(x - 1., y + 1.)]),
                kind: map_core::Marking::Arrow, rgb, deck: None, confidence: 0.9, evidence: Evidence::Detected,
                material: if rgb == 0 { Material::PaintYellow } else { Material::PaintWhite },
            });
        }
    }
    let env = crate::build_with_paint(&inputs, &roads, &mut ground, &paint);
    let frames = env.platforms.iter().filter(|p| p.material == Material::Metal && matches!(p.rgb, 0x248abc | 0xffc127)).collect::<Vec<_>>();
    assert_eq!(frames.len(), 1);
    assert_eq!(frames[0].rgb, 0x248abc);
    assert!(frames[0].polygon.centroid().distance(at(-8., 5.625)) < 0.4);
    let tall = |env: &Environment| {
        let canopy = &env.buildings[0];
        env.platforms.iter().filter(|p| p.id == canopy.id && p.top > 410. + canopy.height + 0.001)
            .filter(|p| p.material == Material::Wall).map(|p| &p.polygon)
            .filter(|face| face.contains(at(-8.35, 5.625))).count()
    };
    assert_eq!(tall(&env), 1, "missing upper display over the detected lane");
    separate_parts(&env);
    clear_lanes(&env, 4, 15.);
    // A mapped height takes precedence even with the same paint evidence.
    inputs.features[3].tags.insert("height".into(), "6.8".into());
    let (roads, mut ground) = map_roads::build(&inputs);
    let low = crate::build_with_paint(&inputs, &roads, &mut ground, &paint);
    assert_eq!(tall(&low), 0);
    let canopy = &low.buildings[0];
    assert!(low.platforms.iter().filter(|p| p.id == canopy.id).all(|p| p.top <= 416.801));
    assert!(low.platforms.iter().any(|p| p.rgb == 0x248abc));
    separate_parts(&low);
}

#[test]
fn a_shared_paved_forecourt_keeps_the_service_gate_and_all_five_lanes_clear() {
    let mut inputs = plaza();
    let service = Id::new(Kind::OsmNode, 12);
    inputs.features.push(feature(service, &[("barrier", "toll_booth"), ("bus", "yes")], Geometry::Point(at(0., -15.))));
    inputs.features.push(feature(Id::new(Kind::OsmWay, 13),
        &[("highway", "service"), ("oneway", "yes"), ("toll", "yes"), ("lanes", "1")],
        Geometry::Line(vec![(11, at(-65., -15.)), (12, at(0., -15.)), (13, at(65., -15.))])));
    roof(&mut inputs, &[("height", "8")], 24.);
    inputs.features.sort_by_key(|f| f.id);
    let (roads, mut ground) = map_roads::build(&inputs);
    assert!(roads.asphalt.contains(at(0., -11.)));
    let env = crate::build(&inputs, &roads, &mut ground);
    assert_eq!(islands(&env).len(), 5);
    assert!(islands(&env).iter().any(|s| s.id == service));
    let bus = stroke(&[at(-20., -15.), at(20., -15.)], 3., Cap::Butt);
    for s in env.platforms.iter().filter(|s| s.bottom < 414.5) {
        assert!(bus.and(&Shape::from(s.polygon.clone())).is_empty());
    }
    clear_lanes(&env, 4, 15.);

    // On the paved side of the service lane, the long island extends
    // beyond the eave. The shorter one fits. Neither may protrude.
    for (near, expected) in [(4., true), (2.5, false)] {
        let roof = inputs.features.iter_mut().find(|f| f.is("building", "roof")).unwrap();
        let outline = Polygon::quad([at(-near, -24.), at(9., -24.), at(9., 24.), at(-near, 24.)]);
        roof.geometry = Geometry::Area(outline.clone());
        let (_, env) = compile(&inputs);
        let gate = islands(&env).into_iter().find(|p| p.id == service);
        assert_eq!(gate.is_some(), expected);
        if let Some(gate) = gate {
            assert!(Shape::from(gate.polygon.clone()).minus(&Shape::from(outline)).is_empty());
            assert!(bus.and(&Shape::from(gate.polygon.clone())).is_empty());
        }
    }
}

#[test]
fn opposed_banks_get_a_divider_until_the_first_opening_only_with_room() {
    for (spacing, opposed, expected) in [(18., true, 2), (14., true, 0), (18., false, 0)] {
        let mut inputs = plaza();
        let mut way = inputs.features[1].clone();
        way.id = Id::new(Kind::OsmWay, 13);
        let dir = if opposed { -1. } else { 1. };
        way.geometry = Geometry::Line(vec![(11, at(-85. * dir, spacing)), (12, at(0., spacing)), (13, at(85. * dir, spacing))]);
        inputs.features.push(way);
        inputs.features.push(feature(Id::new(Kind::OsmNode, 12), &[("barrier", "toll_booth")], Geometry::Point(at(0., spacing))));
        inputs.features.push(feature(Id::new(Kind::OsmWay, 20), &[("highway", "service")],
            Geometry::Line(vec![(21, at(-35., 6.)), (22, at(-35., 12.))])));
        inputs.features.push(feature(Id::new(Kind::OsmNode, 24), &[("barrier", "gate")], Geometry::Point(at(37., 9.))));
        roof(&mut inputs, &[], 30.);
        inputs.features.sort_by_key(|f| f.id);
        let (_, env) = compile(&inputs);
        let walls: Vec<_> = env.barriers.iter().filter(|w| w.material == Material::Concrete && w.height == 0.86).collect();
        assert_eq!(walls.len(), expected, "spacing={spacing} opposed={opposed}");
        for wall in walls {
            let p = *wall.line.last().unwrap();
            let x = (p - at(0., 0.)).dot(P::new(0.8, 0.6));
            assert!((-33.5..35.6).contains(&x) && x.abs() > 28., "{x}");
            assert!(p.distance(at(x, 9.)) < 0.01);
        }
    }
}
