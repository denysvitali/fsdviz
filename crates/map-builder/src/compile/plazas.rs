//! Exercise road interpretation, paint and street furniture on the same
//! lanes. The ordinary tests use a synthetic site in central Zurich.
use map_core::{fixture, geom, Environment, Evidence, Feature, Geometry, Ground, Id, Inputs, Kind, Marking, Material, Photo, Polygon, Shape, P};
use map_ingest::{Library, Region};
use std::path::Path;

fn synthetic(noses: bool, stripes: bool) -> Inputs {
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(410.);
    let feature = |id, geometry, tags: &str| Feature {
        id, source: 0, geometry, evidence: Evidence::Mapped,
        tags: tags.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k,v)| (k.into(),v.into())).collect(),
    };
    inputs.features = vec![
        feature(Id::new(Kind::OsmNode, 2), Geometry::Point(P::ZERO), "barrier=toll_booth"),
        feature(Id::new(Kind::OsmWay, 3), Geometry::Line(vec![(1, -P::X * 110.), (2, P::ZERO), (3, P::X * 110.)]),
            "highway=motorway oneway=yes toll=yes lanes=2 maxspeed=40"),
        feature(Id::new(Kind::OsmWay, 4), Geometry::Area(Polygon::rectangle([P::new(-6., -22.), P::new(6., 22.)])),
            "building=roof layer=1 min_height=6 height=7"),
    ];
    let pixels: Vec<_> = (0..1300 * 500).map(|i| {
        let x = (f64::from(i % 1300 - 650) / 10.).abs();
        let y = f64::from(i / 1300 - 250) / 10.;
        let near = (y - (y / 5.).round() * 5.).abs();
        let tip = noses && (20. ..32.).contains(&x) && near < (32. - x) * 0.1;
        let line = stripes && (35. ..55.).contains(&x) && near <= 0.11;
        if (tip || line) && y.abs() < 21.5 { [235, 232, 228] } else { [124, 122, 119] }
    }).collect();
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    inputs.photo = Some(Photo::new(1300, &pixels, P::new(650., 250.), matrix, 0.1, 0));
    inputs
}

/// Check the entire driveable width, not just dots along a centreline.
fn clear(environment: &Environment, ground: &Ground, origin: P, along: P, lanes: u32, pitch: f64, width: f64) {
    for i in 0..lanes {
        let y = (f64::from(lanes) * 0.5 - f64::from(i) - 0.5) * pitch;
        let centre = origin + along.perp() * y;
        let path = geom::stroke(&[centre - along * 5., centre + along * 5.], width, geom::Cap::Butt);
        let h = ground.floor(centre);
        for p in &environment.platforms {
            if p.top < h + 0.05 || p.bottom >= h + 4. || !geom::overlaps(path.bounds(), p.polygon.bounds()) { continue; }
            assert!(path.and(&Shape::from(p.polygon.clone())).is_empty(), "lane {} obstructed by {:?}", i + 1, p.id);
        }
        let approach = geom::stroke(&[centre - along * 30., centre + along * 30.], width, geom::Cap::Butt);
        for b in &environment.barriers {
            if !geom::overlaps(approach.bounds(), geom::bounds(&b.line)) { continue; }
            let wall = geom::stroke(&b.line, b.thickness, geom::Cap::Butt);
            assert!(wall.and(&approach).is_empty(), "lane {} obstructed by barrier {:?}", i + 1, b.id);
        }
    }
}

/// Trace the bent approaches as well as the short straight stretch under
/// the roof. Each channel needs space all the way past the island ends.
fn clear_islands(env: &Environment, id: Id, line: &[P], width: f64) {
    let path = geom::stroke(line, width, geom::Cap::Butt);
    for b in env.barriers.iter().filter(|b| b.material == Material::Concrete && b.height == 0.86) {
        if geom::overlaps(path.bounds(), geom::bounds(&b.line)) {
            assert!(path.and(&geom::stroke(&b.line, 0.58, geom::Cap::Butt)).is_empty(), "median crosses a lane at {id:?}");
        }
    }
    for p in env.platforms.iter().filter(|p| p.id == id && p.material == Material::Concrete) {
        if !geom::overlaps(path.bounds(), p.polygon.bounds()) { continue; }
        assert!(path.and(&Shape::from(p.polygon.clone())).is_empty(), "obstructed approach at {id:?}");
    }
}

/// Two directions, each with a separate motorway link. The eastbound
/// main road loses a lane precisely where the roof crosses the road.
fn four_roads(lines: bool) -> Inputs {
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(410.);
    let way = |id, geometry, text: &str| Feature {
        id: Id::new(Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped, geometry,
        tags: text.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect(),
    };
    let roof = Polygon::rectangle([P::new(-5., -40.5), P::new(5., 40.5)]);
    inputs.features = vec![way(1, Geometry::Area(roof), "building=roof layer=1 min_height=6 height=7")];
    for (id, y, lanes) in [(2, -35., 1), (3, -20., 4), (4, 7.5, 3), (5, 32.5, 1)] {
        let sign = if y < 0. { 1. } else { -1. };
        let at = |n, x| (id * 10 + n, P::new(sign * x, y));
        let mut nodes = vec![at(0, -125.), at(1, 0.)];
        if lanes == 4 {
            inputs.features.push(way(6, Geometry::Line(vec![at(1, 0.), at(2, 50.), at(3, 125.)]),
                "highway=motorway lanes=3 oneway=yes maxspeed=120"));
        } else { nodes.push(at(2, 125.)); }
        let class = if lanes == 1 { "motorway_link" } else { "motorway" };
        inputs.features.push(way(id, Geometry::Line(nodes), &format!("highway={class} lanes={lanes} oneway=yes toll=yes maxspeed=30")));
    }
    let pixels: Vec<_> = (0..1300 * 900).map(|i| {
        let x = f64::from(i % 1300 - 650) / 10.;
        let y = f64::from(450 - i / 1300) / 10.;
        // A grass splitter runs between the link and main road at
        // just one corner. The stripe at the opposite link is paint.
        if x > 43. && (y + 30.).abs() < 2.3 { return [85, 117, 69]; }
        if x < -44. && (y - 25.).abs() < 0.9 { return [202, 188, 168]; }
        let (x, y) = (x.abs(), y.abs());
        let dy = (y - 5. * (y / 5.).round()).abs();
        let nose = (20. ..32.).contains(&x) && dy < (32. - x) * 0.1;
        let line = lines && (35. ..55.).contains(&x) && dy < 0.11;
        if y < 42. && (line || nose) { [235, 232, 228] } else { [124, 122, 119] }
    }).collect();
    let scale = glam::DMat2::from_diagonal(P::new(10., -10.));
    inputs.photo = Some(Photo::new(1300, &pixels, P::new(650., 450.), scale, 0.1, 0));
    inputs
}

#[test]
fn one_roof_can_serve_both_links_and_a_lane_drop_without_blocking_the_passages() {
    let mut inputs = four_roads(true);
    map_ingest::recognize_plazas(&mut inputs);
    assert_eq!(inputs.features.iter().filter(|f| f.toll_stop()).count(), 4);
    // Leave one mapped mainline stop in place. Repeating inference
    // should yield the same four rows and retain that exact identifier.
    let mut partial = inputs.features.iter().find(|f| f.toll_stop()
        && matches!(f.geometry, Geometry::Point(p) if (p.y + 20.).abs() < 0.1)).unwrap().clone();
    partial.id = Id::new(Kind::OsmNode, 31);
    partial.evidence = Evidence::Mapped;
    inputs.features.retain(|f| !f.toll_stop());
    inputs.features.push(partial);
    for _ in 0..2 { map_ingest::recognize_plazas(&mut inputs); }
    assert_eq!(inputs.features.iter().filter(|f| f.toll_stop()).count(), 4);
    assert!(inputs.features.iter().any(|f| f.toll_stop() && f.id.number() == 31));
    let (roads, mut ground) = map_roads::build(&inputs);
    let paint = map_markings::build(&inputs, &roads);
    let env = map_environment::build_with_paint(&inputs, &roads, &mut ground, &paint.paint);
    let mut counts: Vec<_> = roads.toll_fans.iter().map(|f| f.channels).collect();
    counts.sort_unstable();
    assert_eq!(counts, [2, 3, 4, 7]);
    clear(&env, &ground, P::ZERO, P::X, 16, 5., 3.);
    for x in [-24., 24.] {
        let at = P::new(x, -10.);
        let walls = env.barriers.iter().filter(|b| b.material == Material::Concrete && b.height > 0.5
            && geom::project(&b.line, at).1 < 0.25).count();
        assert_eq!(walls, 1, "missing separation between opposing banks at {at}");
    }
    for i in -7..=7 {
        let p = P::Y * (5. * f64::from(i));
        let bases = env.platforms.iter().filter(|v| v.bottom < ground.floor(p) && v.polygon.contains(p)).count();
        assert_eq!(bases, 1, "expected one shared island at {p:?}");
    }
    let exit = |node| roads.roads.iter().find(|r| r.from == node).unwrap();
    assert_eq!((exit(31).lanes, exit(31).to, exit(32).lanes), (4, 32, 3));
    assert_eq!(exit(31).line.last(), exit(32).line.first());
    assert_eq!(exit(31).speed, exit(32).speed);
    for x in [-58., 58.] {
        for y in [-30., -10., 25.] {
            let paved = roads.asphalt.contains(P::new(x, y));
            assert_eq!(paved, x < 0. || y != -30., "wrong forecourt at {x}, {y}");
        }
    }
}

#[test]
fn narrow_unconfirmed_links_and_free_bypasses_do_not_inherit_a_toll() {
    let mut bypass = four_roads(true);
    bypass.features[1].tags.insert("toll".into(), "no".into());
    for mut inputs in [four_roads(false), bypass] {
        map_ingest::recognize_plazas(&mut inputs);
        for gate in inputs.features.iter().filter(|f| f.toll_stop()) {
            let Geometry::Point(p) = gate.geometry else { panic!() };
            assert!(p.y.abs() < 25., "unsupported link at {p}");
        }
        // The main road may still have its own measured channels.
        let (roads, _) = map_roads::build(&inputs);
        for link in roads.roads.iter().filter(|r| r.class == "motorway_link") {
            assert_eq!(link.lanes, 1);
            let path = geom::stroke(&link.line, 3., geom::Cap::Butt);
            assert!(roads.toll_fans.iter().all(|f| path.and(&f.apron.clone().into()).is_empty()));
        }
    }
}

/// The eave is broader than the nominal motorway. Bright island tips
/// and a dark cabinet on either side of the roof survive a worn apron,
/// even where the thin white lines have disappeared.
fn pale_apron(lanes: u32, shift: f64, both_sides: bool) -> Inputs {
    let mut inputs = synthetic(false, false);
    let way = &mut inputs.features[1];
    way.tags.insert("lanes".into(), lanes.to_string());
    way.geometry = Geometry::Line(vec![(1, -P::X * 186.), (2, P::ZERO)]);
    let mut exit = way.clone();
    exit.id = Id::new(Kind::OsmWay, 5);
    exit.geometry = Geometry::Line(vec![(2, P::ZERO), (3, P::X * 140.)]);
    inputs.features.push(exit);
    let pixels: Vec<_> = (0..700 * 500).map(|i| {
        let x = f64::from(i % 700 - 350) / 10.;
        let y = f64::from(250 - i / 700) / 10. - shift;
        let dy = (y - (y / 5.).round() * 5.).abs();
        if (both_sides || x < 0.) && y.abs() < f64::from(lanes) * 2.5 - 4. && dy <= 0.6 && (8. ..28.).contains(&x.abs()) {
            if x.abs() >= 17. { [238; 3] } else { [50; 3] }
        } else { [156; 3] }
    }).collect();
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    inputs.photo = Some(Photo::new(700, &pixels, P::new(350., 250.), matrix, 0.1, 0));
    inputs
}

#[test]
fn an_offset_row_aligns_the_paint_and_islands_and_tapers_both_approaches() {
    let inputs = pale_apron(6, 2., true);
    let (roads, mut ground) = map_roads::build(&inputs);
    assert_eq!(roads.toll_tapers.len(), 2);
    let centre = roads.toll_point(inputs.features[0].id, P::ZERO);
    assert!(centre.distance(P::Y * 2.) < 0.3);
    for (i, r) in roads.roads.iter().enumerate() {
        assert_eq!(r.lanes, 6);
        let length = geom::length(&r.line);
        let gate = geom::project(&r.line, centre).0;
        let width = |s| r.toll_width(s, roads.toll_tapers.get(&i));
        assert!((width(gate) - 30.).abs() < 0.6);
        assert_eq!(width(length - gate), r.width);
        assert!(r.line[0].y.abs() < 0.01 || r.line.last().unwrap().y.abs() < 0.01);
    }
    let paint = map_markings::build(&inputs, &roads);
    let env = map_environment::build_with_paint(&inputs, &roads, &mut ground, &paint.paint);
    assert!(env.platforms.iter().filter(|p| p.bottom < 410.).count() >= 5);
    clear(&env, &ground, centre, P::X, 6, 5., 2.96);
    for x in [-38., 38.] {
        let outer = centre + P::new(x, 10.);
        assert!(paint.paint.iter().any(|p| p.kind == Marking::Lane
            && p.polygon.rings[0].iter().any(|q| (q.x - x).abs() < 6. && (q.y - outer.y).abs() < 0.4)),
            "no outer guide at {outer:?}");
    }
}

#[test]
fn a_bank_on_one_way_flares_and_recovers_on_both_sides_of_the_stop() {
    let mut inputs = pale_apron(8, 1., true);
    inputs.features.pop();
    inputs.features[1].geometry = Geometry::Line(vec![(1, -P::X * 76.), (2, P::ZERO), (3, P::X * 54.)]);
    // A bank of earth on the nominal shoulder must stay out of the
    // outer payment lane as the carriageway spreads under the canopy.
    let terrain = &mut inputs.terrain;
    for (i, z) in terrain.heights.iter_mut().enumerate() {
        let y = terrain.origin.y + terrain.step * (i / terrain.columns) as f64;
        if y >= 16. { *z += 4.; }
    }
    let (roads, ground) = map_roads::build(&inputs);
    let [r] = roads.roads.as_slice() else { panic!("split a continuous way"); };
    let centre = roads.toll_point(inputs.features[0].id, P::ZERO);
    let station = geom::project(&r.line, centre).0;
    let length = geom::length(&r.line);
    let t = roads.toll_tapers.get(&0).expect("missing measured bank");
    let width = |s| r.toll_width(s, Some(t));
    assert_eq!([width(0.), width(length)], [r.width; 2]);
    assert!((width(station) - 40.).abs() < 0.8);
    let paint = map_markings::build(&inputs, &roads);
    for side in [-1., 1.] {
        let start = station + side * 22.;
        assert!((width(start) - width(station)).abs() < 0.01);
        assert!(width(start + side * 15.) < width(station) - 1.);
        // A 2.5 m dash starts at 41 m. Its outer divider has already
        // moved inward with the pavement. Leave the gap before the next.
        let divider = |d| {
            let s = station + side * d;
            let (p, dir) = geom::at(&r.line, s).unwrap();
            let point = p + dir.perp() * (width(s) * 3. / 8.);
            paint.paint.iter().any(|m| m.kind == Marking::Lane && m.polygon.contains(point))
        };
        assert!(divider(42.), "missing tapered dash on side {side}");
        assert!(!divider(45.), "filled the dash gap on side {side}");
        for s in [station, start, start + side * 12.] {
            let (p, dir) = geom::at(&r.line, s).unwrap();
            let outer = p + dir.perp() * (width(s) * 7. / 16.);
            assert!((ground.floor(outer) - ground.floor(p)).abs() < 1., "step at {outer}");
        }
    }
}

#[test]
fn sparse_equipment_or_explicit_widths_cannot_move_the_road() {
    let mut mapped = pale_apron(6, 2., true);
    for w in mapped.features.iter_mut().filter(|f| f.is("highway", "motorway")) {
        w.tags.insert("width".into(), "23".into());
    }
    let mut undivided = pale_apron(6, 0., true);
    for f in undivided.features.iter_mut().filter(|f| f.tag("highway").is_some()) {
        f.tags.insert("oneway".into(), "no".into());
    }
    let mut repeated = pale_apron(6, 2., true);
    repeated.features.push(Feature {
        id: Id::new(Kind::OsmNode, 9), geometry: Geometry::Point(P::X * 58.), ..repeated.features[0].clone()
    });
    for inputs in [mapped, undivided, repeated, pale_apron(6, 2., false), pale_apron(6, 5., true)] {
        let (roads, _) = map_roads::build(&inputs);
        assert!(roads.toll_tapers.is_empty());
        assert!(roads.toll_centres.is_empty());
        assert!(roads.roads.iter().all(|r| r.width < 24. && r.lanes == 6));
    }
}

#[test]
fn measured_width_continues_when_the_speed_limit_changes_at_the_gate() {
    let mut inputs = synthetic(true, true);
    let way = &mut inputs.features[1];
    way.tags.insert("lanes".into(), "8".into());
    way.geometry = Geometry::Line(vec![(1, -P::X * 110.), (2, P::ZERO)]);
    let mut exit = way.clone();
    exit.id = Id::new(Kind::OsmWay, 5);
    exit.geometry = Geometry::Line(vec![(2, P::ZERO), (3, P::X * 110.)]);
    exit.tags.insert("maxspeed".into(), "110".into());
    inputs.features.push(exit);

    let (roads, mut ground) = map_roads::build(&inputs);
    assert_eq!(roads.roads.len(), 2);
    for road in &roads.roads {
        assert_eq!(road.lanes, 8);
        assert_eq!(road.width_evidence, Evidence::Detected);
        assert!((road.width - 40.).abs() < 0.5);
    }
    let env = map_environment::build(&inputs, &roads, &mut ground);
    assert!(env.platforms.iter().filter(|p| p.bottom < 410.).count() >= 7);
    clear(&env, &ground, P::ZERO, P::X, 8, 5., 3.);

    let guides = |inputs: &Inputs, roads: &map_core::Roads| {
        let paint = map_markings::build(inputs, roads);
        for x in [-24., 24.] {
            for i in -3..=3 {
                let tip = P::new(x, f64::from(i) * 5.);
                assert!(paint.paint.iter().any(|p| p.kind == Marking::Hatch && p.evidence == Evidence::Detected
                    && p.polygon.contains(tip)), "missing painted tip at {tip:?}");
            }
        }
    };
    guides(&inputs, &roads);
    // The exit can come first in the source ordering.
    inputs.features[3].id = Id::new(Kind::OsmWay, 2);
    inputs.features.sort_by_key(|f| f.id);
    guides(&inputs, &map_roads::build(&inputs).0);

    let way = inputs.features.iter_mut().find(|f| f.id == Id::new(Kind::OsmWay, 3)).unwrap();
    way.tags.insert("maxspeed".into(), "110".into());
    let (roads, _) = map_roads::build(&inputs);
    assert!(roads.roads.iter().all(|r| r.width_evidence != Evidence::Detected));
}

#[test]
fn measured_channels_share_the_apron_with_two_through_lanes() {
    let inputs = synthetic(true, true);
    let (roads, mut ground) = map_roads::build(&inputs);
    assert_eq!(roads.roads[0].lanes, 2);
    assert_eq!(roads.toll_fans.len(), 1);
    let bank = &roads.toll_fans[0];
    assert_eq!(bank.channels, 8);
    assert!((bank.pitch - 5.).abs() < 0.1);
    let paint = map_markings::build(&inputs, &roads);
    let env = map_environment::build(&inputs, &roads, &mut ground);
    for k in -3..=3 {
        let y = f64::from(k) * bank.pitch;
        assert!(roads.asphalt.contains(P::new(4., y)));
        assert!(env.platforms.iter().any(|p| p.id == bank.booth && p.bottom < 410. && p.polygon.contains(P::new(0., y))), "no island {k}");
        // At the island there are two edge lines. Its pointed end leads
        // into a single painted divider farther up the approach.
        for side in [-1., 1.] {
            let edge = [P::new(-18., y + side * 0.2), P::new(-18., y + side * 1.1)];
            assert!(paint.paint.iter().any(|p| p.kind == Marking::Lane
                && !Shape::from(p.polygon.clone()).clip(&edge, true).is_empty()), "island {k} side {side}");
        }
        assert!(paint.paint.iter().any(|p| p.kind == Marking::Hatch && p.evidence == Evidence::Detected
            && p.polygon.contains(P::new(-24., y))), "no painted nose {k}");
        assert!(paint.paint.iter().any(|p| p.kind == Marking::Lane && p.polygon.contains(P::new(-40., y))), "no divider {k}");
    }
    clear(&env, &ground, bank.centre, bank.along, bank.channels, bank.pitch, 2.96);
    clear(&env, &ground, P::ZERO, P::X, 2, roads.roads[0].width / 2., 2.96);
}

#[test]
fn neither_a_row_of_vehicles_nor_thin_white_lines_are_islands() {
    for (noses, stripes) in [(false, true), (true, false)] {
        let inputs = synthetic(noses, stripes);
        let (roads, _) = map_roads::build(&inputs);
        assert!(roads.toll_fans.is_empty());
        assert!(!roads.asphalt.contains(P::new(0., 12.)));
    }
}

fn compact(noses: bool, stripes: bool) -> Inputs {
    let mut inputs = synthetic(noses, stripes);
    let mut first = inputs.features.remove(0);
    let mut road = inputs.features.remove(0);
    road.tags.remove("lanes");
    road.tags.insert("highway".into(), "motorway_link".into());
    for (k, y, dir) in [(0, -12.5, 1.), (1, 7.5, -1.)] {
        let centre = P::Y * y;
        let delta = P::X * dir * 60.7;
        first.id = Id::new(Kind::OsmNode, 10 + k);
        first.geometry = Geometry::Point(centre);
        road.id = Id::new(Kind::OsmWay, 20 + k);
        road.geometry = Geometry::Line(vec![(30 + k, centre - delta), (10 + k, centre), (40 + k, centre + delta)]);
        inputs.features.extend([first.clone(), road.clone()]);
    }
    inputs.features.sort_by_key(|f| f.id);
    inputs
}

#[test]
fn two_unmarked_links_share_a_measured_row_of_eight_payment_channels() {
    let inputs = compact(true, true);
    let (roads, mut ground) = map_roads::build(&inputs);
    assert_eq!(roads.roads.len(), 2);
    assert!(roads.roads.iter().all(|r| r.lanes == 1 && r.width < 4.1));
    assert_eq!(roads.toll_fans.iter().map(|f| f.channels).collect::<Vec<_>>(), [3, 5]);
    let paint = map_markings::build(&inputs, &roads);
    let env = map_environment::build_with_paint(&inputs, &roads, &mut ground, &paint.paint);
    // The adjacent banks share their centre island. Include both outer
    // islands and keep the full approach paved up to the merge.
    let islands = env.platforms.iter().filter(|p| roads.toll_fans.iter().any(|b| b.booth == p.id)
        && p.bottom < ground.floor(p.polygon.centroid())).count();
    assert_eq!(islands, 9);
    for bank in &roads.toll_fans {
        assert!(bank.edges == map_core::TollEdges::Both && bank.approach.iter().all(|&d| (50. ..51.).contains(&d)));
        assert!((bank.pitch - 5.).abs() < 0.08);
        assert!(env.platforms.iter().filter(|p| p.id == bank.booth && p.bottom < 410.).count() >= bank.channels as usize - 1);
        clear(&env, &ground, bank.centre, bank.along, bank.channels, bank.pitch, 2.96);
        for path in bank.paths() {
            assert!(roads.asphalt.contains(path[0]) && roads.asphalt.contains(path[1]));
            clear_islands(&env, bank.booth, &path, 2.96);
        }
    }
}

#[test]
fn a_likely_roof_without_booth_or_lane_tags_needs_both_approaches_in_the_photo() {
    for (noses, stripes, fee, mapped, expected) in [
        (true, true, Some("yes"), 0, 2), (true, true, Some("yes"), 1, 2),
        (false, true, Some("yes"), 0, 0), (true, false, Some("yes"), 1, 1),
        (true, true, None, 0, 2), (true, true, None, 1, 2),
        (false, true, None, 0, 0), (true, false, None, 0, 0),
        (true, true, Some("no"), 0, 0), (true, true, Some("no"), 1, 1),
    ] {
        let mut inputs = compact(noses, stripes);
        for f in inputs.features.iter_mut().filter(|f| f.is("highway", "motorway_link")) {
            if let Some(value) = fee { f.tags.insert("toll".into(), value.into()); }
            else { f.tags.remove("toll"); }
        }
        inputs.features.retain(|f| !f.is("barrier", "toll_booth") || (mapped == 1 && f.id.number() == 10));
        map_ingest::recognize_plazas(&mut inputs);
        map_ingest::recognize_plazas(&mut inputs);
        assert_eq!(inputs.features.iter().filter(|f| f.is("barrier", "toll_booth")).count(), expected);
        assert_eq!(inputs.features.iter().filter(|f| f.evidence == Evidence::Inferred).count(), expected - mapped);
        if expected == 2 {
            let (roads, _) = map_roads::build(&inputs);
            let mut channels = roads.toll_fans.iter().map(|f| f.channels).collect::<Vec<_>>();
            channels.sort_unstable();
            assert_eq!(channels, [3, 5]);
        }
    }
}

/// A three-lane entrance and five-lane exit. The outside is painted,
/// with a raised median continuing beyond the seven island noses.
fn divided(outer_lines: bool, median: bool, all_tips: bool) -> Inputs {
    divided_with_surface(outer_lines, median, all_tips, |_, _| [121, 123, 125])
}

fn divided_with_surface(outer_lines: bool, median: bool, all_tips: bool, surface: impl Fn(f64, f64) -> [u8; 3]) -> Inputs {
    let mut inputs = compact(false, false);
    for link in inputs.features.iter_mut().filter(|w| w.is("highway", "motorway_link")) {
        link.tags.insert("lanes".into(), "1".into());
    }
    let pixels: Vec<_> = (0..1200 * 600).map(|i| {
        let x = f64::from(i % 1200 - 600) / 10.;
        let y = f64::from(300 - i / 1200) / 10.;
        let d = x.abs();
        let tip = (14. ..31.).contains(&d) && y.abs() < 17. && (all_tips || x > 0. || (y - 10.).abs() > 2.)
            && (y - (y / 5.).round() * 5.).abs() < ((31. - d) * 0.11).min(0.9);
        let edge = (outer_lines || x > 0.) && d > 9. && (y.abs() - 19.25).abs() < 0.13;
        let rail = (median || x < 0.) && d > 28. && ((y + 5.).abs() - 0.8).abs() < 0.16;
        if tip || edge || rail { [233, 236, 234] } else { surface(x, y) }
    }).collect();
    inputs.photo = Some(Photo::new(1200, &pixels, P::new(600., 300.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
    inputs
}

#[test]
fn a_divided_row_ends_at_paint_and_places_one_shared_median_island() {
    let mut inputs = divided(true, true, true);
    inputs.features.retain(|w| !w.toll_stop());
    map_ingest::recognize_plazas(&mut inputs);
    assert_eq!(inputs.features.iter().filter(|w| w.toll_stop()).count(), 2);
    let (roads, mut ground) = map_roads::build(&inputs);
    assert!(roads.roads.iter().all(|r| r.lanes == 1));
    let mut channels = roads.toll_fans.iter().map(|f| f.channels).collect::<Vec<_>>();
    channels.sort_unstable();
    assert_eq!(channels, [3, 5]);
    let paint = map_markings::build(&inputs, &roads);
    let env = map_environment::build_with_paint(&inputs, &roads, &mut ground, &paint.paint);
    let islands = env.platforms.iter().filter(|p| roads.toll_fans.iter().any(|b| b.booth == p.id)
        && p.bottom < ground.floor(p.polygon.centroid())).count();
    assert_eq!(islands, 7);
    for bank in &roads.toll_fans {
        assert_eq!(bank.edges, map_core::TollEdges::Median);
        assert_eq!(bank.noses.len(), 2 * (bank.channels - 1) as usize);
        assert!((bank.pitch - 5.).abs() < 0.15);
        assert!(bank.centre.y * bank.along.x < 0.);
        clear(&env, &ground, bank.centre, bank.along, bank.channels, bank.pitch, 3.);
    }
}

#[test]
fn a_marked_median_keeps_the_approach_paved_past_yellow_paint_but_stops_at_a_verge() {
    for (colour, paved) in [([227, 211, 157], true), ([75, 115, 51], false)] {
        let inputs = divided_with_surface(true, true, true, |x, y| {
            if (47. ..50.).contains(&x) && y < -5. { colour } else { [121, 123, 125] }
        });
        let (roads, _) = map_roads::build(&inputs);
        let entry = roads.toll_fans.iter().find(|f| f.channels == 3).unwrap();
        let beside = P::new(52., -6.);
        assert_eq!(entry.apron.contains(beside), paved);
        assert_eq!(roads.asphalt.contains(beside), paved);
        // The other carriageway and the mapped end of the link stay put.
        assert!(!entry.apron.contains(P::new(52., -4.)));
        assert!(!entry.apron.contains(P::new(60., -6.)));
    }
}

#[test]
fn a_divided_row_requires_edges_median_and_all_inside_islands_on_both_approaches() {
    for mut inputs in [divided(false, true, true), divided(true, false, true), divided(true, true, false)] {
        let (roads, _) = map_roads::build(&inputs);
        assert!(roads.toll_fans.is_empty());
        inputs.features.retain(|w| !w.toll_stop());
        map_ingest::recognize_plazas(&mut inputs);
        assert!(!inputs.features.iter().any(Feature::toll_stop));
    }
}

#[test]
fn a_matched_single_through_lane_on_each_link_can_serve_a_wider_row() {
    for (stripes, restriction, expected) in [
        (true, None, true), (false, None, false),
        (true, Some(("width", "4")), false), (true, Some(("lanes:forward", "1")), false),
        (true, Some(("destination:lanes", "Centre")), false), (true, Some(("toll", "no")), false),
        (true, Some(("lane_markings", "no")), false),
    ] {
        let mut inputs = compact(true, stripes);
        for link in inputs.features.iter_mut().filter(|w| w.is("highway", "motorway_link")) {
            link.tags.insert("lanes".into(), "1".into());
            if link.id.number() == 21 {
                if let Some((key, value)) = restriction { link.tags.insert(key.into(), value.into()); }
            }
        }
        for masked in [false, true] {
            if masked { inputs.features.retain(|w| !w.toll_stop()); }
            map_ingest::recognize_plazas(&mut inputs);
            let stops = inputs.features.iter().filter(|w| w.toll_stop()).count();
            assert_eq!(stops, if expected || !masked { 2 } else { 0 }, "{restriction:?}");
            let (roads, _) = map_roads::build(&inputs);
            assert!(roads.roads.iter().all(|r| r.lanes == 1 && r.width < 4.1));
            let mut channels = roads.toll_fans.iter().map(|f| f.channels).collect::<Vec<_>>();
            channels.sort_unstable();
            if expected { assert_eq!(channels, [3, 5]); }
            else { assert!(channels.is_empty(), "{restriction:?}"); }
        }
    }
}

#[test]
fn missing_width_and_count_need_repeated_islands_and_independent_guides() {
    for (noses, stripes, tag) in [(false, true, None), (true, false, None),
        (true, true, Some(("lanes", "1"))), (true, true, Some(("lane_markings", "no"))),
        (true, true, Some(("toll", "no")))] {
        let mut inputs = compact(noses, stripes);
        if let Some((k, v)) = tag {
            let link = inputs.features.iter_mut().find(|f| f.is("highway", "motorway_link")).unwrap();
            link.tags.insert(k.into(), v.into());
        }
        let (roads, _) = map_roads::build(&inputs);
        assert!(roads.toll_fans.is_empty(), "{tag:?}");
        assert!(roads.toll_centres.is_empty());
    }
}

/// The exit has a short lead-in before traffic splits off. Only the
/// last ten metres of each painted guide are visible near the roof.
fn short_plaza(edges: bool, lines: bool, space: f64) -> Inputs {
    compact_with_bars(edges, lines, space, &[], false)
}

fn compact_with_bars(edges: bool, lines: bool, space: f64, bars: &[(f64, f64)], cars: bool) -> Inputs {
    let mut inputs = synthetic(false, false);
    let road = &mut inputs.features[1];
    road.tags.insert("lanes".into(), "4".into());
    road.geometry = Geometry::Line(vec![(1, P::new(-space, 0.)), (2, P::ZERO), (3, P::new(space, 0.))]);
    let left = if bars.is_empty() { 320 } else { 900 };
    let width = left + 320;
    let pixels: Vec<_> = (0..width * 500).map(|i| {
        let x = f64::from(i % width - left) / 10.;
        let y = f64::from(i / width - 250) / 10.;
        if edges && y > 18. { return [92, 131, 77]; }
        if bars.iter().any(|&(d, w)| y.abs() < w / 2. && if cars {
            (x + d).abs() < 2.1 && (y - (y / 4.).round() * 4.).abs() < 1.
        } else {
            (x + d).abs() < 0.72 && !(2. ..4.).contains(&y)
        }) {
            return [220, 216, 210];
        }
        let entry = (-21. ..-9.).contains(&x);
        let stripe = lines && [-9., -4.5, 4.5, 13.5].iter().any(|d| (y - d).abs() < 0.16);
        let edge = edges && (y + 13.5).abs() < 0.18;
        if entry && (stripe || edge) { [222, 219, 216] } else { [166, 164, 162] }
    }).collect();
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    inputs.photo = Some(Photo::new(width as usize, &pixels, P::new(f64::from(left), 250.), matrix, 0.1, 0));
    inputs
}

#[test]
fn transverse_bars_measure_the_apron_without_changing_the_approach_lanes() {
    let bars = [(48., 29.), (59., 22.), (72., 16.)];
    let mut inputs = compact_with_bars(true, true, 86., &bars, false);
    let (roads, _) = map_roads::build(&inputs);
    let bank = &roads.toll_fans[0];
    assert_eq!(bank.bars.len(), 3);
    assert_eq!((bank.channels, roads.roads[0].lanes), (7, 4));
    let paint = map_markings::build(&inputs, &roads);
    for ((bar, fraction), (d, width)) in bank.bars.iter().zip(bars) {
        assert!((bar.centroid().x + d).abs() < 0.3);
        assert!((bar.bounds()[1].y - bar.bounds()[0].y - width).abs() < 0.8);
        assert!((0.7..1.).contains(fraction));
        assert!(roads.asphalt.contains(bar.bounds()[1]));
        assert!(paint.paint.iter().any(|p| p.kind == Marking::Hatch && p.evidence == Evidence::Detected
            && p.polygon.contains(bar.centroid()) && p.polygon.area() >= bar.area() * 0.9));
    }
    inputs.features.push(Feature {
        id: Id::new(Kind::OsmWay, 8), source: 0, evidence: Evidence::Mapped,
        geometry: Geometry::Line(vec![(21, P::new(-50., 13.)), (22, P::new(-46., 13.))]),
        tags: [("barrier".into(), "guard_rail".into())].into(),
    });
    assert!(map_roads::build(&inputs).0.toll_fans[0].bars.is_empty());
    for (other, cars) in [(&bars[..2], false), (&[(48., 24.), (59., 24.), (72., 24.)], false), (&bars, true)] {
        let inputs = compact_with_bars(true, true, 86., other, cars);
        let (roads, _) = map_roads::build(&inputs);
        assert!(roads.toll_fans[0].bars.is_empty());
    }
}

#[test]
fn blend_the_outer_warning_bar_into_a_bend_without_crossing_a_barrier() {
    let mut inputs = compact_with_bars(true, true, 94., &[(48., 29.), (59., 22.), (72., 14.)], false);
    inputs.features[1].geometry = Geometry::Line(vec![
        (1, P::new(-94., 4.)), (4, P::new(-56., 0.)), (2, P::ZERO), (3, P::new(94., 0.)),
    ]);
    inputs.features.push(Feature {
        id: Id::new(Kind::OsmWay, 8), source: 0, evidence: Evidence::Mapped,
        geometry: Geometry::Line(vec![(21, P::new(-92., -25.)), (4, P::new(-56., 0.))]),
        tags: [("highway".into(), "service".into()), ("oneway".into(), "yes".into())].into(),
    });
    let bend = P::new(-68., 9.);
    let (roads, _) = map_roads::build(&inputs);
    assert!(roads.asphalt.contains(bend));
    assert!(!roads.asphalt.contains(bend + P::Y));
    assert_eq!(roads.toll_fans[0].bars.len(), 3);

    // If only the smoothed corner is obstructed, keep all three bars.
    inputs.features.push(Feature {
        id: Id::new(Kind::OsmWay, 9), source: 0, evidence: Evidence::Mapped,
        geometry: Geometry::Line(vec![(22, bend), (23, bend + P::X)]),
        tags: [("barrier".into(), "guard_rail".into())].into(),
    });
    let (roads, _) = map_roads::build(&inputs);
    assert!(!roads.asphalt.contains(bend));
    assert_eq!(roads.toll_fans[0].bars.len(), 3);
}

#[test]
fn short_guides_and_both_verges_are_needed_before_a_nearby_split() {
    let inputs = short_plaza(true, true, 53.);
    let (roads, mut ground) = map_roads::build(&inputs);
    let [bank] = roads.toll_fans.as_slice() else { panic!("expected one measured fan") };
    assert_eq!(bank.channels, 7);
    assert!((bank.pitch - 4.5).abs() < 0.08);
    assert!(bank.approach.iter().all(|&d| (28. ..30.).contains(&d)));
    assert_eq!(roads.roads[0].lanes, 4);
    let marks = map_markings::build(&inputs, &roads);
    let env = map_environment::build_with_paint(&inputs, &roads, &mut ground, &marks.paint);
    clear(&env, &ground, bank.centre, bank.along, bank.channels, bank.pitch, 2.96);
    for line in bank.paths() { clear_islands(&env, bank.booth, &line, 2.96); }
    for (edges, lines, space) in [(false, true, 53.), (true, false, 53.), (true, true, 37.)] {
        let (roads, _) = map_roads::build(&short_plaza(edges, lines, space));
        assert!(roads.toll_fans.is_empty());
    }
}

#[test]
fn only_a_shared_pavement_change_extends_the_plaza_between_banks() {
    let mut inputs = synthetic(false, false);
    for (k, side) in [(0, 1.), (10, -1.)] {
        let p = P::new(0., -11.5 * side);
        let mut stop = inputs.features[0].clone();
        let mut way = inputs.features[1].clone();
        stop.id = Id::new(Kind::OsmNode, k + 2);
        stop.geometry = Geometry::Point(p);
        way.id = Id::new(Kind::OsmWay, k + 3);
        way.geometry = Geometry::Line(vec![(k + 1, p - P::X * 95. * side), (k + 2, p), (k + 3, p + P::X * 95. * side)]);
        way.tags.insert("lanes".into(), "4".into());
        if k == 0 { inputs.features[0] = stop; inputs.features[1] = way; }
        else { inputs.features.extend([stop, way]); }
    }
    let photo = |other: f64, median: bool| {
        let pixels: Vec<_> = (0..800 * 200).map(|i| {
            let x = f64::from(i % 800 - 400) / 4.;
            let y = f64::from(i / 800 - 100) / 4.;
            if median && y.abs() < 3. { return [97, 157, 81]; }
            if x.abs() < if y > 0. { other } else { 56. } { [193, 190, 187] } else { [136, 137, 140] }
        }).collect();
        Photo::new(800, &pixels, P::new(400., 100.), glam::DMat2::from_diagonal(P::new(4., -4.)), 0.25, 0)
    };
    for (other, median) in [(0., false), (73., false), (55., true)] {
        inputs.photo = Some(photo(other, median));
        let (roads, _) = map_roads::build(&inputs);
        assert!(roads.toll_slabs.is_empty());
        assert!(!roads.asphalt.contains(P::new(49., 0.)));
    }
    inputs.photo = Some(photo(55., false));
    let (roads, mut ground) = map_roads::build(&inputs);
    for sign in [-1., 1.] {
        assert!(roads.asphalt.contains(P::new(52. * sign, 0.)));
        assert!(roads.toll_slabs.contains(P::new(52. * sign, 0.)));
        assert!(!roads.toll_slabs.contains(P::new(60. * sign, -10.)));
    }
    let paint = map_markings::build(&inputs, &roads);
    let mut env = map_environment::build(&inputs, &roads, &mut ground);
    let dividers: Vec<_> = env.barriers.iter().filter(|b| b.material == Material::Concrete && b.height == 0.86).collect();
    assert_eq!(dividers.len(), 2);
    assert!(dividers.iter().all(|b| b.line.iter().all(|p| p.y.abs() < 0.1 && p.x.abs() <= 56.)));
    let world = crate::tiles::World::new(&inputs, &roads, &ground, &paint, &mut env);
    let id = inputs.frame.tile.descendants(16).find(|&id| inputs.frame.bounds(id)[0] == P::ZERO).unwrap();
    let tile = world.detail(id);
    let surface = tile.meshes.iter().find(|m| m.kind() == Material::Asphalt).unwrap();
    for rgb in [0, 0x898885] { assert!(surface.runs.iter().any(|r| r.rgb == rgb)); }
}

fn paired_plaza() -> Inputs {
    let mut inputs = synthetic(false, false);
    inputs.photo = None;
    let mut features = vec![];
    for (k, sign, lanes) in [(0, 1., 3), (10, -1., 4)] {
        let p = P::new(0., -sign * 11.);
        let mut gate = inputs.features[0].clone();
        gate.id = Id::new(Kind::OsmNode, k + 2);
        gate.geometry = Geometry::Point(p);
        let mut way = inputs.features[1].clone();
        way.id = Id::new(Kind::OsmWay, k + 3);
        way.geometry = Geometry::Line(vec![(k + 1, p - P::X * sign * 98.), (k + 2, p), (k + 3, p + P::X * sign * 98.)]);
        way.tags.insert("lanes".into(), lanes.to_string());
        features.extend([gate, way]);
    }
    let mut roof = inputs.features[2].clone();
    roof.geometry = Geometry::Area(Polygon::rectangle([P::new(-7., -24.), P::new(7., 24.)]));
    let record = Feature {
        id: Id::new(Kind::Survey, 1), geometry: Geometry::Point(P::ZERO), source: 0, evidence: Evidence::Surveyed,
        tags: [("survey:register", "toll_plaza"), ("direction", "90"), ("channels:forward", "4"),
            ("channels:backward", "5"), ("clear_width", "3.5"), ("colour:left", "green")]
            .map(|(k,v)| (k.into(), v.into())).into(),
    };
    features.extend([roof, record]);
    features.sort_by_key(|f| f.id);
    inputs.features = features;
    inputs
}

#[test]
fn a_registered_plaza_keeps_the_through_lanes_and_clears_all_payment_paths() {
    let inputs = paired_plaza();
    let (roads, mut ground) = map_roads::build(&inputs);
    let mut through = roads.roads.iter().map(|r| r.lanes).collect::<Vec<_>>();
    through.sort_unstable();
    assert_eq!(through, [3, 4]);
    let paint = map_markings::build(&inputs, &roads);
    let env = map_environment::build_with_paint(&inputs, &roads, &mut ground, &paint.paint);
    assert_eq!(roads.toll_fans.len(), 2);
    for fan in &roads.toll_fans {
        assert_eq!(fan.register, Some(Id::new(Kind::Survey, 1)));
        assert_eq!(fan.channels, if fan.along.x > 0. { 4 } else { 5 });
        assert!((fan.pitch - 4.86).abs() < 0.01);
        assert!(env.platforms.iter().any(|p| p.id == fan.booth));
        clear(&env, &ground, fan.centre, fan.along, fan.channels, fan.pitch, 3.48);
        for path in fan.paths() { clear_islands(&env, fan.booth, &path, 3.48); }
    }
}

/// A rebuilt two-way plaza with a concrete slab ending 55 m from
/// each gate. Stand the camera on the incoming side of each bank.
fn rebuilt_plaza() -> Inputs {
    let mut inputs = paired_plaza();
    let roof = inputs.features.iter_mut().find(|f| f.is("building", "roof")).unwrap();
    roof.tags.remove("height");
    let survey = inputs.features.iter_mut().find(|f| f.is("survey:register", "toll_plaza")).unwrap();
    for (tag, value) in [("building:material", "wood"), ("roof:solar", "yes"), ("height", "8.5")] {
        survey.tags.insert(tag.into(), value.into());
    }
    let pixels: Vec<_> = (0..800 * 256).map(|i: i32| {
        if (i % 800 - 400).abs() <= 220 { [200, 201, 200] } else { [114, 110, 110] }
    }).collect();
    inputs.photo = Some(Photo::new(800, &pixels, P::new(400., 128.), glam::DMat2::from_diagonal(P::new(4., -4.)), 0.25, 0));
    inputs
}

#[test]
fn registered_passages_have_paired_edges_and_join_the_through_lanes_at_the_slab() {
    let inputs = rebuilt_plaza();
    let (roads, mut ground) = map_roads::build(&inputs);
    let paint = map_markings::build(&inputs, &roads);
    let env = map_environment::build_with_paint(&inputs, &roads, &mut ground, &paint.paint);
    let roof = env.buildings.iter().find(|b| b.usage == "roof").unwrap();
    assert_eq!((roof.height, roof.height_evidence), (8.5, Evidence::Surveyed));
    let panels = env.platforms.iter().filter(|p| p.id == roof.id && p.rgb == 0x20324a).collect::<Vec<_>>();
    assert!(panels.len() > 50);
    assert!(panels.iter().all(|p| p.polygon.rings[0].iter().all(|&q| roof.polygon.contains(q))));
    assert!(env.platforms.iter().any(|p| p.id == roof.id && p.rgb == 0xc08b52));
    assert_eq!(roads.toll_fans.len(), 2);
    for fan in &roads.toll_fans {
        assert!(fan.approach.iter().all(|d| (54. ..=56.).contains(d)), "slab limits {:?}", fan.approach);
        let across = fan.along.perp();
        for [a,b] in fan.paths() {
            for t in [0.10, 0.90] {
                let p = a.lerp(b, t);
                assert!(roads.asphalt.contains(p));
                for sign in [-1., 1.] {
                    let q = p + across * (sign * 1.67);
                    assert!(paint.paint.iter().any(|m| m.material == Material::PaintWhite && m.rgb == 0 && m.polygon.contains(q)), "missing edge at {q:?}");
                }
            }
        }
        for (i, join) in fan.merges.iter().enumerate() {
            let j = join.expect("no transition to the open road");
            assert_eq!(j.lanes, fan.channels - 1);
            let left = fan.paths().next().unwrap()[i];
            let near = j.centre + j.side * (1. - 1. / f64::from(j.lanes));
            let p = left.lerp(near, 0.42);
            assert!(roads.asphalt.contains(p));
            assert_eq!(paint.paint.iter().any(|m| m.rgb == 0x398663 && m.polygon.contains(p)), i == 0);
        }
    }
}

#[test]
fn a_registered_canopy_preserves_explicit_heights_and_solar_exclusions() {
    let mut inputs = rebuilt_plaza();
    let roof = inputs.features.iter_mut().find(|f| f.is("building", "roof")).unwrap();
    roof.tags.insert("height".into(), "7.8".into());
    roof.tags.insert("roof:solar".into(), "no".into());
    roof.tags.insert("building:material".into(), "metal".into());
    let (roads, mut ground) = map_roads::build(&inputs);
    let env = map_environment::build_with_paint(&inputs, &roads, &mut ground, &[]);
    let roof = env.buildings.iter().find(|b| b.usage == "roof").unwrap();
    assert_eq!(roof.height, 7.8);
    assert!(!env.platforms.iter().any(|p| p.id == roof.id && matches!(p.rgb, 0x20324a | 0xc08b52)));
}

#[test]
fn a_stale_or_ambiguous_register_never_moves_just_one_bank() {
    for change in 0..6 {
        let mut inputs = paired_plaza();
        let record = inputs.features.last_mut().unwrap();
        match change {
            0 => { record.tags.insert("direction".into(), "180".into()); }
            1 => { record.tags.insert("channels:forward".into(), "2".into()); }
            2 => { record.tags.insert("channels:backward".into(), "6".into()); }
            3 => record.evidence = Evidence::Mapped,
            4 => {
                let mut other = record.clone();
                other.id = Id::new(Kind::Survey, 2);
                inputs.features.push(other);
            }
            _ => inputs.features.push(Feature {
                id: Id::new(Kind::OsmWay, 18), source: 0, evidence: Evidence::Mapped,
                geometry: Geometry::Line(vec![(20, P::new(-22., 21.)), (21, P::new(22., 21.))]),
                tags: [("barrier".into(), "wall".into())].into(),
            }),
        }
        let (roads, _) = map_roads::build(&inputs);
        assert!(roads.toll_fans.is_empty() && roads.toll_centres.is_empty(), "case {change}");
    }
}

fn compile_banks(name: &str, inputs: &Inputs, gates: &[(Id, P)]) -> Vec<u32> {
    let mut counts = vec![];
    let (roads, mut ground) = map_roads::build(inputs);
    let paint = map_markings::build(inputs, &roads);
    let env = map_environment::build_with_paint(inputs, &roads, &mut ground, &paint.paint);
    let medians = env.barriers.iter().filter(|b| b.material == Material::Concrete && b.height == 0.86).count();
    if name == "it/a1-napoli-nord" {
        let rows = &roads.toll_fans;
        assert_eq!(rows.len(), 4);
        let main = rows.iter().find(|r| r.channels == 11).unwrap();
        for sign in [-1., 1.] {
            let count = (1..main.channels).filter(|&k| {
                let y = (f64::from(main.channels) / 2. - f64::from(k)) * main.pitch;
                let p = main.centre + main.along * (sign * 15.) + main.along.perp() * y;
                env.platforms.iter().any(|v| v.id == main.booth && v.bottom < ground.floor(p) && v.polygon.contains(p))
            }).count();
            assert!(count >= 4, "lost the long islands on side {sign}");
        }
        let left = rows[0].along.perp();
        let mut channels: Vec<_> = rows.iter().flat_map(|row| {
            assert!((5.55..5.95).contains(&row.pitch));
            row.paths().map(move |[p, _]| p + row.along * row.approach[0])
        }).collect();
        channels.sort_by(|a, b| a.dot(left).total_cmp(&b.dot(left)));
        assert_eq!(channels.len(), 20);
        for &p in &channels {
            for s in [-45., 45.] {
                let guide = p + rows[0].along * s;
                assert!(roads.asphalt.contains(guide), "unpaved approach at {guide}");
            }
        }
        for pair in channels.windows(2) {
            let p = (pair[0] + pair[1]) / 2.;
            assert!((pair[0].distance(pair[1]) - rows[0].pitch).abs() < 0.2);
            let islands = env.platforms.iter().filter(|v| rows.iter().any(|r| v.id == r.booth)
                && v.bottom < ground.floor(p) && v.polygon.contains(p)).count();
            assert_eq!(islands, 1, "expected one separating island at {p:?}");
        }
    }
    if name == "it/a9-grandate" { assert!(medians > 0, "missing separation of opposing banks"); }
    if matches!(name, "it/a1-milano-sud" | "it/a58-paullo" | "it/a1-napoli-nord") {
        assert_eq!(medians, 2, "missing median between the measured banks");
    }
    if matches!(name, "it/a21-cremona" | "it/a21-manerbio" | "it/a58-paullo") {
        let islands = env.platforms.iter().filter(|p| gates.iter().any(|&(id, _)| id == p.id)
            && p.bottom < ground.floor(p.polygon.centroid())).count();
        let count = match name { "it/a21-cremona" => 7, "it/a21-manerbio" => 5, _ => 9 };
        assert_eq!(islands, count, "{name} needs one island per divider, sharing the centre island");
        assert_eq!(roads.toll_fans.len(), 2);
    }
    if name == "at/bosruck" {
        let area = roads.toll_slabs.area();
        assert!((7_000. ..7_900.).contains(&area), "{name} lost pavement at the booths: {area} m²");
        assert_eq!(medians, 2, "{name} missing median on the measured apron");
        assert_eq!(roads.toll_fans.len(), 2);
        assert!(roads.toll_fans.iter().all(|f| f.register.is_some() && (f.pitch - 4.86).abs() < 0.01));
        let mut counts: Vec<_> = roads.toll_fans.iter().map(|f| (f.along.y > 0., f.channels)).collect();
        counts.sort_unstable();
        assert_eq!(counts, [(false, 7), (true, 6)]);
        assert!(roads.notes.iter().all(|n| n.stage != "toll"));
    } else {
        assert!(roads.toll_slabs.is_empty(), "{name} unconfirmed pavement change");
    }
    println!("{name} {medians} median sections");
    if matches!(name, "it/a1-milano-sud" | "it/a9-grandate" | "it/a58-paullo" | "it/a21-cremona" | "it/a21-manerbio") {
        let triangles = paint.paint.iter().filter(|m| m.kind == Marking::Hatch && m.material == Material::PaintWhite
            && m.evidence == Evidence::Detected && m.polygon.rings[0].len() == 3 && m.polygon.area() >= 2.
            && gates.iter().any(|&(_, p)| p.distance(m.polygon.centroid()) < 65.)).count();
        assert!(triangles >= 3, "{name} missing payment island markings");
        let extended = env.platforms.iter().filter(|p| p.material == Material::Concrete
            && gates.iter().any(|&(id, _)| p.id == id)
            && p.polygon.rings[0].len() > 4 && {
                let [a, b] = p.polygon.bounds();
                a.distance(b) > 15.
            }).count();
        println!("{name} {extended} extended islands");
        let minimum = match name { "it/a21-cremona" => 6, "it/a21-manerbio" => 4, _ => 3 };
        assert!(extended >= minimum, "{name} missing island extensions");
    }
    if name == "it/a1-milano-sud" {
        let arrows = || paint.paint.iter().filter(|p| p.kind == Marking::Arrow && p.evidence == Evidence::Detected);
        assert!(arrows().filter(|p| p.rgb != 0).count() >= 3, "missing blue chevrons");
        assert!(arrows().filter(|p| p.material == Material::PaintYellow).count() >= 3, "missing yellow chevrons");
        assert_eq!(roads.toll_centres.len(), 2);
        assert!(roads.toll_fans.is_empty());
        for rgb in [0x248abc, 0xffc127] {
            assert!(env.platforms.iter().any(|p| p.material == Material::Metal && p.rgb == rgb), "missing trim {rgb:x}");
        }
    }
    for &(id, p) in gates {
        let p = roads.toll_point(id, p);
        let (i, road) = roads.roads.iter().enumerate().filter(|(_, r)| geom::project(&r.line, p).1 < 0.6).max_by_key(|(_, r)| r.lanes).unwrap();
        let station = geom::project(&road.line, p).0;
        let width = road.toll_width(station, roads.toll_tapers.get(&i));
        let (q, dir) = geom::at(&road.line, station).unwrap();
        assert_eq!(road.structure, map_core::Structure::Ground);
        if name == "it/a1-roma-sud" && road.lanes == 15 {
            let chevrons = || paint.paint.iter().filter(|m| {
                let d = m.polygon.centroid() - q;
                m.kind == Marking::Arrow && m.evidence == Evidence::Detected
                    && (-86. ..-26.).contains(&d.dot(dir)) && d.dot(dir.perp()).abs() < width / 2.
            });
            assert!(chevrons().filter(|m| m.rgb == 0x248abc).count() >= 3);
            for side in [-1., 1.] {
                assert!(chevrons().filter(|m| m.material == Material::PaintYellow
                    && (m.polygon.centroid() - q).dot(dir.perp()) * side > 20.).count() >= 5,
                    "lost the outer yellow row on side {side}");
            }
        }
        let measured = match (name, road.lanes) {
            ("it/a22-brennero", 13) => Some(70. ..73.),
            ("it/a22-brennero", 6) => Some(31. ..35.),
            ("it/a22-brennero", 5) => Some(26. ..29.),
            ("it/a1-roma-sud", 15) => Some(84. ..88.),
            ("it/a1-roma-sud", 7) => Some(37. ..40.),
            _ => None,
        };
        if let Some(range) = measured {
            assert!(range.contains(&width), "{name} lost measured width for {} lanes ({width:.1} m)", road.lanes);
            // A verge island must never make up for a missing divider.
            for k in 1..road.lanes {
                let side = width * (0.5 - f64::from(k) / f64::from(road.lanes));
                assert!(env.platforms.iter().any(|p| {
                    let c = p.polygon.centroid();
                    p.id == id && p.material == Material::Concrete && p.bottom < ground.floor(c)
                        && ((c - q).dot(dir.perp()) - side).abs() < 0.5
                }), "{name} missing island {k} of {} payment lanes", road.lanes);
            }
        }
        if name == "si/hrusica" && road.lanes == 4 {
            let fan = roads.toll_fans.iter().find(|f| f.booth == id).expect("missing short payment apron");
            assert_eq!(fan.channels, 7);
            assert!((4.4..4.7).contains(&fan.pitch));
            assert!(fan.approach.iter().all(|&d| (20. ..36.).contains(&d)));
            assert_eq!(fan.bars.len(), 3, "missing transverse approach bars");
            for (bar, _) in &fan.bars {
                assert!(paint.paint.iter().any(|p| p.kind == Marking::Hatch && p.evidence == Evidence::Detected
                    && p.polygon.contains(bar.centroid()) && p.polygon.area() > 13.));
            }
            let islands = env.platforms.iter().filter(|p| p.id == id && p.bottom < ground.floor(p.polygon.centroid())).count();
            assert!(islands >= 6, "missing islands between payment channels");
        }
        if name == "it/a58-paullo" {
            assert_eq!(road.lanes, 1, "preserve the single through road on either side");
            let fan = roads.toll_fans.iter().find(|f| f.booth == id).expect("missing Paullo payment channels");
            assert!((5. ..5.5).contains(&fan.pitch));
            if fan.channels == 5 {
                let mut mixed: Vec<_> = paint.paint.iter().filter_map(|m| {
                    let pos = m.polygon.centroid() - fan.centre;
                    let ahead = pos.dot(fan.along);
                    (m.kind == Marking::Arrow && m.evidence == Evidence::Detected && (-55. ..-30.).contains(&ahead)
                        && (pos.dot(fan.along.perp()) - fan.pitch).abs() < 1.5).then_some((-ahead, m.rgb))
                }).collect();
                mixed.sort_by(|a, b| a.0.total_cmp(&b.0));
                assert_eq!(mixed.iter().map(|p| p.1).collect::<Vec<_>>(), [0, 0x248abc, 0, 0x248abc]);
            }
            counts.push(fan.channels);
        } else if matches!(name, "it/a21-cremona" | "it/a21-manerbio") {
            let fan = roads.toll_fans.iter().find(|f| f.booth == id).expect("missing divided bank");
            assert_eq!(road.lanes, 1);
            assert_eq!(fan.edges, map_core::TollEdges::Median);
            let (expected, pitch) = if name == "it/a21-cremona" {
                (if fan.along.x < 0. { 5 } else { 3 }, 5.42)
            } else {
                (if fan.along.y > 0. { 2 } else { 4 }, 5.76)
            };
            assert_eq!(fan.channels, expected, "{name} wrong side of median");
            for side in [-1., 1.] {
                let mut dividers: Vec<_> = fan.noses.iter().filter(|t| t.start * side > 0.).map(|t| t.divider).collect();
                dividers.sort_unstable();
                assert_eq!(dividers, (1..expected).collect::<Vec<_>>(), "{name} incomplete island tips");
            }
            let arrows = paint.paint.iter().filter(|p| p.kind == Marking::Arrow
                && p.material == Material::PaintYellow && p.evidence == Evidence::Detected
                && fan.apron.contains(p.polygon.centroid()));
            let expected_arrows = match fan.channels { 5 | 3 => 4, 4 => 9, _ => 0 };
            assert_eq!(arrows.count(), expected_arrows, "{name} payment chevrons");

            assert!((fan.pitch - pitch).abs() < 0.15);
            counts.push(fan.channels);
        } else if name == "it/a1-napoli-nord" {
            if let Some(fan) = roads.toll_fans.iter().find(|bank| bank.booth == id) {
                assert!(matches!((road.lanes, fan.channels), (1, 2 | 3) | (3, 11) | (4, 4)));
                counts.push(fan.channels);
            } else { counts.push(road.lanes); }
        } else {
            counts.push(road.lanes);
        }
        if name == "it/a1-milano-sud" {
            assert!((road.width - f64::from(road.lanes) * 5.).abs() < 0.1);
            let approach = || paint.paint.iter().filter(|p| {
                let d = p.polygon.centroid() - q;
                p.evidence == Evidence::Detected && (-66. ..-15.).contains(&d.dot(dir))
                    && d.dot(dir.perp()).abs() < road.width * 0.5
            });
            if road.lanes == 22 {
                // Five transverse bars twice in each of nine channels.
                // The farther row straddles the change of lane count.
                for i in 0..9 {
                    let y = -2.5 - 5. * f64::from(i);
                    for station in [36.5, 56.5] {
                        let bars = approach().filter(|p| {
                            let at = p.polygon.centroid() - q;
                            p.kind == Marking::Hatch && p.material == Material::PaintWhite
                                && p.polygon.rings[0].len() == 4 && (at.dot(dir.perp()) - y).abs() < 0.5
                                && (at.dot(dir) + station).abs() < 2.5
                        }).count();
                        assert_eq!(bars, 5, "transverse bars at {y} m, {station} m before booths");
                    }
                }
                // Check separate lane positions. Short fragments at a
                // way split must not compensate for a missing stripe.
                for (kind, offsets) in [(Material::PaintYellow, &[50., 45.][..]), (Material::PaintWhite, &[35., 30., 25., 20., 15., 10., 5.][..])] {
                    for &y in offsets {
                        let rgb = if kind == Material::PaintWhite { 0x248abc } else { 0 };
                        assert!(approach().any(|p| p.kind == Marking::Lane && p.rgb == rgb && p.material == kind && p.polygon.area() > 1.
                            && ((p.polygon.centroid() - q).dot(dir.perp()) - y).abs() < 0.5), "no guide at {y} m");
                    }
                }
            } else {
                // A row angled across the approach used to jump into the
                // adjacent lane halfway through the way.
                for y in [10., 15., 20.] {
                    assert!(approach().filter(|p| p.kind == Marking::Arrow && p.material == Material::PaintYellow
                        && ((p.polygon.centroid() - q).dot(dir.perp()) - y).abs() < 1.5).count() >= 3, "missing yellow row at {y} m");
                }
            }
        }
        if name == "it/a9-grandate" {
            let fan = roads.toll_fans.iter().find(|f| f.booth == id);
            let (centre, width) = fan.map_or((q, road.width), |f| (f.centre, f.pitch * f64::from(f.channels)));
            for colour in [Material::PaintWhite, Material::PaintYellow] {
                let n = paint.paint.iter().filter(|m| {
                    let v = m.polygon.centroid() - centre;
                    m.kind == Marking::Arrow && m.evidence == Evidence::Detected && m.material == colour
                        && (colour == Material::PaintYellow || m.rgb == 0x248abc)
                        && (-66. ..-22.).contains(&v.dot(dir)) && v.dot(dir.perp()).abs() < 0.5 * width
                }).count();
                assert!(n >= 3, "missing {colour:?} row at {id:?}");
            }
        }
        if name == "it/a9-grandate" && road.lanes == 2 {
            let fan = roads.toll_fans.iter().find(|f| f.booth == id).expect("missing A9 payment channels");
            assert_eq!(fan.channels, 9);
            assert!((5.5..6.).contains(&fan.pitch));
        }
        assert!(env.platforms.iter().any(|part| part.id == id && part.bottom < ground.floor(q)), "{name} no island at {id:?}");
        clear(&env, &ground, q, dir, road.lanes, width / f64::from(road.lanes), 2.96);
        for (j, r) in roads.roads.iter().enumerate().filter(|(_, r)| r.structure == road.structure && r.lanes == road.lanes) {
            let (station, distance) = geom::project(&r.line, q);
            let taper = roads.toll_tapers.get(&j);
            if distance >= 28. || (r.toll_width(station, taper) - width).abs() >= 0.15 { continue; }
            // Follow the actual lane as the paved bank narrows on either arm.
            let offsets = geom::offset(&r.line, 1.);
            let mut s = 0.;
            let normals: Vec<_> = r.line.iter().enumerate().map(|(k, &p)| {
                if k > 0 { s += p.distance(r.line[k - 1]); }
                (offsets[k] - p) * r.toll_width(s, taper)
            }).collect();
            for lane in 0..r.lanes {
                let share = 0.5 - (f64::from(lane) + 0.5) / f64::from(r.lanes);
                let line: Vec<_> = r.line.iter().zip(&normals).map(|(&p, &v)| p + v * share).collect();
                clear_islands(&env, id, &line, 2.96);
            }
        }
        let nearby = paint.paint.iter().filter(|m| matches!(m.kind, Marking::Edge | Marking::Lane)
            && m.polygon.centroid().distance(q) < 60.).count();
        assert!(nearby >= road.lanes as usize, "{name} missing toll paint");
        println!("{name} {} lanes over {width:.1} m, {nearby} nearby guides", road.lanes);
    }
    for fan in &roads.toll_fans {
        // One centimetre on either side for geometry rounding at the kerb.
        let width = if fan.register.is_some() { 3.48 } else { 2.96 };
        clear(&env, &ground, fan.centre, fan.along, fan.channels, fan.pitch, width);
        for line in fan.paths() { clear_islands(&env, fan.booth, &line, width); }
        println!("{name} {} payment channels at {:.2} m", fan.channels, fan.pitch);
    }
    counts
}

#[test]
#[ignore = "requires the fetched toll regions in FSDVIZ_MAP_CACHE"]
fn check_plazas() {
    let cache = std::env::var_os("FSDVIZ_MAP_CACHE").expect("set FSDVIZ_MAP_CACHE");
    // Each Maps job has one region in its offline cache. Keep the local
    // all-sites check and make a mistyped or missing case fail in CI.
    let selected = std::env::var("FSDVIZ_TEST_PLAZA").ok();
    let mut checked = 0;
    for (name, expected) in [
        ("it/a21-cremona", &[3, 5][..]), ("it/a21-manerbio", &[2, 4]),
        ("it/a58-paullo", &[3, 5]), ("it/a1-milano-sud", &[9, 22]), ("it/a9-grandate", &[2, 11]),
        ("at/bosruck", &[5, 6]), ("si/hrusica", &[1, 4]),
        ("it/a22-brennero", &[1, 1, 1, 5, 6, 13]), ("it/a1-roma-sud", &[7, 15]),
        ("it/a1-napoli-nord", &[1, 1, 1, 1, 2, 3, 4, 11]),
    ] {
        if selected.as_ref().is_some_and(|id| *id != name.replace('/', "-")) { continue; }
        let region = Region::read(&Path::new("../../regions").join(format!("{name}.toml"))).unwrap();
        let library = Library::open(&region, Path::new(&cache)).unwrap();
        let mut counts = vec![];
        for &unit in library.units() {
            let mut inputs = library.inputs(unit).unwrap();
            let gates: Vec<_> = inputs.features.iter().filter_map(|f| match f.geometry {
                Geometry::Point(p) if f.is("barrier", "toll_booth")
                    && inputs.frame.fraction(p).iter().all(|k| (0. ..1.).contains(k)) => Some((f.id, p)),
                _ => None,
            }).collect();
            if gates.is_empty() { continue; }
            // Test the fallback with labels hidden, then restore the exact
            // source for checking mapped booths, lanes and clearance.
            let original = std::mem::take(&mut inputs.features);
            inputs.features = original.iter().filter(|f| !f.is("barrier", "toll_booth")).cloned().collect();
            map_ingest::recognize_plazas(&mut inputs);
            let found: Vec<_> = inputs.features.iter().filter_map(|f| match f.geometry {
                Geometry::Point(p) if f.is("barrier", "toll_booth") => Some((f.id, p)),
                _ => None,
            }).collect();
            for &(id, p) in &found {
                assert_eq!(gates.iter().filter(|&&(_, q)| q.distance(p) < 6.).count(), 1, "{name} unmatched bank {id:?}");
            }
            // Require the geometry to survive, too. The single service
            // lane is outside the scope of motorway canopy inference.
            let mut recovered = compile_banks(name, &inputs, &found);
            recovered.sort_unstable();
            assert_eq!(recovered, expected.iter().copied().filter(|&n| n > 1).collect::<Vec<_>>(), "{name} masked labels");
            if !expected.contains(&1) {
                for &(id, p) in &gates {
                    inputs.features = original.iter().filter(|f| f.id != id).cloned().collect();
                    map_ingest::recognize_plazas(&mut inputs);
                    let inferred: Vec<_> = inputs.features.iter().filter_map(|f| match f.geometry {
                        Geometry::Point(q) if f.is("barrier", "toll_booth") && f.evidence == Evidence::Inferred => Some(q),
                        _ => None,
                    }).collect();
                    assert_eq!(inferred.len(), 1, "{name} masked just {id:?}");
                    assert!(inferred[0].distance(p) < 6., "{name} found the wrong side at {id:?}");
                    map_ingest::recognize_plazas(&mut inputs);
                    assert_eq!(inputs.features.len(), original.len(), "{name} repeated a partial prediction");
                }
            }
            inputs.features = original;
            let n = inputs.features.len();
            map_ingest::recognize_plazas(&mut inputs);
            assert_eq!(inputs.features.len(), n, "{name} duplicated a booth");
            counts.extend(compile_banks(name, &inputs, &gates));
        }
        counts.sort_unstable();
        assert_eq!(counts, expected, "{name}");
        checked += 1;
    }
    assert!(checked > 0, "no plaza check matched {selected:?}");
}
