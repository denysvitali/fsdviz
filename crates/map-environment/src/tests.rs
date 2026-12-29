use super::*;
use map_core::geom::{stroke, Cap};
use map_core::{fixture, Divider, Evidence, Feature, Geometry, Id, Kind, Material, Model, Side, Site as Crossing, Terrain};

fn next(frame: &Frame, dx: i32, dy: i32) -> Frame {
    let mut tile = frame.tile;
    tile.x = tile.x.wrapping_add_signed(dx);
    tile.y = tile.y.wrapping_add_signed(dy);
    Frame::new(tile)
}

/// Roads good enough to stand beside, without the road stage.
fn roads(inputs: &Inputs) -> Roads {
    let mut out = Roads::default();
    let mut asphalt = vec![];
    for f in &inputs.features {
        let Geometry::Line(nodes) = &f.geometry else { continue };
        let Some(class) = f.tag("highway").filter(|c| *c != "footway") else { continue };
        let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
        let structure = if f.is("bridge", "yes") { Structure::Bridge } else if f.is("tunnel", "yes") { Structure::Tunnel } else { Structure::Ground };
        if structure == Structure::Ground { asphalt.extend(stroke(&line, 7., Cap::Butt).0); }
        out.roads.push(Road {
            id: f.id, from: nodes[0].0, to: nodes[nodes.len() - 1].0, heights: vec![0.; line.len()], line, class: class.into(), name: String::new(), width: 7.,
            width_evidence: Evidence::Inferred, lanes: 2, forward: 1, oneway: f.is("oneway", "yes"), roundabout: false, layer: 0, structure, speed: 50,
            unpaved: false, divider: Divider::None, left: Side::default(), right: Side { sidewalk: 2., ..Side::default() }, turns: vec![], turns_back: vec![],
        });
    }
    for f in inputs.features.iter().filter(|f| f.is("highway", "crossing")) {
        let Geometry::Point(p) = f.geometry else { continue };
        let Some(road) = out.roads.iter().position(|r| r.structure == Structure::Ground && map_core::geom::project(&r.line, p).1 < 0.2) else { continue };
        let station = map_core::geom::project(&out.roads[road].line, p).0;
        let signals = f.is("crossing", "traffic_signals");
        out.sites.push(Crossing { id: f.id, road, station, zebra: true, signals, island: false });
    }
    out.asphalt = Shape::union(asphalt);
    out
}

fn build_town(inputs: &Inputs, reach: f64) -> (Roads, Environment) {
    let roads = roads(inputs);
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let env = compile(inputs, &roads, &mut ground, reach, &[], &[]);
    (roads, env)
}

/// The same place as another unit sees it.
fn seen_from(inputs: &Inputs, frame: Frame) -> Inputs {
    let to = |p: P| { let (lat, lon) = inputs.frame.unproject(p); frame.project(lat, lon) };
    let mut out = inputs.clone();
    for f in &mut out.features {
        match &mut f.geometry {
            Geometry::Point(p) => *p = to(*p),
            Geometry::Line(nodes) => for n in nodes { n.1 = to(n.1); },
            Geometry::Area(a) => for p in a.rings.iter_mut().flatten() { *p = to(*p); },
        }
    }
    let step = 8.;
    let columns = 301;
    let origin = P::splat(-150. * step);
    let heights = (0..columns * columns).map(|i| {
        let (lat, lon) = frame.unproject(origin + P::new((i % columns) as f64, (i / columns) as f64) * step);
        fixture::height(inputs.frame.project(lat, lon)) as f32
    }).collect();
    out.terrain = Terrain { origin, step, columns, heights };
    out.frame = frame;
    out
}

fn add(inputs: &mut Inputs, id: u64, tags: &[(&str, &str)], geometry: Geometry) {
    let tags = tags.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect();
    inputs.features.push(Feature { id: Id::new(Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped, tags, geometry });
    inputs.features.sort_by_key(|f| f.id);
}

fn area(x: f64, y: f64, w: f64, d: f64) -> Geometry {
    Geometry::Area(Polygon::rectangle([P::new(x, y), P::new(x + w, y + d)]))
}

#[test]
fn a_planted_median_needs_leaf_colour_along_its_length_and_clear_sides() {
    let strip = |length: f64| Polygon::rectangle([P::new(-length, -1.), P::new(length, 1.)]);
    let photo = |green: fn(f64, f64) -> bool| {
        let rgb: Vec<_> = (0..64).flat_map(|y| (0..480).map(move |x| {
            let (x, y) = ((f64::from(x) - 239.5) * 0.1, (f64::from(y) - 31.5) * 0.1);
            if green(x, y) { [74, 101, 52] } else { [110, 115, 119] }
        })).collect();
        map_core::Photo::new(480, &rgb, P::new(240., 32.), glam::DMat2::from_diagonal(P::splat(10.)), 0.1, 0)
    };
    let bed = photo(|x, y| y.abs() < 0.8 && x.abs() > 3.);
    assert!(planted_median(&bed, &strip(20.)));
    assert!(!planted_median(&bed, &strip(30.))); // beyond the image
    assert!(!planted_median(&bed, &strip(8.))); // a short refuge
    assert!(!planted_median(&photo(|x, y| x.abs() < 4. && y.abs() < 1.), &strip(20.)));
    assert!(!planted_median(&photo(|_, _| true), &strip(20.)));
    assert!(!planted_median(&photo(|_, _| false), &strip(20.)));
}

#[test]
fn a_selected_building_can_anchor_objects_across_the_unit_edge() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    let x = inputs.frame.side / 2. + 15.;
    for (i, y) in [(1, 30.), (2, -30.)] {
        add(&mut inputs, i, &[("building", "yes")], area(x, y, 10., 10.));
    }
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let anchor = Id::new(Kind::OsmWay, 2);
    let env = build_with_anchors(&inputs, &Roads::default(), &mut ground, &[], &[anchor]);
    assert_eq!(env.buildings.iter().map(|b| b.id).collect::<Vec<_>>(), [anchor]);
}

#[test]
fn outdoor_baths_leave_room_for_lawns_and_their_mapped_surfaces() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    for (i, tags) in [vec![], vec![("surface", "paved")], vec![("indoor", "yes")]].into_iter().enumerate() {
        let mut site = vec![("leisure", "sports_centre"), ("sport", "swimming")];
        site.extend(tags);
        add(&mut inputs, i as u64 + 1, &site, area(i as f64 * 50., 0., 40., 40.));
    }
    let land = land::land(&inputs, &Roads::default());
    assert_eq!(land.at(P::new(5., 10.)), Some(Material::Grass));
    assert_eq!(land.at(P::new(55., 10.)), Some(Material::Paving));
    assert_eq!(land.at(P::new(105., 10.)), None);
}

/// Things where they mustn't be, and all sorts of others.
fn crowded() -> Inputs {
    let mut inputs = fixture::town();
    let point = |x, y| Geometry::Point(P::new(x, y));
    let line = |points: &[[f64; 2]]| Geometry::Line(points.iter().enumerate().map(|(i, &p)| (i as u64 + 1, P::from(p))).collect());
    let tree: &[(&str, &str)] = &[("natural", "tree")];
    for (i, (x, y)) in [(30., 0.), (32., 3.2), (34., 5.), (-25., 3.4), (-50., 20.), (-160., -90.), (0., 36.), (150., 30.)].into_iter().enumerate() {
        add(&mut inputs, 1000 + i as u64, tree, point(x, y));
    }
    add(&mut inputs, 1100, &[("natural", "tree_row"), ("species", "Tilia cordata")], line(&[[-300., -2.], [60., 12.]]));
    add(&mut inputs, 1101, &[("barrier", "fence")], line(&[[80., -30.], [80., 30.]]));
    add(&mut inputs, 1102, &[("barrier", "hedge")], line(&[[-190., -90.], [-120., -88.]]));
    add(&mut inputs, 1103, &[("barrier", "bollard")], line(&[[-100., -10.], [-100., 10.]]));
    add(&mut inputs, 1104, &[("natural", "wood")], area(-600., 100., 330., 260.));
    add(&mut inputs, 1105, &[("natural", "tree"), ("genus", "Trachycarpus")], point(200., -60.));
    add(&mut inputs, 1106, &[("amenity", "bicycle_parking"), ("capacity", "20")], area(-260., -40., 12., 4.));
    inputs
}

#[test]
fn props_keep_clear() {
    let inputs = crowded();
    let (roads, env) = build_town(&inputs, 0.);
    assert!(env.props.len() > 300, "{}", env.props.len());
    let half = inputs.frame.side / 2.;
    for p in &env.props {
        assert!(p.at.abs().max_element() <= half);
        // Flush with the road, or far above it.
        if matches!(p.model, Model::Drain | Model::Manhole) {
            assert!(roads.asphalt.contains(p.at) && p.height < 0.01);
            continue;
        }
        if p.model == Model::LampSuspended { assert!(p.height > 5.4); continue; }
        assert!(!roads.asphalt.contains(p.at), "{p:?} on the road");
        let gap = roads.asphalt.0.iter().flat_map(|q| &q.rings).map(|r| {
            let closed: Vec<P> = r.iter().chain(r.first()).copied().collect();
            map_core::geom::project(&closed, p.at).1
        }).fold(f64::INFINITY, f64::min);
        assert!(gap >= 0.6, "{p:?} {gap} from the road");
        for s in &roads.sites {
            let road = &roads.roads[s.road];
            let (at, along) = map_core::geom::at(&road.line, s.station).unwrap();
            let d = p.at - at;
            assert!(d.dot(along).abs() > 2. || d.perp_dot(along).abs() > road.width / 2. + 1.5, "{p:?} on a crossing");
        }
        assert!(!env.buildings.iter().any(|b| b.min_height < p.height && b.polygon.contains(p.at)), "{p:?} in a building");
        assert!(!env.water.iter().any(|w| w.0.contains(p.at)), "{p:?} in water");
        assert!(p.height > 0. && p.width > 0. && (0. ..std::f64::consts::TAU).contains(&p.yaw));
    }
    for b in &env.barriers {
        for w in b.line.windows(2) {
            let middle = (w[0] + w[1]) / 2.;
            assert!(!roads.asphalt.contains(middle) && !env.water.iter().any(|w| w.0.contains(middle)));
        }
        assert!(roads.asphalt.clip(&b.line, true).iter().map(|l| map_core::geom::length(l)).sum::<f64>() < 0.5);
    }
    let count = |m: Model| env.props.iter().filter(|p| p.model == m).count();
    for m in [Model::Lamp, Model::TrafficLight, Model::SignCrossing, Model::Bench, Model::BusShelter, Model::BicycleRack, Model::Bollard, Model::TreePalm, Model::TreeConifer, Model::TreeBroadleaf] {
        assert!(count(m) > 0, "no {m:?}");
    }
    // Mapped ones stay about where they are, others say they are made up.
    assert!(env.props.iter().filter(|p| p.model == Model::Lamp && p.evidence == Evidence::Mapped).count() == 5);
    assert!(env.props.iter().any(|p| p.model == Model::Lamp && p.evidence == Evidence::Inferred));
}

#[test]
fn signs_face_drivers_and_lamps_the_road() {
    let inputs = fixture::town();
    let (roads, env) = build_town(&inputs, 0.);
    let facing = |p: &Prop| P::new(p.yaw.sin(), p.yaw.cos());
    for p in env.props.iter().filter(|p| matches!(p.model, Model::Lamp | Model::BusShelter)) {
        let near = roads.roads.iter().filter(|r| r.structure == Structure::Ground)
            .filter_map(|r| { let (s, d) = map_core::geom::project(&r.line, p.at); Some((d, map_core::geom::at(&r.line, s)?.0)) }).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        assert!((near.1 - p.at).normalize().dot(facing(p)) > 0.5, "{p:?}");
    }
    // Eastbound drivers keep right, so their sign is south and looks west.
    let sign = env.props.iter().find(|p| p.model == Model::SignCrossing && p.at.distance(P::new(117., -4.2)) < 2.).expect("a sign before the crossing");
    assert!(facing(sign).x < -0.9);
}

#[test]
fn neighbouring_units_agree() {
    let mut inputs = crowded();
    let half = inputs.frame.side / 2.;
    // Something across each edge: a wood, a street, a lake and a river.
    for (i, [x, y, w, d]) in [[half - 150., 200., 300., 200.], [-300., half - 120., 400., 260.]].into_iter().enumerate() {
        add(&mut inputs, 2000 + i as u64, &[("natural", "wood")], area(x, y, w, d));
        add(&mut inputs, 2010 + i as u64, &[("leisure", "park")], area(x - 400., y - 100., w + 200., d));
    }
    add(&mut inputs, 2020, &[("natural", "water"), ("water", "river")], area(half - 200., -400., 420., 30.));
    let street: Vec<(u64, P)> = [(half - 180., -300.), (half + 190., -260.)].iter().enumerate().map(|(i, p)| (77 + i as u64, P::new(p.0, p.1))).collect();
    add(&mut inputs, 2030, &[("highway", "residential"), ("lit", "yes")], Geometry::Line(street));
    let street = [(200., half - 150.), (240., half + 180.)].iter().enumerate().map(|(i, p)| (87 + i as u64, P::new(p.0, p.1))).collect();
    add(&mut inputs, 2031, &[("highway", "residential"), ("lit", "yes")], Geometry::Line(street));
    // A promenade with a pier.
    add(&mut inputs, 2040, &[("natural", "water"), ("water", "lake")], area(half - 260., -760., 520., 80.));
    add(&mut inputs, 2041, &[("highway", "pedestrian")], area(half - 260., -680., 520., 12.));
    add(&mut inputs, 2042, &[("man_made", "pier")], area(half + 10., -690., 2., 12.));
    // A tram and cafes between houses, along the streets.
    for (i, [(ax, ay), (bx, by)]) in [[(half - 180., -300.), (half + 190., -260.)], [(200., half - 150.), (240., half + 180.)]].into_iter().enumerate() {
        let (a, b, i) = (P::new(ax, ay), P::new(bx, by), i as u64);
        let (u, n) = ((b - a).normalize(), (b - a).normalize().perp());
        add(&mut inputs, 2050 + i, &[("railway", "tram")], Geometry::Line(vec![(97 + 2 * i, a + n), (98 + 2 * i, b + n)]));
        for k in 0..9 {
            let c = a + u * (f64::from(k) * 38. + 30.) + n * 18.;
            add(&mut inputs, 2100 + 20 * i + k as u64, &[("building", "apartments"), ("height", "15"), ("amenity", "cafe"), ("outdoor_seating", "yes")],
                Geometry::Area(Polygon::quad([c - u * 12. - n * 6., c + u * 12. - n * 6., c + u * 12. + n * 6., c - u * 12. + n * 6.])));
        }
        add(&mut inputs, 2150 + i, &[("highway", "pedestrian")], Geometry::Area(Polygon::quad([a + n * 4., b + n * 4., b + n * 12., a + n * 12.])));
    }
    let (_, here) = build_town(&inputs, 60.);
    for (dx, dy) in [(1, 0), (0, -1)] {
        let frame = next(&inputs.frame, dx, dy);
        let there = seen_from(&inputs, frame);
        let (_, other) = build_town(&there, 60.);
        // Both see the strip along their common edge.
        let strip = |p: P| if dx == 1 { (p.x - half).abs() < 50. && p.y.abs() < half - 5. } else { (p.y - half).abs() < 50. && p.x.abs() < half - 5. };
        let back = |p: P| { let (lat, lon) = frame.unproject(p); inputs.frame.project(lat, lon) };
        let mine: Vec<Prop> = here.props.iter().filter(|p| strip(p.at)).cloned().collect();
        let theirs: Vec<Prop> = other.props.iter().map(|p| Prop { at: back(p.at), ..p.clone() }).filter(|p| strip(p.at)).collect();
        assert!(mine.len() > 60 && mine.iter().any(|p| p.model == Model::Lamp), "{}", mine.len());
        assert_eq!(mine.len(), theirs.len());
        for p in &mine {
            let twin = theirs.iter().find(|q| q.at.distance(p.at) < 0.02).unwrap_or_else(|| panic!("{p:?} is missing next door"));
            assert!(twin.model == p.model && (twin.height - p.height).abs() < 0.01 && (twin.width - p.width).abs() < 0.03 && (twin.yaw - p.yaw).abs() < 0.01, "{p:?} {twin:?}");
        }
        let rails = |all: &[Prop]| all.iter().filter(|p| p.model == Model::Railing).count();
        assert!(dx == 0 || rails(&mine) > 20, "{}", rails(&mine));
        assert!([Model::CafeSet, Model::Mast].iter().all(|m| mine.iter().any(|p| p.model == *m)));
        let ends = |env: &Environment, back: &dyn Fn(P) -> P| -> Vec<(P, bool)> {
            env.wires.iter().flat_map(|w| w.line.iter().map(|&p| (back(p), w.kind == map_core::WireKind::Contact))).filter(|w| strip(w.0)).collect()
        };
        let (wires, others) = (ends(&here, &|p| p), ends(&other, &back));
        assert!(wires.len() > 10 && wires.len() == others.len());
        assert!(wires.iter().all(|w| others.iter().any(|o| o.0.distance(w.0) < 0.02 && o.1 == w.1)));
        for (shape, h) in &here.water {
            for q in shape.0.iter().map(buildings::interior).filter(|&p| strip(p)) {
                let (lat, lon) = inputs.frame.unproject(q);
                let twin = other.water.iter().find(|w| w.0.contains(frame.project(lat, lon)));
                assert!(twin.is_some_and(|t| (t.1 - h).abs() < 1e-6), "water at {h}, next door {:?}", twin.map(|t| t.1));
            }
        }
        // Without the strip each has only its own.
        let (a, b) = (build_town(&inputs, 0.).1, build_town(&there, 0.).1);
        let both: Vec<P> = a.props.iter().map(|p| p.at).chain(b.props.iter().map(|p| back(p.at))).filter(|&p| strip(p)).collect();
        assert_eq!(both.len(), mine.len());
    }
}

#[test]
fn a_lake_is_level_and_a_river_steps_down() {
    let mut inputs = fixture::town();
    let n = inputs.terrain.columns;
    for (i, h) in inputs.terrain.heights.iter_mut().enumerate() {
        let p = inputs.terrain.origin + P::new((i % n) as f64, (i / n) as f64) * inputs.terrain.step;
        *h = if p.y < -400. { 400. } else { 400. + 0.01 * (p.x + 1000.) as f32 };
    }
    add(&mut inputs, 1, &[("natural", "water"), ("water", "lake")], area(-3000., -3000., 6000., 2550.));
    add(&mut inputs, 2, &[("natural", "water"), ("water", "river")], area(-900., 300., 1800., 24.));
    let (_, env) = build_town(&inputs, 0.);
    let level = |p: P| env.water.iter().find(|w| w.0.contains(p)).map(|w| w.1).unwrap();
    assert_eq!(level(P::new(0., -500.)), 400.);
    let river = [-800., -400., 0., 400., 800.].map(|x| level(P::new(x, 310.)));
    assert!(river.windows(2).all(|w| w[1] > w[0]));
    for (x, h) in [-800., -400., 0., 400., 800.].into_iter().zip(river) { assert!((h - (410. + 0.01 * x)).abs() < 0.5, "{x} {h}"); }
}

/// Whichever part of it a unit sees: terrain models are a little higher at
/// one end of a lake than at the other.
#[test]
fn a_lake_is_as_high_in_the_next_unit() {
    let mut inputs = fixture::town();
    let (n, half) = (inputs.terrain.columns, inputs.frame.side / 2.);
    add(&mut inputs, 1, &[("natural", "water"), ("water", "lake")], area(-3000., -3000., 5900., 5400.));
    let tilt = |t: &mut Terrain, there: &dyn Fn(P) -> P| for (i, h) in t.heights.iter_mut().enumerate() {
        let p = there(t.origin + P::new((i % n) as f64, (i / n) as f64) * t.step);
        *h = (400. + 0.00005 * p.y + 0.00003 * p.x) as f32;
    };
    let home = inputs.frame;
    tilt(&mut inputs.terrain, &|p| p);
    let (own, _) = land::water(&inputs, &Ground::new(&home, &inputs.terrain));
    let level = |water: &[(Shape, f64)], p: P| water.iter().find(|w| w.0.contains(p)).map(|w| w.1).unwrap();
    for (dx, dy, edge) in [(0, 1, P::new(0., -half)), (1, 0, P::new(half, 0.))] {
        let mut other = seen_from(&inputs, next(&home, dx, dy));
        let there = |p: P| { let (lat, lon) = home.unproject(p); other.frame.project(lat, lon) };
        let back = |p: P| { let (lat, lon) = next(&home, dx, dy).unproject(p); home.project(lat, lon) };
        tilt(&mut other.terrain, &back);
        let (theirs, _) = land::water(&other, &Ground::new(&other.frame, &other.terrain));
        for i in 0..160 {
            let along = -half + 7. + (2. * half - 14.) * f64::from(i) / 160.;
            let p = if dx == 0 { edge + P::new(along, 0.1) } else { edge + P::new(0.1, along) };
            assert_eq!(level(&own, p), level(&theirs, there(p)), "{p}");
        }
    }
    // And level enough: 9 cm from end to end here.
    let levels: Vec<f64> = own.iter().map(|w| w.1).collect();
    assert!(levels.iter().fold(0f64, |a, h| a.max((h - 400.).abs())) < 0.12);
}

#[test]
fn raising_a_bank_preserves_the_grade_at_the_bridge() {
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(401.);
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    ground.heights.fill(400.);
    let bank = Shape::from(Polygon::rectangle([P::new(1., -80.), P::new(60., 80.)]));
    let road = Shape::from(Polygon::rectangle([P::new(-60., -4.), P::new(1., 4.)]));
    edges::banks(&inputs, &bank, &Segments::of(&inputs.frame, &road), &mut ground);
    for y in [-3., 0., 3.] {
        assert!((ground.at(P::new(1., y)) - 400.).abs() < 1e-6);
    }
    assert!(ground.at(P::new(1., 40.)) > 400.9);
}

#[test]
fn the_bank_of_a_sloping_river_ignores_internal_height_steps() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    let t = &mut inputs.terrain;
    for (i, h) in t.heights.iter_mut().enumerate() {
        let x = t.origin.x + (i % t.columns) as f64 * t.step;
        *h = (400. + x * 0.017) as f32;
    }
    let channel = Polygon::quad([P::new(-440., -93.), P::new(360., 7.), P::new(360., 87.), P::new(-440., -13.)]);
    add(&mut inputs, 1, &[("natural", "water"), ("water", "river")], Geometry::Area(channel));
    let (levels, shore) = land::water(&inputs, &Ground::new(&inputs.frame, &inputs.terrain));
    assert!(levels.len() > 20);
    let banks = Segments::of(&inputs.frame, &shore);
    for x in -400..320 {
        let p = P::new(f64::from(x), f64::from(x) / 8. + 2.);
        assert!(banks.contains(p) && banks.nearest(p, 35.).is_none(), "false bank at {p}");
    }
}

#[test]
fn a_promenade_ends_in_a_quay_with_a_railing() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    let n = inputs.terrain.columns;
    for (i, h) in inputs.terrain.heights.iter_mut().enumerate() {
        let y = inputs.terrain.origin.y + (i / n) as f64 * inputs.terrain.step;
        *h = if y < 0. { 400. } else { 401.6 };
    }
    // The shore is off the grid of the ground, the pier has a gap to itself.
    add(&mut inputs, 1, &[("natural", "water"), ("water", "lake")], area(-300., -300., 600., 299.));
    add(&mut inputs, 2, &[("highway", "pedestrian")], area(-100., -1., 200., 9.));
    let pier = vec![(1, P::new(20., 1.)), (2, P::new(20., -30.))];
    add(&mut inputs, 3, &[("man_made", "pier"), ("width", "3")], Geometry::Line(pier));
    add(&mut inputs, 4, &[("man_made", "pier"), ("floating", "yes")], area(40., -40., 10., 3.));
    let roads = roads(&inputs);
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let env = build(&inputs, &roads, &mut ground);
    assert!([-80., -31.3, 5., 66.].iter().all(|&x| (ground.at(P::new(x, -0.9)) - 401.6).abs() < 0.02));
    let mut rails: Vec<_> = env.props.iter().filter(|p| p.model == Model::Railing).collect();
    rails.sort_by(|a, b| a.at.x.total_cmp(&b.at.x));
    assert!(rails.iter().all(|p| (p.at.y + 0.78).abs() < 0.01 && p.at.x.abs() < 101.5 && p.evidence == Evidence::Inferred));
    // Panels touch, but for the way onto the pier.
    let gaps: Vec<_> = rails.windows(2).map(|w| (w[0].at.x + w[0].width / 2., w[1].at.x - w[1].width / 2.)).filter(|g| g.1 - g.0 > 0.01).collect();
    assert!(gaps.len() == 1 && gaps[0].0 < 18.5 && gaps[0].1 > 21.5 && gaps[0].1 - gaps[0].0 < 9., "{gaps:?}");
    let [fixed, floating] = &env.platforms[..] else { panic!("{:?}", env.platforms) };
    assert!((fixed.top - 401.6).abs() < 0.1 && (floating.top - 400.45).abs() < 0.1);
    assert!(env.barriers.iter().any(|b| b.height < 0.2 && map_core::geom::length(&b.line) > 190.));
}

#[test]
fn a_shelter_roof_serves_a_stop_further_along_the_same_platform() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    add(&mut inputs, 1, &[("highway", "residential")],
        Geometry::Line(vec![(1, P::new(-50., 0.)), (2, P::new(50., 0.))]));
    let stop = &[("highway", "bus_stop"), ("shelter", "yes")];
    add(&mut inputs, 2, stop, Geometry::Point(P::new(9., 6.)));
    add(&mut inputs, 3, stop, Geometry::Point(P::new(0., -6.)));
    add(&mut inputs, 4, &[("amenity", "shelter"), ("shelter_type", "public_transport"), ("building", "roof")],
        area(-2., 5.1, 4., 1.8));
    let (_, env) = build_town(&inputs, 100.);
    assert!(env.buildings.iter().any(|b| b.usage == "roof"));
    let stops: Vec<_> = env.props.iter().filter(|p| p.model == Model::BusShelter).collect();
    assert_eq!(stops.len(), 1);
    assert!(stops[0].at.y < 0.);
}

#[test]
fn a_tram_gets_wires_and_a_cafe_its_tables() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    let line = |points: &[[f64; 2]]| Geometry::Line(points.iter().enumerate().map(|(i, &p)| (i as u64 + 1, P::from(p))).collect());
    add(&mut inputs, 1, &[("highway", "residential")], line(&[[-150., 0.], [150., 0.]]));
    add(&mut inputs, 2, &[("railway", "tram"), ("electrified", "contact_line")], line(&[[-150., 1.6], [150., 1.6]]));
    add(&mut inputs, 3, &[("railway", "tram")], line(&[[-150., -1.6], [150., -1.6]]));
    // Houses along the western half, paving everywhere.
    for (i, y) in [10., -22.].into_iter().enumerate() {
        add(&mut inputs, 10 + i as u64, &[("building", "apartments"), ("building:levels", "5")], area(-150., y, 150., 12.));
        add(&mut inputs, 20 + i as u64, &[("highway", "pedestrian")], area(-150., if i == 0 { 3.5 } else { -12. }, 300., 8.5));
    }
    let point = |x, y| Geometry::Point(P::new(x, y));
    add(&mut inputs, 30, &[("amenity", "cafe"), ("outdoor_seating", "yes")], point(-60., 12.));
    add(&mut inputs, 31, &[("amenity", "restaurant")], point(-110., 12.));
    add(&mut inputs, 32, &[("shop", "books")], point(-60., -11.));
    add(&mut inputs, 33, &[("office", "lawyer")], point(-61., -11.));
    let (_, env) = build_town(&inputs, 0.);
    let contact: f64 = env.wires.iter().filter(|w| w.kind == map_core::WireKind::Contact).map(|w| map_core::geom::length(&w.line)).sum();
    assert!((contact - 600.).abs() < 1., "{contact}");
    assert!(env.wires.iter().all(|w| w.line.len() == w.heights.len() && w.heights.iter().all(|h| (5. ..10.).contains(h))));
    // Spans hold both wires, from walls or from masts clear of the track.
    let spans: Vec<_> = env.wires.iter().filter(|w| w.kind != map_core::WireKind::Contact && w.line.len() == 4).collect();
    assert!((8..=16).contains(&spans.len()), "{}", spans.len());
    let masts: Vec<_> = env.props.iter().filter(|p| p.model == Model::Mast).collect();
    assert!(!masts.is_empty() && masts.iter().all(|p| p.at.x > -1. && p.at.y.abs() > 3.5));
    assert!(spans.iter().any(|w| w.line[0].x < -5. && w.line[0].y.abs() > 9.9 && w.line[3].y.abs() > 9.9));
    // Tables only where the map says so, with a way past them.
    let tables: Vec<_> = env.props.iter().filter(|p| matches!(p.model, Model::CafeSet | Model::CafeTable)).collect();
    assert!(tables.len() > 2 && tables.iter().all(|p| (p.at.x + 60.).abs() < 14. && p.at.y - 3.5 > 1.5 && p.at.y < 9.7 && p.evidence == Evidence::Inferred), "{tables:?}");
    let uses: Vec<_> = env.buildings.iter().map(|b| b.ground_use.as_str()).collect();
    // Of two of a kind the one with the lower id, and shops before offices.
    assert_eq!(uses, ["cafe", "books"]);
}

#[test]
fn a_retaining_wall_is_as_high_as_its_terrace() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    let (step, columns) = (2., 401);
    let origin = P::new(-400., -401.);
    let heights = (0..columns * columns).map(|i| if origin.y + (i / columns) as f64 * step < 0. { 400. } else { 402.5 }).collect();
    inputs.terrain = Terrain { origin, step, columns, heights };
    add(&mut inputs, 1, &[("barrier", "retaining_wall")], Geometry::Line(vec![(1, P::new(-20., 0.)), (2, P::new(20., 0.))]));
    add(&mut inputs, 2, &[("highway", "pedestrian")], area(-20., 0.4, 40., 5.));
    let (_, env) = build_town(&inputs, 0.);
    let [wall] = &env.barriers[..] else { panic!("{:?}", env.barriers) };
    assert!(wall.tops.len() == wall.line.len() && wall.tops.iter().all(|t| (t - 402.58).abs() < 0.05), "{:?}", wall.tops);
    let rails: Vec<_> = env.props.iter().filter(|p| p.model == Model::Railing).collect();
    assert!(rails.len() > 15 && rails.iter().all(|p| p.foot.is_some_and(|h| (h - 402.58).abs() < 0.05)));
}

#[test]
fn a_garage_parapet_follows_the_high_side_even_where_the_ramp_levels_out() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    let (step, columns) = (2., 401);
    let origin = P::new(-400., -401.);
    let heights = (0..columns * columns).map(|i| {
        let x = origin.x + (i % columns) as f64 * step;
        let y = origin.y + (i / columns) as f64 * step;
        if y < 0. { 402. - (0.2 * x as f32).clamp(0., 2.) } else { 402. }
    }).collect();
    inputs.terrain = Terrain { origin, step, columns, heights };
    add(&mut inputs, 1, &[("barrier", "retaining_wall")], Geometry::Line(vec![(1, P::new(-8., 0.)), (2, P::new(12., 0.))]));
    add(&mut inputs, 2, &[("highway", "pedestrian")], area(-10., 0.4, 25., 5.));
    let tags = &[("amenity", "parking_entrance"), ("parking", "underground")];
    // An unrelated garage above the wall leaves the railing alone.
    add(&mut inputs, 3, tags, Geometry::Point(P::new(11., 2.)));
    let (_, env) = build_town(&inputs, 0.);
    assert!(env.props.iter().any(|p| p.model == Model::Railing));
    add(&mut inputs, 4, tags, Geometry::Point(P::new(11., -2.)));
    let (_, env) = build_town(&inputs, 0.);
    let [wall] = &env.barriers[..] else { panic!("{:?}", env.barriers) };
    assert_eq!(wall.line[0], P::new(-8., 0.));
    assert_eq!(wall.tops.len(), wall.line.len());
    assert!(wall.tops.iter().all(|t| (t - 403.).abs() < 0.05), "{:?}", wall.tops);
    assert!(!env.props.iter().any(|p| p.model == Model::Railing));
}

#[test]
fn smaller_areas_lie_over_larger_ones() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    add(&mut inputs, 1, &[("landuse", "meadow")], area(20., 20., 10., 10.));
    add(&mut inputs, 2, &[("landuse", "forest")], area(0., 0., 100., 100.));
    add(&mut inputs, 3, &[("landuse", "farmland")], area(-50., -50., 300., 300.));
    add(&mut inputs, 4, &[("natural", "wood")], area(22., 22., 3., 3.));
    let line = vec![(1, P::new(-20., 50.)), (2, P::new(120., 50.))];
    add(&mut inputs, 5, &[("railway", "rail")], Geometry::Line(line));
    let (_, env) = build_town(&inputs, 0.);
    let top = |x, y| env.land.iter().rev().find(|l| l.1.contains(P::new(x, y))).map(|l| l.0);
    assert_eq!(
        [top(-10., 0.), top(50., 5.), top(28., 28.), top(23., 23.), top(60., 50.), top(300., 300.)],
        [Some(Material::Farmland), Some(Material::Woodland), Some(Material::Grass), Some(Material::Woodland), Some(Material::Ballast), None]
    );
    // Trees leave out the meadow and the tracks.
    let trees: Vec<_> = env.props.iter().filter(|p| p.model != Model::Shrub).collect();
    assert!(trees.len() > 15 && trees.iter().all(|p| (p.at.y - 50.).abs() > 3.));
}

#[test]
fn everything_is_reproducible() {
    let inputs = crowded();
    let (a, b) = (build_town(&inputs, 0.).1, build_town(&inputs, 0.).1);
    assert!(a.props == b.props && a.buildings == b.buildings && a.land == b.land && a.water == b.water && a.barriers == b.barriers);
}

#[test]
fn a_photo_tells_grass_from_paving_and_colours_roofs() {
    let mut inputs = fixture::town();
    // One metre per pixel: grass north of the main road, concrete south, and
    // the office with a red roof.
    let (n, office) = (1200usize, Polygon::rectangle([P::new(140., 18.), P::new(166., 40.)]));
    let at = |i: usize| P::new((i % n) as f64 - 599.5, 599.5 - (i / n) as f64);
    let rgb: Vec<[u8; 3]> = (0..n * n).map(|i| if office.contains(at(i)) { [170, 90, 70] } else if at(i).y > 0. { [80, 120, 60] } else { [170, 168, 165] }).collect();
    inputs.photo = Some(map_core::Photo::new(n, &rgb, P::splat(600.), glam::DMat2::from_diagonal(P::new(1., -1.)), 1., 0));
    let (_, env) = build_town(&inputs, 0.);
    let top = |x, y| env.land.iter().rev().find(|l| l.1.contains(P::new(x, y))).map(|l| l.0);
    assert_eq!([top(80., 30.), top(80., -30.), top(200., -400.)], [Some(Material::Grass), Some(Material::Paving), None]);
    let roof = env.buildings.iter().find(|b| b.usage == "office").unwrap().roof_rgb;
    assert!(tags::channels(roof)[0] > tags::channels(roof)[2] + 60., "{roof:06x}");
}

#[test]
fn a_scan_replaces_guesses_and_sizes_mapped_trees() {
    let mut inputs = fixture::town();
    let tree = |height: &'static str| [("natural", "tree"), ("scan", "yes"), ("height", height), ("diameter_crown", "7")];
    // Beside the mapped tree at (-120, -130), alone in the park, and on the road.
    for (i, (p, h)) in [([-119., -131.], "16.5"), ([-190., -60.], "9.5"), ([60., 0.], "8")].into_iter().enumerate() {
        add(&mut inputs, 1000 + i as u64, &tree(h), Geometry::Point(P::from(p)));
    }
    // Bare in winter, with leaves almost to the ground, and a stone pine.
    for (i, (x, foot, shine)) in [(-210., "7.5", "28"), (-220., "2", "70"), (-230., "7.5", "70")].into_iter().enumerate() {
        add(&mut inputs, 1020 + i as u64, &[("natural", "tree"), ("scan", "yes"), ("height", "12"), ("diameter_crown", "9"), ("scan:foot", foot), ("scan:shine", shine)], Geometry::Point(P::new(x, -60.)));
    }
    add(&mut inputs, 1010, &[("scan:coverage", "tree")], area(-500., -500., 1000., 1000.));
    let (_, env) = build_town(&inputs, 0.);
    let near = |x, y| env.props.iter().filter(|p| p.at.distance(P::new(x, y)) < 2. && p.height > 3.).collect::<Vec<_>>();
    let [mapped] = near(-120., -130.)[..] else { panic!("{:?}", near(-120., -130.)) };
    assert_eq!((mapped.model, mapped.height, mapped.evidence), (Model::TreeConifer, 16.5, Evidence::Mapped));
    let [measured] = near(-190., -60.)[..] else { panic!("{:?}", near(-190., -60.)) };
    assert_eq!((measured.height, measured.evidence), (9.5, Evidence::Measured));
    assert!(near(60., 0.).is_empty());
    let pines: Vec<_> = env.props.iter().filter(|p| p.crown > 0.).collect();
    assert!(matches!(pines[..], [p] if p.at.distance(P::new(-230., -60.)) < 2. && p.crown == 7.5 && p.model == Model::TreeConifer), "{pines:?}");
    // The mapped forest stays bare where the scan saw no trees.
    let trees = env.props.iter().filter(|p| matches!(p.model, Model::TreeBroadleaf | Model::TreeConifer));
    assert!(trees.filter(|p| (60. ..180.).contains(&p.at.x) && (200. ..290.).contains(&p.at.y)).count() == 0);
}

#[test]
fn a_street_without_lamps_on_the_map_gets_a_row() {
    let street = |inputs: &Inputs| {
        let (_, env) = build_town(inputs, 0.);
        let mut out: Vec<Prop> = env.props.into_iter().filter(|p| p.model == Model::Lamp && (-300. ..300.).contains(&p.at.x) && p.at.y.abs() < 30.).collect();
        out.sort_by(|a, b| a.at.x.total_cmp(&b.at.x));
        out
    };
    let town = fixture::town();
    let real: Vec<P> = town.features.iter().filter(|f| f.is("highway", "street_lamp")).filter_map(|f| if let Geometry::Point(p) = f.geometry { Some(p) } else { None }).collect();
    let made = |all: &[Prop]| all.iter().filter(|p| p.evidence == Evidence::Inferred).map(|p| p.at).collect::<Vec<P>>();
    let beside = made(&street(&town));
    assert!(!beside.is_empty() && beside.iter().all(|p| real.iter().all(|q| p.distance(*q) > 45.)), "{beside:?}");
    let mut dark = town.clone();
    dark.features.retain(|f| !f.is("highway", "street_lamp"));
    let row = made(&street(&dark));
    assert!(row.len() > beside.len() && row.windows(2).all(|w| w[0].distance(w[1]) > 12.), "{row:?}");
    // Lanterns away from the road light something else.
    for (i, x) in [-200., -160., -120.].into_iter().enumerate() { add(&mut dark, 2000 + i as u64, &[("highway", "street_lamp")], Geometry::Point(P::new(x, 25.))); }
    assert_eq!(made(&street(&dark)), row);
}

/// Lamps of bridges and tunnels, on the decks that the road stage makes.
#[test]
fn shrubs_clear_the_opening_but_can_grow_above_a_buried_tunnel() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    inputs.terrain.heights.fill(410.);
    let line = vec![P::new(-60., 0.), P::new(60., 0.)];
    add(&mut inputs, 1, &[("highway", "trunk"), ("tunnel", "yes")],
        Geometry::Line(vec![(1, line[0]), (2, line[1])]));
    let points = [P::new(-52., 0.), P::new(-36., 5.2), P::new(52., 0.), P::new(-52., 9.)];
    for (i, p) in points.iter().enumerate() {
        add(&mut inputs, 2 + i as u64, &[("natural", "shrub"), ("height", "2")], Geometry::Point(*p));
    }
    let mut net = roads(&inputs);
    net.decks.push(map_core::Deck {
        structure: Structure::Tunnel, layer: -1, heights: vec![409., 401.],
        outline: stroke(&line, 9., Cap::Butt), asphalt: stroke(&line, 7., Cap::Butt),
        line, roads: vec![0], bore: map_core::Bore::STREET,
    });
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let env = build(&inputs, &net, &mut ground);
    let grows = points.map(|at| env.props.iter().any(|p| p.model == Model::Shrub && p.at == at));
    assert_eq!(grows, [false, false, true, true]);
}

#[test]
fn lamps_stand_on_bridges_and_hang_in_tunnels() {
    let mut inputs = fixture::town();
    inputs.features.retain(|f| !f.is("highway", "street_lamp"));
    for f in &mut inputs.features {
        if f.is("name", "Hochbahn") || f.is("name", "Tief") { f.tags.insert("lit".into(), "yes".into()); }
        if f.is("name", "Hochbahn") { f.tags.insert("sidewalk".into(), "both".into()); }
    }
    // One that a mapper put on the bridge, and one on the street below it.
    let node = |inputs: &mut Inputs, id, layer: &str, p: [f64; 2]| add(inputs, id, &[("highway", "street_lamp"), ("layer", layer)], Geometry::Point(P::from(p)));
    node(&mut inputs, 3000, "1", [40., 150.]);
    let (roads, mut ground) = map_roads::build(&inputs);
    let env = build(&inputs, &roads, &mut ground);
    let decks = |s: Structure| roads.decks.iter().filter(move |d| d.structure == s);
    let (mut above, mut below) = (0, 0);
    for p in env.props.iter().filter(|p| matches!(p.model, Model::Lamp | Model::LampSuspended | Model::Lantern | Model::LampWall)) {
        let around = |r: f64| (0..16).map(move |k| P::from_angle(f64::from(k) * std::f64::consts::TAU / 16.) * r).map(|d| p.at + d);
        match (p.foot, p.model) {
            (Some(foot), Model::Lamp) => {
                above += 1;
                assert!(decks(Structure::Bridge).any(|d| d.outline.contains(p.at) && (d.height(p.at) + map_core::RAISED - foot).abs() < 1e-6), "{p:?} beside its deck");
                assert!(around(0.3).all(|q| decks(Structure::Bridge).all(|d| !d.asphalt.contains(q))), "{p:?} in a lane");
            }
            (Some(foot), Model::LampSuspended) => {
                below += 1;
                let deck = decks(Structure::Tunnel).find(|d| d.outline.contains(p.at)).unwrap_or_else(|| panic!("{p:?} in no tunnel"));
                assert!(foot == deck.height(p.at) && foot + p.height < deck.ceiling(p.at, ground.at(p.at)) && deck.buried(p.at, ground.at(p.at)), "{p:?} through its ceiling");
            }
            (None, model) => {
                assert!(!decks(Structure::Bridge).any(|d| d.outline.contains(p.at)), "{p:?} under a bridge");
                assert!(!decks(Structure::Tunnel).any(|d| d.outline.contains(p.at) && !d.buried(p.at, ground.at(p.at))), "{p:?} on the roof of a tunnel");
                assert!(model == Model::LampSuspended || around(0.3).all(|q| !roads.asphalt.contains(q)), "{p:?} in the road");
            }
            _ => panic!("{p:?}"),
        }
    }
    assert!(above > 2 && below > 4, "{above} on bridges, {below} in tunnels");
    assert_eq!(env.props.iter().filter(|p| p.foot.is_some() && p.model == Model::Lamp && p.evidence == Evidence::Mapped).count(), 1);
}

#[test]
fn only_exposed_electrified_tracks_get_catenary_and_the_masts_stand_outside_the_pair() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    inputs.terrain.heights.fill(401.);
    for (id, y, tag) in [(1, -1.9, ("name", "A")), (2, 1.9, ("name", "B")), (3, 38., ("service", "yard")),
        (4, 65., ("tunnel", "yes")), (5, 90., ("electrified", "no")), (6, 113., ("covered", "yes"))] {
        add(&mut inputs, id, &[("railway", "rail"), ("electrified", "contact_line"), tag],
            Geometry::Line(vec![(id * 2, P::new(-155., y)), (id * 2 + 1, P::new(155., y))]));
    }
    let (_, env) = build_town(&inputs, 0.);
    assert_eq!(env.wires.iter().filter(|w| w.kind == map_core::WireKind::Contact).count(), 2);
    assert!(env.wires.iter().all(|w| w.line.iter().all(|p| p.y.abs() < 7.)));
    let poles: Vec<_> = env.props.iter().filter(|p| p.model == Model::Mast).collect();
    assert!(poles.len() >= 6 && poles.iter().all(|p| p.at.y.abs() > 4.3));
    assert_eq!(env.wires.iter().filter(|w| w.kind == map_core::WireKind::Arm).count(), 2 * poles.len());
}

#[test]
fn a_local_power_line_sags_between_mapped_poles_and_stops_at_an_unknown_support() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    inputs.terrain.heights.fill(401.);
    let nodes = vec![(1, P::new(-50., 15.)), (2, P::new(50., 15.)), (3, P::new(145., 15.))];
    for &(id, p) in &nodes[..2] { add(&mut inputs, id, &[("power", "pole"), ("height", "12")], Geometry::Point(p)); }
    add(&mut inputs, 4, &[("power", "line"), ("cables", "3")], Geometry::Line(nodes));
    let (_, env) = build_town(&inputs, 0.);
    assert_eq!(env.props.iter().filter(|p| p.model == Model::Mast && p.evidence == Evidence::Mapped).count(), 2);
    let lines: Vec<_> = env.wires.iter().filter(|w| w.kind == map_core::WireKind::Cable).collect();
    assert_eq!(lines.len(), 3);
    for w in lines {
        assert!(w.line.iter().all(|p| p.x <= 50.));
        assert!(w.heights[0] - w.heights[w.heights.len() / 2] > 1.5);
    }
}

#[test]
fn two_tracks_share_one_railway_span_over_water() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    inputs.terrain.heights.fill(401.);
    add(&mut inputs, 1, &[("natural", "water"), ("water", "river")], area(-30., -90., 60., 180.));
    add(&mut inputs, 2, &[("man_made", "bridge")], area(-40., -4., 80., 8.));
    for (id, y) in [(3, -1.8), (4, 1.8)] {
        let line = Geometry::Line(vec![(1, P::new(-40., y)), (2, P::new(40., y))]);
        add(&mut inputs, id, &[("railway", "rail"), ("bridge", "yes"), ("gauge", "1000"), ("electrified", "contact_line")], line);
    }
    let (_, env) = build_town(&inputs, 0.);
    let deck = env.platforms.iter().find(|p| p.material == Material::Ballast).unwrap();
    assert_eq!(env.platforms.len(), 5);
    let spans = env.wires.iter().filter(|w| w.base == map_core::WireBase::Span(deck.top));
    assert_eq!(spans.clone().filter(|w| w.kind == map_core::WireKind::Contact).count(), 2);
    assert_eq!(spans.filter(|w| w.kind == map_core::WireKind::Cable).count(), 2);
    assert!(env.props.iter().all(|p| p.model != Model::Mast));
    for y in [-2.3, -1.3, 1.3, 2.3] {
        assert!(env.platforms.iter().any(|p| p.material == Material::Rail && p.bottom == deck.top && p.polygon.contains(P::new(0., y))));
    }
    let road = Geometry::Line(vec![(1, P::new(-40., 0.)), (2, P::new(40., 0.))]);
    add(&mut inputs, 5, &[("highway", "primary"), ("bridge", "yes")], road);
    assert!(build_town(&inputs, 0.).1.platforms.is_empty());
}

#[test]
fn a_separate_footbridge_needs_a_matching_span_over_water() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    inputs.terrain.heights.fill(401.);
    add(&mut inputs, 1, &[("natural", "water"), ("water", "river")], area(-30., -90., 60., 180.));
    add(&mut inputs, 2, &[("man_made", "bridge"), ("layer", "1")], area(-47., -1.1, 94., 2.2));
    let walk = |half: f64, y: f64| Geometry::Line(vec![(1, P::new(-half, y)), (2, P::new(0., y)), (3, P::new(half, y))]);
    let tags = [("highway", "footway"), ("bridge", "yes"), ("layer", "1")];
    add(&mut inputs, 3, &tags, walk(47., 3.));
    add(&mut inputs, 4, &tags, walk(8., 0.));
    add(&mut inputs, 5, &[("highway", "footway"), ("bridge", "yes"), ("layer", "2")], walk(47., 0.));
    assert!(build_town(&inputs, 0.).1.platforms.is_empty());
    add(&mut inputs, 6, &tags, walk(47., 0.3));
    let (_, env) = build_town(&inputs, 0.);
    assert_eq!(env.platforms.len(), 1);
    let deck = &env.platforms[0];
    assert_eq!(deck.material, Material::Paving);
    assert!(deck.polygon.contains(P::new(0., -1.)));
    assert!(!deck.polygon.contains(P::new(0., 1.2)));
}

#[test]
fn motorway_rails_leave_the_ramp_open() {
    let mut inputs = fixture::town();
    inputs.features.clear();
    let line = |points: &[(u64, f64, f64)]| Geometry::Line(points.iter().map(|&(id, x, y)| (id, P::new(x, y))).collect());
    let tags = [("highway", "motorway"), ("lanes", "2")];
    add(&mut inputs, 1, &tags, line(&[(1, -150., 0.), (2, 0., 0.), (3, 150., 0.)]));
    add(&mut inputs, 2, &tags, line(&[(4, 150., 12.), (5, -150., 12.)]));
    add(&mut inputs, 3, &[("highway", "motorway_link")], line(&[(2, 0., 0.), (6, 100., -30.)]));
    let (roads, mut ground) = map_roads::build(&inputs);
    let env = build(&inputs, &roads, &mut ground);
    let rails: Vec<_> = env.barriers.iter().filter(|b| b.material == Material::Metal).collect();
    for y in [-7., 4.75, 7.25, 19.] {
        assert!(rails.iter().any(|r| map_core::geom::project(&r.line, P::new(-60., y)).1 < 0.2), "missing rail at {y}");
    }
    for rail in rails {
        for w in rail.line.windows(2) {
            for i in 0..=10 { assert!(!roads.asphalt.contains(w[0].lerp(w[1], f64::from(i) / 10.))); }
        }
    }
}

mod motorway_rails {
    use super::*;
    use map_core::{geom, Barrier};

    fn divided(separation: f64) -> Inputs {
        let mut inputs = fixture::town();
        inputs.features.clear();
        let tags = [("highway", "motorway"), ("lanes", "2"), ("width", "8")];
        // A short piece, with the opposing way split elsewhere. Neither
        // way number nor the number of panels decides whether a run fits.
        for (id, node, x, end, y) in [
            (1, 11, -180., -2., 0.), (5, 12, -2., 1., 0.), (3, 13, 1., 180., 0.),
            (4, 21, 180., 25., separation), (2, 22, 25., -180., separation),
        ] {
            add(&mut inputs, id, &tags, Geometry::Line(vec![(node, P::new(x, y)), (node + 1, P::new(end, y))]));
        }
        inputs
    }

    fn inferred(inputs: &Inputs) -> Vec<Barrier> {
        with_decks(inputs, map_roads::build(inputs))
    }

    fn with_decks(inputs: &Inputs, (roads, mut ground): (Roads, Ground)) -> Vec<Barrier> {
        let env = build(inputs, &roads, &mut ground);
        let rails: Vec<_> = env.barriers.into_iter().filter(|b| roads.roads.iter().any(|r| r.id == b.id)).collect();
        for b in &rails {
            assert_eq!((b.material, b.height, b.thickness), (Material::Metal, 0.75, 0.12));
            assert!(b.tops.is_empty());
            let beam = stroke(&b.line, b.thickness, Cap::Round);
            assert!(beam.and(&roads.asphalt).is_empty() && beam.and(&roads.sidewalk).is_empty(), "{b:?}");
            assert!(roads.decks.iter().all(|d| beam.and(&d.outline).is_empty()));
            assert!(env.water.iter().all(|(s, _)| beam.and(s).is_empty()));
            assert!(env.buildings.iter().all(|roof| beam.and(&roof.polygon.clone().into()).is_empty()));
        }
        rails
    }

    fn section(rails: &[Barrier], x: f64) -> Vec<f64> {
        let mut ys: Vec<_> = rails.iter().flat_map(|b| b.line.windows(2)).filter(|w| (w[0].x > x) != (w[1].x > x))
            .map(|w| w[0].lerp(w[1], (x - w[0].x) / (w[1].x - w[0].x)).y).collect();
        ys.sort_by(f64::total_cmp);
        ys
    }

    #[test]
    fn one_beam_in_a_narrow_median_and_both_verges_across_short_ways() {
        let mut inputs = divided(9.2);
        // Surveyed pavement gradually widens on one side only.
        add(&mut inputs, 6, &[("survey:surface", "road")], Geometry::Area(Polygon::quad([
            P::new(-180., -4.), P::new(180., -7.), P::new(180., 4.), P::new(-180., 4.),
        ])));
        let rails = inferred(&inputs);
        for i in -150..150 {
            let x = f64::from(i) + 0.25;
            let ys = section(&rails, x);
            assert_eq!(ys.len(), 3, "at {x}: {ys:?}");
            let edge = -5.5 - x / 120.;
            assert!((0.3..1.).contains(&(edge - ys[0])) && (ys[1] - 4.6).abs() < 0.1 && (13.5..14.2).contains(&ys[2]), "at {x}: {ys:?}");
        }
        assert!(rails.iter().any(|b| b.id == Id::new(Kind::OsmWay, 5) && geom::length(&b.line) > 2.9));
    }

    #[test]
    fn touching_pavements_leave_only_the_outer_rails() {
        let rails = inferred(&divided(8.));
        let ys = section(&rails, 0.);
        assert_eq!(ys.len(), 2);
        assert!(ys[0] < -4. && ys[1] > 12.);
    }

    #[test]
    fn a_shared_beam_stays_whole_around_a_bend() {
        let mut inputs = fixture::town();
        inputs.features.clear();
        let tags = [("highway", "motorway"), ("lanes", "2"), ("width", "8")];
        // Different vertex spacing on the two sides of the same curve.
        for (id, radius, steps, sweep) in [(1, 240., 20, 1.3), (2, 230., 23, -1.3)] {
            let nodes = (0..=steps).map(|k| {
                let angle = 1. + sweep * (k as f64 / steps as f64 - 0.5);
                (100 * id + k, P::from_angle(angle) * radius)
            }).collect();
            add(&mut inputs, id, &tags, Geometry::Line(nodes));
        }
        let rails = inferred(&inputs);
        assert_eq!(rails.len(), 3);
        // Even the shortest, on the inside, must span the whole turn
        // apart from end panels where the opposite carriageway runs out.
        assert!(rails.iter().all(|b| b.line[0].angle_to(*b.line.last().unwrap()).abs() > 1.27));
        assert_eq!(rails.iter().filter(|b| b.line.iter().all(|p| (p.length() - 235.).abs() < 0.2)).count(), 1);
    }

    #[test]
    fn a_lane_added_across_a_short_way_has_a_continuous_flare() {
        let mut inputs = divided(16.);
        for f in inputs.features.iter_mut().filter(|f| matches!(f.id.number(), 3 | 5)) {
            f.tags.insert("width".into(), if f.id.number() == 3 { "12" } else { "10" }.into());
            f.tags.insert("lanes".into(), "3".into());
        }
        let rails = inferred(&inputs);
        let mut last = section(&rails, -40.);
        assert!((-5. ..-4.3).contains(&last[0]));
        for x in -39..40 {
            let ys = section(&rails, f64::from(x));
            assert_eq!(ys.len(), 4, "at {x}: {ys:?}");
            assert!(ys.iter().zip(&last).all(|(a, b)| (a - b).abs() < 0.25), "at {x}: {last:?} to {ys:?}");
            last = ys;
        }
        assert!((-7. ..-6.3).contains(&last[0]));
    }

    #[test]
    fn do_not_follow_the_branch_at_a_fork_or_pair_it_across_the_through_lanes() {
        for class in ["motorway_link", "motorway"] {
            let mut inputs = divided(12.);
            add(&mut inputs, 6, &[("highway", class), ("lanes", "2"), ("width", "8"), ("oneway", "yes")],
                Geometry::Line(vec![(13, P::new(1., 0.)), (65, P::new(110., -16.))]));
            let rails = inferred(&inputs);
            assert!(rails.iter().all(|b| b.id.number() != 6), "{class}");
            for x in [10., 20., 30.] {
                assert!(section(&rails, x).iter().all(|&y| y > 0.), "{class} at {x}");
            }
            assert_eq!(section(&rails, -50.).len(), 4);
            assert_eq!(section(&rails, 140.).len(), 4);
        }
    }

    #[test]
    fn both_units_see_the_same_three_rails_through_a_way_split() {
        let mut inputs = divided(9.2);
        let frame = inputs.frame;
        let edge = P::Y * (frame.side / 2.);
        for f in &mut inputs.features {
            let Geometry::Line(nodes) = &mut f.geometry else { unreachable!() };
            for (_, p) in nodes { *p = edge + p.perp(); }
        }
        let cross = |input: &Inputs| {
            let mut rails = inferred(input);
            for p in rails.iter_mut().flat_map(|b| &mut b.line) {
                let (lat, lon) = input.frame.unproject(*p);
                *p = (edge - frame.project(lat, lon)).perp();
            }
            section(&rails, 0.)
        };
        let north = seen_from(&inputs, next(&frame, 0, -1));
        let (a, b) = (cross(&inputs), cross(&north));
        assert_eq!((a.len(), b.len()), (3, 3));
        assert!(a.iter().zip(&b).all(|(u, v)| (u - v).abs() < 0.01), "{a:?} {b:?}");
    }

    #[test]
    fn only_opposing_mainlines_on_the_same_level_form_a_pair() {
        for tag in [
            ("oneway", "-1"), ("layer", "1"), ("highway", "motorway_link"), ("maxspeed", "50"),
            ("bridge", "yes"), ("tunnel", "yes"), ("tunnel", "building_passage"), ("covered", "yes"),
        ] {
            let mut inputs = divided(12.);
            for f in inputs.features.iter_mut().filter(|f| matches!(f.id.number(), 2 | 4)) {
                f.tags.insert(tag.0.into(), tag.1.into());
            }
            assert!(inferred(&inputs).is_empty(), "{tag:?}");
        }
    }

    #[test]
    fn toll_approaches_clear_even_on_the_fast_continuations() {
        let mut inputs = divided(12.);
        for f in &mut inputs.features { f.tags.insert("toll".into(), "yes".into()); }
        assert_eq!(section(&inferred(&inputs), 0.).len(), 4);
        add(&mut inputs, 6, &[("barrier", "toll_booth")], Geometry::Point(P::ZERO));
        let rails = inferred(&inputs);
        assert!(rails.iter().all(|b| geom::project(&b.line, P::ZERO).1 > 66.));
        assert_eq!(section(&rails, 150.).len(), 4);
    }

    #[test]
    fn rails_resume_beyond_a_toll_taper_partway_along_one_way() {
        let mut inputs = fixture::town();
        inputs.features.clear();
        let line = |points: &[(u64, f64, f64)]| Geometry::Line(points.iter().map(|&(id, x, y)| (id, P::new(x, y))).collect());
        let through = [("highway", "motorway"), ("lanes", "2")];
        add(&mut inputs, 1, &[("highway", "motorway"), ("lanes", "6"), ("maxspeed", "50")],
            line(&[(10, -80., 0.), (11, 0., 0.), (12, 70., 0.)]));
        add(&mut inputs, 2, &through, line(&[(12, 70., 0.), (13, 550., 0.)]));
        add(&mut inputs, 3, &through, line(&[(14, 550., 22.), (15, -80., 22.)]));
        add(&mut inputs, 11, &[("barrier", "toll_booth")], Geometry::Point(P::ZERO));
        let rails = inferred(&inputs);
        // The bank ends at 70 m and its pavement tapers for another 75 m.
        for x in [50., 120., 140.] { assert!(section(&rails, x).is_empty(), "at {x}"); }
        for x in [160., 400.] { assert_eq!(section(&rails, x).len(), 4, "at {x}"); }
    }

    #[test]
    fn buried_cross_street_does_not_interrupt_the_motorway() {
        let mut inputs = divided(12.);
        add(&mut inputs, 6, &[("highway", "service"), ("tunnel", "yes")],
            Geometry::Line(vec![(61, P::new(50., -65.)), (62, P::new(50., 65.))]));
        let (mut roads, mut ground) = map_roads::build(&inputs);
        let tunnel = &mut roads.decks[0];
        // The ceiling fits here, but there is no depth for a post
        // without shortening the bore below its intended clearance.
        tunnel.heights = tunnel.line.iter().map(|&p| ground.floor(p) - tunnel.bore.depth() - 0.4).collect();
        let shallow = build(&inputs, &roads, &mut ground.clone());
        assert!(section(&shallow.barriers, 50.).is_empty());

        let tunnel = &mut roads.decks[0];
        tunnel.heights = tunnel.line.iter().map(|&p| ground.at(p) - 10.).collect();
        let env = build(&inputs, &roads, &mut ground);
        assert_eq!(section(&env.barriers, 50.).len(), 4);
    }

    #[test]
    fn leave_gates_mapped_barriers_roofs_water_and_decks_open() {
        let mut inputs = divided(12.);
        add(&mut inputs, 6, &[("barrier", "gate")], Geometry::Point(P::new(-130., -4.)));
        add(&mut inputs, 7, &[("barrier", "jersey_barrier")], Geometry::Line(vec![(41, P::new(-100., -5.)), (42, P::new(-80., -5.))]));
        add(&mut inputs, 8, &[("barrier", "guard_rail")], Geometry::Line(vec![(43, P::new(-60., -5.)), (44, P::new(-40., -5.))]));
        add(&mut inputs, 9, &[("building", "roof"), ("min_height", "5")], area(-20., -8., 10., 5.));
        add(&mut inputs, 10, &[("natural", "water")], area(20., -14., 15., 10.));
        for (id, x, structure) in [(11, 60., "bridge"), (12, 100., "tunnel")] {
            add(&mut inputs, id, &[("highway", "secondary"), (structure, "yes")],
                Geometry::Line(vec![(id * 10, P::new(x, -60.)), (id * 10 + 1, P::new(x, 0.))]));
        }
        // Exercise an exposed roof explicitly. Automatic grading can bury
        // this tunnel, in which case the rail should continue over it.
        let (mut roads, ground) = map_roads::build(&inputs);
        let tunnel = roads.decks.iter_mut().find(|d| d.structure == map_core::Structure::Tunnel).unwrap();
        tunnel.heights = tunnel.line.iter().map(|&p| ground.at(p) - 3.).collect();
        let rails = with_decks(&inputs, (roads, ground));
        for x in [-130., -90., -50., -15., 25., 60., 100.] {
            assert!(section(&rails, x).iter().all(|&y| y > 0.), "at {x}");
        }
        for x in [-150., -70., 45., 140.] {
            assert!(section(&rails, x).iter().any(|&y| y < -4.), "at {x}");
        }
    }
}

/// Parallel one-way toll lanes. Each node sits on its own centre line.
fn plaza(spacing: f64) -> Inputs {
    let mut inputs = fixture::town();
    inputs.features.clear();
    inputs.country = map_core::Country::IT;
    for i in 1..=3 {
        let p = P::new(0., (i as f64 - 2.) * spacing);
        let id = 10 * i;
        add(&mut inputs, id, &[("highway", "motorway_link"), ("oneway", "yes"), ("width", "4")],
            Geometry::Line(vec![(id - 1, p - P::X * 50.), (id, p), (id + 1, p + P::X * 50.)]));
        inputs.features.push(Feature {
            id: Id::new(Kind::OsmNode, id), source: 0, evidence: Evidence::Mapped, geometry: Geometry::Point(p),
            tags: [("barrier".into(), "toll_booth".into())].into(),
        });
    }
    inputs.features.sort_by_key(|f| f.id);
    inputs
}

#[test]
fn toll_cabins_face_each_lane_and_leave_the_road_open() {
    for (country, spacing) in [(map_core::Country::IT, 6.), (map_core::Country::CH, 5.)] {
        let mut inputs = plaza(spacing);
        inputs.country = country;
        let (roads, mut ground) = map_roads::build(&inputs);
        let env = build(&inputs, &roads, &mut ground);
        for f in inputs.features.iter().filter(|f| f.is("barrier", "toll_booth")) {
            let Geometry::Point(p) = f.geometry else { unreachable!() };
            let parts: Vec<_> = env.platforms.iter().filter(|b| b.id == f.id).collect();
            let island = parts[0];
            let offset = island.polygon.centroid() - p;
            assert!(offset.x.abs() < 0.02 && (2.5..2.8).contains(&offset.y));
            assert!(parts.iter().any(|b| b.top > island.top + 2. && b.bottom > island.top));
            assert!(parts.iter().all(|b| b.top > b.bottom && b.rgb != 0 && roads.asphalt.and(&Shape::from(b.polygon.clone())).is_empty()));
        }
    }
}

#[test]
fn parking_aisles_get_a_compact_reader_only_when_motor_traffic_is_allowed() {
    let mut inputs = plaza(8.);
    for f in &mut inputs.features {
        if f.is("barrier", "toll_booth") {
            let (general, mode, vehicles) = match f.id.number() {
                10 => ("no", "motor_vehicle", "yes"),
                20 => ("yes", "motor_vehicle", "no"),
                _ => ("no", "motorcar", "customers"),
            };
            f.tags.insert("access".into(), general.into());
            f.tags.insert(mode.into(), vehicles.into());
        } else {
            f.tags.insert("highway".into(), "service".into());
            f.tags.insert("service".into(), "parking_aisle".into());
        }
    }
    let (roads, mut ground) = map_roads::build(&inputs);
    let env = build(&inputs, &roads, &mut ground);
    for id in [10, 20, 30] {
        let parts: Vec<_> = env.platforms.iter().filter(|b| b.id == Id::new(Kind::OsmNode, id)).collect();
        if id == 20 {
            assert!(parts.is_empty());
            continue;
        }
        let island = &parts[0];
        assert!(island.polygon.area() < 3.);
        assert!(parts.iter().any(|b| b.top > island.top + 1.3));
        for b in &parts {
            let footprint = Shape::from(b.polygon.clone());
            assert!(b.top > b.bottom && b.top <= island.top + 1.5);
            assert!(footprint.minus(&Shape::from(island.polygon.clone())).is_empty());
            assert!(roads.asphalt.and(&footprint).is_empty());
        }
    }
}

#[test]
fn cramped_toll_lanes_use_only_the_outer_verges() {
    let inputs = plaza(4.5);
    let (roads, mut ground) = map_roads::build(&inputs);
    let env = build(&inputs, &roads, &mut ground);
    for id in [10, 30] {
        assert!(env.platforms.iter().any(|p| p.id == Id::new(Kind::OsmNode, id)));
    }
    assert!(env.platforms.iter().all(|p| p.polygon.centroid().y.abs() > 6.5));
}

#[test]
fn toll_payment_alone_and_unattached_or_hidden_nodes_make_no_cabin() {
    let mut inputs = plaza(6.);
    inputs.features[0].tags = [("toll".into(), "yes".into())].into();
    inputs.features[1].geometry = Geometry::Point(P::new(0., 30.));
    inputs.features[2].tags.insert("location".into(), "underground".into());
    let (roads, mut ground) = map_roads::build(&inputs);
    assert!(build(&inputs, &roads, &mut ground).platforms.is_empty());
}

#[test]
fn a_single_covered_toll_node_serves_a_bank_of_lanes() {
    let mut inputs = plaza(6.);
    inputs.features.retain(|f| f.id.number() == 20);
    let way = inputs.features.iter_mut().find(|f| f.tag("highway").is_some()).unwrap();
    way.tags = [("highway", "motorway"), ("covered", "yes"), ("lanes", "11"), ("maxspeed", "60")]
        .map(|(k, v)| (k.into(), v.into())).into();
    let (roads, mut ground) = map_roads::build(&inputs);
    let env = build(&inputs, &roads, &mut ground);
    let road = &roads.roads[0];
    let islands = env.platforms.iter().filter(|p| p.bottom < ground.floor(p.polygon.centroid()));
    assert_eq!(islands.count(), 11);
    for i in 0..11 {
        let y = road.width * (0.5 - (f64::from(i) + 0.5) / 11.);
        let lane = Shape::from(Polygon::rectangle([P::new(-4., y - 1.45), P::new(4., y + 1.45)]));
        assert!(env.platforms.iter().all(|p| lane.and(&Shape::from(p.polygon.clone())).is_empty()));
    }
}
