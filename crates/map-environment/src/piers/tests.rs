use super::*;
use map_core::{fixture, Barrier, Cut, Evidence, Kind, Model, Wire, WireBase, WireKind};

fn feature(id: u64, tags: &str, geometry: Geometry) -> Feature {
    let kind = if matches!(geometry, Geometry::Point(_)) { Kind::OsmNode } else { Kind::OsmWay };
    let tags = tags.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
    Feature { id: Id::new(kind, id), source: 0, evidence: Evidence::Mapped, tags, geometry }
}

fn line(a: P, b: P) -> Geometry {
    Geometry::Line(vec![(1, a), (2, b)])
}

fn band(a: P, b: P, width: f64) -> Shape {
    geom::stroke(&[a, b], width, geom::Cap::Butt)
}

fn span() -> (Inputs, Roads, Ground) {
    let mut inputs = fixture::town();
    inputs.features = vec![feature(1, "highway=motorway lanes=2 bridge=viaduct layer=1", line(-P::X * 114., P::X * 114.))];
    inputs.terrain.heights.fill(408.);
    let (mut roads, ground) = map_roads::build(&inputs);
    assert_eq!(roads.decks.len(), 1);
    roads.decks[0].heights.fill(420.);
    (inputs, roads, ground)
}

fn parts(inputs: &Inputs, roads: &Roads, ground: &Ground) -> Vec<Platform> {
    let mut env = Environment::default();
    build(inputs, roads, ground, &mut env);
    env.platforms
}

#[test]
fn regular_bays_and_heads_meet_the_slab_on_a_grade() {
    let (inputs, mut roads, mut ground) = span();
    let d = &mut roads.decks[0];
    d.heights = d.line.iter().map(|p| 420. + p.x * 0.055).collect();
    for i in 0..ground.heights.len() { ground.heights[i] += ground.node(i).y * 0.16; }
    let all = parts(&inputs, &roads, &ground);
    assert_eq!(all, parts(&inputs, &roads, &ground));
    assert_eq!(all.len(), 10);
    let mut centres = vec![];
    for pair in all.chunks_exact(2) {
        let (post, cap) = (&pair[0], &pair[1]);
        assert_eq!(post.id, cap.id);
        assert!(cap.polygon.area() > post.polygon.area() && post.top >= cap.bottom);
        let centre = post.polygon.centroid();
        assert!(centre.distance(cap.polygon.centroid()) < 1e-6);
        assert!(post.polygon.rings[0].iter().all(|&q| post.bottom < ground.at(q)));
        for p in pair {
            assert_eq!(p.material, Material::Concrete);
            assert!(p.bottom < p.top && p.piles.is_none());
            for &q in &p.polygon.rings[0] {
                assert!(roads.decks[0].outline.contains(q));
                let penetration = cap.top - (roads.decks[0].height(q) - SLAB);
                assert!((0.08..0.4).contains(&penetration));
            }
        }
        centres.push(centre);
    }
    assert!(centres.windows(2).all(|w| (w[0].distance(w[1]) - BAY).abs() < 0.02));
}

#[test]
fn the_photo_sees_the_top_of_the_bridge() {
    let (mut inputs, _, _) = span();
    inputs.features.push(feature(2, "highway=secondary lanes=2", Geometry::Line(vec![
        (3, P::new(-135., 25.)), (4, P::new(135., 25.)),
    ])));
    inputs.photo = Some(map_core::Photo::new(320, &vec![[145; 3]; 320 * 320], P::splat(160.), glam::DMat2::IDENTITY, 1., 0));
    let (mut roads, mut ground) = map_roads::build(&inputs);
    roads.decks[0].heights.fill(420.);
    let env = crate::build(&inputs, &roads, &mut ground);
    assert!(env.land.iter().any(|(m, s)| *m == Material::Paving && s.contains(P::ZERO)));
    assert!(env.platforms.iter().any(|p| p.material == Material::Concrete && p.polygon.contains(P::ZERO) && p.top > 419.));
}

#[test]
fn a_parallel_lower_street_keeps_its_walk_and_the_railway_keeps_its_verge() {
    let (mut inputs, mut roads, ground) = span();
    let path = |x, y| P::new(x, y + 0.35 * x);
    let strip = |y, w| band(path(-140., y), path(140., y), w);
    roads.asphalt = strip(-4., 6.2);
    roads.sidewalk = strip(0., 2.);
    inputs.features.push(feature(2, "railway=rail", line(path(-140., 11.), path(140., 11.))));
    let all = parts(&inputs, &roads, &ground);
    assert!(!all.is_empty());
    let tracks = strip(11., 6.);
    for p in all {
        let protected = Shape::from(p.polygon).buffer(1.);
        for obstacle in [&roads.asphalt, &roads.sidewalk, &tracks] { assert!(protected.and(obstacle).is_empty()); }
    }
}

#[test]
fn no_piers_on_short_low_or_non_beam_spans_or_through_a_second_deck() {
    let (mut inputs, mut roads, mut ground) = span();
    let absent = |i: &Inputs, r: &Roads, g: &Ground| assert!(parts(i, r, g).is_empty());
    ground.heights.fill(417.);
    absent(&inputs, &roads, &ground);
    ground.heights.fill(408.);
    inputs.features[0].tags.insert("bridge:structure".into(), "arch".into());
    absent(&inputs, &roads, &ground);
    inputs.features[0].tags.remove("bridge:structure");
    roads.roads[0].class = "primary".into();
    absent(&inputs, &roads, &ground);
    roads.roads[0].class = "trunk".into();
    assert!(!parts(&inputs, &roads, &ground).is_empty());
    inputs.deck_heights.insert((Structure::Bridge, 1), 360.);
    absent(&inputs, &roads, &ground);
    inputs.deck_heights.clear();
    roads.decks.push(roads.decks[0].clone());
    absent(&inputs, &roads, &ground);
    roads.decks[1].structure = Structure::Tunnel;
    absent(&inputs, &roads, &ground);
    roads.decks.pop();
    roads.roads[0].line = vec![-P::X * 20., P::X * 20.];
    absent(&inputs, &roads, &ground);
}

#[test]
fn a_mapped_low_beam_can_stand_along_a_sunken_street_beyond_the_walk() {
    let (mut inputs, mut roads, mut ground) = span();
    let line = vec![-P::X * 37., P::X * 37.];
    roads.roads[0].line = line.clone();
    let deck = &mut roads.decks[0];
    deck.line = line;
    deck.heights = vec![414.; 2];
    deck.outline = band(deck.line[0], deck.line[1], 11.);
    let beam = Polygon::rectangle([P::new(-38., -14.), P::new(38., 6.)]);
    inputs.features.push(feature(2, "man_made=bridge bridge:structure=beam layer=1", Geometry::Area(beam)));
    let mut street = roads.roads[0].clone();
    street.structure = Structure::Ground;
    street.class = "secondary".into();
    street.line = vec![P::new(-90., -8.5), P::new(90., -8.5)];
    street.width = 6.2;
    street.oneway = false;
    street.left.sidewalk = 2.;
    roads.roads.push(street);
    roads.asphalt = band(P::new(-90., -8.5), P::new(90., -8.5), 6.2);
    roads.sidewalk = band(P::new(-90., -4.4), P::new(90., -4.4), 2.);
    let cut = band(P::new(-90., -8.5), P::new(90., -8.5), 11.);
    ground.cuts.push(Cut::new(0, cut.clone(), Default::default()));
    let all = parts(&inputs, &roads, &ground);
    assert_eq!(all.len(), 8);
    for part in &all {
        assert!(part.polygon.area() < 1.2);
        let protected = Shape::from(part.polygon.clone()).buffer(1.);
        for shape in [&roads.asphalt, &roads.sidewalk, &cut] { assert!(protected.and(shape).is_empty()); }
    }
    assert!(all.windows(3).all(|w| (w[0].polygon.centroid().distance(w[2].polygon.centroid()) - 8.).abs() < 0.01));
    // One blocked inner station breaks the row. The one ordinary
    // bearing still fits. The same holds without the mapped beam.
    inputs.features.push(feature(3, "barrier=wall", Geometry::Point(P::X * 4.)));
    assert_eq!(parts(&inputs, &roads, &ground).len(), 2);
    inputs.features.truncate(1);
    assert_eq!(parts(&inputs, &roads, &ground).len(), 2);
}

#[test]
fn mapped_positions_take_precedence_but_never_override_a_conflict() {
    let (mut inputs, roads, ground) = span();
    let p = P::X * 7.;
    let mapped = feature(7, "bridge:support=pier", Geometry::Point(p));
    let id = mapped.id;
    inputs.features.insert(0, mapped);
    let all = parts(&inputs, &roads, &ground);
    let near = |a: &&Platform| a.polygon.centroid().distance(p) < 30.;
    assert_eq!(all.iter().filter(near).count(), 2);
    assert!(all.iter().filter(near).all(|a| a.id == id && a.polygon.centroid().distance(p) < 1e-6));
    inputs.features.push(feature(8, "highway=path surface=gravel", line(p - P::X * 3., p + P::X * 3.)));
    assert_eq!(parts(&inputs, &roads, &ground).iter().filter(near).count(), 0);
}

#[test]
fn the_same_pier_mapped_as_a_ring_and_an_area_only_stands_once() {
    let (mut inputs, mut roads, ground) = span();
    let deck = &mut roads.decks[0];
    deck.outline = band(deck.line[0], *deck.line.last().unwrap(), 11.);
    let p = P::X * 8.;
    // Less than 10 m corner to corner, but over 12 m across the
    // axis-aligned bounds. Both encodings must give the same centre.
    let (a, b) = (P::new(3.2, 3.2), P::new(-1.35, 1.35));
    let shape = Polygon::quad([p - a - b, p + a - b, p + a + b, p - a + b]);
    let ring = shape.rings[0].iter().copied().enumerate().map(|(k, q)| (k as u64, q));
    let line = Geometry::Line(ring.chain([(0, shape.rings[0][0])]).collect());
    inputs.features.push(feature(5, "bridge:support=pier", line));
    inputs.features.push(feature(6, "bridge:support=pier", Geometry::Area(shape)));
    assert!(mapped(&inputs.features[2]).unwrap().1.distance(p) < 1e-6);
    let wall = Polygon::rectangle([p - P::new(7., 1.), p + P::new(7., 1.)]);
    assert!(mapped(&feature(7, "bridge:support=pier", Geometry::Area(wall))).is_none());
    let all = parts(&inputs, &roads, &ground);
    let here: Vec<_> = all.iter().filter(|part| part.polygon.centroid().distance(p) < BAY - 0.1).collect();
    assert_eq!(here.len(), 2);
    assert!(here.iter().all(|part| part.id == inputs.features[1].id && part.polygon.contains(p)));
    let [lo, hi] = here[1].polygon.bounds();
    assert!(hi.y - lo.y > 5.);
    // Clear of a narrow post, within the margin of this wider cap.
    inputs.features.insert(0, feature(8, "barrier=wall", Geometry::Point(p + P::Y * 3.9)));
    assert!(parts(&inputs, &roads, &ground).iter().all(|part| part.polygon.centroid().distance(p) >= BAY - 0.1));
}

#[test]
fn a_crown_across_the_unit_edge_keeps_its_space_but_not_a_second_tree() {
    let (mut inputs, _, _) = span();
    let mid = P::Y * (inputs.frame.side / 2. - 14.);
    inputs.features[0].geometry = line(mid - P::X * 114., mid + P::X * 114.);
    let (mut roads, ground) = map_roads::build(&inputs);
    roads.decks[0].heights.fill(420.);
    let scene = |inputs: &Inputs| crate::build(inputs, &roads, &mut ground.clone());
    assert!(scene(&inputs).platforms.iter().any(|p| p.polygon.contains(mid)));
    let tree = mid + P::Y * 14.5;
    inputs.features.insert(0, feature(9, "natural=tree leaf_type=broadleaved height=28", Geometry::Point(tree)));
    let env = scene(&inputs);
    assert!(env.props.iter().all(|p| p.at.distance(tree) > 0.1));
    assert!(!env.platforms.is_empty());
    assert!(env.platforms.iter().all(|p| p.polygon.centroid().distance(tree) > 20.));
}

#[test]
fn even_a_small_obstacle_under_a_cap_or_within_its_margin_rules_it_out() {
    let (mut inputs, mut roads, mut ground) = span();
    let mut env = Environment::default();
    let clear = |i: &Inputs, r: &Roads, g: &Ground, e: &Environment| Room::new(i, r, g, e).clear(P::ZERO, 1.5, 0, 1.);
    assert!(clear(&inputs, &roads, &ground, &env));
    let p = P::Y * 2.5;
    let patch = Polygon::rectangle([p - 0.05, p + 0.05]);
    for tags in ["building=yes", "natural=wetland", "area:highway=footway", "man_made=bridge bridge:structure=arch",
        "bridge:support=abutment", "public_transport=platform surface=gravel", "place=square", "leisure=playground"] {
        inputs.features.push(feature(2, tags, Geometry::Area(patch.clone())));
        assert!(!clear(&inputs, &roads, &ground, &env), "{tags}");
        inputs.features.pop();
    }
    for tags in ["highway=cycleway", "railway=tram bridge=yes", "waterway=stream tunnel=culvert", "barrier=wall"] {
        inputs.features.push(feature(2, tags, line(p - P::X * 10., p + P::X * 10.)));
        assert!(!clear(&inputs, &roads, &ground, &env), "{tags}");
        inputs.features.pop();
    }
    roads.island = patch.clone().into();
    assert!(!clear(&inputs, &roads, &ground, &env));
    roads.island = Shape::default();
    ground.cuts.push(Cut::new(0, patch.clone().into(), Default::default()));
    assert!(!clear(&inputs, &roads, &ground, &env));
    ground.cuts.clear();
    env.water.push((patch.clone().into(), 408.));
    assert!(!clear(&inputs, &roads, &ground, &env));
    env.water.clear();
    for m in [Material::Paving, Material::Gravel, Material::Pitch] {
        env.land.push((m, patch.clone().into()));
        assert!(!clear(&inputs, &roads, &ground, &env));
        env.land.clear();
    }
    env.platforms.push(Platform { id: Id(2), material: Material::Concrete, polygon: patch, rgb: 0, top: 410., bottom: 408., piles: None });
    assert!(!clear(&inputs, &roads, &ground, &env));
    env.platforms.clear();
    env.props.push(crate::prop(Model::Lamp, p, 0., [8., 1.], Evidence::Mapped));
    assert!(!clear(&inputs, &roads, &ground, &env));
    env.props.clear();
    env.props.push(crate::prop(Model::TreeBroadleaf, P::Y * 9., 0., [0., 0.], Evidence::Mapped));
    assert!(!clear(&inputs, &roads, &ground, &env));
    env.props.clear();
    for model in [Model::TreeBroadleaf, Model::TreeConifer, Model::TreePalm] {
        env.props.push(crate::prop(model, P::Y * 16.3, 0., [16., 12.], Evidence::Procedural));
        assert!(!clear(&inputs, &roads, &ground, &env));
        env.props.clear();
    }
    let line = vec![p - P::X * 12., p + P::X * 12.];
    env.barriers.push(Barrier { id: Id(3), material: Material::Metal, line: line.clone(), height: 1., thickness: 0.2, tops: vec![] });
    assert!(!clear(&inputs, &roads, &ground, &env));
    env.barriers.clear();
    env.wires.push(Wire { line, heights: vec![5.; 2], kind: WireKind::Contact, base: WireBase::Ground, evidence: Evidence::Inferred });
    assert!(!clear(&inputs, &roads, &ground, &env));
}

#[test]
fn keep_clear_of_the_coping_and_a_steep_bank_beyond_the_cap() {
    let (inputs, roads, mut ground) = span();
    let clear = |g: &Ground, p| Room::new(&inputs, &roads, g, &Environment::default()).clear(p, 1.5, 0, 1.);
    let cut = Polygon::rectangle([P::new(-8., 2.8), P::new(8., 6.)]);
    ground.cuts.push(Cut::new(0, cut.into(), Default::default()));
    // The cut is 1.30 m beyond the cap. The coping leaves only 1.08 m.
    assert!(!clear(&ground, P::ZERO));
    assert!(clear(&ground, -P::Y * 0.25));
    ground.cuts.clear();

    // The cap is entirely on flat ground, with the bank beginning a
    // metre beyond it. A small shift gives the foot its whole ledge.
    for i in 0..ground.heights.len() {
        if ground.node(i).x > 0.1 { ground.heights[i] -= ground.step * 1.5; }
    }
    assert!(!clear(&ground, -P::X * 2.5));
    assert!(clear(&ground, -P::X * 3.));
}

#[test]
fn a_gap_in_asphalt_is_not_a_gap_in_the_shoulder_or_a_place_in_the_median() {
    let (inputs, mut roads, ground) = span();
    let lower = |y: f64| {
        let mut r = roads.roads[0].clone();
        r.structure = Structure::Ground;
        r.oneway = true;
        r.line = [-150., 150.].map(|x| P::new(x * y.signum(), y)).to_vec();
        r.width = 7.5;
        r
    };
    let (near, far, opposite) = (lower(8.), lower(14.), lower(-14.));
    roads.roads.push(near);
    assert!(parts(&inputs, &roads, &ground).is_empty());
    roads.roads[1] = far;
    assert!(!parts(&inputs, &roads, &ground).is_empty());
    roads.roads.push(opposite);
    assert!(parts(&inputs, &roads, &ground).is_empty());
}

#[test]
fn avoid_approaches_to_portals_and_uncertain_or_steep_ground() {
    let (mut inputs, mut roads, mut ground) = span();
    let mut tunnel = roads.decks[0].clone();
    tunnel.structure = Structure::Tunnel;
    tunnel.line = vec![P::Y * 9., P::Y * 80.];
    tunnel.outline = band(tunnel.line[0], tunnel.line[1], 9.);
    roads.decks.push(tunnel);
    let all = parts(&inputs, &roads, &ground);
    assert!(!all.is_empty());
    assert!(all.iter().all(|p| p.polygon.centroid().distance(P::Y * 9.) > 13.));
    roads.decks.pop();
    inputs.terrain.heights.fill(f32::NAN);
    assert!(parts(&inputs, &roads, &ground).is_empty());
    inputs.terrain.heights.fill(408.);
    for i in 0..ground.heights.len() { ground.heights[i] = 408. + ground.node(i).y; }
    assert!(parts(&inputs, &roads, &ground).is_empty());
}

#[test]
fn a_long_way_clipped_differently_in_each_unit_keeps_one_row_across_the_seam() {
    let (mut inputs, mut roads, ground) = span();
    let home = inputs.frame;
    for axis in [P::X, P::Y] {
        let mut next = home.tile;
        next.x += axis.x as u32;
        next.y -= axis.y as u32;
        let seam = axis * (home.side / 2.);
        let mut row = |frame: Frame, from, to| {
            let project = |s| {
                let (lat, lon) = home.unproject(seam + axis * s);
                frame.project(lat, lon)
            };
            inputs.frame = frame;
            let (a, b) = (project(from), project(to));
            roads.roads[0].line = vec![a, b];
            let d = &mut roads.decks[0];
            d.line = vec![a, b];
            d.heights = vec![420.; 2];
            d.outline = band(a, b, 10.);
            d.asphalt = d.outline.clone();
            let mut centres: Vec<_> = parts(&inputs, &roads, &ground).into_iter().step_by(2).map(|p| {
                let q = p.polygon.centroid();
                assert!(q.abs().max_element() < frame.side / 2. - 11.99);
                let (lat, lon) = frame.unproject(q);
                (home.project(lat, lon) - seam).dot(axis)
            }).collect();
            centres.sort_by(f64::total_cmp);
            centres
        };
        let left = row(home, -249., 165.);
        let right = row(Frame::new(next), -178., 234.);
        let shifted = row(home, 248.02, -249.01);
        assert_eq!(left.len(), shifted.len());
        assert!(left.iter().zip(shifted).all(|(a, b)| (a - b).abs() < 0.02));
        let separation = right[0] - left.last().unwrap();
        assert!((MIN_SPACING..45.).contains(&separation));
    }
}
