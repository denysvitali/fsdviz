use super::*;
use map_core::{fixture, Country, Frame, Ground, Id, Inputs, Kind as Source, Roads, Shape};

fn lot() -> Inputs {
    let mut input = fixture::town();
    input.features.clear();
    input.terrain.heights.fill(408.);
    input
}

fn add(input: &mut Inputs, tags: &str, geometry: Geometry) -> Id {
    let kind = if matches!(geometry, Geometry::Point(_)) { Source::OsmNode } else { Source::OsmWay };
    let id = Id::new(kind, input.features.len() as u64 + 1);
    let tags = tags.split_whitespace().filter_map(|s| s.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
    input.features.push(Feature { id, tags, geometry, source: 0, evidence: Evidence::Mapped });
    id
}

fn area(p: P, width: f64, depth: f64) -> Geometry {
    let half = P::new(width, depth) / 2.;
    Geometry::Area(Polygon::rectangle([p - half, p + half]))
}

fn run(mut input: Inputs) -> Vec<Platform> {
    input.features.sort_by_key(|f| f.id);
    let (roads, mut ground) = map_roads::build(&input);
    crate::build(&input, &roads, &mut ground).platforms
}

fn ids(parts: &[Platform]) -> Vec<Id> {
    let mut ids: Vec<_> = parts.iter().map(|p| p.id).collect();
    ids.sort_unstable();
    ids.dedup();
    ids
}

#[test]
fn one_device_per_mapped_position_with_blank_panels_and_a_buried_foot() {
    let mut input = lot();
    let charger = add(&mut input, "man_made=charge_point amenity=charging_station capacity=6 socket:type2_combo=6 direction=E height=210cm width=0.9 colour=#babaab", Geometry::Point(P::ZERO));
    let pump = add(&mut input, "man_made=fuel_pump", Geometry::Point(P::X * 8.));
    add(&mut input, "amenity=charging_station capacity=12", area(P::ZERO, 20., 12.));
    add(&mut input, "amenity=fuel", area(P::X * 8., 20., 12.));
    let parts = run(input);
    assert_eq!(ids(&parts), [charger, pump]);
    for (id, centre) in [(charger, P::ZERO), (pump, P::X * 8.)] {
        let stack: Vec<_> = parts.iter().filter(|p| p.id == id).collect();
        assert_eq!(stack.iter().filter(|p| p.bottom < 408.).count(), 1);
        assert!(stack[0].polygon.centroid().distance(centre) < 1e-6);
        assert!((stack.iter().map(|p| p.top).fold(0., f64::max) - 410.1).abs() < 1e-8);
        for p in stack {
            assert!(p.polygon.area() > 0.0005 && p.bottom < p.top && p.rgb != 0 && p.piles.is_none());
            assert!(p.polygon.rings[0].iter().all(|q| q.distance(centre) <= 0.64));
        }
    }
    assert!(parts.iter().any(|p| p.id == charger && p.rgb == 0xbabaab));
    assert!(parts.iter().any(|p| p.id == charger && p.polygon.centroid().x > 0.2 && p.bottom > 409.));
    assert!(parts.iter().any(|p| p.id == pump && p.top > 410. && p.polygon.area() > 0.5));
}

#[test]
fn explicit_device_beats_the_site_marker_and_the_outline_beats_a_second_point() {
    let mut input = lot();
    add(&mut input, "amenity=parking", area(P::ZERO, 40., 20.));
    add(&mut input, "amenity=charging_station capacity=2 socket:type2=2", Geometry::Point(P::X * 3.));
    add(&mut input, "man_made=charge_point", Geometry::Point(P::new(0.1, 0.)));
    let outline = add(&mut input, "man_made=charge_point direction=N", area(P::ZERO, 0.4, 0.9));
    let other = add(&mut input, "man_made=charge_point", Geometry::Point(P::Y * 2.6));
    add(&mut input, "man_made=charge_point", Geometry::Point(P::Y * 2.7));
    add(&mut input, "man_made=fuel_pump", area(P::new(10., 0.), 9., 12.));
    let parts = run(input);
    assert_eq!(ids(&parts), [other, outline]);
    let [sw, ne] = parts.iter().find(|p| p.id == outline).unwrap().polygon.bounds();
    assert!((ne.y - sw.y) > 0.7 && ne.x - sw.x < 0.4);
}

#[test]
fn a_surveyed_position_wins_and_a_wall_charger_suppresses_its_own_site() {
    let mut input = lot();
    add(&mut input, "amenity=parking", area(P::ZERO, 100., 20.));
    add(&mut input, "man_made=charge_point", area(P::ZERO, 0.7, 0.4));
    let measured = P::X * 0.22;
    add(&mut input, "man_made=charge_point", Geometry::Point(measured));
    let survey = Id::new(Source::Survey, 10);
    let point = input.features.last_mut().unwrap();
    point.id = survey;
    point.evidence = Evidence::Surveyed;
    add(&mut input, "man_made=charge_point operator=A support=wall", Geometry::Point(P::X * 25.));
    add(&mut input, "amenity=charging_station operator=A capacity=1 socket:type2=1", Geometry::Point(P::X * 28.));
    let other = add(&mut input, "amenity=charging_station operator=B capacity=1 socket:type2=1", Geometry::Point(P::X * 36.));
    let parts = run(input);
    assert_eq!(ids(&parts), [other, survey]);
    let foot = parts.iter().find(|p| p.id == survey).unwrap();
    assert!(foot.polygon.centroid().distance(measured) < 1e-6);
}

#[test]
fn repeated_station_tags_follow_the_row_without_repeating_capacity() {
    let mut input = lot();
    add(&mut input, "highway=service service=parking_aisle width=4", Geometry::Line(vec![(1, P::new(-30., 8.)), (2, P::new(30., 8.))]));
    let stations: Vec<_> = (-1..=1).map(|i| {
        let p = P::new(2.8, 0.5) * f64::from(i);
        add(&mut input, "amenity=charging_station capacity=6 socket:type2_combo=6", Geometry::Point(p))
    }).collect();
    let single = add(&mut input, "amenity=charging_station capacity=1 socket:type2=1", Geometry::Point(P::new(22., 0.)));
    add(&mut input, "amenity=charging_station capacity=6 socket:type2_combo=6", Geometry::Point(P::new(-22., 0.)));
    for country in [Country::CH, Country::IT, Country::AT, Country::SI] {
        input.country = country;
        let parts = run(input.clone());
        assert_eq!(ids(&parts), [stations[0], stations[1], stations[2], single]);
        for (n, id) in stations.iter().enumerate() {
            let p = P::new(2.8, 0.5) * (n as f64 - 1.);
            let forward = P::new(-0.5, 2.8).normalize();
            let face = parts.iter().filter(|b| b.id == *id).map(|b| b.polygon.centroid() - p).max_by(|a, b| a.y.total_cmp(&b.y)).unwrap();
            assert!(face.dot(forward) > 0.19 && face.perp_dot(forward).abs() < 1e-6);
        }
    }
}

#[test]
fn only_unambiguous_station_sockets_can_supply_a_missing_cabinet_type() {
    let mut input = lot();
    add(&mut input, "amenity=charging_station operator=A capacity=8 socket:type2_combo=8", Geometry::Point(P::ZERO));
    let dc = add(&mut input, "man_made=charge_point operator=A", Geometry::Point(P::X * 6.));
    let ac = add(&mut input, "man_made=charge_point operator=A socket:type2=2", Geometry::Point(P::X * 9.));
    let other = add(&mut input, "man_made=charge_point operator=B", Geometry::Point(P::X * 12.));
    let far = add(&mut input, "man_made=charge_point operator=A", Geometry::Point(P::X * 20.));
    add(&mut input, "amenity=charging_station operator=A socket:type2=2 socket:type2_combo=2", area(P::X * 50., 16., 10.));
    let mixed = add(&mut input, "man_made=charge_point operator=A", Geometry::Point(P::X * 48.));
    let parts = run(input);
    assert_eq!(ids(&parts), [dc, ac, other, far, mixed]);
    let tall = |id| parts.iter().any(|p| p.id == id && p.top > 409.8);
    assert!(tall(dc));
    assert!(![ac, other, far, mixed].into_iter().any(tall));
}

#[test]
fn a_site_alone_indoor_wall_mounted_or_bicycle_chargers_never_make_a_cabinet() {
    let mut input = lot();
    add(&mut input, "amenity=parking", area(P::ZERO, 300., 70.));
    for (i, tags) in [
        "amenity=fuel fuel:diesel=yes", "amenity=charging_station", "amenity=charging_station socket:type2=4 capacity=4", "parking_space=charging",
        "man_made=charge_point location=underground", "man_made=charge_point level=0;1", "man_made=charge_point support=wall",
        "man_made=charge_point bicycle=yes", "man_made=charge_point motorcar=no", "man_made=charge_point indoor=yes",
        "man_made=fuel_pump layer=1", "man_made=charge_point disused=yes", "man_made=fuel_pump height=9", "man_made=charge_point width=50",
        "amenity=charging_station capacity=2 socket:type2=8",
    ].iter().enumerate() { add(&mut input, tags, Geometry::Point(P::new(i as f64 * 20. - 140., 0.))); }
    add(&mut input, "amenity=charging_station capacity=1 socket:type2=1", area(P::new(0., 25.), 5., 3.));
    add(&mut input, "amenity=charging_station bicycle=yes", area(P::new(-20., 25.), 6., 8.));
    add(&mut input, "man_made=charge_point", Geometry::Point(P::new(-20., 25.)));
    add(&mut input, "man_made=charge_point", Geometry::Point(P::new(20., 25.)));
    input.features.last_mut().unwrap().evidence = Evidence::Inferred;
    assert!(run(input).is_empty());
}

#[test]
fn no_relocation_from_lanes_sidewalks_crossings_or_hazards() {
    let mut input = lot();
    let mut roads = Roads::default();
    let strip = |y| Shape::from(Polygon::rectangle([P::new(-12., y), P::new(12., y + 3.)]));
    roads.asphalt = strip(0.);
    roads.sidewalk = strip(5.);
    roads.island = strip(10.);
    for y in [0., 3.54, 5., 8.21, 10., 12.6] { add(&mut input, "man_made=fuel_pump", Geometry::Point(P::new(y - 6., y))); }
    for (i, tags) in ["entrance=main", "door=yes", "emergency=fire_hydrant", "barrier=lift_gate", "highway=crossing", "hazard=falling_rocks"].iter().enumerate() {
        let p = P::new(i as f64 * 6., 20.);
        add(&mut input, tags, Geometry::Point(p));
        add(&mut input, "man_made=charge_point", Geometry::Point(p + P::Y * 1.4));
    }
    for (i, tags) in ["amenity=parking_space", "survey:surface=walk", "survey:surface=road", "area:highway=service",
        "building=yes", "natural=water", "highway=service area=yes", "survey:surface=lake", "hazard=yes"].iter().enumerate()
    {
        let p = P::new(i as f64 * 10., 36.);
        add(&mut input, tags, area(p, 6., 6.));
        add(&mut input, "man_made=charge_point", Geometry::Point(p));
    }
    let line = |y| Geometry::Line(vec![(101, P::new(-5., y)), (102, P::new(5., y))]);
    add(&mut input, "highway=footway width=2", line(50.));
    add(&mut input, "man_made=charge_point", Geometry::Point(P::new(0., 51.1)));
    add(&mut input, "barrier=wall", line(60.));
    add(&mut input, "man_made=fuel_pump", Geometry::Point(P::new(0., 60.3)));
    add(&mut input, "man_made=street_cabinet width=2", Geometry::Point(P::Y * 70.));
    add(&mut input, "man_made=charge_point", Geometry::Point(P::Y * 71.));
    let clear = add(&mut input, "man_made=charge_point", Geometry::Point(P::Y * 75.));
    input.features.sort_by_key(|f| f.id);
    let mut ground = Ground::new(&input.frame, &input.terrain);
    let env = crate::build(&input, &roads, &mut ground);
    assert_eq!(ids(&env.platforms), [clear]);
}

#[test]
fn a_bay_orients_the_charger_and_a_low_canopy_vetoes_the_pump() {
    let mut input = lot();
    add(&mut input, "amenity=parking_space parking_space=charging", area(P::new(-3.2, 0.), 5., 2.5));
    let ev = add(&mut input, "man_made=charge_point", Geometry::Point(P::ZERO));
    for (x, tags) in [(20., "building=roof min_height=2.2 height=4"), (40., "building=roof min_height=4 height=5")] {
        add(&mut input, tags, area(P::X * x, 12., 16.));
        add(&mut input, "man_made=fuel_pump", Geometry::Point(P::X * x));
    }
    let pump = input.features.last().unwrap().id;
    let parts = run(input);
    assert_eq!(ids(&parts), [ev, pump]);
    assert!(parts.iter().any(|p| p.id == ev && p.polygon.centroid().x < -0.12));
}

#[test]
fn a_shared_charger_must_fit_between_the_corners_of_two_angled_bays() {
    let ahead = P::new(0.6, 0.8);
    let place = |gap| {
        let mut input = lot();
        for side in [-1., 1.] {
            let a = ahead * gap + ahead.perp() * (side * 0.3);
            let b = a + ahead.perp() * (side * 2.4);
            let bay = Polygon::quad([a, b, b + ahead * 5., a + ahead * 5.]);
            add(&mut input, "amenity=parking_space parking_space=charging", Geometry::Area(bay));
        }
        add(&mut input, "man_made=charge_point socket:type2_combo=2", Geometry::Point(P::ZERO));
        run(input)
    };
    let parts = place(0.37);
    assert!(parts.iter().any(|p| p.polygon.centroid().dot(ahead) > 0.2));
    assert!(parts.iter().flat_map(|p| &p.polygon.rings[0]).all(|p| p.dot(ahead) <= 0.22501));
    assert!(place(0.2).is_empty());
}

#[test]
fn covered_chargers_face_the_spaces_even_with_an_aisle_behind_them() {
    let mut input = lot();
    add(&mut input, "building=carport", area(P::ZERO, 13., 7.));
    add(&mut input, "highway=service width=3", Geometry::Line(vec![(1, P::new(-20., 7.)), (2, P::new(20., 7.))]));
    let pair = [-2., 2.].map(|x| add(&mut input, "man_made=charge_point", Geometry::Point(P::new(x, 2.8))));
    let parts = run(input);
    assert_eq!(ids(&parts), pair);
    for id in pair {
        assert!(parts.iter().any(|p| p.id == id && p.polygon.centroid().y < 2.67));
    }
}

#[test]
fn a_station_outline_orients_irregularly_spaced_posts_without_creating_one() {
    let mut input = lot();
    add(&mut input, "amenity=charging_station operator=A capacity=4 socket:type2_combo=4", area(P::ZERO, 6., 17.));
    let points = [-6., -3., 1., 8.].map(|y| {
        add(&mut input, "man_made=charge_point operator=A", Geometry::Point(P::new(1., y)))
    });
    let parts = run(input);
    assert_eq!(ids(&parts), points);
    for id in points {
        assert!(parts.iter().any(|p| p.id == id && p.polygon.centroid().x < 0.8 && p.top > 409.5));
    }
}

#[test]
fn no_equipment_on_an_adjacent_toll_cabin_or_its_island() {
    let mut input = lot();
    let booth = add(&mut input, "barrier=toll_booth", Geometry::Point(P::ZERO));
    add(&mut input, "highway=motorway_link oneway=yes width=4",
        Geometry::Line(vec![(100, -P::X * 50.), (booth.number(), P::ZERO), (101, P::X * 50.)]));
    let initial = run(input.clone());
    let island = initial.iter().find(|p| p.id == booth).unwrap().polygon.centroid();
    add(&mut input, "man_made=charge_point", Geometry::Point(island));
    add(&mut input, "man_made=fuel_pump", Geometry::Point(island + P::X * 2.));
    let clear = add(&mut input, "man_made=charge_point", Geometry::Point(island + P::Y * 12.));
    let parts = run(input);
    assert_eq!(ids(&parts), [booth, clear]);
}

#[test]
fn tandem_pumps_face_the_service_lane_even_next_to_the_cross_aisle() {
    let mut input = lot();
    let lane = "highway=service oneway=yes width=3";
    add(&mut input, lane, Geometry::Line(vec![(1, P::new(-12., 4.)), (2, P::new(12., 4.))]));
    add(&mut input, lane, Geometry::Line(vec![(3, P::new(5.5, -10.)), (4, P::new(5.5, 10.))]));
    let pumps = [-2., 2.].map(|x| add(&mut input, "man_made=fuel_pump", Geometry::Point(P::X * x)));
    let parts = run(input);
    assert_eq!(ids(&parts), pumps);
    for id in pumps {
        let [lo, hi] = parts.iter().find(|b| b.id == id).unwrap().polygon.bounds();
        assert!(hi.x - lo.x > 0.9 && hi.y - lo.y < 0.5);
    }
}

#[test]
fn clearance_under_a_sloping_forecourt_roof_starts_at_its_low_corner() {
    let mut input = lot();
    for (i, h) in input.terrain.heights.iter_mut().enumerate() {
        let y = input.terrain.origin.y + (i / input.terrain.columns) as f64 * input.terrain.step;
        *h += (0.08 * y) as f32;
    }
    add(&mut input, "building=roof min_height=3 height=4", area(P::ZERO, 18., 20.));
    add(&mut input, "man_made=fuel_pump", Geometry::Point(P::Y * 7.));
    let low = add(&mut input, "man_made=fuel_pump", Geometry::Point(P::Y * -7.));
    assert_eq!(ids(&run(input)), [low]);
}

#[test]
fn both_rows_of_tiles_cut_the_same_device_at_their_edge() {
    let input = lot();
    let frame = input.frame;
    let mut tile = frame.tile;
    tile.y -= 1;
    let centre = P::new(0., frame.side / 2.);
    let location = |p| frame.unproject(centre + p);
    let from = |f: Frame| {
        let mut scene = input.clone();
        scene.frame = f;
        for (i, y) in [-0.04, 0.05].into_iter().enumerate() {
            let (lat, lon) = location(P::Y * y);
            let p = f.project(lat, lon);
            let tags = ["man_made=charge_point direction=SW", "man_made=charge_point direction=E"][i];
            add(&mut scene, tags, Geometry::Point(p));
        }
        let parts = run(scene);
        assert_eq!(ids(&parts), [Id::new(Source::OsmNode, 1)]);
        parts.iter().flat_map(|b| &b.polygon.rings[0]).map(|&p| {
            let (lat, lon) = f.unproject(p);
            frame.project(lat, lon)
        }).collect::<Vec<_>>()
    };
    let (a, b) = (from(frame), from(Frame::new(tile)));
    assert_eq!(a.len(), b.len());
    assert!(a.iter().zip(b).all(|(p, q)| p.distance(q) < 1e-6));
}
