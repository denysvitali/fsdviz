use map_core::{fixture, geom, Evidence, Feature, Frame, Geometry, Id, Inputs, Kind, Model, Prop, P};

fn town() -> Inputs {
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(408.);
    inputs.features.clear();
    inputs
}

fn bore(inputs: &mut Inputs, class: &str, a: P, b: P, lit: Option<&str>) {
    let id = Id::new(Kind::OsmWay, inputs.features.len() as u64 + 1);
    let tags = [("highway", class), ("tunnel", "yes"), ("lanes", "2")].into_iter()
        .chain(lit.map(|v| ("lit", v))).map(|(k, v)| (k.to_owned(), v.to_owned())).collect();
    let nodes = [a, b].map(|p| (Id::derived("node", p.x, p.y).number(), p));
    inputs.features.push(Feature { id, source: 0, evidence: Evidence::Mapped, tags, geometry: Geometry::Line(nodes.into()) });
}

fn lamps(inputs: &Inputs, reach: f64) -> Vec<Prop> {
    let (roads, mut ground) = map_roads::build(inputs);
    let env = crate::compile(inputs, &roads, &mut ground, reach, &[], &[]);
    let mut lights: Vec<_> = env.props.into_iter().filter(|p| p.model == Model::LampSuspended).collect();
    for p in &lights {
        let deck = roads.decks.iter().find(|d| d.outline.contains(p.at)).unwrap();
        assert!(geom::project(&deck.line, p.at).1 < 1e-6);
        assert!(deck.buried(p.at, ground.at(p.at)));
        assert!((p.foot.unwrap() - deck.height(p.at)).abs() < 1e-6);
        assert!((p.foot.unwrap() + p.height + 0.02 - deck.ceiling(p.at, ground.at(p.at))).abs() < 1e-6);
    }
    lights.sort_by(|a, b| a.at.x.total_cmp(&b.at.x));
    lights
}

#[test]
fn a_motorway_lights_the_same_centre_line_through_short_and_reversed_ways() {
    let mut inputs = town();
    let at = |i| P::new(f64::from(i) * 15., 31.);
    bore(&mut inputs, "motorway", at(-24), at(24), None);
    let whole = lamps(&inputs, 0.);
    inputs.features.clear();
    for i in -24..24 {
        let (a, b) = if i % 2 == 0 { (i, i + 1) } else { (i + 1, i) };
        bore(&mut inputs, "motorway", at(a), at(b), (i % 3 == 0).then_some("yes"));
    }
    let split = lamps(&inputs, 0.);
    assert!((70..=90).contains(&split.len()), "{} lamps", split.len());
    assert_eq!(split.len(), whole.len());
    assert!(split.iter().zip(&whole).all(|(a, b)| a.at.distance(b.at) < 1e-5));
    assert!(split.windows(2).all(|w| (7. ..9.).contains(&w[0].at.distance(w[1].at))));
}

#[test]
fn a_diagonal_bore_keeps_its_pitch_past_grid_corners() {
    let mut inputs = town();
    let at = |x| P::new(x, x + 2.5);
    bore(&mut inputs, "motorway", at(-450.), at(450.), None);
    let row = lamps(&inputs, 0.);
    assert!(row.len() > 120, "{} lights", row.len());
    for w in row.windows(2) {
        let gap = w[0].at.distance(w[1].at);
        assert!((7. ..9.).contains(&gap), "{gap} m at {:?}", w[0].at);
    }
}

#[test]
fn each_direction_has_one_row_and_short_underpasses_have_none() {
    let mut inputs = town();
    bore(&mut inputs, "motorway", P::new(-650., -8.), P::new(650., -8.), None);
    bore(&mut inputs, "motorway", P::new(650., 8.), P::new(-650., 8.), Some("yes"));
    bore(&mut inputs, "motorway", P::new(-30., 50.), P::new(30., 50.), Some("yes"));
    let lights = lamps(&inputs, 0.);
    assert!(lights.iter().all(|p| p.at.y.abs() == 8. && p.width == 1.6));
    for y in [-8., 8.] {
        let row: Vec<_> = lights.iter().filter(|p| p.at.y == y && p.at.x.abs() < 500.).collect();
        assert!((120..=130).contains(&row.len()), "{} lights/km", row.len());
        assert!(row.windows(2).all(|w| (7. ..9.).contains(&w[0].at.distance(w[1].at))));
    }
}

#[test]
fn a_dark_stretch_stays_dark_and_a_fork_has_only_one_row_until_it_splits() {
    let mut inputs = town();
    for (a, b, lit) in [(-400., -200., None), (-200., -100., Some("no")), (-100., 0., None), (0., 400., Some("yes"))] {
        bore(&mut inputs, "motorway", P::X * a, P::X * b, lit);
    }
    bore(&mut inputs, "motorway_link", P::ZERO, P::new(280., 35.), None);
    let lights = lamps(&inputs, 0.);
    assert!(!lights.iter().any(|p| (-200. ..-100.).contains(&p.at.x)));
    assert!(lights.iter().any(|p| p.at.y > 15.));
    assert!(lights.iter().any(|p| p.at.length() < 6.));
    for (i, p) in lights.iter().enumerate() {
        assert!(lights[..i].iter().all(|q| p.at.distance(q.at) >= 4.), "{p:?}");
    }
}

#[test]
fn neighbouring_units_agree_without_knowing_the_far_portals() {
    let mut inputs = town();
    let home = inputs.frame;
    let mut tile = home.tile;
    tile.y -= 1;
    let edge = P::new(-43., home.side / 2.);
    let row = |inputs: &mut Inputs, ways: std::ops::Range<i32>| {
        let frame = inputs.frame;
        let at = |i| {
            let (lat, lon) = home.unproject(edge + P::new(5., 29.) * f64::from(i));
            frame.project(lat, lon)
        };
        for i in ways { bore(inputs, "trunk", at(i), at(i + 1), None); }
        lamps(inputs, 60.).iter().map(|p| {
            let (lat, lon) = frame.unproject(p.at);
            home.project(lat, lon) - edge
        }).filter(|p| p.y.abs() < 55.).collect::<Vec<_>>()
    };
    let a = row(&mut inputs, -21..9);
    inputs.features.clear();
    inputs.frame = Frame::new(tile);
    let b = row(&mut inputs, -9..19);
    assert!((12..=15).contains(&a.len()), "{a:?}");
    assert_eq!(a.len(), b.len());
    assert!(a.iter().zip(&b).all(|(p, q)| p.distance(*q) < 1e-5), "{a:?} {b:?}");
}
