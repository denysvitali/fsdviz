use super::*;
use map_core::{fixture, geom, Divider, Evidence, Kind, Polygon, Road, Shape, Side, Site};

/// A two-lane street in town, 6.5 m wide.
pub fn road(line: &[[f64; 2]]) -> Road {
    let node = |p: [f64; 2]| ((p[0] + 5000.) * 1e8 + p[1] + 5000.) as u64;
    let line: Vec<P> = line.iter().map(|&p| P::from(p)).collect();
    Road {
        id: Id::new(Kind::OsmWay, 1), from: node(line[0].into()), to: node(line[line.len() - 1].into()), heights: vec![0.; line.len()], line,
        class: "tertiary".into(), name: String::new(), width: 6.5, width_evidence: Evidence::Inferred, lanes: 2, forward: 1, oneway: false,
        roundabout: false, layer: 0, structure: Structure::Ground, speed: 50, unpaved: false, divider: Divider::Dashed,
        left: Side::default(), right: Side::default(), turns: vec![], turns_back: vec![],
    }
}

pub fn site(road: usize, station: f64) -> Site {
    Site { id: Id::new(Kind::OsmNode, 1), road, station, zebra: true, signals: false, island: false }
}

pub fn town(roads: Vec<Road>, sites: Vec<Site>) -> Roads {
    let strokes = roads.iter().flat_map(|r| geom::stroke(&r.line, r.width, geom::Cap::Round).0);
    Roads { asphalt: Shape::union(strokes), roads, sites, ..Default::default() }
}

fn inputs(country: Country) -> Inputs {
    Inputs { country, features: vec![], ..fixture::town() }
}

fn of(m: &Markings, kind: Marking) -> Vec<&map_core::Paint> {
    m.paint.iter().filter(|p| p.kind == kind).collect()
}

/// No two polygons overlap and all lie on the asphalt.
fn check(m: &Markings, roads: &Roads) {
    for (i, a) in m.paint.iter().enumerate() {
        let shape = Shape::from(a.polygon.clone());
        let surface = a.deck.map_or(&roads.asphalt, |d| &roads.decks[d].asphalt);
        assert!(shape.minus(surface).area() < 0.01, "{a:?}");
        for b in &m.paint[i + 1..] {
            if a.deck != b.deck || !geom::overlaps(a.polygon.bounds(), b.polygon.bounds()) { continue; }
            assert!(shape.and(&Shape::from(b.polygon.clone())).area() < 0.005, "{a:?} {b:?}");
        }
    }
}

#[test]
fn a_crossing_has_the_countrys_paint() {
    let roads = town(vec![road(&[[-60., 0.], [60., 0.]])], vec![site(0, 60.)]);
    for (country, ink) in [(Country::CH, Material::PaintYellow), (Country::IT, Material::PaintWhite)] {
        let m = build(&inputs(country), &roads);
        check(&m, &roads);
        let bars = of(&m, Marking::Zebra);
        assert_eq!((bars.len(), m.crossings[0].stripes), (6, 6));
        assert!(bars.iter().all(|b| b.material == ink && (b.polygon.area() - 2.).abs() < 0.01 && b.evidence == Evidence::Inferred));
        assert!(of(&m, Marking::Lane).iter().all(|l| { let [lo, hi] = l.polygon.bounds(); hi.x < -2.3 || lo.x > 2.3 }));
    }
    let mut signalled = roads.clone();
    signalled.sites[0] = Site { zebra: false, signals: true, ..site(0, 60.) };
    let m = build(&inputs(Country::DE), &signalled);
    check(&m, &signalled);
    assert!(!m.crossings[0].zebra && of(&m, Marking::Zebra).iter().all(|b| b.polygon.centroid().x.abs() > 1.7));
    assert_eq!(of(&m, Marking::Stop).len(), 2);
}

#[test]
fn a_refuge_stays_clear() {
    let mut roads = town(vec![Road { width: 9.5, ..road(&[[-60., 0.], [60., 0.]]) }], vec![Site { island: true, ..site(0, 60.) }]);
    let island: Shape = Polygon::rectangle([P::new(-5., -0.75), P::new(5., 0.75)]).into();
    roads.asphalt = roads.asphalt.minus(&island);
    let m = build(&inputs(Country::DE), &roads);
    check(&m, &roads);
    assert_eq!(of(&m, Marking::Zebra).len(), 8);
    assert!(of(&m, Marking::Hatch).len() >= 2);
}

#[test]
fn cycle_space_does_not_count_toward_motor_lane_width() {
    let mut street = road(&[[0., 0.], [70., 0.]]);
    street.right.cycle = 1.5;
    for (width, divider) in [(5.7, false), (6., true)] {
        street.width = width;
        let lines = lines::expected(Country::CH, &street, false);
        assert!(lines.iter().any(|l| l.kind == Marking::Cycle));
        assert_eq!(lines.iter().any(|l| l.kind == Marking::Lane), divider);
    }
}

#[test]
fn dashes_count_from_the_roads_start() {
    let roads = town(vec![road(&[[-60., 0.], [60., 0.]])], vec![]);
    let m = build(&inputs(Country::CH), &roads);
    let lanes = of(&m, Marking::Lane);
    assert_eq!(lanes.len(), 14);
    assert!(lanes.iter().take(13).enumerate().all(|(i, l)| (l.polygon.bounds()[0].x + 60. - 9. * i as f64).abs() < 0.01));
}

#[test]
fn the_town_is_painted_without_overlaps() {
    let (roads, _) = map_roads::build(&fixture::town());
    let m = build(&fixture::town(), &roads);
    assert_eq!(m.crossings.len(), roads.sites.len());
    check(&m, &roads);
}

#[test]
fn a_zebra_straddles_a_bridge_end_but_never_the_road_below() {
    let bridge = Road { structure: Structure::Bridge, layer: 1, ..road(&[[-20., 0.], [0., 0.]]) };
    let approach = road(&[[0., 0.], [30., 0.]]);
    let deck = geom::stroke(&bridge.line, bridge.width, geom::Cap::Butt);
    let mut roads = Roads {
        roads: vec![bridge, approach],
        decks: vec![map_core::Deck {
            structure: Structure::Bridge, layer: 1, line: vec![P::new(-20., 0.), P::ZERO], heights: vec![5., 0.],
            outline: deck.clone(), asphalt: deck, roads: vec![0], bore: map_core::Bore::STREET,
        }],
        // Ground asphalt also runs under the bridge.
        asphalt: Polygon::rectangle([P::new(-20., -4.), P::new(30., 4.)]).into(),
        ..Default::default()
    };
    for (i, s, x, end) in [(0, 19.5, -0.5, 0.), (1, 0.5, 0.5, 0.), (1, 0.5, 0.5, 1.2)] {
        let deck = geom::stroke(&[P::new(-20., 0.), P::new(end, 0.)], roads.roads[0].width, geom::Cap::Butt);
        roads.decks[0].outline = deck.clone();
        roads.decks[0].asphalt = deck;
        roads.sites = vec![site(i, s)];
        let m = build(&inputs(Country::CH), &roads);
        check(&m, &roads);
        assert_eq!(m.crossings[0].stripes, 6);
        let bars = of(&m, Marking::Zebra);
        assert_eq!(bars.len(), 12);
        for bar in bars {
            let [lo, hi] = bar.polygon.bounds();
            let (a, b) = if bar.deck.is_some() { (x - 2., end) } else { (end, x + 2.) };
            assert!((lo.x - a).abs() < 0.01 && (hi.x - b).abs() < 0.01);
        }
    }
}

#[test]
fn a_signal_before_a_crossing_does_not_cancel_the_give_way_after_it() {
    let mut inputs = inputs(Country::CH);
    inputs.features.push(Feature {
        id: Id::new(Kind::OsmNode, 2), source: 0, evidence: Evidence::Mapped,
        geometry: Geometry::Point(P::new(7., 0.)), tags: [("highway".into(), "give_way".into())].into(),
    });
    let street = Road { oneway: true, forward: 2, ..road(&[[-40., 0.], [12., 0.]]) };
    let roads = town(vec![street], vec![Site { signals: true, ..site(0, 40.) }]);
    let m = build(&inputs, &roads);
    check(&m, &roads);
    assert_eq!(of(&m, Marking::Stop).len(), 1);
    assert!(!of(&m, Marking::GiveWay).is_empty());
}

#[test]
fn a_roundabout_uses_one_oblique_row_even_without_a_zebra() {
    let circle = |line: &[[f64; 2]]| Road { roundabout: true, oneway: true, lanes: 1, ..road(line) };
    let roads = town(vec![
        road(&[[-30., 0.], [0., 0.]]),
        circle(&[[0., -20.], [0., 0.]]),
        circle(&[[0., 0.], [0., 20.]]),
    ], vec![]);
    let mut input = inputs(Country::CH);
    let fallback = build(&input, &roads);
    assert_eq!(of(&fallback, Marking::GiveWay).len(), 4);
    input.features.push(Feature {
        id: Id::new(Kind::OsmNode, 2), source: 0, evidence: Evidence::Mapped,
        geometry: Geometry::Point(P::new(-7.5, 0.)), tags: [("highway".into(), "give_way".into())].into(),
    });
    let mapped = build(&input, &roads);
    let row = of(&mapped, Marking::GiveWay);
    assert_eq!(row.len(), 4);
    assert!(row.iter().all(|p| p.evidence == Evidence::Mapped));
    let along = P::from_angle(0.3);
    let at = P::new(-5.5, -1.6);
    for (paint, material) in [([235; 3], Material::PaintWhite), ([218, 201, 130], Material::PaintYellow)] {
        let image: Vec<_> = (0..400 * 400).map(|i| {
            let p = P::new(f64::from(i % 400) - 199.5, 199.5 - f64::from(i / 400)) * 0.1 - at;
            let (x, y) = (p.dot(along), p.dot(along.perp()));
            let tooth = (-0.7..=0.).contains(&x) && [-1.125, -0.375, 0.375, 1.125].iter().any(|c| (c - y).abs() < 0.3 * (1. + x / 0.7));
            if tooth { paint } else { [110; 3] }
        }).collect();
        input.photo = Some(map_core::Photo::new(400, &image, P::splat(200.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
        let m = build(&input, &roads);
        check(&m, &roads);
        let row = of(&m, Marking::GiveWay);
        assert_eq!(row.len(), 4);
        assert!(row.iter().all(|p| p.material == material && p.evidence == Evidence::Detected && ((p.polygon.centroid() - at).dot(along) + 0.23).abs() < 0.2));
        input.features.clear();
    }
}

#[test]
fn a_splitter_and_teeth_after_a_zebra_leave_the_approach_intact() {
    let street = Road { width: 11., lanes: 3, forward: 2, ..road(&[[-30., 0.], [15., 0.]]) };
    let roads = town(vec![street], vec![site(0, 30.)]);
    let pixels: Vec<_> = (0..400 * 400).map(|i| {
        let x = (f64::from(i % 400) - 199.5) * 0.1;
        let y = (199.5 - f64::from(i / 400)) * 0.1;
        let zebra = x.abs() < 2. && y.abs() < 5.4 && (y - y.round()).abs() < 0.24;
        let bar = (x + 3.5).abs() < 0.25 && (-5.3..1.5).contains(&y);
        let s = x - 3.;
        let d = -y - 1.;
        let island = (0. ..=10.).contains(&s) && (0. ..=s * 0.32).contains(&d)
            && (d < 0.22 || s * 0.32 - d < 0.22 || s > 9.7 || (s - 0.6 * d - 5.).abs() < 0.3);
        let teeth = (3.5..4.2).contains(&x) && [2.5, 3.25, 4., 4.75].iter().any(|at| (y - at).abs() < 0.3 * (4.2 - x) / 0.7);
        if zebra { [230, 195, 70] } else if bar || island || teeth { [230; 3] } else { [110; 3] }
    }).collect();
    let mut input = inputs(Country::CH);
    input.photo = Some(map_core::Photo::new(400, &pixels, P::splat(200.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
    let m = build(&input, &roads);
    check(&m, &roads);
    assert_eq!(m.crossings[0].evidence, Evidence::Detected);
    assert_eq!(of(&m, Marking::Hatch).len(), 1);
    assert_eq!(of(&m, Marking::GiveWay).len(), 4);
    assert!(of(&m, Marking::Arrow).is_empty());
    let bars = of(&m, Marking::Stop);
    assert_eq!(bars.len(), 1);
    assert!(bars[0].polygon.centroid().x < 0.);
}

#[test]
fn separate_bus_and_turn_lanes_before_a_signal() {
    let street = Road { oneway: true, forward: 2, ..road(&[[-30., 0.], [30., 0.]]) };
    let roads = town(vec![street], vec![Site { signals: true, zebra: false, ..site(0, 30.) }]);
    let mut input = inputs(Country::CH);
    let pixels: Vec<_> = (0..400 * 400).map(|i| {
        let x = (f64::from(i % 400) - 199.5) * 0.1;
        let y = (199.5 - f64::from(i / 400)) * 0.1;
        let bus = y > 0.;
        let stop = (x + 4.).abs() < 0.25 && (0.15..3.05).contains(&y.abs());
        let off = y.abs() - 1.6;
        let t = (x + 14.) / 6.;
        let stem = (0.0..0.68).contains(&t) && off.abs() < 0.11;
        let head = (0.65..1.).contains(&t) && if bus {
            (off.abs() - 1.2 * (1. - t)).abs() < 0.12
        } else {
            (off - (t - 0.65) * 2.5).abs() < 0.12 || (0.3..0.9).contains(&off) && (0.73..0.95).contains(&t)
        };
        if !stop && !stem && !head { [130; 3] } else if bus { [220, 190, 75] } else { [220; 3] }
    }).collect();
    input.photo = Some(map_core::Photo::new(400, &pixels, P::splat(200.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
    let m = build(&input, &roads);
    check(&m, &roads);
    for kind in [Marking::Stop, Marking::Arrow] {
        let marks = of(&m, kind);
        for material in [Material::PaintWhite, Material::PaintYellow] {
            assert!(marks.iter().any(|p| p.material == material && p.evidence == Evidence::Detected), "{kind:?} {marks:?}");
        }
    }
}

#[test]
fn arrows_align_with_detected_lane_lines() {
    // 4-lane one-way road whose painted lanes sit shifted +2.5 m left of the OSM
    // centerline (with a bus bay on the right from -3.7 m to -6.5 m).
    let mut r = road(&[[0., 0.], [40., 0.]]);
    r.oneway = true;
    r.lanes = 4;
    r.forward = 4;
    r.width = 14.8;
    r.turns = ["left", "left", "through", "through"].map(Into::into).to_vec();
    let mut next = road(&[[40., 0.], [80., 0.]]);
    next.oneway = true;
    next.lanes = 2;
    next.forward = 2;
    next.width = 6.4;
    // Asphalt covers the 4 real lanes [-3.7, +8.7] plus the bus bay [-6.5, -3.7] on [0, 38],
    // narrowing back to [-3.7, +8.7] past the bus bay.
    let asphalt = Shape::union([
        Polygon::rectangle([P::new(-5., -6.5), P::new(38., 9.0)]),
        Polygon::rectangle([P::new(38., -3.7), P::new(85., 9.0)]),
    ]);
    let roads = Roads { asphalt, roads: vec![r, next], ..Default::default() };
    // Synthetic aerial photo (0.1 m/px) covering [-5..85] x [-12..12]:
    // solid divider at y = +2.5 (between left and through) and dashed at y = -0.6 (between through lanes).
    let (res, n) = (0.1_f64, 900usize);
    let mut pixels = vec![[104u8, 106, 108]; n * n];
    for row in 0..n {
        let y = 45. - (row as f64 + 0.5) * res;
        for col in 0..n {
            let x = (col as f64 + 0.5) * res - 5.;
            let solid = (y - 2.5).abs() < 0.09 && (2. ..78.).contains(&x);
            let dashed = (y + 0.6).abs() < 0.09 && (2. ..78.).contains(&x) && x.rem_euclid(6.) < 3.;
            if solid || dashed { pixels[row * n + col] = [225, 225, 222]; }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(1. / res, -1. / res));
    let photo = map_core::Photo::new(n, &pixels, P::new(50., 450.), matrix, res, 0);
    let inp = Inputs { photo: Some(photo), ..inputs(Country::CH) };
    let m = build(&inp, &roads);
    check(&m, &roads);
    let mut ys: Vec<f64> = of(&m, Marking::Arrow).iter().map(|p| p.polygon.centroid().y).collect();
    ys.sort_by(f64::total_cmp);
    // Expected centers: ~ -2.15, +0.95, +4.05, +7.15 (none in the bus bay < -3.7 or on +2.5 / -0.6).
    assert_eq!(ys.len(), 4, "{ys:?}");
    for (got, want) in ys.iter().zip([-2.15, 0.95, 4.05, 7.15]) {
        assert!((got - want).abs() < 0.45, "got {ys:?}, want ~{want}");
    }
}

#[test]
fn swiss_mapped_arrows_clear_stop_lines_and_use_open_heads() {
    let mut r = road(&[[0., 0.], [50., 0.]]);
    r.oneway = true;
    r.lanes = 2;
    r.forward = 2;
    r.width = 6.4;
    r.turns = ["through", "right"].map(Into::into).to_vec();
    let roads = town(vec![r], vec![Site { signals: true, zebra: true, ..site(0, 42.) }]);
    let mut inp = inputs(Country::CH);
    // Add a mapped traffic signal stop bar well upstream of the crossing (at x = 35).
    inp.features.push(Feature {
        id: Id(10),
        source: 0,
        evidence: Evidence::Mapped,
        tags: [("highway", "traffic_signals")].into_iter().map(|(k, v)| (k.into(), v.into())).collect(),
        geometry: Geometry::Point(P::new(35., 0.)),
    });
    let m = build(&inp, &roads);
    check(&m, &roads);
    let stop_x = of(&m, Marking::Stop).iter().map(|p| p.polygon.bounds()[0].x).fold(f64::INFINITY, f64::min);
    let arrows = of(&m, Marking::Arrow);
    assert_eq!(arrows.len(), 2, "{arrows:?}");
    for a in &arrows {
        let [_, hi] = a.polygon.bounds();
        // Arrow tip must sit cleanly upstream of the stop bar, never overlapping it.
        assert!(hi.x < stop_x - 3.5, "arrow {hi:?} too close to stop {stop_x}");
    }
    // Swiss mapped through arrow is 6.0 m long (vs 5.4 m non-CH arrow).
    let max_len = arrows.iter().map(|a| a.polygon.bounds()[1].x - a.polygon.bounds()[0].x).fold(0., f64::max);
    assert!(max_len > 5.8, "expected Swiss 6 m arrow, got {max_len:.2}");
}

#[test]
fn detected_rows_suppress_duplicates_and_align_occluded_lane() {
    // 2-lane one-way road tagged with turn:lanes, NO stop bar.
    // The photo shows a crisp through arrow in the right lane (y = -1.6) at x = 12 and 28,
    // while the left lane (y = +1.6) is occluded by a car.
    let mut r = road(&[[0., 0.], [40., 0.]]);
    r.oneway = true;
    r.lanes = 2;
    r.forward = 2;
    r.width = 6.4;
    r.turns = ["left", "through"].map(Into::into).to_vec();
    let roads = town(vec![r], vec![]);
    let (res, n) = (0.1_f64, 500usize);
    let mut pixels = vec![[115u8; 3]; n * n];
    for row in 0..n {
        let y = 25. - (row as f64 + 0.5) * res;
        for col in 0..n {
            let x = (col as f64 + 0.5) * res - 5.;
            let lx = x - if x < 20. { 12. } else { 28. };
            let ly = y + 1.6;
            let shaft = (-2.6..0.8).contains(&lx) && ly.abs() < 0.11;
            let tip = (0.8..2.6).contains(&lx) && (ly.abs() - (2.6 - lx) * 0.22).abs() < 0.12;
            if shaft || tip { pixels[row * n + col] = [225; 3]; }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(1. / res, -1. / res));
    let photo = map_core::Photo::new(n, &pixels, P::new(50., 250.), matrix, res, 0);
    let m = build(&Inputs { photo: Some(photo), ..inputs(Country::CH) }, &roads);
    check(&m, &roads);
    let arrows = of(&m, Marking::Arrow);
    assert_eq!(arrows.len(), 4, "{arrows:?}");
    for x in [12., 28.] {
        let row: Vec<_> = arrows.iter().filter(|p| (p.polygon.centroid().x - x).abs() < 1.5).collect();
        assert_eq!(row.len(), 2, "{row:?}");
        assert!(row.iter().any(|p| p.evidence == Evidence::Detected && p.polygon.centroid().y < 0.));
        assert!(row.iter().any(|p| p.evidence == Evidence::Mapped && p.polygon.centroid().y > 0.));
    }
}

#[test]
fn solid_line_hidden_before_crossing_continues_to_it() {
    // A 2-lane road with a solid white line visible from x = 5..28, then hidden
    // by a bright tent from x = 28..38 right before a zebra crossing at x = 40.
    let mut r = road(&[[0., 0.], [50., 0.]]);
    r.lanes = 2;
    r.forward = 1;
    r.width = 7.0;
    let roads = town(vec![r], vec![site(0, 40.)]);
    let (res, n) = (0.1_f64, 600usize);
    let mut pixels = vec![[115u8; 3]; n * n];
    for row in 0..n {
        let y = 30. - (row as f64 + 0.5) * res;
        for col in 0..n {
            let x = (col as f64 + 0.5) * res - 5.;
            if (28. ..38.).contains(&x) && y.abs() < 2.0 {
                pixels[row * n + col] = [245; 3]; // white market tent covering the line
            } else if (5. ..28.).contains(&x) && (y - 1.4).abs() < 0.09 {
                pixels[row * n + col] = [225; 3]; // solid white divider offset from nominal centre
            }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(1. / res, -1. / res));
    let photo = map_core::Photo::new(n, &pixels, P::new(50., 300.), matrix, res, 0);
    let m = build(&Inputs { photo: Some(photo), ..inputs(Country::CH) }, &roads);
    check(&m, &roads);
    // The offset white line at y = 1.4 must continue past x = 35 right up to the crossing.
    let max_x = of(&m, Marking::Lane).iter()
        .filter(|p| (p.polygon.centroid().y - 1.4).abs() < 0.4)
        .map(|p| p.polygon.bounds()[1].x)
        .fold(0., f64::max);
    assert!(max_x > 36., "expected occluded solid line to reach crossing, stopped at {max_x:.1}");
}

#[test]
fn roads_without_survey_align_to_painted_lane_lines() {
    // 3-lane two-way road (1 backward, 2 forward) whose OSM centreline sits 1.2 m
    // too far left of the real painted lane lines (+0.35 and -2.75 instead of +1.55 and -1.55).
    let mut inp = inputs(Country::CH);
    inp.features.push(Feature {
        id: Id(1),
        source: 0,
        evidence: Evidence::Mapped,
        tags: [("highway", "secondary"), ("lanes", "3"), ("lanes:forward", "2"), ("lanes:backward", "1")]
            .into_iter().map(|(k, v)| (k.into(), v.into())).collect(),
        geometry: Geometry::Line(vec![(1, P::new(0., 0.)), (2, P::new(80., 0.))]),
    });
    let (res, n) = (0.1_f64, 900usize);
    let mut pixels = vec![[115u8; 3]; n * n];
    for row in 0..n {
        let y = 45. - (row as f64 + 0.5) * res;
        for col in 0..n {
            let x = (col as f64 + 0.5) * res - 5.;
            if (2. ..78.).contains(&x) && ((y - 0.35).abs() < 0.09 || (y + 2.75).abs() < 0.09) {
                pixels[row * n + col] = [230; 3];
            }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(1. / res, -1. / res));
    inp.photo = Some(map_core::Photo::new(n, &pixels, P::new(50., 450.), matrix, res, 0));
    let (roads, _) = map_roads::build(&inp);
    // Shifted right by ~1.2 m: right kerb covers the real outer lane (-5.3 m),
    // and left kerb no longer extends 1.2 m onto the north sidewalk (+4.2 m).
    assert!(roads.asphalt.contains(P::new(40., -5.3)));
    assert!(!roads.asphalt.contains(P::new(40., 4.2)));
}

#[test]
fn bus_arrow_follows_the_outer_kerb_on_a_wide_approach() {
    let mut r = road(&[[0., 0.], [40., 0.]]);
    r.left.bus = true;
    r.lanes = 3;
    r.width = 9.3;
    let mut roads = town(vec![r], vec![]);
    roads.asphalt = Polygon::rectangle([P::new(0., -5.), P::new(40., 7.8)]).into();
    let mut pixels = vec![[115u8; 3]; 500 * 500];
    for (i, rgb) in pixels.iter_mut().enumerate() {
        // The bus travels against the way. Its shaft is outside the tagged width.
        let x = 25. - (i % 500) as f64 * 0.1;
        let y = 25. - (i / 500) as f64 * 0.1 - 6.2;
        if (-3. ..1.).contains(&x) && y.abs() < 0.11
            || (1. ..3.).contains(&x) && (y.abs() - (3. - x) * 0.2).abs() < 0.12 {
            *rgb = [235, 200, 70];
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    let photo = map_core::Photo::new(500, &pixels, P::new(50., 250.), matrix, 0.1, 0);
    let m = build(&Inputs { photo: Some(photo), ..inputs(Country::CH) }, &roads);
    let arrows = of(&m, Marking::Arrow);
    assert_eq!(arrows.len(), 1, "{arrows:?}");
    assert_eq!(arrows[0].material, Material::PaintYellow);
    assert!((arrows[0].polygon.centroid().y - 6.2).abs() < 0.25);
}

/// A 70 m aerial strip sampled at the same resolution as the Swiss survey.
fn strip(colour: impl Fn(f64, f64) -> [u8; 3]) -> Inputs {
    let pixels: Vec<_> = (0..700 * 700).map(|i| {
        let x = (f64::from(i % 700) + 0.5) / 10.;
        let y = 35. - (f64::from(i / 700) + 0.5) / 10.;
        colour(x, y)
    }).collect();
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    let photo = map_core::Photo::new(700, &pixels, P::new(0., 350.), matrix, 0.1, 0);
    Inputs { photo: Some(photo), ..inputs(Country::CH) }
}

#[test]
fn arrow_shafts_do_not_split_a_turn_pocket_or_the_through_lane() {
    // Two dividers 2.5 m apart and repeated long white shafts in both
    // forward lanes. In deep shade the heads can disappear entirely.
    let image = strip(|x, y| {
        let divider = (y.abs() - 1.25).abs() < 0.09 && (10. ..55.).contains(&x);
        let shaft = (y.abs() < 0.11 || (y + 2.8).abs() < 0.11)
            && ((17. ..24.).contains(&x) || (30. ..37.).contains(&x));
        if shaft || divider { [225; 3] } else { [110; 3] }
    });
    let street = Road { lanes: 3, forward: 2, width: 9., ..road(&[[0., 0.], [70., 0.]]) };
    let roads = town(vec![street], vec![]);
    let marks = build(&image, &roads);
    check(&marks, &roads);
    let lanes = of(&marks, Marking::Lane);
    for x in [20., 33.] {
        for y in [-1.25, 1.25] {
            assert!(lanes.iter().any(|p| p.polygon.contains(P::new(x, y))));
        }
        assert!(!lanes.iter().any(|p| p.polygon.contains(P::new(x, 0.)) || p.polygon.contains(P::new(x, -2.8))));
    }
}

#[test]
fn a_long_painted_median_continues_across_way_splits_without_a_centre_line() {
    let image = strip(|x, y| {
        let bars = (0..18).any(|i| (x + y - 12. - 2.4 * f64::from(i)).abs() < 0.35);
        if y.abs() < 1. && bars || (y.abs() - 1.).abs() < 0.1 && (9. ..56.).contains(&x) { [220; 3] } else { [130; 3] }
    });
    for split in [20., 41.] {
        let roads = town(vec![road(&[[0., 0.], [split, 0.]]), road(&[[split, 0.], [70., 0.]])], vec![]);
        let marks = build(&image, &roads);
        check(&marks, &roads);
        for i in 0..18 {
            let x = 12. + 2.4 * f64::from(i);
            assert!(of(&marks, Marking::Hatch).iter().any(|p| p.polygon.contains(P::new(x, 0.))), "missing at {x}");
            if i < 17 { assert!(!marks.paint.iter().any(|p| p.polygon.contains(P::new(x + 1.2, 0.)))); }
        }
    }
}

#[test]
fn a_dash_before_a_hidden_crossing_does_not_grow_into_a_solid() {
    let image = strip(|x, y| {
        if (34. ..45.).contains(&x) && y.abs() < 3. { [245; 3] }
        else if (4. ..34.).contains(&x) && (x - 4.) % 9. < 3. && (y - 1.4).abs() < 0.1 { [225; 3] }
        else { [115; 3] }
    });
    let roads = town(vec![road(&[[0., 0.], [70., 0.]])], vec![site(0, 47.)]);
    let marks = build(&image, &roads);
    let along = |x| marks.paint.iter().any(|p| p.polygon.contains(P::new(x, 1.4)));
    assert!(along(32.));
    assert!(!along(40.));
}

#[test]
fn a_shared_zebra_rhythm_does_not_paint_a_mapped_refuge() {
    let image = strip(|x, y| {
        if (x - 35.).abs() < 2. && (1. ..4.5).contains(&y.abs()) && (y - y.round()).abs() < 0.25 {
            [240, 195, 45]
        } else { [115; 3] }
    });
    let roads = town(vec![Road { width: 9.5, ..road(&[[0., 0.], [70., 0.]]) }], vec![Site { island: true, ..site(0, 35.) }]);
    let marks = build(&image, &roads);
    assert_eq!(marks.crossings[0].evidence, Evidence::Detected);
    assert!(!of(&marks, Marking::Zebra).iter().any(|p| p.polygon.contains(P::new(35., 0.))));
}

#[test]
fn a_broken_roundabout_rim_stops_at_the_unpainted_entry() {
    let centre = P::new(35., 0.);
    let ring = |r| (0..=80).map(|k| centre + P::from_angle(f64::from(k) * std::f64::consts::TAU / 80.) * r).collect::<Vec<_>>();
    let island = Shape::from(Polygon::new(vec![ring(5.)]));
    let asphalt = Shape::from(Polygon::new(vec![ring(16.)])).minus(&island);
    let circle = Road { roundabout: true, oneway: true, lanes: 1, line: ring(10.), ..road(&[[0., 0.], [1., 0.]]) };
    let roads = Roads { roads: vec![circle], asphalt, island, ..Roads::default() };
    for dashed in [true, false] {
        let image = strip(|x, y| {
            let p = P::new(x, y) - centre;
            let arc = p.to_angle().abs() * 13.;
            if (p.length() - 13.).abs() < 0.12 && (!dashed || arc > 5. && arc % 1. < 0.5) { [235; 3] } else { [120; 3] }
        });
        let marks = build(&image, &roads);
        let edge = of(&marks, Marking::Edge);
        if dashed {
            assert!(edge.len() > 40, "only {} dashes", edge.len());
            assert!(edge.iter().all(|p| p.polygon.centroid().x < 47.2));
        } else {
            assert!(edge.is_empty(), "a bright continuous kerb is not a dashed rim");
        }
    }
}

#[test]
fn a_motorway_merge_does_not_add_two_edges_or_a_turn_arrow() {
    let ramp = Road {
        class: "motorway_link".into(), oneway: true, lanes: 1, width: 4., turns: vec!["merge_to_left".into()],
        ..road(&[[-15., 0.], [15., 0.]])
    };
    let roads = town(vec![ramp], vec![]);
    let mut input = inputs(Country::CH);
    let fallback = build(&input, &roads);
    assert!(!of(&fallback, Marking::Edge).is_empty());
    assert!(of(&fallback, Marking::Arrow).is_empty());
    let image = vec![[120; 3]; 400 * 400];
    input.photo = Some(map_core::Photo::new(400, &image, P::splat(200.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
    let m = build(&input, &roads);
    assert!(m.paint.is_empty(), "{:?}", m.paint);
}

#[test]
fn a_measured_edge_survives_a_deck_inferred_from_lane_widths() {
    let r = Road {
        class: "motorway".into(), width: 7.5, oneway: true, forward: 2, structure: Structure::Bridge,
        ..road(&[[-15., 0.], [15., 0.]])
    };
    let asphalt = geom::stroke(&r.line, r.width, geom::Cap::Butt);
    let deck = map_core::Deck {
        structure: Structure::Bridge, layer: 1, line: r.line.clone(), heights: vec![5., 5.],
        outline: asphalt.clone(), asphalt, roads: vec![0], bore: map_core::Bore::STREET,
    };
    let mut roads = Roads { roads: vec![r], decks: vec![deck], ..Default::default() };
    let image: Vec<_> = (0..400 * 400).map(|i| {
        let left = (199.5 - f64::from(i / 400)) * 0.1;
        [if (left - 3.8).abs() < 0.11 { 240 } else { 120 }; 3]
    }).collect();
    let mut input = inputs(Country::CH);
    input.photo = Some(map_core::Photo::new(400, &image, P::splat(200.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
    let m = build(&input, &roads);
    check(&m, &roads);
    let edges = of(&m, Marking::Edge);
    assert!(edges.iter().all(|p| p.evidence == Evidence::Inferred && p.deck == Some(0)));
    assert!((edges.iter().map(|p| p.polygon.area()).sum::<f64>() - 6.).abs() < 0.1);

    roads.decks[0].asphalt = geom::stroke(&roads.roads[0].line, 9., geom::Cap::Butt);
    let m = build(&input, &roads);
    check(&m, &roads);
    let edges = of(&m, Marking::Edge);
    assert!(!edges.is_empty());
    assert!(edges.iter().all(|p| p.evidence == Evidence::Detected && (p.polygon.centroid().y - 3.8).abs() < 0.05));
}

#[test]
fn overlapping_motorway_ramps_have_only_outside_fallback_edges() {
    let lane = |y| Road { class: "motorway_link".into(), oneway: true, lanes: 1, width: 4., ..road(&[[-36., y], [36., y]]) };
    let roads = town(vec![lane(0.), lane(3.5)], vec![]);
    let m = build(&inputs(Country::CH), &roads);
    let edges = of(&m, Marking::Edge);
    assert!(edges.iter().all(|e| !(0. ..=3.5).contains(&e.polygon.centroid().y)));
    for side in [-1., 1.] {
        assert!(edges.iter().any(|e| e.polygon.centroid().y * side > 1.));
    }
}

fn motorway(line: &[[f64; 2]], link: bool) -> Road {
    let (class, lanes, width) = if link { ("motorway_link", 1, 4.) } else { ("motorway", 2, 7.5) };
    Road { class: class.into(), lanes, forward: lanes, width, oneway: true, speed: 100, ..road(line) }
}

#[test]
fn swiss_motorway_dashes_survive_cuts_in_paint_and_in_gaps() {
    // Start in the middle of the chain in storage order. The first dash
    // spans three pieces and the last ends just inside a new piece.
    let mut pieces: Vec<_> = [0., 2., 4., 11., 23.8, 45.].windows(2)
        .map(|w| motorway(&[[w[0], 0.], [w[1], 0.]], false)).collect();
    pieces.rotate_left(2);
    let roads = town(pieces, vec![]);
    let m = build(&inputs(Country::CH), &roads);
    check(&m, &roads);
    let lanes = of(&m, Marking::Lane);
    for k in 0..450 {
        let x = (f64::from(k) + 0.5) / 10.;
        assert_eq!(lanes.iter().any(|p| p.polygon.contains(P::new(x, 0.))), x % 18. < 6., "at {x}");
    }
}

#[test]
fn split_motorway_and_link_edges_meet_on_bends() {
    for link in [false, true] {
        let a = motorway(&[[-24.15, 0.], [0., 0.]], link);
        let mut b = motorway(&[[0., 0.], [36., 9.]], link);
        b.width += 0.4;
        let roads = town(vec![a, b], vec![]);
        let m = build(&inputs(Country::CH), &roads);
        check(&m, &roads);
        let edges = of(&m, Marking::Edge);
        for sign in [-1., 1.] {
            let y = sign * if link { 1.7 } else { 3.45 };
            let x = -y * 9. / (36. + 36_f64.hypot(9.));
            for d in [-0.08, 0.08] {
                assert!(edges.iter().any(|p| p.polygon.contains(P::new(x + d, y))), "{link} {sign} {d}");
            }
        }
    }
}

#[test]
fn ramp_edges_stop_at_the_motorway_on_entry_and_exit() {
    for direction in [-1., 1.] {
        for side in [-1., 1.] {
            let main = |a, b| motorway(&[[direction * a, 0.], [direction * b, 0.]], false);
            let link = |a, b| motorway(&[[direction * a, side * a / 4.], [direction * b, side * b / 4.]], true);
            let mut pieces = vec![main(-20., 0.), main(0., 12.), main(12., 60.), link(0., 10.), link(10., 60.)];
            if direction < 0. {
                for piece in &mut pieces {
                    piece.line.reverse();
                    std::mem::swap(&mut piece.from, &mut piece.to);
                }
            }
            let roads = town(pieces, vec![]);
            let m = build(&inputs(Country::CH), &roads);
            check(&m, &roads);
            let at = |kind, x, y| of(&m, kind).iter().any(|p| p.polygon.contains(P::new(direction * x, side * y)));
            assert!(at(Marking::Edge, 3., 3.45) && at(Marking::Edge, 26., 3.45));
            assert!(!at(Marking::Edge, 14., 3.45) && at(Marking::Edge, 14., -3.45));
            assert!(!at(Marking::Edge, 4., 1. + 1.7 * 1.0625_f64.sqrt()));
            for sign in [-1., 1.] { assert!(at(Marking::Edge, 30., 7.5 + sign * 1.7 * 1.0625_f64.sqrt())); }
            assert!(at(Marking::Lane, 1., 0.) && !at(Marking::Lane, 9., 0.));
        }
    }
}

#[test]
fn motorway_phase_stops_at_ambiguous_forks_and_country_rules_are_local() {
    let incoming = motorway(&[[-10., 0.], [0., 0.]], false);
    let onward = motorway(&[[0., 0.], [40., 0.]], false);
    let branch = motorway(&[[0., 0.], [40., -16.]], false);
    let starts_with_dash = |country, roads| {
        let m = build(&inputs(country), &town(roads, vec![]));
        of(&m, Marking::Lane).iter().any(|p| p.polygon.contains(P::new(1., 0.)))
    };
    assert!(!starts_with_dash(Country::CH, vec![incoming.clone(), onward.clone()]));
    assert!(starts_with_dash(Country::DE, vec![incoming.clone(), onward.clone()]));
    assert!(starts_with_dash(Country::CH, vec![incoming, onward, branch]));
}

#[test]
fn unresolved_paint_in_an_aerial_photo_keeps_motorway_stripes() {
    let pixels = vec![[104u8, 106, 108]; 600 * 600];
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    let photo = map_core::Photo::new(600, &pixels, P::splat(300.), matrix, 0.1, 0);
    let input = Inputs { photo: Some(photo), ..inputs(Country::CH) };
    let mut road = motorway(&[[-24., 0.], [24., 0.]], false);
    for marked in [true, false] {
        if !marked { road.divider = Divider::None; }
        let roads = town(vec![road.clone()], vec![]);
        let m = build(&input, &roads);
        assert_eq!(!of(&m, Marking::Lane).is_empty(), marked);
        for side in [-1., 1.] {
            assert!(of(&m, Marking::Edge).iter().any(|p| p.polygon.contains(P::new(1., side * 3.45))));
        }
    }
}

#[test]
fn toll_channels_reach_every_gate_across_split_approaches() {
    for (country, lanes, link) in [(Country::IT, 11, false), (Country::AT, 6, false), (Country::SI, 4, false), (Country::IT, 5, true)] {
        let mut input = inputs(country);
        input.features.push(Feature {
            geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 22), source: 0,
            tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
        });
        let roads = town([-72., -7., 6., 72.].windows(2).map(|w| Road {
            lanes, forward: lanes, speed: 50, width: f64::from(lanes) * 3.75,
            ..motorway(&[[w[0], 0.], [w[1], 0.]], link)
        }).collect(), vec![]);
        let m = build(&input, &roads);
        check(&m, &roads);
        let stripes = of(&m, Marking::Lane);
        let painted = |x, y| stripes.iter().any(|p| p.polygon.contains(P::new(x, y)));
        let half = roads.roads[0].width / 2.;
        for k in 1..lanes {
            let y = half - f64::from(k) * 3.75;
            for side in [-1., 1.] {
                assert!(painted(side * 1., y - 0.375) && painted(side * 1., y + 0.375));
                assert!(painted(side * 18., y) && painted(side * 32., y));
                assert!(!painted(side * 1., y) && !painted(side * 30., y));
            }
        }
    }
}

#[test]
fn coloured_toll_chevrons_need_repetition_in_the_photo() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 22), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let mut pixels = vec![[126, 126, 126]; 800 * 300];
    for (i, c) in pixels.iter_mut().enumerate() {
        let d = (700. - (i % 800) as f64) * 0.1;
        let y = (150. - (i / 800) as f64) * 0.1;
        for (left, colour) in [(5., [40, 154, 203]), (0., [225, 190, 66]), (-5., [223, 183, 75])] {
            let lateral = (y - left).abs();
            if lateral > 1.7 { continue; }
            for tip in [27., 33., 39., 45.] {
                if left < 0. && tip > 27. { continue; }
                if (d - tip - 1.12 * lateral).abs() < 0.34 { *c = colour; }
            }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    input.photo = Some(map_core::Photo::new(800, &pixels, P::new(700., 150.), matrix, 0.1, 0));
    let roads = town(vec![Road { lanes: 3, forward: 3, speed: 40, width: 15., ..motorway(&[[-66., 0.], [10., 0.]], false) }], vec![]);
    let m = build(&input, &roads);
    check(&m, &roads);
    let arrows = of(&m, Marking::Arrow);
    assert_eq!(arrows.len(), 8);
    assert!(arrows.iter().all(|p| p.evidence == Evidence::Detected && p.confidence >= 0.75));
    assert_eq!(arrows.iter().filter(|p| p.material == Material::PaintYellow).count(), 4);
    assert_eq!(arrows.iter().filter(|p| p.rgb == 0x248abc).count(), 4);
}

#[test]
fn a_mixed_payment_lane_needs_four_regular_alternating_chevrons() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 1), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let mut pixels = vec![[92, 96, 105]; 800 * 300];
    for (i, c) in pixels.iter_mut().enumerate() {
        let d = (700. - (i % 800) as f64) * 0.1;
        let y = (150. - (i / 800) as f64) * 0.1;
        for (left, tips) in [(5., &[30., 36., 42.][..]), (0., &[30., 36., 42., 48.]), (-5., &[30., 36., 42., 50.])] {
            let lateral = (y - left).abs();
            if lateral > 1.7 { continue; }
            for (k, tip) in tips.iter().enumerate() {
                if (d - tip - 1.12 * lateral).abs() < 0.34 { *c = [[215, 184, 100], [72, 150, 176]][k % 2]; }
            }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    input.photo = Some(map_core::Photo::new(800, &pixels, P::new(700., 150.), matrix, 0.1, 0));
    let roads = town(vec![Road { lanes: 3, forward: 3, speed: 40, width: 15., ..motorway(&[[-66., 0.], [10., 0.]], false) }], vec![]);
    let m = build(&input, &roads);
    let mut arrows = of(&m, Marking::Arrow);
    assert_eq!(arrows.len(), 4);
    arrows.sort_by(|a, b| b.polygon.centroid().x.total_cmp(&a.polygon.centroid().x));
    for (k, arrow) in arrows.iter().enumerate() {
        assert!(arrow.polygon.centroid().y.abs() < 0.5);
        assert_eq!(arrow.rgb == 0x248abc, k % 2 == 1);
        assert_eq!(arrow.material == Material::PaintYellow, k % 2 == 0);
    }
}

#[test]
fn two_way_toll_approaches_can_reverse_at_the_canopy() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 22), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let bank = |a, b, forward| Road {
        lanes: 10, forward, speed: 30, width: 40., oneway: false,
        ..motorway(&[[a, 0.], [b, 0.]], true)
    };
    let roads = town(vec![bank(72., 6., 6), bank(-72., -6., 4), bank(-6., 6., 4)], vec![]);
    let m = build(&input, &roads);
    check(&m, &roads);
    let lines = of(&m, Marking::Lane);
    for side in [-1., 1.] {
        for k in -4..=4 {
            let y = f64::from(k) * 4.;
            assert!(lines.iter().any(|p| p.polygon.contains(P::new(side * 18., y))));
            assert!(!lines.iter().any(|p| p.polygon.contains(P::new(side * 30., y))));
        }
    }
}

#[test]
fn paired_service_gates_get_short_guides_without_a_fee_tag() {
    let mut input = inputs(Country::IT);
    let mut ways = vec![];
    for (id, y, x) in [(1, -8., -45.), (2, 8., 45.)] {
        let way = Id::new(Kind::OsmWay, id);
        input.features.push(Feature {
            geometry: Geometry::Point(P::new(0., y)), id: Id::new(Kind::OsmNode, id), source: 0,
            tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
        });
        input.features.push(Feature {
            id: way, source: 0, evidence: Evidence::Mapped, tags: [("highway".into(), "service".into())].into(),
            geometry: Geometry::Line(vec![(10 + id, P::new(x, y)), (id, P::new(0., y)), (20 + id, P::new(-x, y))]),
        });
        ways.push(Road { id: way, class: "service".into(), speed: 20, divider: Divider::None, ..motorway(&[[x, y], [-x, y]], true) });
    }
    input.features.sort_by_key(|f| f.id);
    let roads = town(ways, vec![]);
    let edges = |input: &Inputs, roads: &Roads, x: f64| {
        let paint = build(input, roads);
        [-8., 8.].into_iter().flat_map(|y| [y - 1.78, y + 1.78]).filter(|&y| {
            of(&paint, Marking::Edge).iter().any(|p| p.polygon.contains(P::new(x, y)))
        }).count()
    };
    assert_eq!(edges(&input, &roads, 8.), 4);
    assert_eq!(edges(&input, &roads, -8.), 4);
    assert_eq!(edges(&input, &roads, 35.), 0);
    for key in ["lane_markings", "toll"] {
        let mut excluded = input.clone();
        excluded.features.last_mut().unwrap().tags.insert(key.into(), "no".into());
        assert_eq!(edges(&excluded, &roads, 8.), 0);
    }
    input.features.remove(0);
    assert_eq!(edges(&input, &roads, 8.), 0);
}

#[test]
fn individually_mapped_toll_lanes_keep_both_edges_on_shared_asphalt() {
    let mut input = inputs(Country::IT);
    let mut ways = vec![];
    for (id, y) in [(1, -2.5), (2, 2.5)] {
        input.features.push(Feature {
            geometry: Geometry::Point(P::new(0., y)), id: Id::new(Kind::OsmNode, id), source: 0,
            tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
        });
        ways.push(Road { speed: 30, divider: Divider::None, ..motorway(&[[-30., y], [30., y]], true) });
    }
    let mut roads = town(ways, vec![]);
    roads.asphalt = Shape::from(Polygon::rectangle([P::new(-30., -8.), P::new(30., 8.)]));
    let m = build(&input, &roads);
    check(&m, &roads);
    for y in [-2.5, 2.5] {
        for side in [-1., 1.] {
            assert!(of(&m, Marking::Edge).iter().any(|p| p.polygon.contains(P::new(5., y + side * 1.78))));
        }
    }
    assert!(of(&m, Marking::Lane).is_empty());
}

#[test]
fn an_arrow_beyond_a_split_is_still_on_the_same_stripe() {
    let track = track::Track::new(&[P::new(-3., -4.), P::new(3., 4.)]).unwrap();
    for s in [-2., 12.] {
        let at = track.at(s, -3.8);
        let (station, left) = track.locate_extended(at);
        assert!((station - s).abs() < 1e-6 && (left + 3.8).abs() < 1e-6);
    }
}

#[test]
fn toll_dividers_keep_measured_offsets_gaps_and_pigment() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 22), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let mut pixels = vec![[124, 122, 119]; 800 * 300];
    for (i, pixel) in pixels.iter_mut().enumerate() {
        let d = (700. - (i % 800) as f64) * 0.1;
        let y = (150. - (i / 800) as f64) * 0.1;
        if (y - 2.4).abs() < 0.11 && ((28. ..=32.).contains(&d) || (36. ..=40.).contains(&d)) {
            *pixel = [238, 194, 54];
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    input.photo = Some(map_core::Photo::new(800, &pixels, P::new(700., 150.), matrix, 0.1, 0));
    let roads = town(vec![Road { lanes: 3, forward: 3, speed: 40, width: 12., ..motorway(&[[-66., 0.], [10., 0.]], false) }], vec![]);
    let m = build(&input, &roads);
    check(&m, &roads);
    let lines = of(&m, Marking::Lane);
    for d in [30., 38.] {
        let line = lines.iter().find(|p| p.polygon.contains(P::new(-d, 2.4))).expect("measured stroke");
        assert_eq!((line.evidence, line.material), (Evidence::Detected, Material::PaintYellow));
        assert!(line.confidence >= 0.95);
    }
    assert!(!lines.iter().any(|p| p.polygon.contains(P::new(-34., 2.4)) || p.polygon.contains(P::new(-32., 2.))));
    assert!(lines.iter().any(|p| p.evidence == Evidence::Inferred && p.polygon.contains(P::new(-32., -2.))));
}

#[test]
fn white_payment_chevrons_need_open_centres_repetition_and_adjacent_rows() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 42), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let mut pixels = vec![[123, 124, 125]; 1200 * 400];
    for (i, c) in pixels.iter_mut().enumerate() {
        let x = ((i % 1200) as f64 - 600.) * 0.1;
        let y = (200. - (i / 1200) as f64) * 0.1;
        for k in -2..=2 {
            let offset = (y - 5.6 * f64::from(k) - 0.35).abs();
            if offset > 1.15 { continue; }
            // Both directions have three matching dividers. Beside
            // them are transverse bars and an isolated pair of Vs.
            let count = if k == 2 { 2 } else { 4 };
            for j in 0..count {
                let rise = if k == 1 { 0. } else { 0.8 * offset };
                let d = x.signum() * (23. + 2.5 * f64::from(j)) + rise;
                if (x - d).abs() < 0.35 { *c = [237, 235, 234]; }
            }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    input.photo = Some(map_core::Photo::new(1200, &pixels, P::new(600., 200.), matrix, 0.1, 0));
    let roads = town(vec![Road { lanes: 6, forward: 6, speed: 40, width: 33.6,
        ..motorway(&[[-60., 0.], [60., 0.]], false) }], vec![]);
    let m = build(&input, &roads);
    check(&m, &roads);
    let chevrons = of(&m, Marking::Hatch);
    assert_eq!(chevrons.len(), 24);
    for v in chevrons {
        assert!(v.polygon.centroid().y < 1.);
        assert_eq!(v.evidence, Evidence::Detected);
        assert_eq!(v.material, Material::PaintWhite);
        assert_eq!(v.polygon.rings[0].len(), 6);
    }
}

#[test]
fn painted_payment_islands_need_several_tapers_across_the_same_bank() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 22), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let mut pixels = vec![[123, 124, 125]; 1200 * 400];
    for (i, c) in pixels.iter_mut().enumerate() {
        let x = ((i % 1200) as f64 - 600.) * 0.1;
        let y = (200. - (i / 1200) as f64) * 0.1;
        for left in [-10., -5., 0., 5., 10.] {
            // Three white triangles, one white truck and a narrow lane
            // line. The opposite side has just one convincing triangle.
            let half = if x > 0. && left == 0. || x < 0. && left < 5. {
                (34. - x.abs()) * 0.1
            } else if left == 5. { 1.1 } else { 0.1 };
            if (24. ..=34.).contains(&x.abs()) && (y - left - 0.3).abs() <= half { *c = [230, 230, 230]; }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    input.photo = Some(map_core::Photo::new(1200, &pixels, P::new(600., 200.), matrix, 0.1, 0));
    let roads = town(vec![Road { lanes: 6, forward: 6, speed: 40, width: 30., ..motorway(&[[-60., 0.], [60., 0.]], false) }], vec![]);
    let m = build(&input, &roads);
    check(&m, &roads);
    let noses = of(&m, Marking::Hatch);
    assert_eq!(noses.len(), 3);
    for (k, left) in [-10., -5., 0.].into_iter().enumerate() {
        let nose = noses.iter().find(|n| n.polygon.contains(P::new(-26., left))).unwrap_or_else(|| panic!("missing nose {k}"));
        assert_eq!((nose.evidence, nose.material), (Evidence::Detected, Material::PaintWhite));
        assert!(nose.polygon.area() > 5.);
        assert!(nose.polygon.rings[0].iter().all(|p| (p.y - left).abs() <= 1.));
        assert!(!nose.polygon.contains(P::new(-33., left + 0.7)));
    }
}

#[test]
fn thin_toll_guides_need_pigment_between_repeated_chevrons() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 22), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let mut pixels = vec![[156, 154, 147]; 800 * 300];
    for (i, c) in pixels.iter_mut().enumerate() {
        let d = (700. - (i % 800) as f64) * 0.1;
        let y = (150. - (i / 800) as f64) * 0.1;
        for left in [10., 5., 0., -5., -10.] {
            let lateral = (y - left).abs();
            if lateral > 1.7 { continue; }
            for tip in [27., 33., 39., 45.] {
                if (d - tip - 1.12 * lateral).abs() < 0.34 {
                    *c = if left > 0. { [225, 190, 66] } else { [40, 154, 203] };
                }
            }
        }
        if !(25. ..48.).contains(&d) { continue; }
        if (y - 7.5).abs() < 0.15 { *c = [191, 177, 153]; }
        if (y + 2.5).abs() < 0.15 { *c = [156, 172, 177]; }
        // A brief blue patch and an unbroken shadow are not a line.
        if (y + 7.5).abs() < 0.7 { *c = if (32. ..35.).contains(&d) { [23, 100, 140] } else { [90, 101, 111] }; }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    input.photo = Some(map_core::Photo::new(800, &pixels, P::new(700., 150.), matrix, 0.1, 0));
    // Split the row between the second and third arrows. Neither way
    // alone carries enough chevrons to identify the coloured guides.
    let part = |a, b| Road { lanes: 5, forward: 5, speed: 40, width: 25., ..motorway(&[[a, 0.], [b, 0.]], false) };
    let roads = town(vec![part(-36., 10.), part(-66., -36.)], vec![]);
    let m = build(&input, &roads);
    check(&m, &roads);
    for (y, material, rgb) in [(7.5, Material::PaintYellow, 0), (-2.5, Material::PaintWhite, 0x248abc)] {
        for d in [30., 38., 43.] {
            assert!(m.paint.iter().any(|p| p.kind == Marking::Lane && p.evidence == Evidence::Detected
                && p.material == material && p.rgb == rgb && p.polygon.contains(P::new(-d, y))), "missing guide at {d}, {y}");
        }
    }
    assert!(!m.paint.iter().any(|p| p.kind == Marking::Lane && p.rgb != 0 && p.polygon.centroid().y < -5.));
}

#[test]
fn faded_toll_rows_stay_in_their_lanes_across_a_skewed_approach() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 22), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let mut pixels = vec![[149, 149, 143]; 800 * 300];
    for (i, pixel) in pixels.iter_mut().enumerate() {
        let d = (700. - (i % 800) as f64) * 0.1;
        let y = (150. - (i / 800) as f64) * 0.1;
        // A blue shadow and two isolated yellow marks are not rows.
        if y < -9. { *pixel = [144, 155, 151]; }
        for (left, colour) in [(0., [173, 164, 145]), (-5., [144, 155, 151]), (5., [176, 170, 150])] {
            for tip in [25., 31., 37., 43., 49., 55.] {
                if left > 0. && tip > 31. || left < 0. && tip == 37. { continue; }
                let offset = (tip - 24.) * 0.11;
                let arm = (y - left - offset).abs();
                if arm < 1.7 && (d - tip - 0.74 * arm).abs() < 0.32 { *pixel = colour; }
            }
        }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    input.photo = Some(map_core::Photo::new(800, &pixels, P::new(700., 150.), matrix, 0.1, 0));
    let roads = town(vec![Road { lanes: 5, forward: 5, speed: 40, width: 25., ..motorway(&[[-66., 0.], [10., 0.]], false) }], vec![]);
    let m = build(&input, &roads);
    check(&m, &roads);
    let arrows = of(&m, Marking::Arrow);
    assert_eq!(arrows.len(), 11);
    for arrow in arrows {
        let c = arrow.polygon.centroid();
        assert_eq!(arrow.evidence, Evidence::Detected);
        if arrow.material == Material::PaintYellow {
            assert!(c.y.abs() < 0.5, "yellow drifted to {c:?}");
        } else {
            assert_eq!(arrow.rgb, 0x248abc);
            assert!((c.y + 5.).abs() < 0.5 && (c.x + 37.).abs() > 2., "unobserved blue at {c:?}");
        }
    }
}

#[test]
fn faint_blue_toll_arrows_stay_inside_an_offset_divider() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 29), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    let mut pixels = vec![[148, 148, 139]; 800 * 300];
    for (i, pixel) in pixels.iter_mut().enumerate() {
        let d = (700. - (i % 800) as f64) * 0.1;
        let y = (150. - (i / 800) as f64) * 0.1;
        if y.abs() < 1.7 && [27., 33., 39., 45.].iter().any(|tip| (d - tip - 1.12 * y.abs()).abs() < 0.34) {
            *pixel = [146, 150, 144];
        }
        if (y - 1.5).abs() < 0.12 && (19. ..54.).contains(&d) { *pixel = [239, 239, 235]; }
    }
    let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
    input.photo = Some(map_core::Photo::new(800, &pixels, P::new(700., 150.), matrix, 0.1, 0));
    let roads = town(vec![Road { lanes: 3, forward: 3, speed: 40, width: 15., ..motorway(&[[-66., 0.], [10., 0.]], false) }], vec![]);
    let m = build(&input, &roads);
    let arrows = of(&m, Marking::Arrow);
    assert_eq!(arrows.len(), 4);
    for arrow in arrows {
        assert_eq!(arrow.rgb, 0x248abc);
        assert!(arrow.polygon.bounds()[1].y < 1.4);
        let x = arrow.polygon.centroid().x;
        assert!(of(&m, Marking::Lane).iter().any(|p| p.evidence == Evidence::Detected && p.polygon.contains(P::new(x, 1.5))));
    }
}

#[test]
fn transverse_bars_need_paired_groups_across_adjacent_payment_lanes() {
    let mut input = inputs(Country::IT);
    input.features.push(Feature {
        geometry: Geometry::Point(P::ZERO), id: Id::new(Kind::OsmNode, 33), source: 0,
        tags: [("barrier".into(), "toll_booth".into())].into(), evidence: Evidence::Mapped,
    });
    // The outer group lies just beyond the way split.
    let roads = town(vec![
        Road { lanes: 4, forward: 4, speed: 40, width: 20., ..motorway(&[[-55., 0.], [10., 0.]], false) },
        Road { lanes: 3, forward: 3, speed: 40, width: 16., ..motorway(&[[-80., 0.], [-55., 0.]], false) },
    ], vec![]);
    for (lanes, paired, solid, bars) in [(3, true, false, 30), (2, true, false, 0), (3, false, false, 0), (3, true, true, 0)] {
        let mut pixels = vec![[125, 125, 125]; 800 * 300];
        for (i, pixel) in pixels.iter_mut().enumerate() {
            let d = (700. - (i % 800) as f64) * 0.1;
            let y = (150. - (i / 800) as f64) * 0.1;
            if !(0..lanes).any(|k| (y - (7.5 - f64::from(k) * 5.)).abs() < 1.7) { continue; }
            let at = |s: f64| if solid { s.abs() < 1.6 } else { (-2..=2).any(|k| (s - f64::from(k) * 0.65).abs() < 0.16) };
            if at(d - 36.) || paired && at(d - 56.) { *pixel = [236, 235, 233]; }
        }
        let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
        input.photo = Some(map_core::Photo::new(800, &pixels, P::new(700., 150.), matrix, 0.1, 0));
        let marks = build(&input, &roads);
        let actual = of(&marks, Marking::Hatch).into_iter().filter(|p| p.evidence == Evidence::Detected && p.polygon.rings[0].len() == 4).count();
        assert_eq!(actual, bars, "{lanes} lanes, paired {paired}, solid {solid}");
    }
}

#[test]
fn westbound_bus_and_bicycle_legends_follow_the_photo() {
    // Approximate blurred lettering and a cycle with two distinct wheels.
    let image = strip(|x, y| {
        let across = (y - 1.8).abs();
        let word = (x - 12.).abs() < 0.65 && (across < 0.19 || (across - 0.5).abs() < 0.16);
        let bike = match x {
            13.2..13.5 => across < 0.17,
            13.5..13.8 => across < 0.4,
            13.8..14.1 => (across - 0.3).abs() < 0.15,
            _ => false,
        };
        if word || bike { [230, 190, 60] } else { [90; 3] }
    });
    let mut street = road(&[[0., 0.], [24., 0.]]);
    let detect = |street| {
        let roads = town(vec![street], vec![]);
        let scene = Scene::new(&image, &roads);
        let mut canvas = Canvas::new(&roads, scene.within);
        legends::paint(&scene, &mut canvas);
        canvas.paint
    };
    assert!(detect(street.clone()).is_empty());
    street.left.cycle = 1.4;
    assert_eq!(detect(street.clone()).iter().filter(|p| p.kind == Marking::Bus).count(), 3);
    street.left.cycle = 0.;
    street.left.bus = true;
    let paint = detect(street);
    assert!(paint.iter().all(|p| p.material == Material::PaintYellow && p.evidence == Evidence::Detected));
    let letters: Vec<_> = paint.iter().filter(|p| p.kind == Marking::Bus).collect();
    assert_eq!(letters.len(), 3);
    let b = letters.iter().find(|p| p.polygon.rings.len() == 3).unwrap();
    assert!(b.polygon.centroid().distance(P::new(12., 1.28)) < 0.25);
    let bikes: Vec<_> = paint.iter().filter(|p| p.kind == Marking::Cycle).collect();
    assert_eq!(bikes.len(), 1);
    assert!(bikes[0].polygon.centroid().distance(P::new(13.65, 1.8)) < 0.25);
}

#[test]
fn yellow_lines_and_crossings_are_not_legends() {
    let image = strip(|x, y| {
        let zebra = (x - 12.).abs() < 1.6 && y.rem_euclid(1.) < 0.5;
        if zebra || (y - 1.8).abs() < 0.09 { [230, 190, 60] } else { [90; 3] }
    });
    let mut street = road(&[[0., 0.], [24., 0.]]);
    street.left.bus = true;
    let roads = town(vec![street], vec![]);
    let scene = Scene::new(&image, &roads);
    let mut canvas = Canvas::new(&roads, scene.within);
    legends::paint(&scene, &mut canvas);
    assert!(canvas.paint.is_empty());
}

#[test]
fn measured_dividers_pass_a_side_street_only_where_paint_is_visible() {
    let roads = town(vec![
        road(&[[-20., 0.], [0., 0.]]), road(&[[0., 0.], [20., 0.]]), road(&[[0., 0.], [0., 20.]])
    ], vec![]);
    for gap in [0., 2.] {
        let image: Vec<_> = (0..500 * 500).map(|i| {
            let x = (f64::from(i % 500) - 249.5) * 0.1;
            let y = (249.5 - f64::from(i / 500)) * 0.1;
            [if y.abs() < 0.1 && x.abs() >= gap { 230 } else { 120 }; 3]
        }).collect();
        let mut input = inputs(Country::CH);
        input.photo = Some(map_core::Photo::new(500, &image, P::splat(250.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
        let m = build(&input, &roads);
        check(&m, &roads);
        for x in [-1., 1.] {
            let hit = of(&m, Marking::Lane).into_iter().find(|p| p.polygon.contains(P::new(x, 0.)));
            assert_eq!(hit.map(|p| p.evidence), (gap == 0.).then_some(Evidence::Detected));
        }
    }
}
