use super::*;
use map_core::{fixture, geom, Cut, Frame, Id, Inputs, Kind, Polygon, Shape};

fn crossing() -> (Inputs, Roads, Ground) {
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(400.);
    let way = |id: u64, tags: &str, end: P| Feature {
        id: Id::new(Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped,
        tags: tags.split_whitespace().filter_map(|s| s.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect(),
        geometry: Geometry::Line(vec![(2 * id, -end), (2 * id + 1, end)]),
    };
    inputs.features = vec![
        way(1, "highway=motorway bridge=yes layer=1 lanes=2", P::Y * 90.),
        way(2, "railway=rail electrified=contact_line", P::X * 160.),
    ];
    let (roads, ground) = map_roads::build(&inputs);
    assert_eq!(roads.decks.len(), 1);
    (inputs, roads, ground)
}

fn strip(left: f64, right: f64) -> Shape {
    Polygon::rectangle([P::new(left, -80.), P::new(right, 80.)]).into()
}

fn lines(roads: &Roads, ground: &Ground) -> Vec<Wire> {
    let mut out = vec![];
    Crossings::new(roads, ground).conductors(WireBase::Ground, pieces(&[-P::X * 160., P::X * 160.], 1.), Network::Rail, &mut out);
    out
}

#[test]
fn a_wire_can_enter_and_leave_the_same_deck_several_times() {
    let (_, mut roads, ground) = crossing();
    let hole = Polygon::rectangle([P::new(-3., -15.), P::new(3., 15.)]);
    roads.decks[0].outline = strip(-8., 8.).minus(&hole.into());
    let crossings = Crossings::new(&roads, &ground);
    let bridge = &crossings.bridges[0];
    for end in [P::new(10., 0.), P::new(9., 4.), P::new(-4., -8.)] {
        let spans = bridge.covered([-end, end]);
        assert_eq!(spans.len(), 2);
        let inner = 3. - EDGE;
        let outer = (8. + EDGE).min(end.x.abs());
        for (t, x) in spans.iter().flatten().zip([outer, inner, inner, outer]) {
            assert!(((-end).lerp(end, *t).x.abs() - x).abs() < 0.001);
        }
    }
    assert!(bridge.covered([-P::Y * 8., P::Y * 8.]).is_empty());
}

/// The mesh interpolates the two altitudes, not the two offsets.
fn clear(roads: &Roads, ground: &Ground, wires: &[Wire]) {
    for w in wires {
        assert_eq!(w.line.len(), w.heights.len());
        assert!(w.line.len() >= 2);
        for (pair, h) in w.line.windows(2).zip(w.heights.windows(2)) {
            let n = (pair[0].distance(pair[1]) / 0.1).ceil() as usize;
            assert!(n > 0);
            let [a, b] = [0, 1].map(|i| ground.floor(pair[i]) + h[i]);
            for j in 0..=n {
                let t = j as f64 / n as f64;
                let p = pair[0].lerp(pair[1], t);
                let z = a + (b - a) * t;
                for d in &roads.decks {
                    assert!(!d.outline.contains(p) || z < d.height(p) - SLAB - 0.1, "{:?} at {p} ({z})", w.kind);
                }
            }
        }
    }
}

#[test]
fn both_approaches_fit_the_lower_of_overlapping_slabs_above_a_cut() {
    let (_, mut roads, mut ground) = crossing();
    let bed = (0..ground.heights.len()).filter(|&i| ground.node(i).y.abs() < 12.).map(|i| (i, 400.)).collect();
    ground.heights.fill(406.);
    ground.cuts.push(Cut::new(0, strip(-200., 200.), bed));
    roads.decks[0].heights.fill(407.3);
    roads.decks[0].outline = strip(-18., 6.);
    let mut lower = roads.decks[0].clone();
    lower.heights.fill(406.25);
    lower.outline = strip(-4., 15.);
    roads.decks.push(lower);
    let wires = lines(&roads, &ground);
    clear(&roads, &ground, &wires);
    let contacts: Vec<_> = wires.iter().filter(|w| w.kind == WireKind::Contact).collect();
    assert_eq!(contacts.len(), 1);
    let w = contacts[0];
    assert!((geom::length(&w.line) - 320.).abs() < 0.001);
    assert!((geom::value(&w.line, &w.heights, P::ZERO) - 5.15).abs() < 0.01);
    assert!(w.heights.iter().all(|&h| (LOW..=CONTACT).contains(&h)));
    for (p, h) in w.line.windows(2).zip(w.heights.windows(2)) {
        assert!((h[1] - h[0]).abs() <= 0.036 * p[0].distance(p[1]) + 1e-6);
    }
    let carriers: Vec<_> = wires.iter().filter(|w| w.kind == WireKind::Cable).collect();
    assert_eq!(carriers.len(), 2);
    assert!(carriers.iter().all(|c| c.heights.contains(&CARRIER) && project(&c.line, P::ZERO).1 > 3.));
    roads.decks.reverse();
    assert_eq!(lines(&roads, &ground), wires);
}

#[test]
fn an_infeasible_corner_between_samples_cuts_only_the_crossing_and_no_median_stub_survives() {
    let (_, mut roads, ground) = crossing();
    roads.decks[0].heights.fill(404.8);
    roads.decks[0].outline = strip(2.3, 3.1);
    let mut other = roads.decks[0].clone();
    other.outline = strip(6., 9.);
    roads.decks.push(other);
    let wires = lines(&roads, &ground);
    clear(&roads, &ground, &wires);
    for kind in [WireKind::Contact, WireKind::Cable] {
        let lengths: Vec<_> = wires.iter().filter(|w| w.kind == kind).map(|w| geom::length(&w.line)).collect();
        assert_eq!(lengths.len(), 2);
        assert!((lengths.iter().sum::<f64>() - 312.6).abs() < 0.01);
    }
}

#[test]
fn the_wire_reaches_under_the_shoulder_without_following_a_false_terrain_step() {
    let (_, mut roads, mut ground) = crossing();
    for i in 0..ground.heights.len() {
        if ground.node(i).x > 1. { ground.heights[i] += 6.; }
    }
    roads.decks[0].outline = strip(-7., 18.);
    // Under the higher span the wire would have room to follow the
    // first two metres of the terrain step almost vertically.
    for top in [406.9, 407.8] {
        roads.decks[0].heights.fill(top);
        let wires = lines(&roads, &ground);
        clear(&roads, &ground, &wires);
        let contact = wires.iter().find(|w| w.kind == WireKind::Contact).unwrap();
        assert!(contact.line.last().unwrap().x >= 0.);
        for (p, h) in contact.line.windows(2).zip(contact.heights.windows(2)) {
            let [a, b] = [0, 1].map(|i| ground.floor(p[i]) + h[i]);
            assert!((a - b).abs() < 0.04 * p[0].distance(p[1]) + 1e-6);
        }
    }
}

#[test]
fn a_climb_can_start_earlier_to_keep_the_span_and_a_rack_railway_can_climb_faster() {
    let (mut inputs, mut roads, mut ground) = crossing();
    roads.decks[0].heights.fill(407.5);
    roads.decks[0].outline = strip(-5., 7.);
    for (slope, rack) in [(0.15, false), (0.2, true)] {
        if rack { inputs.features[1].tags.insert("rack".into(), "yes".into()); }
        for i in 0..ground.heights.len() { ground.heights[i] = 400. + ground.node(i).x * slope; }
        let env = crate::build(&inputs, &roads, &mut ground);
        clear(&roads, &ground, &env.wires);
        let wire = env.wires.iter().find(|w| w.kind == WireKind::Contact).unwrap();
        assert!((geom::length(&wire.line) - 320.).abs() < 0.001);
        assert!(wire.heights.iter().any(|&h| h < CONTACT));
        if !rack {
            for (p, h) in wire.line.windows(2).zip(wire.heights.windows(2)) {
                if !p.iter().all(|&v| roads.decks[0].outline.contains(v)) { continue; }
                let [a, b] = [0, 1].map(|i| ground.floor(p[i]) + h[i]);
                assert!((a - b).abs() <= GRADE * p[0].distance(p[1]) + 1e-6);
            }
        }
    }
}

#[test]
fn fitting_one_bridge_does_not_resample_a_distant_clear_one_on_the_same_way() {
    let (_, mut roads, ground) = crossing();
    roads.decks[0].outline = strip(-110., -70.);
    roads.decks[0].heights.fill(406.25);
    let west = lines(&roads, &ground);
    assert!(west.iter().any(|w| w.kind == WireKind::Contact && w.heights.iter().any(|&h| h < CONTACT)));
    let mut far = roads.decks[0].clone();
    far.outline = strip(50., 110.);
    far.heights.fill(415.);
    roads.decks.push(far);
    assert_eq!(lines(&roads, &ground), west);
}

#[test]
fn a_lowered_wire_meets_its_other_half_across_a_change_of_tile_scale() {
    let (inputs, roads, _) = crossing();
    let north = inputs.frame;
    let mut tile = north.tile;
    tile.y += 1;
    let sample = |frame: Frame| {
        let project = |p: P| {
            let (lat, lon) = north.unproject(p - P::Y * north.side / 2.);
            frame.project(lat, lon)
        };
        let mut roads = roads.clone();
        let deck = &mut roads.decks[0];
        deck.outline = Polygon::rectangle([P::new(-80., 8.), P::new(80., 18.)].map(project)).into();
        deck.heights.fill(406.25);
        let ground = Ground::new(&frame, &inputs.terrain);
        // 16 chords in the northern frame and 17 in the southern one
        // if measured in frame units instead of true metres.
        let way = [-P::Y * 159.99, P::Y * 159.99].map(project);
        let mut wires = vec![];
        Crossings::new(&roads, &ground).conductors(WireBase::Ground, pieces(&way, frame.metre(way[0])), Network::Rail, &mut wires);
        let seam = project(P::ZERO);
        [WireKind::Contact, WireKind::Cable].map(|kind| {
            let w = wires.iter().find(|w| w.kind == kind && geom::project(&w.line, seam).1 < 0.001).unwrap();
            geom::value(&w.line, &w.heights, seam)
        })
    };
    let [a, b] = [north, Frame::new(tile)].map(sample);
    assert!(a[0] < CONTACT && a[1] < CARRIER);
    for i in 0..2 { assert!((a[i] - b[i]).abs() < 0.001, "{a:?} vs {b:?}"); }
}

#[test]
fn high_bridges_tunnels_and_the_wires_own_deck_leave_valid_spans_alone() {
    let (_, mut roads, ground) = crossing();
    let line = pieces(&[-P::X * 160., P::X * 160.], 1.);
    roads.decks[0].heights.fill(415.);
    let high = lines(&roads, &ground);
    assert_eq!(high.len(), 2);
    assert!(high.iter().all(|w| w.line == line));
    let mut out = vec![];
    Crossings::new(&roads, &ground).conductors(WireBase::Road(0), line.clone(), Network::Street, &mut out);
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].line, line);
    assert_eq!(out[0].heights, vec![CONTACT; line.len()]);
    roads.decks[0].heights.fill(400.1);
    roads.decks[0].outline = strip(-2., 18.);
    let lane = pieces(&[-P::X * 160., -P::X * 1.2], 1.);
    Crossings::new(&roads, &ground).conductors(WireBase::Ground, lane.clone(), Network::Street, &mut out);
    assert_eq!(out[1].line, lane);
    roads.decks[0].structure = Structure::Tunnel;
    roads.decks[0].heights.fill(395.);
    assert_eq!(lines(&roads, &ground), high);
}

#[test]
fn a_clear_mast_foot_is_not_enough_when_the_arm_hits_a_corner() {
    let (inputs, mut roads, mut ground) = crossing();
    roads.decks[0].heights.fill(406.8);
    let before = crate::build(&inputs, &roads, &mut ground.clone());
    let foot = before.wires.iter().find(|w| w.kind == WireKind::Arm && w.line[0].x.abs() < 100.).unwrap().line[0];
    let y = foot.y.signum();
    roads.decks[0].outline = Polygon::rectangle([
        P::new(foot.x - 2., 1.3 * y - 0.3), P::new(foot.x + 2., 1.3 * y + 0.3),
    ]).into();
    let after = crate::build(&inputs, &roads, &mut ground);
    let masts: Vec<_> = after.props.iter().filter(|p| p.model == Model::Mast).collect();
    assert!(!masts.is_empty() && masts.iter().all(|p| p.at.distance(foot) > 0.5));
    assert_eq!(after.wires.iter().filter(|w| w.kind == WireKind::Arm).count(), 2 * masts.len());
    clear(&roads, &ground, &after.wires);
    roads.decks[0].heights.fill(412.);
    let high = crate::build(&inputs, &roads, &mut ground);
    assert!(high.props.iter().any(|p| p.model == Model::Mast && p.at.distance(foot) < 0.01));
    clear(&roads, &ground, &high.wires);
}

#[test]
fn a_support_between_two_walls_can_hit_a_ramp_on_either_side_of_the_open_middle() {
    let (_, mut roads, ground) = crossing();
    let ends = [(-P::X * 10., 8.2), (P::X * 10., 8.2)];
    roads.decks[0].outline = strip(-9., -2.).or(&strip(2., 9.));
    roads.decks[0].heights.fill(406.);
    assert!(!Crossings::new(&roads, &ground).clear_span(&ends));
    roads.decks[0].heights.fill(410.);
    assert!(Crossings::new(&roads, &ground).clear_span(&ends));
}

#[test]
fn a_mast_can_stand_over_a_buried_tunnel_but_must_move_off_an_exposed_roof() {
    let (inputs, mut roads, ground) = crossing();
    roads.decks[0].structure = Structure::Tunnel;
    roads.decks[0].bore = Bore::STREET;
    roads.decks[0].heights.fill(394.);
    let build = |roads: &Roads| crate::build(&inputs, roads, &mut ground.clone());
    let plain = build(&roads);
    let foot = plain.props.iter().find(|p| p.model == Model::Mast && p.at.x.abs() < 100.).unwrap().at;
    roads.decks[0].outline = Polygon::rectangle([foot - 0.5, foot + 0.5]).into();
    let buried = build(&roads);
    assert!(buried.props.iter().any(|p| p.model == Model::Mast && p.at.distance(foot) < 0.01));
    roads.decks[0].heights.fill(399.7);
    let exposed = build(&roads);
    let roof = roads.decks[0].outline.buffer(0.3);
    let poles: Vec<_> = exposed.props.iter().filter(|p| p.model == Model::Mast).collect();
    assert!(poles.iter().all(|p| !roof.contains(p.at)));
    assert!(poles.iter().any(|p| (p.at.x - foot.x).abs() < 0.01));
    let contacts = |w: &&Wire| w.kind == WireKind::Contact;
    assert!(exposed.wires.iter().filter(contacts).eq(buried.wires.iter().filter(contacts)));
}

#[test]
fn a_small_rise_above_nominal_keeps_contact_over_a_bump() {
    let (_, mut roads, mut ground) = crossing();
    for i in 0..ground.heights.len() {
        if ground.node(i).x.abs() < 1. { ground.heights[i] += 1.9; }
    }
    roads.decks[0].heights.fill(407.9);
    roads.decks[0].outline = strip(-15., 15.);
    let wires = lines(&roads, &ground);
    clear(&roads, &ground, &wires);
    let w = wires.iter().find(|w| w.kind == WireKind::Contact).unwrap();
    assert!((geom::length(&w.line) - 320.).abs() < 0.001);
    assert!(w.heights.iter().any(|&h| h > CONTACT + 0.1));
    assert!(w.heights.iter().all(|&h| (LOW..=5.8).contains(&h)));
    for (p, h) in w.line.windows(2).zip(w.heights.windows(2)) {
        let [a, b] = [0, 1].map(|i| ground.floor(p[i]) + h[i]);
        assert!((a - b).abs() <= GRADE * p[0].distance(p[1]) + 1e-6);
    }
}
