mod place;
mod viaducts;
use map_core::{fixture, geom, *};
use map_format::TileId;
use place::{check, frame, id, Place};
use std::f64::consts::TAU;

fn flat(_: P) -> f64 {
    400.
}

fn hillside(p: P) -> f64 {
    400. + p.y * 0.25 + (p.x / 7.).sin() * 0.3
}

fn rolling(p: P) -> f64 {
    420. + 9. * (p.x / 90.).sin() + 7. * (p.y / 70.).cos() + 0.03 * p.x
}

fn named<'a>(roads: &'a Roads, name: &str) -> Vec<&'a Road> {
    roads.roads.iter().filter(|r| r.name == name).collect()
}

fn height(road: &Road, p: P) -> f64 {
    let s = geom::project(&road.line, p).0;
    let mut along = 0.;
    for (w, h) in road.line.windows(2).zip(road.heights.windows(2)) {
        let n = w[0].distance(w[1]);
        if s <= along + n { return h[0] + (h[1] - h[0]) * (s - along) / n; }
        along += n;
    }
    *road.heights.last().unwrap()
}

#[test]
fn a_toll_roof_is_not_an_underground_road() {
    for (roof, barrier, tags, expected) in [
        (true, "toll_booth", "", Structure::Ground),
        (true, "toll_booth", "tunnel=building_passage", Structure::Ground),
        (true, "toll_gantry", "", Structure::Tunnel),
        (false, "toll_booth", "", Structure::Tunnel),
        (true, "toll_booth", "tunnel=yes", Structure::Tunnel),
        (true, "toll_booth", "location=underground", Structure::Tunnel),
    ] {
        let mut place = Place::new(flat);
        place.way(&format!("highway=motorway toll=yes lanes=22 width=110 covered=yes layer=-1 {tags}"), &[[-6., 0.], [0., 0.], [6., 0.]])
            .node(&format!("barrier={barrier}"), 0., 0.);
        if roof { place.area("building=roof", &[[-6., -56.], [6., -56.], [6., 56.], [-6., 56.]]); }
        let (roads, _) = place.build();
        let r = &roads.roads[0];
        assert_eq!(r.structure, expected, "roof={roof} barrier={barrier} {tags}");
        assert_eq!(r.layer, if expected == Structure::Ground { 0 } else { -1 });
        assert_eq!(roads.decks.is_empty(), expected == Structure::Ground);
    }
}

#[test]
fn toll_stops_follow_the_lane_reference_through_a_short_canopy() {
    for lanes in [5, 6] {
        let mut place = Place::new(flat);
        let road = format!("highway=motorway toll=yes oneway=yes lanes={lanes} maxspeed=40");
        let approach = format!("{road} placement=right_of:2");
        place.way(&approach, &[[-80., 0.], [-6., 0.]])
            .way(&road, &[[-6., 0.], [0., 0.], [6., 0.]])
            .way(&approach, &[[6., 0.], [80., 0.]])
            .area("building=roof", &[[-6., -20.], [6., -20.], [6., 20.], [-6., 20.]])
            .node("barrier=toll_booth", 0., 0.)
            .node("barrier=toll_booth", 3., 4.);
        let (roads, _) = place.build();
        let gate = roads.toll_point(Id::new(Kind::OsmNode, id(0., 0.)), P::ZERO);
        assert!(gate.y < -1.8 && gate.x.abs() < 0.01);
        assert!(geom::project(&roads.roads[1].line, gate).1 < 0.01);
        assert_eq!(roads.toll_centres.len(), 1, "an unrelated stop moved with the road");
    }
}

#[test]
fn a_split_toll_canopy_keeps_the_matching_lanes_on_both_approaches() {
    let build = |other: u32, extra: &str, fork: bool| {
        let mut place = Place::new(flat);
        let link = "highway=motorway_link oneway=no maxspeed=40";
        place.way(&format!("{link} lanes=7"), &[[-85., -1.], [-6., 0.]])
            .way(&format!("{link} name=Bank covered=yes {extra}"), &[[-6., 0.], [0., 0.]])
            .way(&format!("{link} name=Bank covered=yes {extra}"), &[[0., 0.], [6., 0.]])
            .way(&format!("{link} lanes={other}"), &[[6., 0.], [100., 2.]])
            .area("building=roof", &[[-6., -20.], [6., -20.], [6., 20.], [-6., 20.]])
            .node("barrier=toll_booth", 0., 0.);
        if fork { place.way("highway=service", &[[6., 0.], [30., 36.]]); }
        place.build().0
    };
    let roads = build(7, "", false);
    let banks = named(&roads, "Bank");
    assert_eq!(banks.len(), 2);
    assert!(banks.iter().all(|r| (r.lanes, r.forward) == (7, 3) && r.width > 24.));
    for (n, tags, fork) in [(6, "", false), (7, "lanes=2", false), (7, "width=7", false), (7, "", true)] {
        assert!(named(&build(n, tags, fork), "Bank").iter().all(|r| r.lanes == 2));
    }
}

#[test]
fn the_town_holds_together() {
    let inputs = fixture::town();
    let (roads, ground) = map_roads::build(&inputs);
    check(&roads, &ground);
    assert_eq!(roads.sites.len(), 3);
    assert!(roads.sites.iter().all(|s| s.zebra));
    assert_eq!(roads.sites.iter().map(|s| (s.signals, s.island)).filter(|s| s.0 || s.1).count(), 2);
    assert_eq!(roads.decks.len(), 2);
    let bridge = roads.decks.iter().find(|d| d.structure == Structure::Bridge).unwrap();
    let below = named(&roads, "Hofweg")[0];
    let at = P::new(16., 154.);
    assert!(bridge.height(at) - height(below, at) > 4.7, "{}", bridge.height(at) - height(below, at));
    let tunnel = roads.decks.iter().find(|d| d.structure == Structure::Tunnel).unwrap();
    let at = P::new(-225., -197.);
    assert!(ground.at(at) - tunnel.height(at) > 5.5);
    let again = map_roads::build(&inputs);
    assert!(again.0.roads == roads.roads && again.0.asphalt == roads.asphalt && again.0.sidewalk == roads.sidewalk && again.1.heights == ground.heights);
}

#[test]
fn kerbs_turn_the_corner_at_a_junction() {
    let mut place = Place::new(flat);
    place.way("highway=secondary lanes=2 width=8 maxspeed=50 sidewalk=both name=Main", &[[-80., 0.], [0., 0.], [80., 0.]])
        .way("highway=residential width=6 sidewalk=both name=Side", &[[0., 0.], [0., 80.]]);
    let (roads, _) = place.build();
    assert_eq!(roads.roads.len(), 3);
    assert!(roads.roads.iter().filter(|r| r.from == id(0., 0.) || r.to == id(0., 0.)).count() == 3);
    // Beyond the sharp corner at (3, 4), and the sidewalk around it.
    assert!(roads.asphalt.contains(P::new(3.8, 4.8)) && roads.asphalt.contains(P::new(-3.8, 4.8)));
    assert!(!roads.asphalt.contains(P::new(6., 7.)));
    assert!(roads.sidewalk.contains(P::new(5.3, 6.3)));
    assert_eq!(roads.asphalt.0.len(), 1);
    // Nothing across the mouth of the side street, nor beyond the far kerb.
    let mouth = Shape::from(Polygon::rectangle([P::new(-3., -4.), P::new(3., 20.)]));
    assert!(roads.sidewalk.and(&mouth).area() < 1e-3);
    assert!((roads.asphalt.area() - (160. * 8. + 76. * 6.)).abs() < 15.);
}

#[test]
fn a_roundabout_has_a_middle() {
    let ring: Vec<[f64; 2]> = (0..=8).map(|i| { let a = TAU * f64::from(i % 8) / 8.; [18. * a.cos(), 18. * a.sin()] }).collect();
    let mut place = Place::new(flat);
    place.way("highway=primary junction=roundabout", &ring)
        .way("highway=primary lanes=2 maxspeed=50", &[ring[0], [100., 0.]])
        .way("highway=primary lanes=2 maxspeed=50", &[ring[4], [-100., 0.]]);
    let (roads, _) = place.build();
    assert_eq!(roads.island.0.len(), 1);
    assert!(roads.island.contains(P::ZERO));
    let r = (roads.island.area() / std::f64::consts::PI).sqrt();
    assert!((14. ..16.5).contains(&r), "{r}");
    for road in roads.roads.iter().filter(|r| r.roundabout) {
        assert!(road.oneway && road.line.iter().all(|p| (p.length() - 18.).abs() < 0.4), "{:?}", road.line);
        assert_eq!(road.left.sidewalk, 0.);
    }
}

#[test]
fn a_median_between_two_carriageways() {
    let mut place = Place::new(flat);
    place.way("highway=primary oneway=yes lanes=2 maxspeed=50 name=Allee", &[[-90., 0.], [90., 0.]])
        .way("highway=primary oneway=yes lanes=2 maxspeed=50 name=Allee", &[[90., 9.], [-90., 9.]]);
    let (roads, _) = place.build();
    assert_eq!(roads.island.0.len(), 1);
    assert!((roads.island.area() - 180. * 2.6).abs() < 15., "{}", roads.island.area());
    assert!(!roads.sidewalk.contains(P::new(0., 4.5)) && roads.sidewalk.contains(P::new(0., -4.)) && roads.sidewalk.contains(P::new(0., 13.)));
    assert!(roads.roads.iter().all(|r| r.left.sidewalk == 0. && r.right.sidewalk > 0.));
}

#[test]
fn one_way_streets_run_along_their_line() {
    let mut place = Place::new(flat);
    place.way("highway=residential oneway=yes name=There", &[[-60., 0.], [60., 0.]])
        .way("highway=residential oneway=-1 name=Back", &[[-60., 40.], [60., 40.]]);
    let (roads, _) = place.build();
    let (there, back) = (named(&roads, "There")[0], named(&roads, "Back")[0]);
    assert!(there.line[0].x < 0. && back.line[0].x > 0. && back.from == id(60., 40.));
    // Far enough apart for both to keep their sidewalks.
    assert!(roads.island.is_empty() && there.left.sidewalk > 0. && back.left.sidewalk > 0.);
}

#[test]
fn a_hairpin_climbs_without_leaning() {
    let mut place = Place::new(hillside);
    let mut line = vec![[-120., 0.], [-40., 5.]];
    line.extend((0..=6).map(|i| { let a = TAU * (-0.25 + f64::from(i) / 12.); [12. * a.cos(), 20. + 12. * a.sin()] }));
    line.extend([[-40., 38.], [-120., 48.]]);
    place.way("highway=tertiary width=6 name=Pass", &line);
    let (roads, ground) = place.build();
    let road = named(&roads, "Pass")[0];
    let mut worst: f64 = 0.;
    for s in (5..geom::length(&road.line) as usize - 5).step_by(3) {
        let (p, along) = geom::at(&road.line, s as f64).unwrap();
        worst = worst.max((ground.at(p + along.perp() * 2.8) - ground.at(p - along.perp() * 2.8)).abs() / 5.6);
    }
    // The hill itself leans by 25 %.
    assert!(worst < 0.06, "leans {worst}");
    let steps = road.line.windows(2).zip(road.heights.windows(2)).map(|(w, h)| (h[1] - h[0]).abs() / w[0].distance(w[1]));
    assert!(steps.fold(0., f64::max) < 0.3);
    // A road's length away the hill is as it was.
    assert!((ground.at(P::new(-60., -40.)) - hillside(P::new(-60., -40.))).abs() < 0.2);
}

fn crossing(kind: &str, terrain: fn(P) -> f64) -> (Roads, Ground) {
    let mut place = Place::new(terrain);
    place.way("highway=primary lanes=2 maxspeed=50 name=Over", &[[-200., 0.], [-60., 0.]])
        .way(&format!("highway=primary lanes=2 maxspeed=50 name=Over {kind}"), &[[-60., 0.], [-10., 0.]])
        .way(&format!("highway=primary lanes=2 maxspeed=50 name=Over {kind}"), &[[-10., 0.], [60., 0.]])
        .way("highway=primary lanes=2 maxspeed=50 name=Over", &[[60., 0.], [200., 0.]])
        .way("highway=residential name=Cross", &[[5., -120.], [5., 120.]]);
    place.build()
}

#[test]
fn a_bridge_clears_the_street_below() {
    let (roads, ground) = crossing("bridge=yes layer=1", flat);
    assert_eq!(roads.decks.len(), 1);
    let deck = &roads.decks[0];
    assert_eq!((deck.structure, deck.roads.len()), (Structure::Bridge, 2));
    let below = named(&roads, "Cross")[0];
    let at = P::new(5., 0.);
    assert!(deck.height(at) - height(below, at) > 4.7, "{}", deck.height(at) - height(below, at));
    assert!(height(below, at) < 400.05 && ground.at(P::new(-30., 0.)) < 400.05);
    let grade = deck.line.windows(2).zip(deck.heights.windows(2)).map(|(w, h)| (h[1] - h[0]).abs() / w[0].distance(w[1])).fold(0., f64::max);
    assert!(grade < 0.12, "{grade}");
    assert!(!roads.asphalt.contains(P::new(-30., 0.)) && roads.asphalt.contains(at) && deck.asphalt.contains(at));
}

#[test]
fn short_motorway_spans_clear_the_whole_underpass_at_both_abutments() {
    for (class, width, start, end) in [("primary", 7.4, -8., 10.), ("service", 4.1, -3., 27.)] {
        let mut place = Place::new(flat);
        place.way(&format!("highway={class} width={width} name=Below"), &[[0., -150.], [0., 150.]]);
        for y in [-8., 8.] {
            let point = |x| [x, y + x * 0.2];
            place.way("highway=motorway lanes=3", &[point(-140.), point(start)])
                .way("highway=motorway lanes=3 bridge=viaduct layer=1", &[point(start), point(end)])
                .way("highway=motorway lanes=3", &[point(end), point(140.)]);
        }
        let (roads, ground) = place.build();
        assert_eq!(roads.decks.len(), 2);
        for deck in &roads.decks {
            for &p in [deck.line[0], *deck.line.last().unwrap()].iter() {
                assert!((deck.height(p) - 400.).abs() < 0.15, "sunken abutment {p:?}");
            }
            for y in -17..=17 {
                for side in [-0.4, 0., 0.4] {
                    let p = P::new(side * width, f64::from(y));
                    if !deck.asphalt.contains(p) { continue; }
                    let gap = deck.height(p) - ground.floor(p);
                    assert!(gap >= 4.7, "{class} at {p:?} only has {gap:.2} m");
                }
            }
        }
    }
}

#[test]
fn a_shallow_crossing_clears_the_footway_before_the_motorway_lands() {
    let mut p = Place::new(flat);
    p.way("highway=secondary width=6.2 sidewalk=right", &[[-180., -72.], [180., 72.]])
        .way("highway=motorway lanes=2", &[[-140., 0.], [-55., 0.]])
        .way("highway=motorway lanes=2 bridge=yes layer=1", &[[-55., 0.], [12.5, 0.]])
        .way("highway=motorway lanes=2", &[[12.5, 0.], [120., 0.]]);
    let (roads, ground) = p.build();
    let deck = &roads.decks[0];
    let end = deck.line.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
    assert!((24. ..=30.).contains(&end), "deck ends at {end}");
    for side in [-3., 0., 3.] {
        for i in 0..=16 {
            let at = P::new(end + f64::from(i) * 0.5, side);
            assert!((ground.floor(at) - 400.).abs() < 0.25, "approach drops at {at:?}");
        }
    }
    let along = P::new(1., 0.4).normalize();
    for i in -18..=18 {
        for side in [-2.4, 0., 2.4] {
            let at = along * f64::from(i) + along.perp() * side;
            if deck.asphalt.contains(at) {
                assert!(deck.height(at) - ground.floor(at) >= 4.1, "low edge at {at:?}");
            }
        }
    }
}

#[test]
fn a_tunnel_stays_below_the_street() {
    let (with, ground) = crossing("tunnel=yes layer=-1", rolling);
    let deck = &with.decks[0];
    assert_eq!(deck.structure, Structure::Tunnel);
    let at = P::new(5., 0.);
    assert!(ground.at(at) - deck.height(at) > 5., "{}", ground.at(at) - deck.height(at));
    // The street above doesn't know of it.
    let mut alone = Place::new(rolling);
    alone.way("highway=residential name=Cross", &[[5., -120.], [5., 120.]]);
    let (without, bare) = alone.build();
    for y in [-60., 0., 60.] { assert!((ground.at(P::new(5., y)) - bare.at(P::new(5., y))).abs() < 0.01); }
    assert!((height(named(&without, "Cross")[0], at) - height(named(&with, "Cross")[0], at)).abs() < 0.01);
}

#[test]
fn a_short_underpass_digs_its_ramps() {
    let mut place = Place::new(flat);
    place.way("highway=tertiary name=Under", &[[-150., 0.], [-12., 0.]])
        .way("highway=tertiary name=Under tunnel=yes layer=-1", &[[-12., 0.], [12., 0.]])
        .way("highway=tertiary name=Under", &[[12., 0.], [150., 0.]])
        .way("highway=primary name=Top", &[[0., -120.], [0., 120.]]);
    let (roads, ground) = place.build();
    assert!(roads.decks[0].height(P::ZERO) < 395.5, "{}", roads.decks[0].height(P::ZERO));
    assert!((ground.at(P::new(-140., 0.)) - 400.).abs() < 0.05);
    assert!(!roads.notes.is_empty());
}

#[test]
fn a_tunnel_mapped_in_parts_has_no_gap_at_a_bend() {
    let mut place = Place::new(|_| 400.);
    let around = [P::new(-120., 0.), P::ZERO, P::new(120., 60.)];
    place.way("highway=motorway oneway=yes lanes=2 name=Bore tunnel=yes layer=-1", &[[-120., 0.], [0., 0.]])
        // Mapped wider, so that nothing makes one road of the two.
        .way("highway=motorway oneway=yes lanes=3 name=Bore tunnel=yes layer=-1", &[[0., 0.], [120., 60.]]);
    let (roads, _) = place.build();
    let [deck] = &roads.decks[..] else { panic!("{} decks", roads.decks.len()) };
    assert_eq!((deck.outline.0.len(), deck.outline.0[0].rings.len()), (1, 1));
    let wide = 2. * 3.;
    for i in 0..=80 {
        let (p, along) = geom::at(&around, 100. + f64::from(i) / 2.).unwrap();
        for side in [-0.5, 0., 0.5] {
            let q = p + along.perp() * side * wide;
            assert!(deck.outline.contains(q) && deck.asphalt.contains(q), "{q}");
        }
    }
}

#[test]
fn tunnels_side_by_side_share_the_room_between_them() {
    let mut place = Place::new(|_| 400.);
    let bend = |x: f64, y: f64| [x, y + x * x / 900.];
    for y in [0., 7.] { place.way("highway=primary oneway=yes lanes=2 width=5.8 tunnel=yes layer=-1", &[-120., -70., -30., 0., 40., 80., 120.].map(|x| bend(x, y))); }
    let (roads, _) = place.build();
    let [a, b] = &roads.decks[..] else { panic!("{} decks", roads.decks.len()) };
    assert!(a.outline.and(&b.outline).area() < 0.1);
    for (deck, other) in [(a, b), (b, a)] {
        assert!(deck.outline.0.iter().all(|p| p.area() > 1.) && deck.outline.0.len() == 1);
        for i in 1..40 {
            let (p, along) = geom::at(&deck.line, f64::from(i) * 6.).unwrap();
            for off in [-3.1, 3.1] { assert!(deck.outline.contains(p + along.perp() * off), "{p} {off}"); }
            // Nor any edge of the other's in the lanes.
            let across = [-2.9, 2.9].map(|off| p + along.perp() * off);
            assert!(other.outline.clip(&across, true).is_empty() && other.outline.0.iter().flat_map(|p| &p.rings).flatten().all(|q| geom::project(&across, *q).1 > 0.05 || geom::project(&deck.line, *q).1 > 2.9));
        }
    }
}

#[test]
fn a_garage_does_not_undermine_the_street() {
    let mut place = Place::new(flat);
    place.way("highway=primary lanes=2 maxspeed=50 name=Street", &[[0., -120.], [0., 120.]])
        .way("highway=service", &[[60., 0.], [8., 0.]])
        .way("highway=service tunnel=yes layer=-1", &[[8., 0.], [-30., 0.]]);
    let (roads, _) = place.build();
    assert!(named(&roads, "Street")[0].heights.iter().all(|h| (h - 400.).abs() < 0.3), "{:?}", named(&roads, "Street")[0].heights);
}

#[test]
fn stacked_roads_keep_apart() {
    let mut place = Place::new(flat);
    place.way("highway=residential name=Low", &[[0., -150.], [0., 150.]]);
    for (layer, a) in [(1, 0.5f64), (2, -0.5)] {
        let p = |r: f64| [r * a.cos(), r * a.sin()];
        place.way(&format!("highway=primary name=Ramp{layer}"), &[p(-300.), p(-130.)])
            .way(&format!("highway=primary name=Deck{layer} bridge=yes layer={layer}"), &[p(-130.), p(130.)])
            .way(&format!("highway=primary name=Ramp{layer}"), &[p(130.), p(300.)]);
    }
    let (roads, ground) = place.build();
    let level = |layer| roads.decks.iter().find(|d| d.layer == layer).unwrap().height(P::ZERO);
    assert!(level(1) - ground.at(P::ZERO) > 4.7 && level(2) - level(1) > 4.7);
}

#[test]
fn twin_bridges_lie_side_by_side() {
    let mut place = Place::new(flat);
    for (y, east) in [(0., true), (8., false)] {
        for (from, to, kind) in [(200., 60., ""), (60., -60., "bridge=yes"), (-60., -200., "")] {
            let ends = if east { [[-from, y], [-to, y]] } else { [[from, y], [to, y]] };
            place.way(&format!("highway=primary oneway=yes lanes=2 maxspeed=50 sidewalk=both name=Twin {kind}"), &ends);
        }
    }
    let (roads, _) = place.build();
    let [a, b] = &roads.decks[..] else { panic!("{} decks", roads.decks.len()) };
    assert!(a.outline.and(&b.outline).area() < 0.1);
    assert!((a.asphalt.area() - 120. * 6.4).abs() < 1. && (b.asphalt.area() - 120. * 6.4).abs() < 1.);
}

#[test]
fn a_fork_on_a_bridge_shares_its_height() {
    let mut place = Place::new(rolling);
    place.way("highway=primary name=A", &[[-200., 0.], [-80., 0.]])
        .way("highway=primary name=A bridge=yes", &[[-80., 0.], [0., 0.], [80., 0.]])
        .way("highway=primary name=A", &[[80., 0.], [200., 0.]])
        .way("highway=primary_link oneway=yes bridge=yes name=B", &[[0., 0.], [40., -10.], [80., -40.]])
        .way("highway=primary_link oneway=yes name=B", &[[80., -40.], [100., -120.]]);
    let (roads, _) = place.build();
    assert_eq!(roads.decks.len(), 2);
    assert!(roads.decks[0].asphalt.and(&roads.decks[1].asphalt).area() < 0.5);
}

#[test]
fn neighbouring_units_agree() {
    let a = frame();
    let b = Frame::new(TileId { x: a.tile.x + 1, ..a.tile });
    let edge = a.side / 2.;
    let mut place = Place::new(rolling);
    place.way("highway=primary lanes=2 maxspeed=50 name=Main", &[[-1200., 10.], [edge - 90., 0.], [edge - 30., 4.], [edge + 40., 0.], [edge + 1400., -30.]])
        .way("highway=residential name=Side", &[[edge - 30., 4.], [edge - 10., 60.], [edge + 10., 110.], [edge + 5., 300.]])
        .way("highway=residential name=Along", &[[edge + 1., -400.], [edge - 2., -100.], [edge + 40., 0.]])
        .way("highway=tertiary name=High", &[[edge - 300., -200.], [edge - 60., -200.]])
        .way("highway=tertiary name=High bridge=yes", &[[edge - 60., -200.], [edge + 70., -205.]])
        .way("highway=tertiary name=High", &[[edge + 70., -205.], [edge + 300., -200.]])
        .way("highway=service", &[[edge + 1000., -20.], [edge + 1000., 80.]])
        .node("highway=crossing crossing=marked", edge + 40., 0.);
    let build = |f: Frame| {
        let out = map_roads::build(&place.inputs_for(f));
        check(&out.0, &out.1);
        out
    };
    let ((ra, ga), (rb, gb)) = (build(a), build(b));
    let there = |p: P| { let (lat, lon) = a.unproject(p); b.project(lat, lon) };
    // Every node of the shared strip.
    let mut count = 0;
    for i in 0..ga.heights.len() {
        let p = ga.node(i);
        if (p.x - edge).abs() > 45. || p.y.abs() > edge { continue; }
        count += 1;
        assert!((ga.heights[i] - gb.at(there(p))).abs() < 0.01, "{p}: {} {}", ga.heights[i], gb.at(there(p)));
    }
    assert!(count > 1000);
    for (sa, sb) in [(&ra.asphalt, &rb.asphalt), (&ra.sidewalk, &rb.sidewalk)] {
        for i in 0..40_000 {
            let p = P::new(edge - 20. + f64::from(i % 80) * 0.5, -250. + f64::from(i / 80));
            if sa.contains(p) != sb.contains(there(p)) {
                let border = sb.0.iter().flat_map(|s| &s.rings).map(|r| {
                    let closed: Vec<P> = r.iter().chain(r.first()).copied().collect();
                    geom::project(&closed, there(p)).1
                }).fold(f64::INFINITY, f64::min);
                assert!(border < 0.02, "{p}");
            }
        }
    }
    let deck = |r: &Roads| r.decks[0].clone();
    let p = P::new(edge, -202.);
    assert!((deck(&ra).height(p) - deck(&rb).height(there(p))).abs() < 0.01);
    assert_eq!(ra.sites[0].id, rb.sites[0].id);
}

#[test]
fn motorway_bores_follow_the_portals_through_a_mountain_and_across_units() {
    let west = frame();
    let east = Frame::new(TileId { x: west.tile.x + 1, ..west.tile });
    let edge = west.side / 2.;
    let mut place = Place::new(|p| 850. + 0.15 * p.x);
    let stations = [-1600., -550., 550., 1600.];
    for pair in stations.windows(2) {
        place.way("highway=motorway tunnel=yes lanes=2 layer=-1", &[[edge + pair[0], 0.], [edge + pair[1], 0.]]);
    }
    for unit in [west, east] {
        let mut inputs = place.inputs_for(unit);
        // Neither unit sees the whole bore. The portal grade is one percent.
        assert_eq!(inputs.features.len(), 2);
        inputs.deck_heights = stations.map(|x| ((Structure::Tunnel, id(edge + x, 0.)), 425. + 0.01 * x)).into();
        let (roads, _) = map_roads::build(&inputs);
        let [deck] = roads.decks.as_slice() else { panic!("expected one bore") };
        for x in [-300., -60., 0., 60., 300.] {
            let (lat, lon) = west.unproject(P::new(edge + x, 0.));
            let z = deck.height(unit.project(lat, lon));
            assert!((z - (425. + 0.01 * x)).abs() < 0.01, "{x} has height {z}");
        }
    }
}

#[test]
fn a_motorway_viaduct_crosses_a_deep_valley_without_following_it() {
    let west = frame();
    let east = Frame::new(TileId { x: west.tile.x + 1, ..west.tile });
    let edge = west.side / 2.;
    let mut place = Place::new(|p| 290. + 20. * (p.x / 70.).cos());
    let stations = [-1350., -475., 625., 1480.];
    for pair in stations.windows(2) {
        place.way("highway=motorway bridge=yes lanes=2 layer=1", &[[edge + pair[0], 0.], [edge + pair[1], 0.]]);
    }
    for unit in [west, east] {
        let mut inputs = place.inputs_for(unit);
        inputs.deck_heights = stations.map(|x| ((Structure::Bridge, id(edge + x, 0.)), 540. - 0.02 * x)).into();
        let (roads, _) = map_roads::build(&inputs);
        let [deck] = roads.decks.as_slice() else { panic!("expected one span") };
        for x in [-300., -60., 0., 60., 300.] {
            let (lat, lon) = west.unproject(P::new(edge + x, 0.));
            let z = deck.height(unit.project(lat, lon));
            assert!((z - (540. - 0.02 * x)).abs() < 0.01, "{x} has height {z}");
        }
    }
}

/// Each unit sees something at the far end of a deck that the other can't.
#[test]
fn long_decks_agree_on_the_edge() {
    fn valley(p: P) -> f64 {
        420. + 12. * (p.x / 60.).sin() + 9. * (p.y / 45.).cos() + 0.02 * p.x
    }
    let a = frame();
    let b = Frame::new(TileId { x: a.tile.x + 1, ..a.tile });
    let edge = a.side / 2.;
    let mut place = Place::new(valley);
    for (row, (west, east)) in [(180., 330.), (700., 60.), (45., 900.), (90., 100.), (600., 600.)].into_iter().enumerate() {
        for (y, kind) in [(row as f64 * 130. - 600., "bridge=yes layer=1"), (row as f64 * 130. + 50., "tunnel=yes layer=-1")] {
            let (w, e) = (edge - west, edge + east);
            place.way("highway=primary lanes=2 name=On", &[[w - 90., y], [w, y]])
                .way(&format!("highway=primary lanes=2 name=On {kind}"), &[[w, y], [w + 30., y + 1.]])
                .way(&format!("highway=primary lanes=2 maxspeed=50 name=On {kind}"), &[[w + 30., y + 1.], [e - 20., y]])
                .way(&format!("highway=primary lanes=2 name=On {kind}"), &[[e - 20., y], [e, y]])
                .way("highway=primary lanes=2 name=On", &[[e, y], [e + 90., y + 8.]]);
            for x in [w + 14., w + 60., edge - 35., edge + 20., e - 25.] { place.way("highway=residential name=Cross", &[[x, y - 50.], [x + 3., y + 55.]]); }
        }
    }
    let build = |f: Frame| {
        let out = map_roads::build(&place.inputs_for(f));
        check(&out.0, &out.1);
        out
    };
    let ((ra, ga), (rb, gb)) = (build(a), build(b));
    let there = |p: P| { let (lat, lon) = a.unproject(p); b.project(lat, lon) };
    for i in (0..ga.heights.len()).filter(|&i| (ga.node(i).x - edge).abs() < 0.1 && ga.node(i).y.abs() <= edge) {
        let p = ga.node(i);
        assert!((ga.heights[i] - gb.at(there(p))).abs() < 0.005, "{p}: {} {}", ga.heights[i], gb.at(there(p)));
    }
    let heights = |r: &Roads, at: P| -> Vec<f64> { r.decks.iter().filter(|d| geom::project(&d.line, at).1 < 0.5).map(|d| d.height(at)).collect() };
    for row in 0..5 {
        for y in [f64::from(row) * 130. - 600., f64::from(row) * 130. + 50.] {
            // On the edge the deck is at most a metre off its row.
            let y = ra.decks.iter().filter_map(|d| {
                let w = d.line.windows(2).find(|w| w[0].x.min(w[1].x) <= edge && w[0].x.max(w[1].x) > edge)?;
                Some(w[0].lerp(w[1], (edge - w[0].x) / (w[1].x - w[0].x)).y)
            }).min_by(|p, q| (p - y).abs().total_cmp(&(q - y).abs())).unwrap();
            let p = P::new(edge, y);
            let (ha, hb) = (heights(&ra, p), heights(&rb, there(p)));
            assert_eq!((ha.len(), hb.len()), (1, 1));
            assert!((ha[0] - hb[0]).abs() < 0.005, "{p}: {} {}", ha[0], hb[0]);
        }
    }
}

#[test]
fn malformed_ways_do_no_harm() {
    let mut place = Place::new(flat);
    place.way("highway=residential", &[[0., 0.]])
        .way("highway=residential", &[])
        .way("highway=residential", &[[5., 5.], [5., 5.], [5., 5.]])
        .way("highway=residential name=Twice", &[[0., 0.], [50., 0.]])
        .way("highway=service name=Again", &[[50., 0.], [0., 0.]])
        .way("highway=residential name=Spike", &[[0., 50.], [40., 50.], [0., 50.1], [40., 50.2]])
        .way("highway=residential name=Loop", &[[80., 0.], [100., 0.], [100., 20.], [80., 20.], [80., 0.]])
        .way("highway=residential name=Close", &[[0., 90.], [0.1, 90.], [0.2, 90.], [60., 90.]])
        .way("highway=residential width=-4 lanes=900 maxspeed=x name=Odd", &[[0., 120.], [60., 120.]])
        .way("highway=residential name=NaN", &[[0., 150.], [f64::NAN, 3.], [60., 150.]])
        .way("highway=primary bridge=yes name=Alone", &[[200., 0.], [260., 0.]])
        .way("highway=residential name=Eight", &[[0., 200.], [30., 220.], [30., 200.], [0., 220.], [0., 200.]]);
    let (roads, _) = place.build();
    assert!(named(&roads, "Again").is_empty());
    assert_eq!(named(&roads, "Loop").len(), 2);
    assert_eq!(roads.decks.len(), 1);
    let mut nothing = Place::new(flat);
    nothing.node("highway=crossing", 0., 0.);
    assert!(nothing.build().0.sites.is_empty());
}

#[test]
fn crossings_are_sites_once() {
    let mut place = Place::new(flat);
    place.way("highway=primary lanes=2 maxspeed=50", &[[-80., 0.], [0., 0.], [3., 0.], [40., 0.]])
        .way("highway=primary lanes=2 maxspeed=30", &[[40., 0.], [80., 0.]])
        .way("highway=footway footway=crossing crossing:markings=zebra", &[[-40., -9.], [-40., 0.], [-40., 9.]])
        .node("highway=crossing crossing=uncontrolled crossing:island=yes", 0., 0.)
        .node("highway=crossing crossing=traffic_signals foot=no", 3., 0.)
        .node("highway=crossing crossing=unmarked", 40., 0.);
    place.features[0].geometry = Geometry::Line([[-80., 0.], [-40., 0.], [0., 0.], [3., 0.], [40., 0.]].iter().map(|&[x, y]| (id(x, y), P::new(x, y))).collect());
    let (roads, _) = place.build();
    let found: Vec<_> = roads.sites.iter().map(|s| (s.id.number(), s.zebra, s.island)).collect();
    assert_eq!(found, [(id(-40., 0.), true, false), (id(0., 0.), true, true), (id(40., 0.), false, false)]);
    // A refuge in two halves, open where people walk.
    assert_eq!(roads.island.0.len(), 2);
    assert!(roads.asphalt.contains(P::ZERO) && roads.island.contains(P::new(3., 0.)) && roads.island.contains(P::new(-3., 0.)));
}

#[test]
fn surveyed_kerbs_can_flare_outside_both_approaches() {
    let mut place = Place::new(flat);
    place.way("highway=secondary width=6", &[[-80., 0.], [0., 0.], [80., 0.]])
        .way("highway=secondary width=6", &[[0., 0.], [0., 80.]])
        .area("survey:surface=road", &[[-80., -3.], [80., -3.], [80., 3.], [15., 3.], [3., 15.], [3., 80.], [-3., 80.], [-3., 3.], [-80., 3.]])
        .area("survey:surface=walk", &[[7., 8.], [10., 8.], [10., 10.], [7., 10.]])
        .area("survey:surface=road", &[[20., 10.], [40., 10.], [40., 20.], [20., 20.]]);
    let (roads, _) = place.build();
    assert!(roads.asphalt.contains(P::new(8., 7.)));
    assert!(!roads.asphalt.contains(P::new(8., 9.)));
    assert!(!roads.asphalt.contains(P::new(25., 15.)));
}

#[test]
fn a_third_lane_needs_the_continuation_kerbs_and_both_dividers() {
    let build = |bus: bool, width: f64, outside: bool, reverse: bool| {
        let mut place = Place::new(flat);
        let tags = if bus { "cycleway:right=share_busway" } else { "" };
        let mut line = [[0., 0.], [80., 0.]];
        if reverse { line.reverse(); }
        let h = width / 2.;
        place.way(&format!("highway=secondary name=Main lanes=3 lanes:forward=2 {tags}"), &[[-80., 0.], [0., 0.]])
            .way("highway=secondary name=Main lanes=2", &line)
            .area("survey:surface=road", &[[-85., -h], [85., -h], [85., h], [-85., h]]);
        let mut inputs = place.inputs_for(place.frame);
        let pixels: Vec<_> = (0..160).flat_map(|y| {
            let c = match y {
                79..=80 => [240, 210, 80],
                82..=83 => [225; 3],
                47..=48 if outside => [225; 3],
                _ => [110; 3],
            };
            std::iter::repeat_n(c, 800)
        }).collect();
        inputs.photo = Some(Photo::new(800, &pixels, P::new(0., 80.), glam::DMat2::from_diagonal(P::splat(10.)), 0.1, 0));
        let (roads, _) = map_roads::build(&inputs);
        roads.roads.into_iter().find(|r| r.id.number() == 2).unwrap()
    };
    for reverse in [false, true] {
        let r = build(true, 12.5, true, reverse);
        assert_eq!((r.lanes, r.forward), (3, if reverse { 1 } else { 2 }));
        assert_eq!(r.width_evidence, Evidence::Surveyed);
        assert!((r.width - 12.5).abs() < 0.01);
        assert!(!r.left.bus && !r.right.bus);
        assert_eq!((r.left.inner_bus, r.right.inner_bus), (reverse, !reverse));
    }
    assert_eq!(build(false, 12.5, true, false).lanes, 2);
    assert_eq!(build(true, 7., true, false).lanes, 2);
    assert_eq!(build(true, 12.5, false, false).lanes, 2);
}

#[test]
fn only_a_shared_underground_junction_lowers_a_building_passage() {
    for (continuation, expected) in [
        ("highway=unclassified tunnel=yes layer=-1", Structure::Tunnel),
        ("highway=unclassified tunnel=yes layer=-2", Structure::Ground),
        ("highway=unclassified layer=-1", Structure::Ground),
        ("highway=service tunnel=yes layer=-1", Structure::Ground),
    ] {
        let mut place = Place::new(flat);
        place.way("highway=unclassified name=Passage tunnel=building_passage layer=-1", &[[-80., 0.], [0., 0.]])
            .way(continuation, &[[0., 0.], [80., 0.]]);
        let (roads, _) = place.build();
        assert_eq!(named(&roads, "Passage")[0].structure, expected, "{continuation}");
    }
}

#[test]
fn surveyed_kerbs_come_first() {
    let mut place = Place::new(flat);
    place.way("highway=residential name=S sidewalk=both", &[[-90., 0.], [90., 0.]])
        .area("survey:surface=road", &[[-50., -3.6], [50., -3.6], [50., 3.6], [-50., 3.6]])
        .area("survey:surface=walk", &[[-50., 3.6], [50., 3.6], [50., 5.], [-50., 5.]])
        .area("survey:surface=island", &[[10., -0.5], [14., -0.5], [14., 0.5], [10., 0.5]]);
    let (roads, _) = place.build();
    assert!(roads.asphalt.contains(P::new(0., 3.4)) && roads.sidewalk.contains(P::new(0., 4.8)) && roads.island.contains(P::new(12., 0.)));
    // The rest of the road is as wide.
    assert_eq!(roads.roads[0].width_evidence, Evidence::Surveyed);
    assert!(roads.asphalt.contains(P::new(70., 3.4)) && !roads.asphalt.contains(P::new(70., 3.7)));
    assert!(!roads.asphalt.contains(P::new(12., 0.)));
}

#[test]
fn walls_tell_how_wide_an_italian_street_may_be() {
    let mut place = Place::new(flat);
    for (y, gap, name) in [(0., 2.2, "Vicolo"), (60., 5., "Via"), (120., 0., "Campo")] {
        place.way(&format!("highway=residential oneway=yes name={name}"), &[[-60., y], [60., y]]);
        if gap == 0. { continue; }
        for side in [-1., 1.] { place.area("building=yes", &[[-60., y + side * gap], [60., y + side * gap], [60., y + side * (gap + 9.)], [-60., y + side * (gap + 9.)]]); }
    }
    let width = |country, name| {
        let (roads, ground) = map_roads::build(&Inputs { country, ..place.inputs_for(place.frame) });
        check(&roads, &ground);
        let road = named(&roads, name)[0];
        assert_eq!(road.width_evidence, Evidence::Inferred);
        (road.width * 100.).round() / 100.
    };
    assert_eq!(["Vicolo", "Via", "Campo"].map(|n| width(Country::IT, n)), [3.4, 5.5, 3.4]);
    assert_eq!(width(Country::CH, "Via"), 3.4);
}

#[test]
fn a_street_goes_on_across_a_surveyed_square() {
    let mut place = Place::new(flat);
    place.way("highway=residential width=5", &[[-60., 0.], [60., 0.]])
        .way("highway=service", &[[0., 0.], [0., -60.]])
        .area("survey:surface=walk", &[[-20., -20.], [20., -20.], [20., 20.], [-20., 20.]])
        .area("survey:surface=walk", &[[-20., -42.], [20., -42.], [20., -40.], [-20., -40.]]);
    let (roads, _) = place.build();
    assert!(roads.asphalt.contains(P::new(10., 2.)) && roads.sidewalk.contains(P::new(10., 4.)));
    // A driveway leaves a sidewalk whole.
    assert!(roads.asphalt.contains(P::new(0., -10.)) && roads.sidewalk.contains(P::new(0., -41.)));
}

#[test]
fn a_separate_asphalt_cycle_track_keeps_its_surveyed_kerbs() {
    let mut place = Place::new(flat);
    place.way("highway=secondary oneway=yes lanes=2 cycleway:left=separate", &[[-60., -9.], [60., -9.]])
        .way("highway=cycleway surface=asphalt oneway=no", &[[-50., 0.], [50., 0.]])
        .area("survey:surface=road", &[[-40., -1.75], [40., -1.75], [40., 1.75], [-40., 1.75]])
        .area("survey:surface=walk", &[[-50., 1.75], [50., 1.75], [50., 4.], [-50., 4.]])
        .area("survey:surface=island", &[[9., -2.], [11., -2.], [11., -0.5], [9., -0.5]]);
    let (roads, _) = place.build();
    assert_eq!(roads.roads.len(), 1);
    for y in [-1.65, 0., 1.65] { assert!(roads.asphalt.contains(P::new(0., y))); }
    assert!(roads.sidewalk.contains(P::new(0., 2.)));
    assert!(roads.island.contains(P::new(10., -1.)));
    assert!(!roads.asphalt.contains(P::new(0., -2.)));
}

#[test]
fn only_mapped_ground_cycle_tracks_supply_asphalt() {
    let mut place = Place::new(flat);
    for (y, extra) in [(0., ""), (5., "cycleway=crossing"), (10., "bridge=yes"), (15., "tunnel=yes"), (20., "indoor=yes")] {
        place.way(&format!("highway=cycleway width=3 surface=asphalt {extra}"), &[[-7., y], [7., y]]);
    }
    place.way("highway=footway surface=asphalt", &[[-7., 25.], [7., 25.]])
        .way("highway=cycleway surface=paving_stones", &[[-7., 30.], [7., 30.]])
        .area("survey:surface=walk", &[[-2., 1.], [2., 1.], [2., 2.], [-2., 2.]]);
    let (roads, _) = place.build();
    assert!(roads.asphalt.contains(P::new(-5., 1.4)));
    assert!(roads.sidewalk.contains(P::new(0., 1.4)));
    for y in [5., 10., 15., 20., 25., 30.] { assert!(!roads.asphalt.contains(P::new(0., y))); }
}

#[test]
fn sidewalks_stop_at_buildings() {
    let mut place = Place::new(flat);
    place.way("highway=residential sidewalk=both width=6", &[[-60., 0.], [60., 0.]])
        .area("building=house", &[[-10., 3.8], [10., 3.8], [10., 14.], [-10., 14.]]);
    let (roads, _) = place.build();
    assert!(!roads.sidewalk.contains(P::new(0., 4.2)) && roads.sidewalk.contains(P::new(0., 3.5)) && roads.sidewalk.contains(P::new(0., -4.)));
}

/// A trench 5 m deep and as wide as its road ends at a tunnel at x = 0.
fn trench(p: P) -> f64 {
    400. - if p.y.abs() < 3. { (5. * (1. + p.x / 60.)).clamp(0., 5.) * if p.x > 3. { 0. } else { 1. } } else { 0. }
}

fn ramp(shift: f64, terrain: fn(P) -> f64) -> Place {
    let mut place = Place::new(terrain);
    place.way("highway=tertiary oneway=yes width=4 sidewalk=no name=Down", &[[shift - 150., 0.], [shift - 70., 0.], [shift, 0.]])
        .way("highway=tertiary oneway=yes width=4 sidewalk=no name=Down tunnel=yes layer=-1", &[[shift, 0.], [shift + 60., 0.]])
        .way("highway=tertiary oneway=yes width=4 sidewalk=no name=Down", &[[shift + 60., 0.], [shift + 150., 0.]])
        .way("highway=residential oneway=yes width=4 sidewalk=no name=Beside", &[[shift - 150., 6.5], [shift + 60., 6.5]]);
    place
}

#[test]
fn a_ramp_leaves_the_street_beside_it_alone() {
    let (roads, ground) = ramp(0., trench).build();
    for x in (-120..40).step_by(4).map(f64::from) {
        for y in [4.5, 6.5, 8.5] { assert!((ground.floor(P::new(x, y)) - 400.).abs() < 0.15, "{x} {y}: {}", ground.floor(P::new(x, y))); }
        if (-48. ..-3.).contains(&x) {
            // Level across, on the terrain, and full height beside its walls.
            for y in [-1.5, 0., 1.5] { assert!((ground.floor(P::new(x, y)) - trench(P::new(x, 0.))).abs() < 0.9, "{x} {y}: {}", ground.floor(P::new(x, y))); }
            for y in [-2.7, 2.7] { assert!((ground.at(P::new(x, y)) - 400.).abs() < 0.4, "{x} {y}: {}", ground.at(P::new(x, y))); }
        }
    }
    let deck = &roads.decks[0];
    assert!((deck.height(P::ZERO) - ground.floor(P::new(-0.1, 0.))).abs() < 0.05 && deck.height(P::ZERO) < 396.);
    // One surface where the cut ends.
    for cut in &ground.cuts {
        for p in cut.shape.0.iter().flat_map(|s| &s.rings[0]).filter(|p| p.x < -78.) { assert!((cut.at(&ground, *p) - ground.at(*p)).abs() < 1e-9, "{p}"); }
    }
}

#[test]
fn a_ramp_cut_ends_before_its_wall_reaches_a_motorway_lane() {
    // A diagonal motorway, a merging lane and a higher parallel street.
    // The two pavements meet well before the centreline junction.
    let along = P::from_angle(0.5);
    let point = |x: f64, y: f64| (along * x + along.perp() * y).to_array();
    let mut place = Place::new(|p| if P::from_angle(0.5).perp().dot(p) > 12. { 406. } else { 400. });
    place.way("highway=motorway lanes=3", &[point(-180., 0.), point(0., 0.)])
        .way("highway=motorway lanes=4", &[point(0., 0.), point(170., 0.)])
        .way("highway=tertiary width=6 sidewalk=no", &[point(-200., 16.), point(170., 16.)])
        .way("highway=motorway_link oneway=yes lanes=1", &[point(-160., 6.2), point(-20., 6.2), point(-9., 6.2), point(0., 0.)]);
    let (_, ground) = place.build();
    for cut in &ground.cuts {
        for &p in cut.shape.0.iter().flat_map(|s| &s.rings[0]) {
            if (-80. ..0.).contains(&p.dot(along)) && p.dot(along.perp()).abs() < 4.7 {
                let step = (cut.at(&ground, p) - ground.at(p)).abs();
                assert!(step < 0.05, "{p} has a {step:.2} m step across a lane");
            }
        }
    }
    assert!(ground.floor(P::from(point(-25., 16.))) > 405.);
}

#[test]
fn a_ramp_across_an_edge_is_the_same_in_both_units() {
    fn there(p: P) -> f64 { trench(P::new(p.x - frame().side / 2. - 20., p.y)) }
    let a = frame();
    let b = Frame::new(TileId { x: a.tile.x + 1, ..a.tile });
    let edge = a.side / 2.;
    let place = ramp(edge + 20., there);
    let [(_, ga), (_, gb)] = [a, b].map(|f| map_roads::build(&place.inputs_for(f)));
    let across = |p: P| { let (lat, lon) = a.unproject(p); b.project(lat, lon) };
    let mut deep = 0;
    for i in 0..200 {
        let p = P::new(edge, -10. + f64::from(i) * 0.1);
        let (ha, hb) = (ga.floor(p), gb.floor(across(p)));
        let rim = ga.cuts.iter().flat_map(|c| &c.shape.0).flat_map(|s| &s.rings).any(|r| (0..r.len()).any(|k| geom::project(&[r[k], r[(k + 1) % r.len()]], p).1 < 0.1));
        assert!(rim || (ha - hb).abs() < 0.005 && (ga.at(p) - gb.at(across(p))).abs() < 0.005, "{p}: {ha} {hb}");
        deep += i32::from(ha < 398.);
    }
    assert!(deep > 30, "{deep}");
}

#[test]
fn a_wall_beside_a_road_is_not_a_slope() {
    fn terrace(p: P) -> f64 { if p.y > 6. { 406. } else { 400. } }
    let mut place = Place::new(terrace);
    place.way("highway=primary width=8 sidewalk=no name=Below", &[[-120., 0.], [120., 0.]])
        .way("highway=service width=4 name=Above", &[[-120., 14.], [120., 14.]]);
    let (_, ground) = place.build();
    for x in (-90..90).step_by(5).map(f64::from) {
        assert!((ground.floor(P::new(x, 3.5)) - 400.).abs() < 0.1 && (ground.floor(P::new(x, 14.)) - 406.).abs() < 0.1);
        // Nodes under the road serve both of its sides.
        assert!((ground.at(P::new(x, 4.6)) - 406.).abs() < 1.1, "{x}: {}", ground.at(P::new(x, 4.6)));
    }
}

#[test]
fn a_garage_goes_in_level() {
    let mut place = Place::new(|p| 400. + p.x.max(0.) * 0.4);
    place.way("highway=residential name=Street", &[[-20., -90.], [-20., 90.]])
        .way("highway=service", &[[-20., 0.], [0., 0.]])
        .way("highway=service tunnel=yes layer=-1", &[[0., 0.], [20., 0.]]);
    let (roads, _) = place.build();
    let deck = &roads.decks[0];
    let grade = deck.line.windows(2).zip(deck.heights.windows(2)).map(|(w, h)| (h[1] - h[0]).abs() / w[0].distance(w[1])).fold(0., f64::max);
    assert!(grade < 0.15, "{grade}: {:?}", deck.heights);
}

#[test]
fn decks_of_one_bridge_join() {
    let mut place = Place::new(flat);
    for (y, name) in [(0., "A"), (11., "B")] {
        for (from, to, kind) in [(-200., -40., ""), (-40., 40., "bridge=yes layer=1"), (40., 200., "")] {
            place.way(&format!("highway=primary width=7 sidewalk=no name={name} {kind}"), &[[from, y], [to, y]]);
        }
    }
    let apart = place.build().0;
    assert!(!apart.decks.iter().any(|d| d.outline.contains(P::new(0., 5.5))));
    place.area("man_made=bridge layer=1", &[[-41., -5.], [41., -5.], [41., 16.], [-41., 16.]]);
    let (roads, _) = place.build();
    let [a, b] = &roads.decks[..] else { panic!("{} decks", roads.decks.len()) };
    assert!(a.outline.and(&b.outline).area() < 0.1);
    let whole = a.outline.or(&b.outline);
    assert!((whole.area() - 80. * 21.).abs() < 5. && whole.0.len() == 1, "{}", whole.area());
    // Nothing of it lies on the banks.
    assert!(whole.bounds()[0].x > -40.1 && whole.bounds()[1].x < 40.1);
}

#[test]
fn a_cut_takes_in_all_of_its_asphalt() {
    let mut place = ramp(0., trench);
    place.area("survey:surface=road", &[[-60., -4.], [-1., -4.], [-1., 2.], [-60., 2.]]);
    let (roads, ground) = place.build();
    for x in [-40., -25., -10.] {
        let p = P::new(x, -3.6);
        assert!(roads.asphalt.contains(p) && ground.cuts.iter().any(|c| c.contains(p)), "{p}");
        assert!(!ground.cuts.iter().any(|c| c.contains(P::new(x, 5.))));
    }
}

#[test]
fn a_ramp_and_the_quay_it_leaves_have_surfaces_of_their_own() {
    // As `trench`, and past the road beside it the ground drops to a river.
    fn quay(p: P) -> f64 { if p.y > 11. { 396. } else { trench(p) } }
    let mut place = Place::new(quay);
    place.way("highway=tertiary oneway=yes width=4 sidewalk=no name=Quay", &[[-200., 6.5], [-110., 6.5], [60., 6.5]])
        .way("highway=tertiary oneway=yes width=4 sidewalk=no name=Down", &[[-110., 6.5], [-75., 0.], [0., 0.]])
        .way("highway=tertiary oneway=yes width=4 sidewalk=no name=Down tunnel=yes layer=-1", &[[0., 0.], [60., 0.]]);
    let (_, ground) = place.build();
    for x in (-100..40).step_by(4).map(f64::from) {
        for y in [5., 6.5, 8.] { assert!((ground.floor(P::new(x, y)) - 400.).abs() < 0.2, "{x} {y}: {}", ground.floor(P::new(x, y))); }
        if (-40. ..-4.).contains(&x) { for y in [-1.5, 1.5] { assert!(ground.floor(P::new(x, y)) < trench(P::new(x, 0.)) + 0.9, "{x} {y}: {}", ground.floor(P::new(x, y))); } }
    }
}

/// Slopes of 60 % and more, terraces, and a gorge along the edge between two
/// rows of tiles, where a metre isn't quite the same on both sides.
#[test]
fn steep_ground_is_the_same_north_and_south_of_an_edge() {
    fn alp(p: P) -> f64 {
        let terrace = ((p.x + p.y * 0.4) / 23.).floor() * 5.;
        900. + p.x * 0.6 + terrace + 30. * (p.y / 60.).sin() + if (p.x / 170.).sin() > 0.9 { -9. } else { 0. }
    }
    let a = frame();
    let b = Frame::new(TileId { y: a.tile.y + 1, ..a.tile });
    let edge = -a.side / 2.;
    let mut place = Place::new(alp);
    let mut dice = 1u64;
    let mut roll = |lo: f64, hi: f64| {
        dice = dice.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        lo + (hi - lo) * (dice >> 40) as f64 / f64::from(1 << 24)
    };
    for i in 0..26 {
        let x = -780. + 60. * f64::from(i);
        let class = ["tertiary", "residential", "service", "primary"][i as usize % 4];
        // Some known as a whole, some just about, some not.
        let (up, down) = (roll(30., 240.), if i % 5 == 0 { 100. } else { roll(30., 240.) });
        let up = if i % 5 == 0 { 100. + roll(-0.03, 0.03) } else { up };
        let line = [[x + roll(-9., 9.), edge + up], [x + roll(-15., 15.), edge + roll(5., 25.)], [x + roll(-15., 15.), edge - roll(5., 25.)], [x + roll(-9., 9.), edge - down]];
        place.way(&format!("highway={class} name=R{i}"), &line);
        if i % 3 == 0 { place.way("highway=service", &[line[1], [x + 28., edge + roll(-12., 12.)]]); }
        if i % 4 == 1 { place.way("highway=tertiary bridge=yes layer=1", &[line[2], [x + 26., edge - 4.], [x + 31., edge + 30.]]); }
        place.area("survey:surface=road", &[[x - 3.4, edge - 60.], [x + 3.4, edge - 60.], [x + 3.4, edge + 60.], [x - 3.4, edge + 60.]]);
    }
    let [(ra, ga), (rb, gb)] = [a, b].map(|f| map_roads::build(&place.inputs_for(f)));
    check(&ra, &ga);
    assert!(ga.cuts.len() > 5);
    let there = |p: P| { let (lat, lon) = a.unproject(p); b.project(lat, lon) };
    let rim = |g: &Ground, p: P| g.cuts.iter().any(|c| c.rows.edges([p - 0.06, p + 0.06]).any(|e| geom::project(&e, p).1 < 0.05));
    let mut cut = 0;
    for i in 0..=16_000 {
        let p = P::new(-800. + f64::from(i) * 0.1, edge);
        let q = there(p);
        assert!((ga.at(p) - gb.at(q)).abs() < 0.001, "{p}: ground {} {}", ga.at(p), gb.at(q));
        if rim(&ga, p) || rim(&gb, q) { continue; }
        assert!((ga.floor(p) - gb.floor(q)).abs() < 0.001, "{p}: floor {} {}", ga.floor(p), gb.floor(q));
        cut += i32::from(ga.cuts.iter().any(|c| c.contains(p)));
    }
    assert!(cut > 500, "{cut}");
    for r in &ra.roads {
        let Some(s) = rb.roads.iter().find(|s| s.id == r.id && s.from == r.from && s.to == r.to) else { continue };
        if !r.line.iter().any(|p| (p.y - edge).abs() < 30.) { continue; }
        let widths = [r.width / a.metre(r.line[0]), s.width / b.metre(s.line[0])];
        for w in r.line.windows(2) {
            // Decks need only agree on the edge itself.
            let on = w[0].lerp(w[1], ((edge - w[0].y) / (w[1].y - w[0].y)).clamp(0., 1.));
            for p in if r.structure == Structure::Ground { vec![w[0], w[1], on] } else { vec![on] } {
                if (p.y - edge).abs() > if r.structure == Structure::Ground { 30. } else { 1e-6 } { continue; }
                assert!((height(r, p) - height(s, there(p))).abs() < 0.003, "{} {:?} {p}: {} {}", r.name, r.structure, height(r, p), height(s, there(p)));
            }
        }
        assert!((widths[0] - widths[1]).abs() < 1e-3 && r.width_evidence == s.width_evidence, "{}: {widths:?}", r.name);
    }
}

#[test]
fn a_displaced_motorway_axis_fits_the_survey_without_moving_junctions() {
    for left in [3.4, 6.] {
        let mut place = Place::new(flat);
        place.way("highway=motorway lanes=3 oneway=yes placement=right_of:1", &[[-60., 0.], [0., 0.], [60., 0.]])
            .area("survey:surface=road", &[[-70., -8.5], [70., -8.5], [70., left], [-70., left]]);
        let (roads, _) = place.build();
        let road = &roads.roads[0];
        assert!(road.line[0].distance(P::new(-60., 0.)) < 1e-6);
        assert!(road.line.last().unwrap().distance(P::new(60., 0.)) < 1e-6);
        let middle = road.line.iter().find(|p| p.x.abs() < 0.01).unwrap();
        if left > 5. { assert!(middle.y.abs() < 1e-6); } else { assert!(middle.y < -1.); }
        for lane in [-1., 0., 1.] {
            assert!(roads.asphalt.contains(*middle + P::new(0., lane * road.width / 3.)));
        }
        assert!(!roads.asphalt.contains(P::new(0., left + 0.5)));
    }
}

#[test]
fn a_crossing_confirms_the_extra_lane_on_a_short_bridge() {
    let mut place = Place::new(flat);
    place.way("highway=secondary lanes=2 bridge=yes", &[[-16., 0.], [-0.6, 0.], [0., 0.]])
        .way("highway=secondary lanes=3 lanes:backward=2", &[[50., 0.], [0., 0.]]);
    assert_eq!(place.build().0.roads[0].lanes, 2);
    place.way("highway=secondary lanes=2", &[[-60., 0.], [-16., 0.]]);
    place.way("highway=footway footway=crossing bridge=yes", &[[-1., 6.], [-0.6, 0.], [0., -5.8]]);
    let (roads, _) = place.build();
    let bridge = &roads.roads[0];
    assert_eq!((bridge.lanes, bridge.forward), (3, 2));
    assert!((bridge.width - 11.8).abs() < 0.01);
    assert!(roads.decks[0].asphalt.contains(P::new(-8., 5.5)));
    for y in [-5.5, 5.5] {
        assert!(roads.asphalt.contains(P::new(-17., y)));
        assert!(roads.asphalt.contains(P::new(1., y)));
        assert!(!roads.asphalt.contains(P::new(-42., y)));
    }
    assert!(roads.asphalt.and(&roads.decks[0].asphalt).area() < 0.01);
}

#[test]
fn a_narrow_bridge_does_not_put_ground_under_the_span() {
    let mut place = Place::new(flat);
    place.way("highway=primary width=7 bridge=yes", &[[0., 0.], [40., 0.]])
        .way("highway=primary width=10", &[[0., 0.], [-40., 0.]]);
    let (roads, _) = place.build();
    assert!(!roads.asphalt.contains(P::new(1., 0.)));
    assert!(!roads.decks[0].asphalt.contains(P::new(1., 4.)));
}

#[test]
fn a_bridges_bus_lane_keeps_its_side_through_short_surveyed_links() {
    let build = |half: f64, reverse: bool, bus: bool| {
        let mut place = Place::new(flat);
        let west = "bus:backward=designated motor_vehicle:backward=no";
        let east = "bus:forward=designated motor_vehicle:forward=no";
        let mut approach = [[-24., 0.], [-16., 0.]];
        if reverse { approach.reverse(); }
        let tags = if !bus { "" } else if reverse { east } else { west };
        place.way(&format!("highway=secondary lanes=2 bridge=yes {west}"), &[[-16., 0.], [-1., 0.], [0., 0.]])
            .way(&format!("highway=secondary lanes=3 lanes:forward=2 {west}"), &[[0., 0.], [20., 0.]])
            .way("highway=footway footway=crossing bridge=yes", &[[-1., 5.5], [-1., 0.], [-1., -5.5]])
            .way(&format!("highway=secondary lanes=2 {tags}"), &approach)
            .way(&format!("highway=secondary lanes=2 {west}"), &[[-28., 0.], [-24., 0.]])
            .way(&format!("highway=secondary lanes=2 {west}"), &[[-32., 0.], [-28., 0.]])
            .way("highway=residential", &[[-28., 0.], [-28., 20.]])
            .area("survey:surface=road", &[[-35., -half], [-16., -half], [-16., half], [-35., half]]);
        place.build().0.roads
    };
    for reverse in [false, true] {
        let roads = build(5.2, reverse, true);
        assert_eq!((roads[0].lanes, roads[0].forward), (3, 2));
        assert_eq!((roads[2].lanes, roads[2].forward), (3, if reverse { 1 } else { 2 }));
        assert_eq!((roads[3].lanes, roads[3].forward), (3, 2));
        assert!((roads[2].width - 10.4).abs() < 0.01);
        assert_eq!(roads[4].lanes, 2, "stop at a junction");
    }
    assert_eq!(build(3.5, false, true)[2].lanes, 2);
    assert_eq!(build(5.2, false, false)[2].lanes, 2);
}

#[test]
fn a_multi_lane_split_tapers_and_fills_its_gores() {
    let mut place = Place::new(flat);
    // 5-lane trunk splitting into 3 one-way branches (2 + 2 + 1 lanes), like an arterial approach.
    place.way("highway=primary lanes=5 lanes:forward=2 lanes:backward=3 width=16 sidewalk=both name=Quai", &[[0., 0.], [0., -80.]])
        .way("highway=primary oneway=yes lanes=2 sidewalk:left=no sidewalk:right=separate name=Quai", &[[-12., 45.], [0., 0.]])
        .way("highway=secondary_link oneway=yes lanes=2 sidewalk:left=no sidewalk:right=separate name=Quai", &[[0., 0.], [2., 45.]])
        .way("highway=primary oneway=yes lanes=1 sidewalk:left=no sidewalk:right=separate name=Quai", &[[0., 0.], [18., 45.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    // Smooth outer transitions on both sides of the split (no cliff pinch).
    assert!(roads.asphalt.contains(P::new(-6.5, 4.)) && roads.asphalt.contains(P::new(7.2, 4.)));
    // Acute gores between the diverging branches stay asphalt up to the splitter noses.
    assert!(roads.asphalt.contains(P::new(-1.5, 10.)) && roads.asphalt.contains(P::new(2.5, 10.)));
    // Farther out, where the carriageways have separated, space between them is open.
    assert!(!roads.asphalt.contains(P::new(10., 40.)));
}

#[test]
fn motorway_shoulders_do_not_widen_lanes_or_pave_a_toll_fan() {
    let mut place = Place::new(flat);
    place.way("highway=motorway lanes=2 ref=A2", &[[-100., 0.], [100., 0.]])
        .way("highway=motorway lanes=2 shoulder=no", &[[-100., 25.], [100., 25.]])
        .way("highway=motorway lanes=2 oneway=-1 shoulder:left:width=3", &[[-100., 50.], [100., 50.]])
        .way("highway=motorway lanes=2 maxspeed=30", &[[-100., 75.], [100., 75.]])
        .way("highway=motorway_link lanes=1", &[[-100., 100.], [100., 100.]]);
    let (roads, _) = place.build();
    let paved = |y| roads.asphalt.contains(P::new(0., y));
    assert!(paved(-6.) && !paved(5.));
    assert!(paved(56.5) && !paved(45.));
    assert!(!paved(20.) && !paved(70.) && !paved(97.));
    assert!((named(&roads, "A2")[0].width - 7.5).abs() < 0.01);
}

#[test]
fn motorway_bridge_shoulders_follow_the_traffic_side_across_pieces() {
    let mut place = Place::new(flat);
    place.way("highway=motorway lanes=2 shoulder:right=yes", &[[-120., 0.], [-65., 0.]])
        .way("highway=motorway lanes=2 bridge=yes shoulder:right=yes", &[[-65., 0.], [0., 0.]])
        .way("highway=motorway lanes=2 bridge=yes oneway=-1 shoulder:left=yes", &[[65., 0.], [0., 0.]])
        .way("highway=motorway lanes=2 shoulder:right=yes", &[[65., 0.], [120., 0.]])
        .way("highway=motorway lanes=2 bridge=yes shoulder=no", &[[-65., 25.], [65., 25.]])
        .way("highway=motorway lanes=2 bridge=yes shoulder:left:width=1.6 shoulder:right=no", &[[-65., 50.], [65., 50.]]);
    let (roads, _) = place.build();
    let paved = |x, y| roads.decks.iter().any(|deck| deck.asphalt.contains(P::new(x, y)));
    for x in [-64.9, -30., -0.1, 0.1, 30., 64.9] {
        assert!(paved(x, -6.) && !paved(x, 5.), "shoulder at {x}");
    }
    assert!(roads.asphalt.contains(P::new(-65.1, -6.)) && roads.asphalt.contains(P::new(65.1, -6.)));
    assert!(!paved(0., 20.) && !paved(0., 30.));
    assert!(paved(0., 55.2) && !paved(0., 55.6) && !paved(0., 45.));
    assert!(roads.roads.iter().all(|r| (r.width - 7.5).abs() < 0.01 && r.lanes == 2));
}

#[test]
fn a_reversed_duplicate_cannot_hide_a_motorway_bridge() {
    let mut place = Place::new(flat);
    place.way("highway=service", &[[80., 0.], [0., 0.], [-80., 0.]])
        .way("highway=motorway ref=A1 lanes=2 bridge=yes", &[[-80., 0.], [0., 0.], [80., 0.]]);
    let (roads, _) = place.build();
    assert_eq!(roads.roads.len(), 1);
    assert_eq!(roads.roads[0].class, "motorway");
    assert_eq!(roads.decks.len(), 1);
}

#[test]
fn bridge_edges_follow_both_surveyed_banks_independently() {
    let mut place = Place::new(flat);
    let route = "highway=motorway lanes=2 oneway=yes";
    place.way(route, &[[-70., 0.], [-40., 0.]])
        .way(&format!("{route} bridge=yes layer=1"), &[[-40., 0.], [0., 0.], [40., 0.]])
        .way(route, &[[40., 0.], [70., 0.]])
        .area("survey:surface=road", &[[-70., -7.], [-35., -7.], [-35., 4.], [-70., 4.]]);
    // A single flared approach does not establish the width of a span.
    let first = place.build().0;
    assert!(!first.decks[0].asphalt.contains(P::new(0., -5.)));
    place.area("survey:surface=road", &[[35., -6.], [70., -6.], [70., 4.5], [35., 4.5]]);
    let (roads, _) = place.build();
    let deck = &roads.decks[0];
    for x in [-39., 0., 39.] {
        let t = (x + 40.) / 80.;
        for (border, sign) in [(-7. + t, -1.), (4. + t / 2., 1.)] {
            assert!(deck.asphalt.contains(P::new(x, border - 0.1 * sign)));
            assert!(!deck.asphalt.contains(P::new(x, border + 0.1 * sign)));
            assert!(deck.outline.contains(P::new(x, border + 0.1 * sign)));
        }
    }
}

#[test]
fn the_footway_stays_outside_the_bridge_carriageway() {
    let mut place = Place::new(flat);
    let route = "highway=primary lanes=2 cycleway=lane";
    place.way(route, &[[-70., 0.], [-40., 0.]])
        .way(&format!("{route} bridge=yes"), &[[40., 0.], [-40., 0.]])
        .way(route, &[[40., 0.], [70., 0.]]);
    for [a, b] in [[-70., -35.], [35., 70.]] {
        place.area("survey:surface=road", &[[a, -3.6], [b, -3.6], [b, 3.9], [a, 3.9]])
            .area("survey:surface=walk", &[[a, -6.1], [b, -6.1], [b, -3.6], [a, -3.6]]);
    }
    let (roads, _) = place.build();
    let deck = &roads.decks[0];
    assert!(deck.asphalt.contains(P::new(0., -3.5)));
    assert!(!deck.asphalt.contains(P::new(0., -3.7)));
    assert!(deck.outline.contains(P::new(0., -6.)));
    assert!(!deck.outline.contains(P::new(0., 5.)));
}

#[test]
fn unequal_parallel_bridges_close_the_median_once() {
    let mut place = Place::new(flat);
    for (y, width) in [(0., 6.), (10., 10.)] {
        for (a, b, kind) in [(-90., -30., ""), (-30., 30., "bridge=yes"), (30., 90., "")] {
            place.way(&format!("highway=primary width={width} sidewalk=no {kind}"), &[[a, y], [b, y]]);
        }
    }
    let (roads, _) = place.build();
    let [a, b] = &roads.decks[..] else { panic!() };
    let median = P::new(0., 4.);
    assert!(a.outline.contains(median) || b.outline.contains(median));
    assert!(!a.asphalt.contains(median) && !b.asphalt.contains(median));
    assert!(a.outline.and(&b.outline).area() < 0.1);
}

#[test]
fn photo_spacing_recovers_missing_lane_information_only_on_unambiguous_toll_banks() {
    let mut pixels = vec![[124, 122, 119]; 1400 * 360];
    for (i, pixel) in pixels.iter_mut().enumerate() {
        let x = (i % 1400) as f64 * 0.1 - 70.;
        let y = 18. - (i / 1400) as f64 * 0.1;
        if (18. ..=56.).contains(&x.abs()) && [-6., -2., 2., 6.].iter().any(|l| (y - l).abs() <= 0.11) {
            *pixel = [232, 234, 228];
        }
    }
    let test = |tags: &str, next: &str, barrier: &str| {
        let mut place = Place::new(flat);
        let way = |tags| format!("highway=motorway_link oneway=yes maxspeed=40 {tags}");
        place.way(&way(tags), &[[-65., 0.], [-6., 0.]])
            .way(&way(tags), &[[-6., 0.], [6., 0.]])
            .way(&way(next), &[[6., 0.], [65., 0.]])
            .node(&format!("barrier={barrier}"), 0., 0.);
        let mut input = place.inputs_for(frame());
        let matrix = glam::DMat2::from_diagonal(P::new(10., -10.));
        input.photo = Some(Photo::new(1400, &pixels, P::new(700., 180.), matrix, 0.1, 0));
        let (roads, ground) = map_roads::build(&input);
        check(&roads, &ground);
        roads
    };
    let counted = test("width=20", "width=20", "toll_booth");
    assert_eq!(counted.roads.len(), 3);
    assert!(counted.roads.iter().all(|r| (r.lanes, r.forward) == (5, 5) && r.divider == Divider::Dashed));
    assert_eq!(counted.notes.iter().filter(|n| n.stage == "toll-photo").count(), 1);
    let measured = test("lanes=5", "lanes=5", "toll_booth");
    assert!(measured.roads.iter().all(|r| r.width_evidence == Evidence::Detected && (r.width - 20.).abs() < 0.15));
    for (tags, next, marker, expected) in [
        ("width=20", "width=20 lanes=1", "toll_booth", 1),
        ("width=20", "width=20", "toll_gantry", 1),
        ("width=20 lane_markings=no", "width=20", "toll_booth", 1),
        ("width=20 lanes=4", "width=20 lanes=4", "toll_booth", 4),
    ] {
        let control = test(tags, next, marker);
        assert!(control.roads.iter().all(|r| r.lanes == expected && r.width_evidence == Evidence::Mapped));
        assert!(!control.notes.iter().any(|n| n.stage == "toll-photo"));
    }
}

#[test]
fn a_toll_approach_spreads_across_split_ways_and_stops_at_a_guardrail() {
    let mut place = Place::new(flat);
    place.node("barrier=toll_booth", 0., 0.);
    for sign in [-1., 1.] {
        let p = |x| [x * sign, 0.];
        let run = |a, b| if sign > 0. { [p(a), p(b)] } else { [p(b), p(a)] };
        place.way("highway=motorway lanes=12 width=60 maxspeed=30 toll=yes", &run(0., 30.))
            .way("highway=motorway lanes=8 maxspeed=90 toll=yes", &run(30., 45.))
            .way("highway=motorway lanes=8 maxspeed=90 toll=yes", &run(45., 95.))
            .way("highway=motorway lanes=4 maxspeed=90 toll=yes", &run(95., 160.));
    }
    let (roads, _) = place.build();
    for side in [-1., 1.] {
        for sign in [-1., 1.] {
            // At 30 m along a 65 m taper, the 30 m half-width
            // has fallen to 23 m. The split at 15 m is immaterial.
            assert!(roads.asphalt.contains(P::new(sign * 60., side * 22.)));
            assert!(!roads.asphalt.contains(P::new(sign * 60., side * 24.)));
            assert!(roads.asphalt.contains(P::new(sign * 125., side * 11.)));
        }
    }
    place.way("barrier=guard_rail", &[[55., 17.], [55., 26.]]);
    let (bounded, _) = place.build();
    assert!(!bounded.asphalt.contains(P::new(60., 22.)));
    assert!(bounded.asphalt.contains(P::new(-60., 22.)));
    place.features.retain(|f| !f.is("barrier", "toll_booth"));
    let (ordinary, _) = place.build();
    assert!(!ordinary.asphalt.contains(P::new(-60., 22.)));
}

#[test]
fn the_rising_side_of_a_short_underpass_leaves_every_motorway_lane_covered() {
    // The underpass comes up at a junction just beyond the outside lane.
    // A profile starting at the centre crossing would cut into its asphalt.
    let mut place = Place::new(flat);
    place.way("highway=unclassified", &[[-110., 0.], [-15., 0.]])
        .way("highway=unclassified width=5.6 tunnel=yes layer=-1", &[[-15., 0.], [12., 0.]])
        .way("highway=unclassified", &[[12., 0.], [18., 0.]])
        .way("highway=unclassified", &[[18., 68.], [18., 0.], [18., -68.]]);
    for x in [-5.5, 5.5] {
        place.way("highway=motorway lanes=2 width=7.5", &[[x - 25., -100.], [x + 25., 100.]]);
    }
    let (roads, ground) = place.build();
    let tunnel = &roads.decks[0];
    for x in [-5.5, 5.5] {
        for offset in [-3.75, -1.875, 0., 1.875, 3.75] {
            for y in [-3., 0., 3.] {
                let p = P::new(x + offset + y * 0.25, y);
                let depth = ground.floor(p) - tunnel.height(p);
                assert!(depth >= tunnel.bore.low + Bore::COVER, "at {p:?} only {depth:.2} m");
            }
        }
    }
}

#[test]
fn a_skew_motorway_bridge_clears_the_cut_at_both_outer_corners() {
    for (skew, half, walk, lanes) in [
        (-0.52, 6.2, "both", 2), (0.52, 6.2, "both", 2), (0.26, 5.3, "no", 2), (0., 14., "both", 2),
        (-0.62, 7., "both", 3), (0.62, 7., "both", 3),
    ] {
        let mut place = Place::new(flat);
        place.way(&format!("highway=motorway lanes={lanes} name=West"), &[[-140., 0.], [-half, 0.]])
            .way("highway=motorway lanes=2 name=Bridge bridge=yes layer=1", &[[-half, 0.], [half, 0.]])
            .way(&format!("highway=motorway lanes={lanes} name=East"), &[[half, 0.], [140., 0.]])
            .way(&format!("highway=tertiary width=6 sidewalk={walk}"), &[[-100. * skew, -100.], [100. * skew, 100.]]);
        let (roads, ground) = place.build();
        let bridge = named(&roads, "Bridge")[0];
        let [west, east] = [named(&roads, "West")[0], named(&roads, "East")[0]];
        if half == 14. { assert!((geom::length(&bridge.line) - 28.).abs() < 0.02); }
        for (start, end) in [(west, bridge), (bridge, east)] {
            assert_eq!(start.to, end.from);
            assert!(start.line.last().unwrap().distance(end.line[0]) < 1e-6);
            assert!((start.heights.last().unwrap() - end.heights[0]).abs() < 0.02);
            for off in [-0.5, -0.25, 0., 0.25, 0.5] {
                let p = end.line[0] + P::new(0., off * start.width.max(end.width));
                assert!((ground.floor(p) - 400.).abs() < 0.4, "at {p:?} the lane drops to {}", ground.floor(p));
            }
        }
        assert!(roads.decks[0].height(P::ZERO) - ground.floor(P::ZERO) >= 4.7);
    }
}

#[test]
fn the_bore_does_not_pull_a_motorway_up_to_the_hillside_at_its_mouth() {
    // The portal crosses triangles with a vertex above the entrance.
    for offset in [0., 2., 4., 6.] {
        let mut place = Place::new(|p| 400. + ((p.x - 0.64 * p.y - 3.) * 3.).clamp(0., 20.));
        let at = |x: f64| [x + offset, -0.64 * x];
        place.way("highway=motorway lanes=2", &[at(-112.), at(0.)])
            .way("highway=motorway lanes=2 tunnel=yes layer=-1", &[at(0.), at(320.)]);
        let (_, ground) = place.build();
        let dir = P::new(1., -0.64).normalize();
        for side in [-1.875, 0., 1.875] {
            let end = P::new(offset, 0.) + dir.perp() * side;
            for d in 0..=10 {
                let p = end - dir * (d as f64);
                let z = ground.floor(p);
                assert!((z - 400.).abs() < 0.35, "{offset} {side} {d}: {z:.3} m");
            }
        }
    }
}

#[test]
fn a_wide_terrain_transition_does_not_grade_the_approach_like_the_hill() {
    // The DEM already rises 30 m before the tunnel. The approach is
    // divided by a lane change and the crest extends into the bore.
    let mut place = Place::new(|p| 400. + ((p.x + 30.) * 0.4).clamp(0., 10.) + p.x.clamp(0., 9.));
    place.way("highway=motorway lanes=3", &[[-144., 0.], [-12., 0.]])
        .way("highway=motorway lanes=2", &[[-12., 0.], [0., 0.]])
        .way("highway=motorway lanes=2 tunnel=yes layer=-1", &[[0., 0.], [280., 0.]]);
    let (_, ground) = place.build();
    for i in -60..=0 {
        let p = P::new(f64::from(i), 0.);
        let slope = (ground.floor(p) - ground.floor(p - P::X)).abs();
        assert!(slope < 0.12, "{i} m before portal: {slope:.3}");
    }
    assert!(ground.floor(P::ZERO) < 404.);
}

#[test]
fn the_shared_toll_forecourt_includes_the_bus_gate_but_keeps_the_office_clear() {
    let mut place = Place::new(flat);
    place.way("highway=motorway lanes=4 maxspeed=40 toll=yes", &[[-90., 0.], [0., 0.], [90., 0.]])
        .way("highway=service oneway=yes toll=yes", &[[-90., -15.], [0., -15.], [90., -15.]])
        .node("barrier=toll_booth", 0., 0.)
        .node("barrier=toll_booth bus=yes", 0., -15.)
        .area("building=roof", &[[-8., -24.], [8., -24.], [8., 26.], [-8., 26.]])
        .area("building=yes", &[[-9., -29.], [9., -29.], [9., -20.], [-9., -20.]])
        .area("area:highway=traffic_island", &[[11., 9.], [17., 9.], [17., 12.], [11., 12.]]);
    let (roads, _) = place.build();
    for (x, y) in [(0., -10.), (0., -18.), (0., 20.), (16., -10.)] {
        assert!(roads.asphalt.contains(P::new(x, y)), "missing forecourt at {x}, {y}");
    }
    for (x, y) in [(0., -21.), (0., 29.), (14., 10.), (70., -10.)] {
        assert!(!roads.asphalt.contains(P::new(x, y)), "unexpected forecourt at {x}, {y}");
    }
    place.features.retain(|f| !f.is("bus", "yes"));
    let (roads, _) = place.build();
    assert!(!roads.asphalt.contains(P::new(0., -10.)));
}

#[test]
fn a_service_spur_does_not_raise_the_last_piece_of_a_motorway_tunnel() {
    let mut place = Place::new(flat);
    place.way("highway=motorway lanes=3", &[[-180., 0.], [-6., 0.]])
        .way("highway=motorway lanes=3 tunnel=yes layer=-1", &[[-6., 0.], [0., 0.]])
        .way("highway=motorway lanes=3 tunnel=yes layer=-1", &[[0., 0.], [180., 0.]])
        .way("highway=service", &[[0., 0.], [0., 16.]]);
    let (roads, _) = place.build();
    let throat = roads.roads.iter().find(|r| r.structure == Structure::Tunnel && geom::length(&r.line) < 10.).unwrap();
    let rise = (throat.heights[0] - throat.heights.last().unwrap()).abs();
    assert!(rise < 0.6, "six metre bore rises {rise:.3} m");
    assert!(throat.heights[0] < 397.);
}

#[test]
fn a_cut_cannot_step_across_or_along_the_outer_lane_of_a_wide_motorway() {
    let mut place = Place::new(|p| 400. + (p.y * 0.1).clamp(0., 3.));
    place.way("highway=motorway lanes=10 maxspeed=40", &[[-160., 0.], [160., 0.]])
        .way("highway=motorway lanes=5 maxspeed=40", &[[160., 17.], [-160., 29.]]);
    let (_, ground) = place.build();
    let outside = 4.5 * 3.75;
    for i in -550..=550 {
        let p = P::new(f64::from(i) * 0.2, outside);
        for step in [P::X, -P::Y] {
            let drop = (ground.floor(p) - ground.floor(p + step * 0.2)).abs();
            assert!(drop < 0.032, "{drop} m step from {p:?} towards {step:?}");
        }
    }
}

#[test]
fn a_short_ridge_does_not_make_a_motorway_or_its_link_follow_the_dem() {
    for class in ["motorway", "motorway_link"] {
        let mut place = Place::new(|p| 400. + 8. * (1. - (p.x / 23.).abs()).max(0.));
        let tags = format!("highway={class} lanes=2");
        place.way(&tags, &[[-150., 0.], [-17., 0.]])
            .way(&tags, &[[-17., 0.], [0., 0.]])
            .way(&tags, &[[0., 0.], [140., 0.]]);
        let (_, ground) = place.build();
        for x in -80..80 {
            let p = P::new(f64::from(x), 0.);
            let rise = (ground.floor(p) - ground.floor(p + P::X)).abs();
            assert!(rise < 0.13, "{class} at {x} m rises {rise:.3}");
        }
    }
}

#[test]
fn complete_paid_lane_rows_can_separate_two_overlapping_motorway_banks() {
    // The two mapped ways overlap by more than two metres. The photo has
    // a full row of 15 islands for the 8 + 6 tagged lanes, separated by a
    // wider reservation. Both approach ends must stay where they were.
    let run = |lines: bool, obstacle: bool, missing: bool| {
        let mut place = Place::new(flat);
        for (y, sign, tags) in [(0., 1., "lanes=8 width=40"), (29., -1., "lanes=6")] {
            let tags = format!("highway=motorway oneway=yes maxspeed=50 toll=yes {tags}");
            place.way(&tags, &[[-110. * sign, y], [-6. * sign, y]])
                .way(&tags, &[[-6. * sign, y], [0., y], [6. * sign, y]])
                .way(&tags, &[[6. * sign, y], [110. * sign, y]])
                .node("barrier=toll_booth", 0., y);
        }
        place.area("building=roof", &[[-6., -26.], [6., -26.], [6., 50.], [-6., 50.]]);
        if obstacle { place.way("barrier=wall", &[[-20., 46.], [20., 46.]]); }
        let mut input = place.inputs_for(frame());
        let mut pixels = vec![[120, 119, 118]; 1400 * 800];
        for (i, pixel) in pixels.iter_mut().enumerate() {
            let x = ((i % 1400) as f64 * 0.1 - 70.).abs();
            let y = 52. - (i / 1400) as f64 * 0.1;
            if x < 18. || missing && (2. ..10.).contains(&y) { continue; }
            let left = if y < 14. { -24. } else { 23. };
            let k = ((y - left) / 5.).round().clamp(0., if left < 0. { 7. } else { 5. });
            let d = (y - left - k * 5.).abs().min((y - 17.).abs());
            if d < (32. - x) * 0.1 || lines && (35. ..56.).contains(&x) && d < 0.12 { *pixel = [233, 231, 229]; }
        }
        input.photo = Some(Photo::new(1400, &pixels, P::new(700., 520.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
        let (roads, ground) = map_roads::build(&input);
        check(&roads, &ground);
        roads
    };
    let adjusted = run(true, false, false);
    assert_eq!(adjusted.toll_centres.len(), 2);
    for (lanes, y, mapped, width) in [(8, -4., 0., 40.), (6, 33., 29., 30.)] {
        let pieces: Vec<_> = adjusted.roads.iter().filter(|r| r.lanes == lanes).collect();
        assert_eq!(pieces.len(), 3);
        for r in pieces {
            assert!((r.width - width).abs() < 0.05);
            for &p in &r.line {
                if p.x.abs() < 20. { assert!((p.y - y).abs() < 0.3); }
                if p.x.abs() > 109. { assert!((p.y - mapped).abs() < 0.01); }
            }
        }
    }
    for (lines, obstacle, missing) in [(false, false, false), (true, true, false), (true, false, true)] {
        let original = run(lines, obstacle, missing);
        assert!(original.toll_centres.is_empty(), "{lines} {obstacle} {missing}");
        for r in original.roads {
            let y = if r.lanes == 8 { 0. } else { 29. };
            assert!(r.line.iter().all(|p| (p.y - y).abs() < 0.01));
        }
    }
}

#[test]
fn a_closed_crossover_between_viaducts_belongs_on_their_deck() {
    for (access, other, layer, expected) in [
        ("access=no", "bridge=yes", 2, Structure::Bridge),
        ("access=private", "bridge=yes", 2, Structure::Bridge),
        ("access=no bridge=no", "bridge=yes", 2, Structure::Ground),
        ("access=no layer=1", "bridge=yes", 2, Structure::Ground),
        ("access=no", "bridge=yes", 1, Structure::Ground),
        ("access=no", "", 0, Structure::Ground),
        ("", "bridge=yes", 2, Structure::Ground),
    ] {
        let mut place = Place::new(|p| if p.x.abs() < 60. { 385. } else { 400. });
        place.way("highway=trunk_link bridge=yes layer=2", &[[-100., 0.], [0., 0.], [100., 0.]])
            .way(&format!("highway=motorway_link {other} layer={layer}"), &[[100., 12.], [0., 12.], [-100., 12.]])
            .way(&format!("highway=service name=Cross {access}"), &[[0., 12.], [0., 0.]]);
        let (roads, _) = place.build();
        let cross = named(&roads, "Cross")[0];
        assert_eq!(cross.structure, expected, "{access} {other} layer={layer}");
        if expected == Structure::Bridge {
            assert_eq!(cross.layer, 2);
            assert!(cross.heights.iter().all(|&z| z > 399.));
        }
    }
}

#[test]
fn a_private_recess_at_a_motorway_fork_stays_below_the_surface() {
    for (tags, end, expected) in [
        ("access=private layer=-2", false, Structure::Tunnel),
        ("access=private layer=-2 tunnel=no", false, Structure::Ground),
        ("access=private layer=-2 cutting=yes", false, Structure::Ground),
        ("access=private layer=-1", false, Structure::Ground),
        ("layer=-2", false, Structure::Ground),
        ("access=private layer=-2", true, Structure::Ground),
    ] {
        let mut place = Place::new(flat);
        place.way("highway=motorway lanes=2 tunnel=yes layer=-2", &[[-180., 0.], [0., 0.], [180., 0.]])
            .way("highway=motorway_link lanes=1", &[[-110., 5.], [110., 5.]])
            .way(&format!("highway=service name=Recess {tags}"), &[[0., 15.], [0., 0.]]);
        if end { place.way("highway=service", &[[0., 15.], [0., 60.]]); }
        let (roads, ground) = place.build();
        let spur = named(&roads, "Recess")[0];
        assert_eq!(spur.structure, expected, "{tags} outlet={end}");
        if expected == Structure::Tunnel {
            let p = P::new(0., 5.);
            assert!(ground.floor(p) - height(spur, p) >= 4.7);
            assert!(ground.floor(p) > 399.9);
        }
    }
}

#[test]
fn a_service_road_climbing_to_the_upper_ramp_keeps_the_tunnel_below_it() {
    fn ridge(p: P) -> f64 { 400. + (4. - p.y.abs() * 0.24).max(0.) }
    for (run, terrain) in [(28., flat as fn(P) -> f64), (45., ridge)] {
        let mut place = Place::new(terrain);
        place.way("highway=unclassified name=Approach width=6", &[[0., 160.], [0., 18.], [0., 5.]])
            .way("highway=unclassified width=6 tunnel=yes name=Bore layer=-1", &[[0., 5.], [0., -20.]])
            .way("highway=unclassified width=6", &[[0., -20.], [0., -180.]])
            .way("highway=motorway_link name=Ramp width=4", &[[-130., 0.], [run, 0.], [150., 0.]])
            .way("highway=motorway_link name=Return width=4", &[[-130., -10.], [150., -10.]])
            .way("highway=service name=Link", &[[0., 18.], [run - 12., 18.], [run - 7., 10.], [run, 0.]]);
        let (roads, ground) = place.build();
        let bore = named(&roads, "Bore")[0];
        for y in [0., -10.] {
            let p = P::new(0., y);
            let gap = ground.floor(p) - height(bore, p);
            assert!(gap > 4.8, "only {gap} m over the underpass");
        }
        for r in &roads.roads {
            let limit = if r.class == "motorway_link" { 0.10 } else { 0.16 };
            for (p, h) in r.line.windows(2).zip(r.heights.windows(2)) {
                let grade = (h[1] - h[0]).abs() / p[0].distance(p[1]);
                assert!(grade < limit, "{} grades at {grade}", r.name);
            }
        }
    }
}

#[test]
fn a_bend_in_the_open_cut_cannot_leave_a_hole_in_the_motorway() {
    for (back, reverse) in [(false, false), (false, true), (true, false), (true, true)] {
        let mut place = Place::new(flat);
        let mut approach = [[-130., 12.], [-15., 1.], [-5., 0.2], [-3., 0.], [-1., 0.]];
        let mut bore = [[-1., 0.], [50., 0.]];
        if back { approach.reverse(); }
        if reverse { bore.reverse(); }
        place.way("highway=unclassified name=Approach", &approach)
            .way("highway=unclassified name=Bore tunnel=yes layer=-1", &bore)
            .way("highway=unclassified", &[[50., 0.], [180., 0.]])
            .way("highway=motorway lanes=3 width=12", &[[0., -130.], [0., 130.]])
            .node("highway=crossing crossing=marked", -5., 0.2);
        let (roads, ground) = place.build();
        let bore = named(&roads, "Bore")[0];
        assert!(geom::length(&bore.line) > 56.);
        let [site] = roads.sites.as_slice() else { panic!("missing mapped crossing") };
        assert_eq!(roads.roads[site.road].id, bore.id);
        assert!(geom::at(&bore.line, site.station).unwrap().0.distance(P::new(-5., 0.2)) < 0.01);
        for x in [-5., 0., 5.] {
            let p = P::new(x, 0.);
            assert!(ground.floor(p) - height(bore, p) >= 4.7, "no clearance at {p:?}");
        }
    }
}

#[test]
fn an_oblique_underpass_keeps_its_open_cut_clear_of_the_ramp_above() {
    for (skew, half, extend) in [(0.36, 10., true), (-0.36, 10., true), (0.36, 30., false)] {
        let mut place = Place::new(flat);
        place.way("highway=secondary width=6 sidewalk=both name=West", &[[-160., 0.], [-half, 0.]])
            .way("highway=secondary width=6 name=Bore tunnel=yes layer=-1", &[[-half, 0.], [half, 0.]])
            .way("highway=secondary width=6 sidewalk=both name=East", &[[half, 0.], [160., 0.]])
            .way("highway=motorway_link width=4 name=Ramp", &[[-130., -130. * skew], [130., 130. * skew]]);
        let (roads, ground) = place.build();
        let bore = named(&roads, "Bore")[0];
        let west = named(&roads, "West")[0];
        let east = named(&roads, "East")[0];
        assert_eq!(geom::length(&bore.line) > 2. * half + 5., extend);
        for (a, b) in [(west, bore), (bore, east)] {
            assert_eq!(a.to, b.from);
            assert!(a.line.last().unwrap().distance(b.line[0]) < 0.001);
            assert!((a.heights.last().unwrap() - b.heights[0]).abs() < 0.02);
        }
        for x in -25..=25 {
            let x = f64::from(x);
            for side in [-1.5, 0., 1.5] {
                let p = P::new(x, skew * x) + P::new(-skew, 1.).normalize() * side;
                assert!(ground.floor(p) > 399.5, "at {p:?} the ramp drops to {}", ground.floor(p));
            }
        }
        assert!(ground.floor(P::ZERO) - height(bore, P::ZERO) >= 4.7);
    }
}

#[test]
fn an_exit_at_a_tile_edge_starts_at_the_bore_height_below_the_hillside() {
    let west = frame();
    let east = Frame::new(TileId { x: west.tile.x + 1, ..west.tile });
    let edge = west.side / 2.;
    let mut place = Place::new(|p| 400. + (p.y + 45.).clamp(0., 23.));
    place.way("highway=motorway tunnel=yes lanes=3 layer=-1", &[[edge - 480., 0.], [edge, 0.]])
        .way("highway=motorway tunnel=yes lanes=2 layer=-1", &[[edge, 0.], [edge + 480., 0.]])
        .way("highway=motorway tunnel=yes lanes=1 layer=-1 name=Exit", &[[edge, 0.], [edge + 48., -45.]])
        .way("highway=motorway_link lanes=1", &[[edge + 48., -45.], [edge + 144., -135.]]);
    for unit in [west, east] {
        let mut inputs = place.inputs_for(unit);
        inputs.deck_heights = [-480., 0., 480.].map(|x| ((Structure::Tunnel, id(edge + x, 0.)), 398.)).into();
        let (roads, _) = map_roads::build(&inputs);
        let exit = named(&roads, "Exit")[0];
        assert!((exit.heights[0] - 398.).abs() < 0.1);
        for (w, h) in exit.line.windows(2).zip(exit.heights.windows(2)) {
            let grade = (h[1] - h[0]).abs() / w[0].distance(w[1]);
            assert!(grade < 0.12, "slope {grade} near {:?}", w[0]);
        }
    }
}

#[test]
fn a_split_bridge_inside_the_margin_uses_both_banks_over_the_valley() {
    let west = frame();
    let east = Frame::new(TileId { x: west.tile.x + 1, ..west.tile });
    let edge = west.side / 2.;
    let mut place = Place::new(|p| {
        let x = p.x - frame().side / 2.;
        410. + 0.045 * x - (0.22 * (x + 70.).min(156. - x)).clamp(0., 18.)
    });
    for (a, b, kind) in [(-230., -80., ""), (-80., 110., "bridge=yes layer=1"),
        (110., 164., "bridge=yes layer=1"), (164., 290., "")] {
        place.way(&format!("highway=motorway lanes=3 {kind}"), &[[edge + a, 0.], [edge + b, 0.]]);
    }
    let mut joint = None::<f64>;
    for unit in [west, east] {
        let (roads, _) = map_roads::build(&place.inputs_for(unit));
        let [deck] = roads.decks.as_slice() else { panic!("expected a single span") };
        let (lat, lon) = west.unproject(P::new(edge, 0.));
        let z = deck.height(unit.project(lat, lon));
        assert!((z - 410.).abs() < 1., "bridge height {z}");
        assert!((z - *joint.get_or_insert(z)).abs() < 0.01);
        for road in roads.roads.iter().filter(|r| r.structure == Structure::Bridge) {
            for (w, h) in road.line.windows(2).zip(road.heights.windows(2)) {
                let grade = (h[1] - h[0]).abs() / w[0].distance(w[1]);
                assert!(grade < 0.10, "slope {grade} near {:?}", w[0]);
            }
        }
    }
}

#[test]
fn a_sidewalk_in_a_deeper_cut_cannot_swallow_the_ramp_above_it() {
    for reverse in [false, true] {
        let mut place = Place::new(|p| if p.y < -9. || p.y > 12. { 411. } else if p.y < 5. { 400. } else { 405. });
        let mut ways = [
            ("highway=primary width=8 sidewalk=both sidewalk:width=3", 0.),
            ("highway=motorway_link oneway=yes width=4", 8.),
        ];
        if reverse { ways.reverse(); }
        for (tags, y) in ways { place.way(tags, &[[-130., y], [130., y]]); }
        let (_, ground) = place.build();
        for x in [-30., 0., 15.] {
            for y in [-3.5, 0., 3.5, 6.5, 8., 9.5] {
                let level = ground.floor(P::new(x, y));
                let expected = if y < 5. { 400. } else { 405. };
                assert!((level - expected).abs() < 0.5, "{x} {y}, height {level}");
            }
        }
    }
}

#[test]
fn overlapping_widths_on_a_terrace_keep_both_road_surfaces() {
    // The paths fit between the walls but the inferred carriageways
    // overlap by a metre. The lower cut must not take the ramp's edge.
    let along = P::from_angle(0.53);
    let mut place = Place::new(|p| {
        let y = p.dot(P::from_angle(0.53).perp());
        if y < -2. { 400. } else if y < 3.5 { 405. } else { 410. }
    });
    let at = |x: f64, y: f64| along * x + along.perp() * y;
    for (y, tags) in [
        (-4.2, "highway=primary lanes=2 width=6.4 sidewalk=no"),
        (0., "highway=motorway_link lanes=1 oneway=yes layer=1"),
        (7., "highway=motorway_link lanes=1 oneway=yes"),
    ] {
        place.way(tags, &[-160., 160.].map(|x| at(x, y).to_array()));
    }
    let (_, ground) = place.build();
    for x in (-70..70).map(f64::from) {
        // The top ramp rides the corners of several triangles that the
        // lower roads also use. Check between samples and at both wheels.
        for (y, width, height) in [(-4.2, 2.3, 400.), (0., 1.45, 405.), (7., 1.45, 410.)] {
            let z = ground.floor(at(x, y));
            assert!((z - height).abs() < 1.);
            assert!((z - ground.floor(at(x + 1., y))).abs() < 0.11, "grade at {x}, {y}");
            for edge in [y - width, y + width] {
                assert!((z - ground.floor(at(x, edge))).abs() < 0.25, "step at {x}, {edge}");
            }
        }
    }
}

#[test]
fn the_upper_street_keeps_its_full_width_at_a_motorway_portal() {
    // The near lane is only one terrain triangle away from the entrance.
    let mut place = Place::new(|p| if (3.5..120.).contains(&p.x) { 408. } else { 400. });
    place.way("highway=motorway lanes=2", &[[-200., 0.], [0., 0.]])
        .way("highway=motorway lanes=2 tunnel=yes layer=-1", &[[0., 0.], [132., 0.]])
        .way("highway=motorway lanes=2", &[[132., 0.], [222., 0.]])
        .way("highway=primary width=7 lanes=2 sidewalk=no", &[[6., -100.], [6., 100.]]);
    let (roads, ground) = place.build();
    let deck = &roads.decks[0];
    for y in (-12..=12).map(f64::from) {
        let centre = ground.floor(P::new(6., y));
        for x in [3.5, 8.5] {
            let lane = ground.floor(P::new(x, y));
            assert!((lane - centre).abs() < 0.3, "upper road tilts at {x}, {y}");
            if y.abs() < 3. { assert!(lane - deck.height(P::new(x, y)) > 5.); }
        }
    }
    assert!((ground.floor(P::new(-0.1, 0.)) - 400.).abs() < 0.2);
}

#[test]
fn two_parallel_carriageways_on_a_bend_keep_their_own_grade() {
    // Two directions on each terrace. The DEM spreads the wall halfway
    // across the verge, so a slope probe at the kerb alone misses it.
    let mut place = Place::new(|p| {
        let along = P::from_angle(0.73);
        let x = p.dot(along);
        let y = p.dot(along.perp()) - 0.04 * x.abs();
        400. + 0.04 * x + 7. * ((y - 8. + 3.4 + 0.024 * x) / 6.8).clamp(0., 1.)
    });
    let along = P::from_angle(0.73);
    let at = |x: f64, y: f64| along * x + along.perp() * (y + 0.04 * x.abs());
    for side in [0., -6., 16., 23.] {
        let tags = if side < 8. { "highway=trunk lanes=1 oneway=yes width=3.5" } else { "highway=motorway lanes=2 oneway=yes width=7" };
        place.way(tags, &[-130., 0., 130.].map(|x| at(x, side).to_array()));
    }
    let (_, ground) = place.build();
    for x in (-80..80).map(f64::from) {
        for (side, base) in [(0., 400.), (16., 407.)] {
            let z = ground.floor(at(x, side));
            let rise = ground.floor(at(x + 1., side)) - z;
            assert!((z - base - 0.04 * x).abs() < 0.5 && rise.abs() < 0.10, "{x} {side} height {z}, rise {rise}");
        }
    }
}

#[test]
fn a_shared_canopy_can_have_more_channels_than_through_lanes() {
    let mut place = Place::new(flat);
    for (y, sign, lanes) in [(0., 1., 8), (33., -1., 2)] {
        let road = format!("highway=motorway oneway=yes maxspeed=50 toll=yes lanes={lanes}");
        place.way(&road, &[[-160. * sign, y], [-6. * sign, y]])
            .way(&road, &[[-6. * sign, y], [0., y], [6. * sign, y]])
            .way(&road, &[[6. * sign, y], [110. * sign, y]])
            .node("barrier=toll_booth", 0., y);
    }
    place.area("building=roof", &[[-6., -25.], [6., -25.], [6., 65.], [-6., 65.]]);
    place.area("building=industrial", &[[-159., -25.], [-148., -25.], [-148., -18.], [-159., -18.]]);
    let mut inputs = place.inputs_for(frame());
    // One face of the roof has an uninterrupted row of tips, with
    // a reservation between the two directions. Independent stripes
    // confirm which of the tips enclose payment lanes.
    let mut pixels = vec![[120, 119, 118]; 1400 * 940];
    for (i, pixel) in pixels.iter_mut().enumerate() {
        let x = (i % 1400) as f64 * 0.1 - 70.;
        let y = 67. - (i / 1400) as f64 * 0.1;
        let n = (y / 5.5).round();
        if n == 4. || !(-4. ..=11.).contains(&n) { continue; }
        let d = (y - n * 5.5).abs();
        if x < -18. && d < (32. + x) * 0.1 || (35. ..56.).contains(&x.abs()) && d < 0.12 {
            *pixel = [233, 231, 229];
        }
    }
    inputs.photo = Some(Photo::new(1400, &pixels, P::new(700., 670.), glam::DMat2::from_diagonal(P::new(10., -10.)), 0.1, 0));
    let (roads, ground) = map_roads::build(&inputs);
    check(&roads, &ground);
    let [fan] = roads.toll_fans.as_slice() else { panic!("missing bank") };
    assert_eq!(fan.channels, 7);
    let gate = roads.toll_centres[&fan.booth];
    let through = roads.roads.iter().find(|r| geom::project(&r.line, gate).1 < 0.1).unwrap();
    assert_eq!(through.lanes, 2);
    for y in [-0.5, 0.5] {
        let lane = gate + fan.along.perp() * (fan.pitch * y);
        assert!(fan.paths().any(|path| geom::project(&path, lane).1 < 0.05));
    }
    assert!(roads.asphalt.contains(P::new(-60., -20.)));
    assert!(!roads.asphalt.contains(P::new(-152., -20.)));
    assert_eq!(roads.toll_tapers.values().filter(|t| t.bank.is_some()).count(), 1);
}

fn check_motorway_grades(roads: &Roads) {
    for deck in &roads.decks {
        for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
            let slope = (h[1] - h[0]).abs() / w[0].distance(w[1]);
            assert!(slope < 0.101, "{:.1}% on {:?} at {:?}", 100. * slope, deck.structure, w[0]);
        }
    }
}

#[test]
fn a_tunnel_exit_under_a_ridge_can_reach_the_valley_across_a_tile_edge() {
    let west = frame();
    let east = Frame::new(TileId { x: west.tile.x + 1, ..west.tile });
    let edge = west.side / 2.;
    let mut place = Place::new(|p| 400. + (90. - p.y).clamp(0., 35.));
    place.way("highway=motorway lanes=3 tunnel=yes layer=-1", &[[edge - 520., 0.], [edge, 0.]])
        .way("highway=motorway lanes=2 tunnel=yes layer=-1", &[[edge, 0.], [edge + 520., 0.]])
        .way("highway=motorway_link lanes=1 tunnel=yes layer=-1 name=Exit", &[[edge, 0.], [edge + 120., 90.]])
        .way("highway=motorway_link lanes=1", &[[edge + 120., 90.], [edge + 240., 180.]]);
    let levels = [west, east].map(|unit| {
        let mut inputs = place.inputs_for(unit);
        inputs.deck_heights = [-520., 0., 520.].map(|x| ((Structure::Tunnel, id(edge + x, 0.)), 426.)).into();
        let (roads, ground) = map_roads::build(&inputs);
        check(&roads, &ground);
        check_motorway_grades(&roads);
        named(&roads, "Exit")[0].heights[0]
    });
    assert!((levels[0] - levels[1]).abs() < 0.01, "{levels:?}");
    assert!(levels[0] < 416.);
}

#[test]
fn a_viaduct_reaches_a_high_ramp_without_sagging_into_the_road_below() {
    let mut place = Place::new(|p| 395. + (p.y - 40.).clamp(0., 35.));
    place.way("highway=motorway bridge=yes layer=1", &[[-520., 0.], [0., 0.], [520., 0.]])
        .way("highway=trunk_link lanes=1 bridge=yes layer=1", &[[120., 90.], [0., 0.]])
        .way("highway=trunk_link lanes=1", &[[240., 180.], [120., 90.]])
        .way("highway=secondary", &[[-20., 35.], [-20., -75.]]);
    let mut inputs = place.inputs_for(place.frame);
    inputs.deck_heights = [-520., 0., 520.].map(|x| ((Structure::Bridge, id(x, 0.)), 405.)).into();
    let (roads, ground) = map_roads::build(&inputs);
    check(&roads, &ground);
    check_motorway_grades(&roads);
    let p = P::new(-20., 0.);
    let deck = roads.decks.iter().find(|d| d.asphalt.contains(p)).unwrap();
    assert!(deck.height(p) - ground.floor(p) > 5.);
}

#[test]
fn short_forked_viaducts_also_limit_the_height_difference_between_approaches() {
    let mut place = Place::new(|p| 410. + (p.x * 0.3).clamp(-8., 8.));
    for (p, q) in [([-40., 0.], [-160., 0.]), ([40., 0.], [160., 0.]), ([36., -20.], [144., -80.])] {
        place.way("highway=motorway_link bridge=yes layer=1", &[[0., 0.], p])
            .way("highway=motorway_link", &[p, q]);
    }
    let (roads, _) = place.build();
    check_motorway_grades(&roads);
}

#[test]
fn a_long_exit_clears_the_surface_street_across_its_entire_width() {
    let mut place = Place::new(|p| {
        // A high ridge above the main bore and a lower, nearly flat
        // bench with a street above the middle of the ramp.
        400. + (45. - p.y).clamp(0., 40.)
    });
    place.way("highway=motorway tunnel=yes layer=-2", &[[-520., 0.], [0., 0.], [520., 0.]])
        .way("highway=motorway_link tunnel=yes lanes=1 layer=-2 name=Exit", &[[0., 0.], [240., 180.]])
        .way("highway=motorway_link", &[[240., 180.], [320., 240.]])
        .way("highway=primary width=12", &[[52., 84.], [200., 84.]]);
    let mut inputs = place.inputs_for(place.frame);
    inputs.deck_heights = [-520., 0., 520.].map(|x| ((Structure::Tunnel, id(x, 0.)), 430.)).into();
    let (roads, ground) = map_roads::build(&inputs);
    check(&roads, &ground);
    check_motorway_grades(&roads);
    let ramp = named(&roads, "Exit")[0];
    for y in [78., 84., 90.] {
        let p = P::new(y * 4. / 3., y);
        let gap = ground.floor(p) - height(ramp, p);
        assert!(gap >= Bore::STREET.depth(), "only {gap} m between road surfaces at {p}");
    }
}

#[test]
fn a_wide_primary_bridge_clears_a_skew_motorway_exit_at_the_corner() {
    let mut place = Place::new(flat);
    let street = "highway=primary lanes=5 width=18.8";
    place.way(street, &[[-140., 0.], [-15., 0.]])
        .way(street, &[[-15., 0.], [-3., 0.]])
        .way(&format!("{street} bridge=yes layer=1"), &[[-3., 0.], [56., 0.]])
        .way(street, &[[56., 0.], [160., 0.]])
        .way("highway=motorway_link lanes=1 width=4", &[[-90., -90.], [90., 90.]]);
    let (roads, ground) = place.build();
    let bridge = &roads.decks[0];
    for i in -8..=8 {
        let p = P::splat(f64::from(i));
        assert!(bridge.asphalt.contains(p), "missing deck at {p}");
        assert!(bridge.height(p) - ground.floor(p) > 4.6, "clearance at {p}");
    }
}

#[test]
fn a_local_span_across_the_motorway_must_leave_room_for_both_road_surfaces() {
    for (tags, bridge) in [("bridge=yes layer=1", true), ("tunnel=yes layer=-1", false)] {
        let mut place = Place::new(flat);
        // Only the covered section is tagged as a road. Tracks beyond
        // it do not provide approach samples or fixed heights.
        place.way(&format!("highway=service {tags}"), &[[-24., 0.], [24., 0.]])
            .way("highway=motorway lanes=3", &[[-9., -180.], [-9., 180.]])
            .way("highway=motorway_link lanes=1", &[[4., 180.], [4., -180.]]);
        let (roads, ground) = place.build();
        let deck = &roads.decks[0];
        for x in [-14., -9., -4., 2., 4., 6.] {
            let p = P::new(x, 0.);
            let gap = deck.height(p) - ground.floor(p);
            if bridge { assert!(gap > 5., "bridge at {p}: {gap}"); }
            else { assert!(-gap > Bore::SERVICE.depth(), "tunnel at {p}: {gap}"); }
        }
    }
}

#[test]
fn a_local_tunnel_clears_the_slab_of_a_stacked_motorway_bridge() {
    let mut place = Place::new(flat);
    place.way("highway=motorway bridge=yes layer=1", &[[0., -155.], [0., 155.]])
        .way("highway=tertiary", &[[-142., 0.], [-8., 0.]])
        .way("highway=tertiary tunnel=yes layer=-1", &[[-8., 0.], [9., 0.]])
        .way("highway=tertiary", &[[9., 0.], [145., 0.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    let bridge = roads.decks.iter().find(|d| d.structure == Structure::Bridge).unwrap();
    let bore = roads.decks.iter().find(|d| d.structure == Structure::Tunnel).unwrap();
    for x in [-3., 0., 3.] {
        let p = P::new(x, 0.);
        let gap = bridge.height(p) - bore.height(p);
        assert!(gap > bore.bore.depth() + 0.8, "insufficient room for the slab at {p}: {gap}");
    }
}

#[test]
fn the_stacked_underpass_can_lower_the_end_of_its_approach_viaduct() {
    let mut place = Place::new(flat);
    place.way("highway=motorway_link lanes=1 bridge=yes layer=1", &[[-160., 0.], [0., 0.]])
        .way("highway=motorway_link lanes=1 tunnel=yes layer=-1", &[[0., 0.], [160., 0.]])
        .way("highway=unclassified", &[[20., -50.], [20., 50.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    check_motorway_grades(&roads);
    let bore = roads.decks.iter().find(|d| d.structure == Structure::Tunnel).unwrap();
    for x in [17., 20., 23.] {
        let p = P::new(x, 0.);
        let gap = ground.floor(p) - bore.height(p);
        assert!(gap > bore.bore.depth(), "no room for the bore at {p}: {gap}");
    }
}

#[test]
fn stacked_bridges_must_clear_the_fitted_deck_below_them() {
    let mut place = Place::new(flat);
    place.way("highway=motorway_link lanes=1 bridge=yes layer=3", &[[-180., 0.], [40., 0.]])
        .way("highway=motorway_link lanes=1 tunnel=yes layer=-1", &[[40., 0.], [160., 0.]])
        .way("highway=motorway_link lanes=1 bridge=yes layer=1", &[[0., -120.], [0., 120.]])
        .way("highway=unclassified", &[[-65., -8.], [65., -8.]])
        .way("highway=unclassified", &[[-65., 8.], [65., 8.]]);
    for _ in 0..2 {
        let (roads, ground) = place.build();
        check(&roads, &ground);
        check_motorway_grades(&roads);
        let at = |layer| roads.decks.iter().find(|d| d.layer == layer).unwrap().height(P::ZERO);
        let gap = at(3) - at(1);
        assert!(gap > 4.9, "gap between ramps {gap}");
        // Reverse the OSM way order, including which ramp is solved first.
        place.features.reverse();
        for (i, way) in place.features.iter_mut().enumerate() { way.id = Id::new(Kind::OsmWay, i as u64 + 1); }
    }
}

#[test]
fn a_bridge_ending_in_divided_approaches_carries_both_halves_over_the_cut() {
    let mut place = Place::new(|p| 400. + ((p.x.abs() - 3.) * 0.6).clamp(0., 7.));
    let end = [2.5, 0.];
    place.way("highway=primary lanes=3", &[[-150., 0.], [-46., 0.]])
        .way("highway=primary lanes=3 bridge=yes layer=1", &[[-46., 0.], end])
        .way("highway=primary lanes=2 oneway=yes", &[end, [20., -2.], [130., -3.]])
        .way("highway=primary lanes=1 oneway=yes", &[[130., 3.], [20., 2.], end])
        .way("highway=trunk_link lanes=1 oneway=yes", &[[-85., -115.], [85., 115.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    let bridge = &roads.decks[0];
    for i in -4..=4 {
        let p = P::new(f64::from(i) * 85. / 115., f64::from(i));
        assert!(bridge.asphalt.contains(p), "missing deck over the ramp at {p}");
        let gap = bridge.height(p) - ground.floor(p);
        assert!(gap > 4.7, "bridge leaves {gap} m at {p}");
    }
}

#[test]
fn a_named_viaduct_and_the_nearest_lane_count_agree_across_a_long_tunnel() {
    let west = frame();
    let east = Frame::new(TileId { x: west.tile.x + 1, ..west.tile });
    let x = west.side * 0.5;
    let mut place = Place::new(flat);
    place.way("highway=motorway_link oneway=yes bridge=yes layer=1 lanes=2 name=Viaduct", &[[x - 120., 0.], [x - 20., 0.]])
        .way("highway=motorway_link oneway=yes tunnel=yes layer=-1", &[[x - 20., 0.], [x + 270., 0.]])
        .way("highway=motorway_link oneway=yes lanes=2", &[[x + 270., 0.], [x + 300., 0.]])
        .way("highway=motorway_link oneway=yes lanes=3 turn:lanes=through|through|right", &[[x + 300., 0.], [x + 380., 0.]]);
    let lanes = [west, east].map(|unit| {
        let inputs = place.inputs_for(unit);
        let (roads, ground) = map_roads::build(&inputs);
        check(&roads, &ground);
        let ramp = roads.roads.iter().find(|r| r.structure == Structure::Tunnel).unwrap();
        (ramp.lanes, ramp.forward)
    });
    assert_eq!(lanes, [(2, 2), (2, 2)]);
}

#[test]
fn only_a_roofed_carriageway_paired_with_a_bridge_crossing_the_same_street_is_raised() {
    for (open, other, crosses, expected) in [
        ("avalanche_protector:left=open", true, true, Structure::Bridge),
        ("avalanche_protector:left=open", false, true, Structure::Tunnel),
        ("avalanche_protector:left=open", true, false, Structure::Tunnel),
        ("", true, true, Structure::Tunnel),
        ("avalanche_protector:left=open location=underground", true, true, Structure::Tunnel),
    ] {
        let mut place = Place::new(|p| 400. + ((p.x.abs() - 3.) * 0.75).clamp(0., 6.));
        place.way("highway=motorway lanes=2", &[[-120., 0.], [-10., 0.]])
            .way(&format!("highway=motorway lanes=2 tunnel=yes layer=-1 name=Roof {open}"), &[[-10., 0.], [10., 0.]])
            .way("highway=motorway lanes=2", &[[10., 0.], [120., 0.]])
            .way("highway=tertiary", &[[0., -125.], [0., if crosses { 125. } else { 6. }]]);
        if other {
            place.way("highway=motorway lanes=2 bridge=yes layer=1", &[[10., 13.], [-10., 13.]]);
        }
        let (roads, ground) = place.build();
        let roof = named(&roads, "Roof")[0];
        assert_eq!(roof.structure, expected, "tags={open} bridge={other} crosses={crosses}");
        if expected == Structure::Bridge {
            assert_eq!(roof.layer, 1);
            assert!(geom::value(&roof.line, &roof.heights, P::ZERO) - ground.floor(P::ZERO) > 4.7);
        }
    }
}

#[test]
fn a_street_cut_beneath_a_bridge_still_has_room_for_the_motorway_tunnel_below() {
    let mut place = Place::new(flat);
    place.way("highway=tertiary width=7", &[[-150., 0.], [160., 0.]])
        .way("highway=motorway lanes=2 bridge=yes layer=1", &[[-13., -8.], [-13., 8.]])
        .way("highway=motorway lanes=2", &[[-13., -150.], [-13., -8.]])
        .way("highway=motorway lanes=2", &[[-13., 8.], [-13., 150.]])
        .way("highway=motorway lanes=2", &[[0., -150.], [0., -24.]])
        .way("highway=motorway tunnel=yes lanes=2 layer=-1", &[[0., -24.], [0., 54.]])
        .way("highway=motorway lanes=2", &[[0., 54.], [0., 160.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    check_motorway_grades(&roads);
    let bore = roads.decks.iter().find(|d| d.structure == Structure::Tunnel).unwrap();
    let bridge = roads.decks.iter().find(|d| d.structure == Structure::Bridge).unwrap();
    for y in [0., -3., 3.] {
        let p = P::new(0., y);
        let gap = ground.floor(p) - bore.height(p);
        assert!(gap > bore.bore.low + Bore::COVER, "tunnel at {p}: {gap}");
        let q = P::new(-13., y);
        let gap = bridge.height(q) - ground.floor(q);
        assert!(gap > 4.6, "bridge at {q}: {gap}");
    }
}

#[test]
fn a_small_roundabout_on_the_edge_of_a_motorway_cut_is_supported_by_the_bridge() {
    for (y, expected) in [(-5., 2), (-15., 0)] {
        let mut place = Place::new(|p| 400. - 5.8 * (1. - (p.y.abs() - 3.) / 3.).clamp(0., 1.));
        let ring = (0..=16).map(|i| {
            let angle = f64::from(i) / 16. * TAU;
            [-6. * angle.sin(), y - 6. + 6. * angle.cos()]
        }).collect::<Vec<_>>();
        place.way("highway=motorway lanes=2 cutting=yes", &[[-180., 0.], [180., 0.]])
            .way("highway=tertiary", &[[0., 160.], [0., 75.]])
            .way("highway=tertiary bridge=yes layer=1", &[[0., 75.], [0., y + 1.]])
            .way("highway=tertiary", &[[0., y + 1.], [0., y]])
            .way("highway=tertiary width=5.5 junction=roundabout", &ring)
            .way("highway=tertiary", &[ring[4], [-75., y - 6.]])
            .way("highway=tertiary", &[ring[12], [75., y - 6.]]);
        let (roads, ground) = place.build();
        check(&roads, &ground);
        let raised = roads.roads.iter().filter(|r| r.roundabout && r.structure == Structure::Bridge).count();
        assert_eq!(raised, expected);
        let bridge = roads.decks.iter().find(|d| d.asphalt.contains(P::ZERO)).unwrap();
        assert!(bridge.height(P::ZERO) - ground.floor(P::ZERO) > 4.7);
    }
}

#[test]
fn a_skew_ramp_climbing_from_a_tunnel_clears_the_link_beneath_it() {
    let mut place = Place::new(flat);
    place.way("highway=motorway_link lanes=1", &[[-150., 0.], [-60., 0.]])
        .way("highway=motorway_link lanes=1 tunnel=yes layer=-1", &[[-60., 0.], [0., 0.]])
        .way("highway=motorway_link lanes=1 bridge=yes layer=1", &[[0., 0.], [140., 0.]])
        .way("highway=motorway_link lanes=1", &[[140., 0.], [260., 0.]])
        .way("highway=tertiary", &[[-25., -90.], [-25., 90.]])
        .way("highway=motorway_link lanes=1", &[[-10., -52.], [18., -5.], [178., 31.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    check_motorway_grades(&roads);
    let bridge = roads.decks.iter().find(|d| d.structure == Structure::Bridge).unwrap();
    for x in [34., 40., 46.] {
        let p = P::new(x, -5. + (x - 18.) * 0.225);
        let gap = bridge.height(p) - ground.floor(p);
        assert!(gap > 4.7, "ramp at {p}: {gap}");
    }
}

#[test]
fn the_lanes_of_a_shallow_fork_share_one_height_until_the_decks_separate() {
    for tags in ["bridge=yes layer=1", "tunnel=yes layer=-1"] {
        let mut place = Place::new(|p| 400. + (p.y * 0.4).clamp(0., 8.));
        let highway = format!("highway=motorway {tags}");
        place.way(&format!("{highway} lanes=3"), &[[-160., 0.], [0., 0.]])
            .way(&format!("{highway} lanes=2"), &[[0., 0.], [40., 0.], [160., 0.]])
            .way(&format!("highway=motorway_link {tags} lanes=1"), &[[0., 0.], [40., 5.], [95., 24.], [160., 24.]])
            .way("highway=motorway lanes=3", &[[-260., 0.], [-160., 0.]])
            .way("highway=motorway lanes=2", &[[160., 0.], [260., 0.]])
            .way("highway=motorway_link lanes=1", &[[160., 24.], [260., 24.]]);
        let (roads, ground) = place.build();
        check(&roads, &ground);
        check_motorway_grades(&roads);
        let deck = |p| roads.decks.iter().find(|d| d.asphalt.contains(p)).unwrap();
        let ramp = deck(P::new(100., 24.));
        for x in [8., 16., 24.] {
            let p = P::new(x, x / 8.);
            let step = ramp.height(p) - deck(p).height(p);
            assert!(step.abs() < 0.2, "{tags} step {step} at {p}");
        }
    }
}

#[test]
fn leave_the_wall_between_four_lane_tunnels_outside_the_asphalt() {
    for fixed in ["", "width=15"] {
        let mut place = Place::new(flat);
        place.way("highway=motorway tunnel=yes lanes=4", &[[-75., 0.], [75., 0.]])
            .way(&format!("highway=motorway tunnel=yes layer=-2 lanes=4 {fixed}"), &[[75., 14.7], [-75., 14.7]]);
        let (roads, ground) = place.build();
        check(&roads, &ground);
        let widths = roads.roads.iter().map(|r| r.width).collect::<Vec<_>>();
        assert!(widths.iter().sum::<f64>() / 2. < 14.2, "{widths:?}");
        if !fixed.is_empty() { assert!((widths[1] - 15.).abs() < 0.01); }
        for r in &roads.roads {
            assert_eq!(r.lanes, 4);
            assert!(r.width >= 12.5);
        }
    }
}

#[test]
fn parallel_tunnel_linings_must_stay_apart_even_with_different_floor_heights() {
    let mut place = Place::new(|p| 400. + 0.4 * p.y + (60. - p.x.abs()).max(0.) * 0.5);
    place.way("highway=motorway tunnel=yes lanes=2", &[[-130., 0.], [130., 0.]])
        .way("highway=motorway tunnel=yes lanes=2", &[[130., 8.5], [-130., 8.5]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    let (a, b) = (&roads.decks[0], &roads.decks[1]);
    let gap = (a.height(P::ZERO) - b.height(P::ZERO)).abs();
    assert!((2.5..4.3).contains(&gap), "gap {gap}");
    assert!(a.outline.and(&b.outline).area() < 0.01, "overlapping lining");
    for d in [a, b] {
        let p = d.line[0];
        for y in [-3.7, 3.7] { assert!(d.asphalt.contains(P::new(0., p.y + y))); }
    }
}

#[test]
fn keep_the_upper_street_over_a_tunnel_mouth_split_by_an_immediate_exit() {
    // The upper way has its own junction on the roof. The crossing
    // and the part passing the mouth belong to different pieces.
    let mut place = Place::new(|p| if p.y < 12. || p.x > -3. { 406. } else { 400. });
    place.way("highway=motorway lanes=3 tunnel=yes layer=-1", &[[30., -80.], [6., -22.], [3., -15.], [0., -8.], [-3., -1.]])
        .way("highway=motorway lanes=3", &[[-3., -1.], [-4.2, 2.3]])
        .way("highway=motorway lanes=2", &[[-4.2, 2.3], [-12., 19.], [-55., 110.]])
        .way("highway=motorway_link lanes=2", &[[-4.2, 2.3], [-9., 24.], [-14., 110.]])
        .way("highway=primary lanes=1 oneway=yes sidewalk=no", &[[10., -100.], [2.2, -9.], [0.8, 9.], [-1., 88.]])
        .way("highway=secondary", &[[2.2, -9.], [70., -9.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    for k in -12..=24 {
        let y = f64::from(k) / 4.;
        for x in [-1.25, 0., 1.25] {
            let p = P::new(1.5 + x - y * 1.4 / 18., y);
            assert!(ground.floor(p) > 404., "upper lane falls to {} at {p}", ground.floor(p));
        }
    }
    let fork = P::new(-4.2, 2.3);
    assert!(ground.floor(fork) < 401.5, "lower ramp stays in its cut");
}

#[test]
fn a_street_beneath_two_parallel_motorway_decks_needs_clearance_too() {
    let mut place = Place::new(flat);
    for side in [-1., 1.] {
        let p = |x: f64| [x * side, side * 5.5];
        place.way("highway=motorway lanes=2", &[p(-180.), p(-100.)])
            .way("highway=motorway lanes=2 bridge=yes", &[p(-100.), p(100.)])
            .way("highway=motorway lanes=2", &[p(100.), p(180.)]);
    }
    place.way("highway=secondary_link oneway=yes lanes=1 sidewalk=no", &[[-125., 0.], [125., 0.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    assert_eq!(roads.decks.len(), 2);
    for deck in &roads.decks {
        for x in [-30., 0., 30.] {
            let p = P::new(x, 0.);
            let gap = deck.height(p) - ground.floor(p);
            assert!(gap >= 4.9, "gap {gap:.2} at {p}");
        }
    }
}

#[test]
fn keep_the_lower_service_road_level_at_a_motorway_abutment() {
    let mut place = Place::new(|p| if p.x > 13. || p.x < -80. { 407. } else { 400. });
    place.way("highway=motorway lanes=3", &[[-180., 0.], [-90., 0.]])
        .way("highway=motorway bridge=yes lanes=3", &[[-90., 0.], [7.5, 0.]])
        .way("highway=motorway lanes=3", &[[7.5, 0.], [180., 0.]])
        .way("highway=service width=4", &[[0., -130.], [0., 130.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    for y in -6..=6 {
        for x in [-1.5, 0., 1.5] {
            let p = P::new(x, f64::from(y));
            let h = ground.floor(p);
            assert!((h - 400.).abs() < 0.45, "street at {p} has height {h}");
            assert!(roads.decks[0].height(p) - h > 5.);
        }
    }
}

#[test]
fn ease_the_short_street_between_two_underpasses() {
    let mut place = Place::new(|p| if p.x < -24. || p.x > 34. { 401. } else if p.x > 2. { 407. } else { 410. });
    let street = "highway=unclassified width=5.6 sidewalk=no";
    let bore = "highway=unclassified tunnel=yes layer=-1 width=5.6 sidewalk=no";
    place.way(street, &[[-140., 0.], [-30., 0.]])
        .way(bore, &[[-30., 0.], [-3., 0.]])
        .way(street, &[[-3., 0.], [0., 0.]])
        .way(street, &[[0., 0.], [3., 0.]])
        .way(bore, &[[3., 0.], [36., 0.]])
        .way(street, &[[36., 0.], [140., 0.]])
        .way("highway=motorway lanes=2", &[[-14., -180.], [-14., 180.]])
        .way("highway=motorway lanes=2", &[[13., 180.], [13., -180.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    for x in -6..6 {
        let p = P::new(f64::from(x) * 0.5, 0.);
        let grade = (ground.floor(p) - ground.floor(p + P::X * 0.5)).abs() * 2.;
        assert!(grade < 0.16, "slope {grade} at {p}");
    }
}

#[test]
fn a_long_four_lane_bore_fits_the_narrow_end_on_both_sides_of_a_unit_edge() {
    let west = frame();
    let east = Frame::new(TileId { x: west.tile.x + 1, ..west.tile });
    let x = west.side / 2.;
    let mut place = Place::new(flat);
    place.way("highway=motorway lanes=4 tunnel=yes", &[[x - 70., 0.], [x + 64., 0.], [x + 170., 0.]])
        .way("highway=motorway lanes=3 tunnel=yes", &[
            [x + 170., 20.], [x + 60., 18.], [x + 10., 13.], [x - 70., 13.],
        ]);
    let mut previous = None::<f64>;
    for unit in [west, east] {
        let (roads, ground) = map_roads::build(&place.inputs_for(unit));
        check(&roads, &ground);
        let widths: Vec<_> = roads.roads.iter().filter(|r| r.lanes == 4).map(|r| r.width).collect();
        assert_eq!(widths.len(), 2);
        assert!((12.5..13.5).contains(&widths[0]), "{widths:?}");
        assert!((widths[1] - 15.).abs() < 0.02, "{widths:?}");
        if let Some(other) = previous { assert!((widths[0] - other).abs() < 0.001); }
        previous = Some(widths[0]);
    }
}

#[test]
fn staggered_motorway_abutments_keep_their_approaches_at_road_level() {
    let mut place = Place::new(flat);
    place.way("highway=motorway lanes=4", &[[170., 12.], [90., 12.]])
        .way("highway=motorway lanes=4 bridge=yes", &[[90., 12.], [-25., 12.]])
        .way("highway=motorway lanes=4", &[[-25., 12.], [-170., 12.]])
        .way("highway=motorway lanes=3", &[[-170., 0.], [-12., 0.], [0., 0.]])
        .way("highway=motorway lanes=3 bridge=yes", &[[0., 0.], [110., -23.]])
        .way("highway=motorway lanes=3", &[[110., -23.], [200., -44.]]);
    let (roads, ground) = place.build();
    check(&roads, &ground);
    for x in -40..=0 {
        let p = P::new(f64::from(x), 0.);
        let h = ground.floor(p);
        assert!((h - 400.).abs() < 0.25, "approach at {p} has height {h}");
    }
}

#[test]
fn a_four_lane_deck_keeps_the_mapped_axis_in_lane_two_through_an_exit() {
    let mut place = Place::new(flat);
    for (sign, y) in [(1., -6.35), (-1., 6.35)] {
        place.way("highway=motorway lanes=3 placement=middle_of:2", &[[-90. * sign, y], [-13. * sign, y]])
            .way("highway=motorway_link lanes=1 placement=transition", &[[-42. * sign, y * 3.], [-13. * sign, y]])
            .way("highway=motorway lanes=4 placement=middle_of:2 bridge=yes layer=1", &[[-13. * sign, y], [13. * sign, y]])
            .way("highway=motorway lanes=4 placement=middle_of:2", &[[13. * sign, y], [90. * sign, y]]);
    }
    let (roads, _) = place.build();
    let bridges: Vec<_> = roads.roads.iter().filter(|r| r.structure == Structure::Bridge).collect();
    assert_eq!(bridges.len(), 2);
    for road in &bridges {
        let side = road.line[0].y.signum();
        let axis = 6.35 + road.width / 8.;
        assert_eq!(road.lanes, 4);
        assert!((road.width - 15.).abs() < 0.01);
        assert!(road.line.iter().all(|p| (p.y * side - axis).abs() < 0.05));
        let entry: Vec<_> = roads.roads.iter().filter(|r| r.to == road.from).collect();
        assert_eq!(entry.len(), 2);
        assert!(entry.iter().all(|r| r.line.last().unwrap().distance(road.line[0]) < 1e-6));
        assert!(roads.roads.iter().any(|r| r.from == road.to && r.line[0].distance(*road.line.last().unwrap()) < 1e-6));
    }
    assert!((bridges[0].line[0].y - bridges[1].line[0].y).abs() > 15.);
}

#[test]
fn motorway_divider_placement_follows_the_mapped_direction() {
    for (tag, shift) in [
        ("right_of:1", -1.875), ("left_of:2", -1.875), ("right_of:2", 1.875),
        ("middle_of:2", 0.), ("middle_of:4", 0.), ("right_of:0", 0.), ("transition", 0.),
    ] {
        for dir in ["yes", "-1"] {
            let mut place = Place::new(flat);
            place.way(&format!("highway=motorway lanes=3 oneway={dir} placement={tag}"), &[[-75., 0.], [0., 0.], [75., 0.]]);
            let (roads, _) = place.build();
            let r = &roads.roads[0];
            let p = r.line.iter().find(|p| p.x.abs() < 0.01).unwrap();
            assert!((p.y - shift).abs() < 0.01, "{dir} {tag}: {p}");
        }
    }
}

#[test]
fn keep_both_arms_of_a_shallow_exit_above_the_crossing_street() {
    // The street ends under the ramp. Its path crosses only one axis,
    // but the motorway still shares most of the ramp's deck here.
    let mut place = Place::new(flat);
    place.way("highway=motorway lanes=3 bridge=yes layer=1", &[[-160., 0.], [0., 0.]])
        .way("highway=motorway lanes=2 bridge=yes layer=1", &[[0., 0.], [160., 0.]])
        .way("highway=motorway_link lanes=1 bridge=yes layer=1", &[[0., 0.], [70., 8.75], [160., 25.]])
        .way("highway=motorway lanes=3", &[[-260., 0.], [-160., 0.]])
        .way("highway=motorway lanes=2", &[[160., 0.], [260., 0.]])
        .way("highway=motorway_link lanes=1", &[[160., 25.], [260., 25.]])
        .way("highway=secondary width=5", &[[28., 1.5], [28., 110.]]);
    let (roads, ground) = place.build();
    check_motorway_grades(&roads);
    let p = P::new(28., 3.5);
    let mut heights = roads.decks.iter().map(|d| d.height(p));
    let (a, b) = (heights.next().unwrap(), heights.next().unwrap());
    assert!(a.min(b) - ground.floor(p) > 4.7, "the bridge sank to {a}, {b}");
    assert!((a - b).abs() < 0.1, "the shared deck has a step: {a}, {b}");
}

#[test]
fn side_by_side_abutments_preserve_the_grade_of_the_whole_viaduct() {
    let mut place = Place::new(|p| 400. + (p.y * 0.35).clamp(-3., 3.));
    place.way("highway=motorway lanes=2", &[[-220., 0.], [-120., 0.]])
        .way("highway=motorway bridge=yes lanes=2 layer=1", &[[-120., 0.], [0., 0.]])
        .way("highway=secondary", &[[-35., -110.], [-35., 110.]]);
    for sign in [-1., 1.] {
        let end = [25., 2.35 * sign];
        place.way("highway=motorway_link bridge=yes lanes=1 layer=1", &[[0., 0.], end])
            .way("highway=motorway_link lanes=1", &[end, [120., 16. * sign]]);
    }
    let (roads, _) = place.build();
    check_motorway_grades(&roads);
}
