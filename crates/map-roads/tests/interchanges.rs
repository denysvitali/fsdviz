//! Interchange geometry, in the synthetic Zurich frame.
#[path = "roads/place.rs"]
mod place;

use map_core::{geom, Country, Frame, Geometry, Photo, Roads, Structure, P};
use map_format::TileId;
use place::{check, Place};

/// The two arms face east, for either flow. A map edit splits the ramp
/// before the gore and the main carriageway at a different station.
fn fork(merge: bool, side: f64, bridge: bool) -> Place {
    let mut place = Place::new(|p| 400. + 0.045 * p.x);
    let direction = if merge { "-1" } else { "yes" };
    let stem = "highway=motorway lanes=3 width=10.5";
    let span = if bridge { "bridge=yes layer=1" } else { "" };
    place.way(&format!("{stem} oneway={direction}"), &[[-160., 0.], [-70., 0.]])
        .way(&format!("{stem} oneway={direction} {span}"), &[[-70., 0.], [0., 0.]]);
    for [a, b] in [[0., 18.], [18., 120.]] {
        place.way(&format!("highway=motorway lanes=2 width=7 oneway={direction}"), &[[a, 0.], [b, 0.]]);
    }
    for [a, b] in [[0., 8.], [8., 27.], [27., 120.]] {
        place.way(&format!("highway=motorway_link lanes=1 width=4 oneway={direction}"), &[[a, side * 0.15 * a], [b, side * 0.15 * b]]);
    }
    place
}

fn section(roads: &Roads, x: f64) -> Vec<[f64; 2]> {
    let line = [P::new(x, -15.), P::new(x, 15.)];
    let mut pieces: Vec<_> = roads.asphalt.clip(&line, true).into_iter().map(|l| [l[0].y, l.last().unwrap().y]).collect();
    pieces.sort_by(|a, b| a[0].total_cmp(&b[0]));
    pieces
}

#[test]
fn shallow_splits_and_joins_have_a_rounded_nose_and_keep_the_gore_open() {
    for (country, merge, side) in [
        (Country::CH, false, -1.), (Country::IT, true, 1.),
        (Country::AT, false, 1.), (Country::SI, true, -1.),
    ] {
        let place = fork(merge, side, false);
        let mut inputs = place.inputs_for(place.frame);
        inputs.country = country;
        let (roads, ground) = map_roads::build(&inputs);
        check(&roads, &ground);
        // The two ribbons separate 37 m from the junction. No grass
        // needle where the gap would be under a metre wide.
        for x in [1., 8., 19., 36., 40., 42.] {
            assert_eq!(section(&roads, x).len(), 1, "{country:?} at {x} m");
        }
        // Once clear of the nose, both carriageways have their own
        // tagged width and nothing raised has been invented between them.
        for x in [52., 70.] {
            let spans = section(&roads, x);
            assert_eq!(spans.len(), 2, "{country:?} at {x} m");
            let width: f64 = spans.iter().map(|[a, b]| b - a).sum();
            assert!((width - (7. + 4. * 1_f64.hypot(0.15))).abs() < 0.02, "{spans:?}");
        }
        assert!(roads.island.is_empty() && roads.sidewalk.is_empty());
    }
}

#[test]
fn a_wide_bridge_meets_both_ramp_approaches_on_a_grade() {
    for (merge, side) in [(false, -1.), (true, 1.)] {
        let (roads, ground) = fork(merge, side, true).build();
        let deck = &roads.decks[0];
        assert_eq!(deck.structure, Structure::Bridge);
        for sign in [-1., 1.] {
            assert!(deck.asphalt.contains(P::new(-0.1, sign * 5.2)));
            for x in [0.1, 1., 2., 3., 4.] {
                let p = P::new(x, sign * (5.2 - 0.1 * x));
                assert!(roads.asphalt.contains(p), "dropped deck edge at {p}");
                assert!((ground.floor(p) - deck.height(P::ZERO)).abs() < 0.35);
            }
        }
        // No semicircle of ground paving underneath the span.
        assert!(!roads.asphalt.contains(P::new(-1., 0.)));
        for road in roads.roads.iter().filter(|r| r.structure == Structure::Ground) {
            for segment in road.line.windows(2) {
                let (p, along) = geom::at(segment, geom::length(segment) / 2.).unwrap();
                for offset in [-0.48, 0.48] {
                    assert!(roads.asphalt.contains(p + along.perp() * offset * road.width));
                }
            }
        }
    }
}

#[test]
fn an_auxiliary_lane_opens_without_a_slit_across_the_curve() {
    for (side, bridge) in [(1., false), (-1., true)] {
        let mut place = Place::new(|p| 400. + 0.03 * p.x);
        let span = if bridge { "bridge=yes layer=1" } else { "" };
        place.way("highway=motorway lanes=2 width=7", &[[-100., 0.], [0., 0.]])
            .way(&format!("highway=motorway lanes=3 width=10.5 {span}"), &[[0., 0.], [80., side * 1.2]])
            .way("highway=motorway lanes=2 width=7", &[[80., side * 1.2], [180., side * 2.7]])
            .way("highway=motorway_link lanes=1 width=4", &[[80., side * 1.2], [180., -side * 14.]]);
        let (roads, _) = place.build();
        let surface = if bridge {
            assert!(!roads.asphalt.contains(P::new(1., 0.)));
            roads.asphalt.or(&roads.decks[0].asphalt)
        } else { roads.asphalt };
        for y in [1., 3., 4.9] {
            let across = [-0.25, 0.25].map(|x| P::new(x, -side * y));
            let gaps = surface.clip(&across, false);
            assert!(gaps.is_empty(), "bridge={bridge}, offset={y}, gaps={gaps:?}");
        }
    }
}

#[test]
fn a_surveyed_merge_keeps_the_whole_flare_but_not_a_separate_path() {
    let mut place = Place::new(|_| 400.);
    place.way("highway=motorway lanes=3 width=10.5", &[[0., 0.], [-120., 0.]])
        .way("highway=motorway lanes=2 width=7", &[[130., 0.], [0., 0.]])
        .way("highway=motorway_link width=4", &[[130., 15.], [80., 4.], [12., 0.6], [0., 0.]])
        .area("survey:surface=road", &[[-85., -4.], [80., -4.], [80., 6.], [52., 9.5], [-35., 9.5], [-85., 6.]])
        // Even if the road inventory includes the adjoining path and
        // pavement as one piece, the surveyed sidewalk separates them.
        .area("survey:surface=road", &[[22., -4.], [60., -4.], [60., -9.], [22., -9.]])
        .area("survey:surface=walk", &[[21., -4.], [61., -4.], [61., -7.], [21., -7.]])
        .area("survey:surface=island", &[[36., 8.], [48., 8.], [48., 9.], [36., 9.]]);
    let (roads, _) = place.build();
    for x in [-30., -15., 0., 15., 30., 45.] {
        assert!(roads.asphalt.contains(P::new(x, 9.4)), "clipped kerb at {x}");
        assert!(!roads.asphalt.contains(P::new(x, 9.6)));
    }
    assert!(roads.island.contains(P::new(40., 8.5)));
    assert!(roads.sidewalk.contains(P::new(40., -5.)));
    assert!(!roads.asphalt.contains(P::new(40., -8.)));
}

#[test]
fn the_taper_ends_before_a_tight_turn() {
    let mut place = Place::new(|_| 400.);
    place.way("highway=motorway_link lanes=4 width=14", &[[-80., 0.], [0., 0.]])
        .way("highway=motorway_link lanes=3 width=10.5", &[[0., 0.], [80., 0.]])
        .way("highway=motorway_link width=4", &[[0., 0.], [7., -4.], [13., -5.], [17., -7.], [19., -11.], [20., -17.], [20., -80.]]);
    let (roads, _) = place.build();
    assert!(roads.asphalt.contains(P::new(1., -6.8)));
    assert!(!roads.asphalt.contains(P::new(14., -13.)));
    assert!(roads.asphalt.contains(P::new(19., -13.)));
}

#[test]
fn a_long_parallel_strip_between_ramps_stays_open() {
    let mut place = Place::new(|_| 400.);
    place.way("highway=trunk lanes=3 width=10.5 oneway=yes ref=A", &[[-90., 0.], [0., 0.]])
        .way("highway=trunk lanes=2 width=7 oneway=yes ref=A", &[[0., 0.], [120., 0.]])
        .way("highway=trunk_link width=4 oneway=yes ref=A", &[[0., 0.], [12., -4.], [23., -6.1], [57., -6.1], [110., -10.]]);
    let (roads, _) = place.build();
    for x in [36., 45., 54., 67.] {
        let p = P::new(x, -3.8);
        assert!(!roads.asphalt.contains(p) && !roads.island.contains(p), "{p}");
    }
}

#[test]
fn the_nose_uses_the_facing_shoulder_and_leaves_the_through_lanes_alone() {
    for direction in ["yes", "-1"] {
        let mut place = Place::new(|_| 400.);
        let main = format!("highway=motorway lanes=2 oneway={direction}");
        let side = if direction == "yes" { -1. } else { 1. };
        place.way(&main, &[[-120., 0.], [0., 0.]])
            .way(&main, &[[0., 0.], [120., 0.]])
            .way(&format!("highway=motorway_link oneway={direction}"), &[[0., 0.], [120., side * 18.]]);
        let (roads, _) = place.build();
        for r in roads.roads.iter().filter(|r| r.class == "motorway") {
            assert_eq!(r.lanes, 2);
            assert!((r.width - 7.5).abs() < 0.01);
        }
        // 3.75 m half width + 2.5 m hard shoulder + 2 m of ramp.
        assert_eq!(section(&roads, 60.).len(), 1);
        assert_eq!(section(&roads, 74.).len(), 2);
        assert!(!roads.asphalt.contains(P::new(60., -side * 4.3)));
        assert!(!roads.asphalt.contains(P::new(74., side * 6.3)));
    }
}

#[test]
fn a_nose_cannot_reach_past_a_change_of_road_or_surveyed_kerb() {
    let tip = P::new(42., -3.85);
    for (key, value) in [
        ("layer", "1"), ("oneway", "-1"), ("bridge", "yes"), ("tunnel", "yes"),
        ("width", "3.7"), ("highway", "trunk_link"),
    ] {
        let mut place = fork(false, -1., false);
        place.features.last_mut().unwrap().tags.insert(key.into(), value.into());
        let (roads, _) = place.build();
        assert!(!roads.asphalt.contains(tip), "{key}={value}");
    }
    let mut place = fork(false, -1., false);
    place.area("survey:surface=road", &[[30., -3.5], [80., -3.5], [80., 3.5], [30., 3.5]]);
    let (roads, _) = place.build();
    assert!(!roads.asphalt.contains(tip));
}

#[test]
fn a_mapped_splitter_wins_over_the_nose_only_on_its_own_level() {
    let point = P::new(42., -3.85);
    for (extra, raised, paved) in [
        ("", true, false), ("landuse=grass", true, false),
        ("layer=1", false, true), ("bridge=yes", false, true),
        ("traffic_island=painted", false, true), ("kerb=flush", false, true),
    ] {
        let mut place = fork(false, -1., false);
        place.area(&format!("area:highway=traffic_island {extra}"), &[[40., -3.7], [51., -3.7], [51., -5.35]]);
        let (roads, _) = place.build();
        assert_eq!(roads.island.contains(point), raised, "{extra}");
        assert_eq!(roads.asphalt.contains(point), paved, "{extra}");
        assert!(roads.asphalt.contains(P::new(39.8, -3.7)));
        if raised { assert!((roads.island.area() - 11. * 1.65 / 2.).abs() < 0.01); }
    }
}

#[test]
fn a_small_kerbed_nose_survives_cleanup_without_cutting_the_lane() {
    for (y, area) in [(-3.6, 1.6), (-2., 0.675)] {
        let mut place = fork(true, -1., false);
        place.area("area:highway=traffic_island kerb=raised", &[[40., y], [44., y], [44., -4.4]]);
        let (roads, _) = place.build();
        assert!((roads.island.area() - area).abs() < 0.01, "{y} {:?}", roads.island);
        assert!(roads.island.contains(P::new(43.6, -3.9)));
        assert!(!roads.asphalt.contains(P::new(43.6, -3.9)));
        assert!(roads.asphalt.contains(P::new(43., -3.4)));
        assert!(!roads.island.contains(P::new(43., -3.4)));
    }
}

#[test]
fn mapped_rails_bound_the_taper_and_the_nose_but_cannot_cut_into_lanes() {
    for layer in [0, 1] {
        let mut place = fork(false, -1., false);
        place.way(&format!("barrier=guard_rail layer={layer}"), &[[-18., 4.1], [30., 4.1]])
            .way(&format!("barrier=jersey_barrier layer={layer}"), &[[41., -3.85], [64., -3.85]]);
        let (roads, _) = place.build();
        assert!(roads.asphalt.contains(P::new(-1., 5.1)));
        for x in [1., 3., 6.] {
            assert!(roads.asphalt.contains(P::new(x, 4.05)));
            assert_eq!(roads.asphalt.contains(P::new(x, 4.15)), layer == 1);
        }
        assert_eq!(roads.asphalt.contains(P::new(42., -3.85)), layer == 1);
        assert!(roads.island.is_empty());
    }
    // The first rail post can fall between two taper samples.
    let mut place = fork(false, -1., false);
    place.way("barrier=guard_rail", &[[8., 4.1], [35., 4.1]]);
    let (roads, _) = place.build();
    assert!(roads.asphalt.contains(P::new(2., 4.9)));
    assert!(roads.asphalt.contains(P::new(8., 4.05)));
    assert!(!roads.asphalt.contains(P::new(8., 4.15)));
}

#[test]
fn only_repeated_stripes_across_the_gap_extend_the_paved_tip() {
    let place = fork(false, -1., false);
    let mut inputs = place.inputs_for(place.frame);
    for kind in ["hatch", "diagonal", "one stripe", "edge", "one track", "hole", "grass"] {
        // Ten centimetres per pixel. The diagonal bars end at 55 m.
        let pixels: Vec<_> = (0..160).flat_map(|row| (0..400).map(move |col| {
            let (x, y) = (30. + f64::from(col) / 10., -12. + f64::from(row) / 10.);
            let u = x + if kind == "diagonal" { 1.75 } else { 0.6 } * (y + 4.5);
            let diagonal = (43. ..55.6).contains(&u) && (u - 43.) % 3. < 0.55;
            let in_gap = y < -3.4 && y > 1.9 - 0.15 * x;
            if kind == "hole" && (47. ..49.).contains(&x) { return [0; 3]; }
            let bright = match kind {
                "edge" => (y + 3.7).abs() < 0.2,
                "one stripe" => (54. ..54.5).contains(&u),
                "one track" => diagonal && (y + 0.075 * x + 0.75).abs() < 0.12,
                _ => diagonal,
            };
            if in_gap && bright { [230; 3] } else if kind == "grass" && in_gap { [85, 142, 86] } else { [120; 3] }
        })).collect();
        inputs.photo = Some(Photo::new(400, &pixels, P::new(-300., 120.), glam::DMat2::from_diagonal(P::splat(10.)), 0.1, 0));
        let (roads, _) = map_roads::build(&inputs);
        assert_eq!(section(&roads, 53.).len(), if matches!(kind, "hatch" | "diagonal") { 1 } else { 2 }, "{kind}");
        assert_eq!(section(&roads, 61.).len(), 2, "{kind}");
        assert!(roads.island.is_empty());
        if kind == "hatch" {
            // The same aerial bars on a crossing deck say nothing about
            // the surface between the two roads underneath it.
            let mut crossing = fork(false, -1., false);
            crossing.way("highway=primary bridge=yes layer=1 width=18 lanes=4", &[[49., -90.], [49., 90.]]);
            let mut under = crossing.inputs_for(crossing.frame);
            under.photo = inputs.photo.take();
            let (roads, _) = map_roads::build(&under);
            assert!(roads.decks[0].asphalt.contains(P::new(53., -4.4)));
            assert_eq!(section(&roads, 53.).len(), 2, "hatching above the ramp");
        }
    }
}

#[test]
fn adjacent_rows_agree_on_the_nose() {
    let mut place = fork(true, -1., false);
    let a = place.frame;
    let b = Frame::new(TileId { y: a.tile.y + 1, ..a.tile });
    // Only the southern unit sees the distant exit.
    place.way("highway=motorway lanes=2 width=7 oneway=-1", &[[120., 0.], [320., 0.]])
        .way("highway=motorway_link oneway=-1", &[[320., 0.], [390., -30.]]);
    for f in &mut place.features {
        let Geometry::Line(line) = &mut f.geometry else { unreachable!() };
        for (_, p) in line { *p = P::new(p.y, 42. - a.side / 2. - p.x); }
    }
    let [north, south] = [a, b].map(|f| place.inputs_for(f));
    assert!(north.features.len() < south.features.len());
    let [ra, rb] = [north, south].map(|i| map_roads::build(&i).0);
    for x in [39., 42., 48., 52.] {
        let line = [-14., 6.].map(|y| P::new(y, 42. - a.side / 2. - x));
        let across = line.map(|p| { let (lat, lon) = a.unproject(p); b.project(lat, lon) });
        let spans = |roads: &Roads, l: &[P]| {
            let mut ends: Vec<_> = roads.asphalt.clip(l, true).into_iter().flatten().map(|p| (p.x - l[0].x) / geom::length(l)).collect();
            ends.sort_by(f64::total_cmp);
            ends
        };
        let (u, v) = (spans(&ra, &line), spans(&rb, &across));
        assert_eq!(u.len(), if x <= 42. { 2 } else { 4 });
        assert_eq!(u.len(), v.len());
        assert!(u.iter().zip(&v).all(|(p, q)| (p - q).abs() * 20. < 0.005), "{x} m {u:?} {v:?}");
    }
}
