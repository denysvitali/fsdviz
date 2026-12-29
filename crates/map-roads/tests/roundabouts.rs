//! Circulating lanes and the ground they enclose, in the synthetic town.
#[path = "roads/place.rs"]
mod place;

use map_core::{geom, Country, Frame, Geometry, Polygon, Roads, Shape, P};
use map_format::TileId;
use place::Place;
use std::f64::consts::{PI, TAU};

const RING: &str = "highway=secondary junction=roundabout width=6";

fn oval(centre: P, x: f64, y: f64, count: usize) -> Vec<[f64; 2]> {
    (0..=count).map(|i| (centre + P::from_angle(TAU * (i % count) as f64 / count as f64) * P::new(x, y)).to_array()).collect()
}

fn town() -> Place {
    Place::new(|_| 400.)
}

fn check_lanes(out: &Roads) {
    for r in &out.roads {
        let lane = geom::stroke(&r.line, r.width - 0.1, geom::Cap::Butt);
        assert!(lane.minus(&out.asphalt).area() < 0.01);
        assert!(lane.and(&out.island).is_empty());
    }
}

fn annulus(place: &mut Place, tags: &str, outside: &[[f64; 2]], inside: &[[f64; 2]]) -> (Shape, Polygon) {
    place.area(tags, outside);
    let Geometry::Area(p) = &mut place.features.last_mut().unwrap().geometry else { unreachable!() };
    let inner = Polygon::new(vec![inside.iter().copied().map(P::from).collect()]);
    *p = Polygon::new(vec![p.rings[0].clone(), inner.rings[0].clone()]);
    (p.clone().into(), inner)
}

#[test]
fn short_splits_and_small_breaks_keep_the_full_running_width() {
    // One way per chord, with two short gaps. Neither the middle nor the
    // outside of a joint can depend on which way appeared first.
    let ring = oval(P::ZERO, 16., 10., 48);
    let mut place = town();
    for k in (0..48).rev() {
        if k == 0 || k == 24 { continue; }
        if k % 2 == 0 {
            place.way(RING, &ring[k..=k + 1]);
        } else {
            place.way(&format!("{RING} oneway=-1"), &[ring[k + 1], ring[k]]);
        }
    }
    place.way("highway=primary width=11", &[ring[12], [0., 65.]])
        .way("highway=primary width=11", &[ring[36], [0., -65.]]);
    let (out, _) = place.build();
    assert_eq!(out.island.0.len(), 1);
    assert!(out.island.contains(P::ZERO) && out.island.contains(P::new(12.6, 0.)));
    for w in ring.windows(2) {
        let (a, b) = (P::from(w[0]), P::from(w[1]));
        let p = (a + b) / 2.;
        for offset in [-2.85, 0., 2.85] {
            let q = p + (b - a).normalize().perp() * offset;
            assert!(out.asphalt.contains(q) && !out.island.contains(q), "gap at {q}");
        }
    }
}

#[test]
fn a_short_one_way_link_completes_the_ring_without_changing_its_width() {
    let ring = oval(P::ZERO, 12., 10., 24);
    let mut place = town();
    for k in [0, 12] {
        place.way(RING, &ring[k..=k + 10])
            .way("highway=secondary oneway=yes width=7", &ring[k + 10..=k + 12]);
    }
    let (out, _) = place.build();
    assert!(out.island.contains(P::ZERO));
    check_lanes(&out);
}

#[test]
fn an_open_arc_does_not_turn_a_city_block_into_an_island() {
    let ring = oval(P::ZERO, 18., 15., 24);
    let mut place = town();
    place.way(RING, &ring[..=18]).way("highway=residential width=5", &ring[18..]);
    let (out, _) = place.build();
    assert!(out.island.is_empty());
    assert!(!out.asphalt.contains(P::ZERO));
}

#[test]
fn a_traversable_centre_stays_at_road_level() {
    let ring = oval(P::ZERO, 8., 8., 20);
    for node in [Some([0., 0.]), Some(ring[0]), None] {
        let mut place = town();
        place.way(RING, &ring[..=12]);
        if let Some([x, y]) = node {
            place.way(RING, &ring[12..]).node("highway=mini_roundabout", x, y);
        } else {
            place.way(&format!("{RING} central_island:traversable=yes"), &ring[12..]);
        }
        let (out, _) = place.build();
        assert!(out.island.is_empty() && out.asphalt.contains(P::ZERO));
    }
}

#[test]
fn the_survey_can_put_the_inner_kerb_far_from_the_middle_or_omit_it() {
    let ring = oval(P::ZERO, 17., 14., 24);
    let inner = oval(P::new(-6., 0.), 3., 4., 32);
    let outer = oval(P::ZERO, 20., 17., 48);
    for hole in [true, false] {
        let mut place = town();
        place.way(RING, &ring).area("area:highway=traffic_island", &oval(P::ZERO, 7., 7., 20));
        let measured = if hole {
            Some(annulus(&mut place, "survey:surface=road", &outer, &inner).1)
        } else {
            place.area("survey:surface=road", &outer);
            None
        };
        let (out, _) = place.build();
        assert!(out.asphalt.contains(P::ZERO));
        if let Some(measured) = measured {
            assert!((out.island.area() - measured.area()).abs() < 0.01);
            assert!(out.island.contains(measured.centroid()));
        } else {
            assert!(out.island.is_empty());
        }
    }
}

#[test]
fn a_mapped_road_through_the_ring_stays_open() {
    let mut place = town();
    let ring = oval(P::ZERO, 19., 14., 24);
    place.way(RING, &ring).way("highway=busway width=7", &[[-60., 0.], ring[12], ring[0], [60., 0.]]);
    let (out, _) = place.build();
    let corridor = Shape::from(Polygon::rectangle([P::new(-21., -3.4), P::new(21., 3.4)]));
    assert!(corridor.minus(&out.asphalt).area() < 0.01);
    assert!(out.island.and(&corridor).is_empty());
    assert!(out.island.contains(P::new(0., 8.)) && out.island.contains(P::new(0., -8.)));
}

#[test]
fn wide_approaches_do_not_sweep_out_the_inner_kerb_of_a_small_circle() {
    let ring = oval(P::ZERO, 6., 6., 12);
    let mut place = town();
    for i in [0, 4, 8] {
        place.way("highway=primary junction=roundabout width=6", &ring[i..=i + 4])
            .way("highway=primary width=10", &[ring[i], (P::from(ring[i]) * 8.).to_array()]);
    }
    let mut inputs = place.inputs_for(place.frame);
    for country in [Country::CH, Country::IT, Country::AT, Country::SI] {
        inputs.country = country;
        let (out, _) = map_roads::build(&inputs);
        assert!((out.island.area() - 9. * PI).abs() < 2., "{country:?} {}", out.island.area());
        assert!(out.island.contains(P::ZERO));
    }
}

#[test]
fn a_tight_entry_cannot_cut_a_hole_in_a_lane() {
    let mut place = town();
    let ring = oval(P::ZERO, 21., 21., 24);
    // A return that doubles back on itself can cancel part of the lane
    // when the polygons are merged by winding number.
    place.way("highway=primary junction=roundabout width=5.5", &ring)
        .way("highway=primary width=3.4 oneway=yes", &[[42., 12.], [32., 6.], [27., -6.], ring[0]]);
    let (out, _) = place.build();
    check_lanes(&out);
}

#[test]
fn a_nearby_crossing_has_room_for_only_one_half_of_its_refuge() {
    let mut place = town();
    let ring = oval(P::ZERO, 11., 11., 24);
    place.way(RING, &ring)
        .way("highway=primary width=7", &[ring[0], [16.25, 0.], [60., 0.]])
        .node("highway=crossing crossing:island=yes", 16.25, 0.);
    let (out, _) = place.build();
    assert!(out.asphalt.contains(P::new(13., 0.)) && out.island.contains(P::new(19., 0.)));
    assert_eq!(out.island.0.len(), 2);
}

#[test]
fn close_but_unconnected_ends_on_different_levels_stay_open() {
    let ring = oval(P::ZERO, 12., 12., 48);
    let mut place = town();
    place.way(RING, &ring[..=23]).way(&format!("{RING} layer=1"), &ring[24..=47]);
    let (out, _) = place.build();
    assert!(out.island.is_empty());
    assert!(!out.asphalt.contains((P::from(ring[23]) + P::from(ring[24])) / 2.));
}

#[test]
fn ambiguous_ends_do_not_create_a_connection() {
    let ring = oval(P::ZERO, 12., 12., 48);
    let mut place = town();
    // Two possible continuations, both close and pointing along the gap.
    place.way(RING, &ring[..=47]).way(RING, &[[12.45, -0.1], [12.25, 4.]]);
    let (out, _) = place.build();
    assert!(out.island.is_empty());
    assert!(!out.asphalt.contains(P::new(12., -0.8)));
}

#[test]
fn only_a_short_apron_can_be_inferred_from_a_mapped_island() {
    let ring = oval(P::ZERO, 14., 13., 32);
    for r in [9., 2.] {
        let mut place = town();
        let island = oval(P::new(0.5, 0.), r, r, 20);
        place.way(RING, &ring).area("area:highway=traffic_island", &island);
        let (out, _) = place.build();
        let expected = Polygon::new(vec![island.into_iter().map(P::from).collect()]);
        assert!((out.island.area() - expected.area()).abs() < 0.01);
        assert_eq!(out.asphalt.contains(P::new(10., 0.)), r == 9.);
    }
}

#[test]
fn adjacent_units_agree_on_a_split_ring_with_a_short_break() {
    let mut place = town();
    let a = place.frame;
    let b = Frame::new(TileId { y: a.tile.y - 1, ..a.tile });
    let centre = P::new(0., a.side / 2.);
    let ring = oval(centre, 17., 12., 48);
    for i in 1..48 { place.way(RING, &ring[i..=i + 1]); }
    // Only one unit sees this extra arc.
    place.way(RING, &oval(centre + P::new(0., 400.), 8., 8., 16)[..8]);
    let build = |frame| map_roads::build(&place.inputs_for(frame)).0;
    let (south, north) = (build(a), build(b));
    let offset = |p| { let (lat, lon) = a.unproject(p); b.project(lat, lon) };
    for x in -100..=100 {
        let p = centre + P::new((x as f64 + 0.5) / 4., 0.);
        assert_eq!(south.asphalt.contains(p), north.asphalt.contains(offset(p)));
        assert_eq!(south.island.contains(p), north.island.contains(offset(p)));
    }
    assert!(south.island.contains(centre));
}

#[test]
fn the_middle_of_a_concave_ring_need_not_contain_its_centroid() {
    let mut place = town();
    // A horseshoe. The bay at the origin lies outside the circuit.
    let arc = |i: i32, radius: f64| (P::from_angle(f64::from(i) * PI / 24.) * radius).to_array();
    let ring: Vec<_> = (0..=36).map(|i| arc(i, 32.)).chain((0..=36).rev().map(|i| arc(i, 18.)))
        .chain([arc(0, 32.)]).collect();
    for arc in ring.windows(2) { place.way(RING, arc); }
    place.node("highway=mini_roundabout", 0., 0.);
    let (out, _) = place.build();
    assert!(out.island.contains(P::new(-25., 0.)) && out.island.contains(P::new(0., 25.)));
    assert!(!out.island.contains(P::ZERO) && !out.asphalt.contains(P::ZERO));
}

#[test]
fn a_surveyed_walk_or_kerb_off_to_one_side_keeps_its_outline() {
    let ring = oval(P::ZERO, 15., 14., 28);
    let patch = [[-9., -1.], [-7., -2.], [-7., 3.], [-9., 2.]];
    for kind in ["walk", "island"] {
        let mut place = town();
        place.way(RING, &ring).area(&format!("survey:surface={kind}"), &patch);
        let (out, _) = place.build();
        let expected = Shape::from(Polygon::new(vec![patch.into_iter().map(P::from).collect()]));
        let shape = if kind == "walk" { &out.sidewalk } else { &out.island };
        assert!(expected.minus(shape).area() < 0.01);
        assert!(out.island.minus(&expected).is_empty());
        assert!(!out.asphalt.contains(P::ZERO));
    }
}

#[test]
fn a_painted_island_is_pavement() {
    for radius in [5., 2.] {
        let mut place = town();
        place.way(RING, &oval(P::ZERO, 9., 9., 20))
            .area("area:highway=traffic_island traffic_calming=painted_island", &oval(P::ZERO, radius, radius, 20));
        let (out, _) = place.build();
        assert!(out.island.is_empty() && out.asphalt.contains(P::ZERO));
    }
}

#[test]
fn a_mapped_road_area_widens_the_ring_only_at_the_same_level() {
    let ring = oval(P::ZERO, 13., 12., 28);
    let boundary = oval(P::ZERO, 17.5, 16., 40);
    let inner = oval(P::new(1., 0.), 6., 5., 28);
    for layer in [0, 1] {
        let mut place = town();
        place.way(RING, &ring);
        let (mapped, _) = annulus(&mut place, &format!("area:highway=secondary layer={layer}"), &boundary, &inner);
        let (out, _) = place.build();
        if layer == 0 {
            assert!(mapped.minus(&out.asphalt).area() < 0.02);
            assert!(mapped.and(&out.island).is_empty());
        } else {
            assert!(out.island.contains(P::new(-7., 0.)) && !out.asphalt.contains(P::new(17., 0.)));
        }
        assert!(out.island.contains(P::ZERO));
    }
}

#[test]
fn an_island_cannot_clip_a_parallel_circulating_lane() {
    let ring = oval(P::ZERO, 17., 17., 32);
    let mut place = town();
    let outer: Vec<_> = ring.iter().take(17).enumerate().map(|(k, &p)| {
        let offset = 5. * (PI * k as f64 / 16.).sin();
        (P::from(p) * (1. + offset / 17.)).to_array()
    }).collect();
    place.way(RING, &ring)
        .way("highway=secondary junction=roundabout roundabout=turbo width=5", &outer)
        .area("area:highway=traffic_island", &oval(P::ZERO, 14.5, 15.5, 28));
    let (out, _) = place.build();
    assert!(out.island.contains(P::ZERO));
    check_lanes(&out);
}

#[test]
fn a_small_surveyed_hole_survives_crumb_removal() {
    let mut place = town();
    place.way(RING, &oval(P::ZERO, 9., 9., 24));
    let (_, hole) = annulus(&mut place, "survey:surface=road", &oval(P::ZERO, 12., 12., 32), &oval(P::ZERO, 1., 1., 16));
    let (out, _) = place.build();
    assert!(out.asphalt.and(&hole.into()).is_empty());
    assert!(out.asphalt.contains(P::new(1.1, 0.)));
}
