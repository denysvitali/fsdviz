//! Long spans beside a hillside, in the synthetic Zurich frame.
use super::place::{check, frame, id, Place};
use super::{check_motorway_grades, height};
use map_core::{geom, Deck, Frame, Ground, Roads, Structure, P};
use map_format::TileId;
use std::collections::BTreeMap;

// The shelf is about 30 m before the edge of the Zurich tile.
const SHELF: f64 = 800.;
// Offsets along the tile boundary, just inside the skew 7.5 m carriageway.
const ACROSS: [f64; 3] = [-4.15, 0., 4.15];

// The valley runs diagonally past the edge. The abutments give the
// two carriageways the same shallow climb above it.
fn grade(x: f64) -> f64 {
    430. + 0.02 * x
}

fn valley(x: f64, y: f64, setback: f64) -> f64 {
    let drop = ((1280. - x.abs()) * 0.22).clamp(0., 30.);
    let shelf = 1.5 + ((x.abs() - 24.) * 0.17).max(0.);
    let hillside = (y - 0.5 * x - setback).max(0.) * 0.85;
    grade(x) - drop.min(shelf) + hillside
}

fn check_approach(deck: &Deck, roads: &Roads, ground: &Ground, along: impl Fn(f64) -> P) {
    let end = along(1400.);
    let lane = (along(1401.) - end).normalize().perp() * roads.roads[deck.roads[0]].width / 4.;
    for offset in [-lane, P::ZERO, lane] {
        assert!(deck.asphalt.contains(along(1399.9) + offset));
        assert!(roads.asphalt.contains(along(1400.1) + offset));
    }
    assert!((deck.height(end) - ground.floor(end)).abs() < 0.01, "step at {end}");
    let mut prev = end;
    for i in 1..=100 {
        let p = along(1400. + f64::from(i));
        let slope = (ground.floor(p) - ground.floor(prev)).abs() / p.distance(prev);
        assert!(slope < 0.1, "approach grade {slope} at {p}");
        prev = p;
    }
}

fn check_street(deck: &Deck, ground: &Ground, on: impl Fn(f64, f64) -> P) {
    // Both kerbs and the middle of the street, across the deck.
    for x in [-3.5, 0., 3.5] {
        for offset in ACROSS {
            let p = on(x, offset);
            assert!(deck.asphalt.contains(p));
            let gap = deck.height(p) - ground.floor(p);
            assert!((5. ..6.).contains(&gap), "{gap:.3} m over the street at {p}");
        }
    }
}

fn spans(axis: P, terrain: fn(P) -> f64, street: bool) {
    let here = frame();
    let next = if axis == P::X {
        TileId { x: here.tile.x + 1, ..here.tile }
    } else {
        TileId { y: here.tile.y + 1, ..here.tile }
    };
    let mut place = Place::new(terrain);
    let point = |x: f64, y: f64| (axis * (x + SHELF) + axis.perp() * y).to_array();
    let mut reference = BTreeMap::new();
    for dir in [-1., 1.] {
        let on = |s: f64| point(s * dir, (0.5 * s - 7.) * dir);
        let span = [-1400., -700., -50., 80., 700., 1400.].map(|s| {
            let [x, y] = on(s);
            reference.insert((Structure::Bridge, id(x, y)), grade(s * dir));
            [x, y]
        });
        // Each tile sees the whole 3 km way but only its own approach.
        place.way("highway=motorway lanes=2 oneway=yes", &[on(-1550.), on(-1400.)])
            .way("highway=motorway lanes=2 oneway=yes bridge=viaduct layer=1", &span)
            .way("highway=motorway lanes=2 oneway=yes", &[on(1400.), on(1550.)]);
    }
    if street {
        place.way("highway=secondary width=7", &[point(0., -80.), point(0., 80.)]);
    }
    let edge = here.side / 2. - SHELF;
    let units = [here, Frame::new(next)].map(|unit| {
        let mut inputs = place.inputs_for(unit);
        inputs.deck_heights = reference.clone();
        let (roads, ground) = map_roads::build(&inputs);
        check(&roads, &ground);
        check_motorway_grades(&roads);
        assert_eq!(roads.decks.len(), 2);
        (unit, roads, ground)
    });
    for side in [-7., 7.] {
        let [a, b] = units.each_ref().map(|(unit, roads, ground)| {
            let on = |x, offset| {
                let (lat, lon) = here.unproject(P::from(point(x, 0.5 * x + side + offset)));
                unit.project(lat, lon)
            };
            let deck = roads.decks.iter().find(|d| d.asphalt.contains(on(edge, 0.))).unwrap();
            let road = &roads.roads[deck.roads[0]];
            let sign = if *unit == here { -1. } else { 1. };
            check_approach(deck, roads, ground, |x| on(sign * x, 0.));
            if street { check_street(deck, ground, on); }
            for x in [150., 400., 900., 1400.].map(|x| x * sign) {
                let z = deck.height(on(x, 0.));
                assert!((z - grade(x)).abs() < 0.01, "off grade at {x} by {:.3} m", z - grade(x));
            }
            let samples = [-8., 0., 8.].map(|dx| {
                let x = edge + dx;
                let p = on(x, 0.);
                assert!(geom::project(&road.line, p).1 < 0.005);
                if !street { assert!((deck.height(p) - grade(x)).abs() < 0.01); }
                let surface = ACROSS.map(|offset| {
                    let q = on(x, offset);
                    assert!(deck.asphalt.contains(q));
                    deck.height(q)
                });
                (surface, height(road, p))
            });
            let [before, at, after] = samples.map(|(_, z)| z);
            let distance = on(edge, 0.).distance(on(edge + 8., 0.));
            let slopes = [(at - before) / distance, (after - at) / distance];
            assert!(slopes.iter().all(|s| s.abs() < 0.07), "steep grade at the seam {slopes:?}");
            assert!((slopes[0] - slopes[1]).abs() < 0.01, "kink at the seam {slopes:?}");
            samples
        });
        for ((deck, road), (other_deck, other_road)) in a.into_iter().zip(b) {
            for (z, other) in deck.into_iter().zip(other_deck) {
                assert!((z - other).abs() < 0.005, "deck heights {z} vs {other}");
            }
            assert!((road - other_road).abs() < 0.005, "road heights {road} vs {other_road}");
        }
    }
}

#[test]
fn long_viaducts_keep_their_grade_past_the_hillside() {
    // Beyond the first tile's ground grid, repeating its last column
    // along the oblique span would send the deck up the hillside.
    spans(P::X, |p| valley(p.x - SHELF, p.y, 28.), false);
}

#[test]
fn long_viaducts_clear_the_street_across_a_tile_row() {
    // The street on the shelf needs a real lift near the join.
    spans(P::NEG_Y, |p| valley(-p.y - SHELF, p.x, 50.), true);
}
