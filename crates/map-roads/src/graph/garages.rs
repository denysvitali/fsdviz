//! Circulation on a parking deck belongs to the building. Keep the original
//! ways in Inputs, but don't give them junctions, asphalt or tunnel mouths on
//! the street below.
use crate::tags;
use map_core::{geom, Feature, Geometry, Id, Inputs, Polygon, Shape, P};
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

fn garage(f: &Feature) -> Option<&Polygon> {
    let Geometry::Area(p) = &f.geometry else { return None };
    // A parking amenity can span several buildings and their access roads.
    // Require the structure itself, never the extent of the lot.
    if f.is("building:levels", "0") || f.is("location", "underground") { return None; }
    let kind = f.tag("building:part").filter(|&p| !matches!(p, "yes" | "no")).or_else(|| f.tag("building"));
    match (kind, f.tag("parking")) {
        (Some("parking" | "parking_garage"), None | Some("multi-storey")) => Some(p),
        (Some("yes" | "garage" | "garages"), Some("multi-storey")) => Some(p),
        _ => None,
    }
}

fn candidate(f: &Feature) -> bool {
    f.is("highway", "service")
        && matches!(f.tag("service"), None | Some("parking_aisle"))
        && matches!(f.tag("tunnel"), None | Some("yes" | "no"))
        && matches!(f.tag("bridge"), None | Some("yes" | "no"))
        && !["name", "ref", "junction", "cutting", "covered", "location"].iter().any(|k| tags::set(&f.tags, k))
        && !["access", "vehicle", "motor_vehicle", "motorcar"].iter().any(|k| matches!(f.tag(k), Some("yes" | "designated" | "permissive")))
        && !f.is("indoor", "no")
}

/// A one-way ramp winds around the void at a stair or lift core. The way
/// and the polygon arrive whole in every unit, even if the garage is longer
/// than the input margin. A parking entrance node at the far end may not.
fn spiral(garage: &Polygon, line: &[P], metre: f64) -> bool {
    garage.rings.iter().skip(1).any(|ring| {
        let [lo, hi] = geom::bounds(ring);
        let centre = (lo + hi) / 2.;
        // Only count the tight turn around the core, not a circuit
        // around an entire courtyard.
        let near = |p: P| p.distance(centre) < 15. * metre;
        geom::ring_contains(ring, centre) && line.windows(2).filter(|w| near(w[0]) && near(w[1]))
            .map(|w| (w[0] - centre).angle_to(w[1] - centre)).sum::<f64>().abs() > PI
    })
}

fn turn(line: &[P]) -> f64 {
    line.windows(3).map(|w| (w[1] - w[0]).angle_to(w[2] - w[1])).sum::<f64>().abs()
}

/// Allow a sub-metre difference between the tip of a short bore and the
/// traced door. Never bridge a gap in the middle, e.g. across a courtyard.
fn at_door(outside: &[Vec<P>], end: P, metre: f64) -> bool {
    matches!(outside, [gap] if geom::length(gap) <= 0.75 * metre
        && gap.iter().any(|p| p.distance(end) < 0.001 * metre))
}

pub(super) fn indoor(inputs: &Inputs) -> HashSet<Id> {
    let mut indoor = HashSet::new();
    let garages: Vec<_> = inputs.features.iter().filter_map(garage).collect();
    if garages.is_empty() { return indoor; }

    let mut usage = HashMap::<u64, usize>::new();
    let mut services = vec![];
    for f in inputs.features.iter().filter(|f| tags::drivable(&f.tags)) {
        let Geometry::Line(nodes) = &f.geometry else { continue };
        if nodes.len() < 2 || nodes.iter().any(|n| !n.1.is_finite()) { continue; }
        for &(id, _) in nodes { *usage.entry(id).or_default() += 1; }
        if candidate(f) { services.push((f, nodes)); }
    }
    for garage in garages {
        let bounds = garage.bounds();
        let footprint = Shape::from(garage.clone());
        let mut floors = HashSet::new();
        let mut ramps = HashSet::new();
        let mut branches = HashSet::new();
        let mut bends = HashMap::new();
        let mut returns = vec![];
        let mut stubs = vec![];
        let mut joints = vec![];
        for &(f, nodes) in &services {
            let first = nodes[0];
            let last = nodes[nodes.len() - 1];
            if !geom::overlaps(bounds, geom::bounds([&first.1, &last.1])) { continue; }
            let aisle = f.is("service", "parking_aisle");
            let deck = aisle && f.tag("level").and_then(|l| l.parse::<f64>().ok()).is_some_and(|l| l.is_finite() && l != 0.);
            let one_way = matches!(f.tag("oneway"), Some("yes" | "1" | "true" | "-1" | "reverse"));
            if !deck && !one_way { continue; }
            let line: Vec<_> = nodes.iter().map(|n| n.1).collect();
            let m = inputs.frame.metre(first.1);
            let pair = [first.0, last.0];
            let middle = &nodes[1..nodes.len() - 1];
            // Both checks matter. The way can leave the building between
            // two interior nodes, and clipping can return several pieces.
            let outside = footprint.clip(&line, false);
            let full = outside.is_empty() && !footprint.clip(&line, true).is_empty();
            let tunnel = f.is("tunnel", "yes");
            let bridge = f.is("bridge", "yes");
            if full && !bridge && !tunnel {
                if deck {
                    floors.extend(pair);
                    indoor.insert(f.id);
                    continue;
                }
                // Layer alone can mean an open road over a tunnel. Look
                // for a parking aisle making nearly a full turn inside.
                let raised = aisle && f.tag("layer").and_then(|l| l.parse::<i32>().ok()).is_some_and(|l| l > 0)
                    && turn(&line) > 1.5 * PI;
                if raised || spiral(garage, &line, m) {
                    indoor.insert(f.id);
                    ramps.extend(pair);
                    if raised { branches.extend(middle.iter().map(|n| n.0)); }
                    continue;
                }
            }
            // Only follow unbranched, short pieces, never a whole chain.
            if !one_way || middle.iter().any(|n| usage[&n.0] != 1) { continue; }
            let length = geom::length(&line) / m;
            let low = f.tag("maxheight").and_then(|h| tags::metres(h, 1.5, 2.6)).is_some();
            if length <= 30. && (bridge || tunnel) {
                for (inner, door) in [(first, last), (last, first)] {
                    if usage[&inner.0] != 2 { continue; }
                    if full || tunnel && length > 1.5 && at_door(&outside, door.1, m) {
                        stubs.push((f.id, inner.0, door.0, full && aisle && tunnel && low));
                    }
                }
            } else if full && length <= 30. && low {
                joints.push((f.id, pair));
            } else if length <= super::WHOLE / 2. {
                // Check at most two such lengths, within the input margin.
                if full && aisle && tunnel && turn(&line) > PI {
                    for n in pair { if usage[&n] == 2 { bends.insert(n, f.id); } }
                } else if deck && !bridge && !tunnel && pair.iter().all(|n| usage[n] == 2)
                    && garage.rings[0].contains(&first.1) && garage.rings[0].contains(&last.1)
                    && footprint.clip(&line, true).is_empty() && footprint.buffer(6. * m).clip(&line, false).is_empty() {
                    returns.push((f.id, pair));
                }
            }
        }
        // A bore or bridge attaches directly to a spiral. A low parking
        // aisle may also descend from an upper loop to a door.
        let mut ends = HashSet::new();
        for (id, inner, door, low) in stubs {
            if ramps.contains(&inner) || low && branches.contains(&inner) {
                indoor.insert(id);
                ends.insert(door);
            }
        }
        for (id, pair) in joints {
            if pair.iter().all(|n| usage[n] == 2 && ends.contains(n)) { indoor.insert(id); }
        }
        // A lower tunnel turning back to a mapped floor can be joined
        // directly, or by an elevated return hugging the same outer wall.
        // Keep the exit to the street, even when it carries that level too.
        for n in &floors {
            if let Some(id) = bends.get(n) { indoor.insert(*id); }
        }
        for (id, [a, b]) in returns {
            for (start, end) in [(a, b), (b, a)] {
                if !floors.contains(&start) { continue; }
                if let Some(bend) = bends.get(&end) {
                    indoor.insert(*bend);
                    indoor.insert(id);
                } else if floors.contains(&end) {
                    indoor.insert(id);
                }
            }
        }
    }
    indoor
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph;
    use map_core::{fixture, Evidence, Frame, Kind, Structure};

    fn add(inputs: &mut Inputs, text: &str, geometry: Geometry) -> Id {
        let id = Id::new(Kind::OsmWay, inputs.features.len() as u64 + 1);
        let tags = text.split_whitespace().filter_map(|s| s.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
        inputs.features.push(Feature { id, source: 0, evidence: Evidence::Mapped, tags, geometry });
        id
    }

    fn place(tags: &str, area: Polygon) -> Inputs {
        let mut inputs = fixture::town();
        inputs.features.clear();
        add(&mut inputs, tags, Geometry::Area(area));
        inputs
    }

    fn way(inputs: &mut Inputs, tags: &str, points: &[[f64; 2]]) -> Id {
        let nodes = points.iter().map(|&v| {
            let p = P::from(v);
            let (lat, lon) = inputs.frame.unproject(p);
            (Id::derived("node", lat, lon).number(), p)
        }).collect();
        add(inputs, tags, Geometry::Line(nodes))
    }

    const UPPER: &str = "highway=service service=parking_aisle level=2 oneway=yes";
    const SERVICE: &str = "highway=service oneway=yes";

    #[test]
    fn the_upper_return_has_no_junction_with_the_entrance_below() {
        let outline = [[-20., -20.], [20., -20.], [20., 10.], [20., 20.], [-20., 20.], [-20., 10.], [-20., 0.], [-20., -6.]];
        let mut inputs = place("building=yes parking=multi-storey", Polygon::new(vec![outline.map(P::from).to_vec()]));
        let entry = way(&mut inputs, "highway=service service=parking_aisle oneway=yes", &[[-45., 0.], [-20., 0.]]);
        let lower = way(&mut inputs, "highway=service service=parking_aisle tunnel=yes layer=-1 oneway=yes",
            &[[-20., 0.], [10., 0.], [10., -12.], [-5., -12.], [-20., -6.]]);
        let turn = way(&mut inputs, UPPER, &[[-20., -6.], [-24., -6.], [-24., 10.], [-20., 10.]]);
        let floor = way(&mut inputs, UPPER, &[[-20., 10.], [0., 10.], [20., 10.]]);
        let exit = way(&mut inputs, UPPER, &[[20., 10.], [32., 10.], [50., 10.]]);
        let main = way(&mut inputs, "highway=motorway tunnel=yes layer=-1", &[[-70., -5.], [70., -5.]]);
        let ramp = way(&mut inputs, "highway=motorway_link bridge=yes layer=1", &[[12., -15.], [12., 15.]]);
        let original = inputs.features.clone();
        assert_eq!(indoor(&inputs), HashSet::from([lower, turn, floor]));
        let net = graph::build(&inputs);
        assert_eq!(net.roads.iter().map(|r| (r.id, r.structure)).collect::<Vec<_>>(),
            [(entry, Structure::Ground), (exit, Structure::Ground), (main, Structure::Tunnel), (ramp, Structure::Bridge)]);
        assert_eq!(inputs.features, original);

        // A side entrance onto the return makes it an external approach.
        way(&mut inputs, SERVICE, &[[-50., 10.], [-24., 10.]]);
        assert_eq!(indoor(&inputs), HashSet::from([floor]));
        inputs.features.remove(0);
        assert!(indoor(&inputs).is_empty());
    }

    fn tower() -> Inputs {
        let outer = Polygon::rectangle([P::splat(-30.), P::splat(30.)]);
        let hole = Polygon::rectangle([P::splat(-3.), P::splat(3.)]);
        place("building=parking", Polygon::new([outer.rings, hole.rings].concat()))
    }

    #[test]
    fn only_the_spiral_and_its_internal_pieces_belong_to_the_garage() {
        let mut inputs = tower();
        let gate = way(&mut inputs, SERVICE, &[[-48., 0.], [-30.5, 0.]]);
        let bore = way(&mut inputs, "highway=service tunnel=yes layer=-1 oneway=yes", &[[-30.5, 0.], [-8., 0.]]);
        let up = way(&mut inputs, SERVICE, &[[-8., 0.], [0., 8.], [8., 0.], [0., -8.]]);
        let span = way(&mut inputs, "highway=service bridge=yes oneway=yes", &[[0., -8.], [-4., -9.]]);
        let joint = way(&mut inputs, "highway=service maxheight=2.2 oneway=yes", &[[-4., -9.], [-7., -7.]]);
        let next = way(&mut inputs, "highway=service bridge=yes oneway=yes", &[[-7., -7.], [-10., -5.]]);
        let down = way(&mut inputs, "highway=service maxheight=2.2 oneway=yes", &[[-10., -5.], [1., -10.], [10., 0.], [0., 10.]]);
        let approach = way(&mut inputs, "highway=service tunnel=yes oneway=yes", &[[0., 10.], [0., 33.]]);
        let under = way(&mut inputs, "highway=service tunnel=yes layer=-1 maxheight=2.2 oneway=yes", &[[-30., 18.], [30., 18.]]);
        assert_eq!(indoor(&inputs), HashSet::from([bore, up, span, joint, next, down]));
        let net = graph::build(&inputs);
        assert_eq!(net.roads.iter().map(|r| r.id).collect::<Vec<_>>(), [gate, approach, under]);

        // The short bore alone is not evidence, even in a garage.
        inputs.features.retain(|f| f.id != up);
        assert!(!indoor(&inputs).contains(&bore));
    }

    #[test]
    fn a_raised_loop_and_a_low_aisle_end_at_the_three_driveways() {
        let area = Polygon::rectangle([P::splat(-25.), P::splat(25.)]);
        let mut inputs = place("building=yes amenity=parking parking=multi-storey", area);
        let driveway = "highway=service service=driveway oneway=yes";
        let entry = way(&mut inputs, driveway, &[[0., 40.], [0., 25.]]);
        let deck = way(&mut inputs, "highway=service service=parking_aisle oneway=yes layer=1",
            &[[0., 25.], [18., 24.], [18., -12.], [0., -12.], [-18., -12.], [-18., 12.], [-3., 12.]]);
        let bore = way(&mut inputs, "highway=service service=parking_aisle oneway=yes layer=-1 tunnel=yes maxheight=2",
            &[[0., -12.], [0., -25.]]);
        let left = way(&mut inputs, driveway, &[[0., -25.], [-10., -40.]]);
        let right = way(&mut inputs, driveway, &[[0., -25.], [10., -40.]]);
        assert_eq!(indoor(&inputs), HashSet::from([deck, bore]));
        let (world, _) = crate::build(&inputs);
        assert_eq!(world.roads.iter().map(|r| r.id).collect::<Vec<_>>(), [entry, left, right]);
        assert!(world.decks.is_empty());
        assert!(world.asphalt.contains(P::new(0., 32.)));
        assert!(!world.asphalt.contains(P::new(0., -12.)));
        // The same short tunnel without an upper floor is an access.
        inputs.features.retain(|f| f.id != deck);
        assert!(indoor(&inputs).is_empty());
    }

    #[test]
    fn a_level_does_not_excuse_a_gap_or_the_wrong_kind_of_way() {
        let mut inputs = tower();
        let interior = way(&mut inputs, UPPER, &[[-15., 10.], [-12., 14.], [16., 10.]]);
        way(&mut inputs, UPPER, &[[-15., 0.], [15., 0.]]); // Across the courtyard.
        way(&mut inputs, UPPER, &[[-15., 19.], [0., 33.], [15., 19.]]);
        for tags in [
            "highway=service service=parking_aisle layer=1 oneway=yes",
            "highway=service service=parking_aisle level=0",
            "highway=service service=parking_aisle level=2 tunnel=building_passage",
            "highway=service service=parking_aisle level=2 bridge=yes",
            "highway=service service=parking_aisle level=2 access=yes",
            "highway=service service=parking_aisle level=2 name=Strasse",
            "highway=service service=parking_aisle level=2 indoor=no",
            "highway=service tunnel=yes maxheight=2.2 oneway=yes",
            "highway=residential service=parking_aisle level=2",
            "highway=trunk_link service=parking_aisle level=2",
        ] { way(&mut inputs, tags, &[[-15., 18.], [15., 18.]]); }
        assert_eq!(indoor(&inputs), HashSet::from([interior]));
        for tags in [
            "building=retail parking=multi-storey", "building=garages", "amenity=parking parking=multi-storey",
            "building=parking parking=surface", "building=parking building:levels=0", "building=parking parking=underground",
        ] {
            inputs.features[0].tags = tags.split_whitespace().map(|s| s.split_once('=').unwrap()).map(|(k, v)| (k.into(), v.into())).collect();
            assert!(indoor(&inputs).is_empty(), "{tags}");
        }
    }

    #[test]
    fn the_far_end_of_a_long_indoor_ramp_needs_no_neighbouring_features() {
        let mut inputs = tower();
        let Geometry::Area(p) = &mut inputs.features[0].geometry else { panic!() };
        p.rings[0] = Polygon::rectangle([P::splat(-30.), P::new(30., 340.)]).rings.remove(0);
        let ramp = way(&mut inputs, SERVICE, &[[-8., 332.], [-8., 0.], [0., -8.], [8., 0.], [0., 8.]]);
        let origin = inputs.frame;
        let mut tile = origin.tile;
        tile.y -= 1;
        for frame in [origin, Frame::new(tile)] {
            let mut seen = inputs.clone();
            seen.frame = frame;
            let there = |p: &mut P| {
                let (lat, lon) = origin.unproject(*p + P::Y * (origin.side / 2. - 10.));
                *p = frame.project(lat, lon);
            };
            for f in &mut seen.features {
                match &mut f.geometry {
                    Geometry::Area(a) => a.rings.iter_mut().flatten().for_each(there),
                    Geometry::Line(nodes) => nodes.iter_mut().for_each(|n| there(&mut n.1)),
                    Geometry::Point(_) => unreachable!(),
                }
            }
            assert_eq!(indoor(&seen), HashSet::from([ramp]));
        }
    }
}
