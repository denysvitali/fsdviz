//! Circulation on a parking deck belongs to the building. Keep the original
//! ways in Inputs, but don't give them junctions, asphalt or tunnel mouths on
//! the street below.
use crate::tags;
use map_core::{geom, Feature, Geometry, Id, Inputs, Polygon, Shape, P};
use std::collections::{HashMap, HashSet};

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
        && !["name", "ref", "cutting", "covered", "location"].iter().any(|k| tags::set(&f.tags, k))
        && !["access", "vehicle", "motor_vehicle", "motorcar"].iter().any(|k| matches!(f.tag(k), Some("yes" | "designated" | "permissive")))
        && !f.is("indoor", "no") && !(f.is("bridge", "yes") && f.is("tunnel", "yes"))
}

/// Projection can put a half turn just above or below 180° in adjacent units.
/// Round to whole degrees after adding all the small steps around a ramp.
fn sweep(arcs: impl Iterator<Item = (P, P)>) -> f64 {
    arcs.filter(|&(a, b)| a != P::ZERO && b != P::ZERO).map(|(a, b)| a.angle_to(b))
        .sum::<f64>().abs().to_degrees().round()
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
        let arcs = line.windows(2).filter(|w| near(w[0]) && near(w[1])).map(|w| (w[0] - centre, w[1] - centre));
        geom::ring_contains(ring, centre) && sweep(arcs) > 180.
    })
}

fn turn(line: &[P]) -> f64 {
    sweep(line.windows(3).map(|w| (w[1] - w[0], w[2] - w[1])))
}

/// Allow a sub-metre difference between the tip of a short bore and the
/// traced door. Never bridge a gap in the middle, e.g. across a courtyard.
fn at_door(outside: &[Vec<P>], end: P, metre: f64) -> bool {
    matches!(outside, [gap] if geom::length(gap) <= 0.75 * metre
        && gap.iter().any(|p| p.distance(end) < 0.001 * metre))
}

/// All the witnesses for a connection must come from the same footprint.
/// Match after collecting the ways so their source order is immaterial.
#[derive(Default)]
struct Floors {
    aisles: HashSet<u64>,
    bends: HashMap<u64, Id>,
    returns: Vec<(Id, [u64; 2])>,
}

impl Floors {
    fn connect(self, indoor: &mut HashSet<Id>) {
        // A lower tunnel turning back to a mapped floor can be joined
        // directly, or by an elevated return hugging the same outer wall.
        // Keep the exit to the street, even when it carries that level too.
        for n in &self.aisles {
            if let Some(id) = self.bends.get(n) { indoor.insert(*id); }
        }
        for (id, [a, b]) in self.returns {
            for (start, end) in [(a, b), (b, a)] {
                if !self.aisles.contains(&start) { continue; }
                if let Some(bend) = self.bends.get(&end) {
                    indoor.extend([*bend, id]);
                } else if self.aisles.contains(&end) {
                    indoor.insert(id);
                }
            }
        }
    }
}

#[derive(Default)]
struct Ramps {
    spirals: HashSet<u64>,
    branches: HashSet<u64>,
    bores: Vec<(Id, u64, bool)>,
    spans: Vec<(Id, [u64; 2])>,
    joints: Vec<(Id, [u64; 2])>,
}

impl Ramps {
    fn connect(self, indoor: &mut HashSet<Id>) {
        // A bore attaches directly to a spiral. A low parking aisle
        // may also descend from the middle of an upper loop to a door.
        for (id, inner, low) in self.bores {
            if self.spirals.contains(&inner) || low && self.branches.contains(&inner) { indoor.insert(id); }
        }
        // An access bridge can reach a spiral too. Require both ends
        // on internal ramps, directly or across a low connecting joint.
        let mut ends = HashMap::new();
        for (id, [a, b]) in self.spans {
            if self.spirals.contains(&a) && self.spirals.contains(&b) { indoor.insert(id); }
            if self.spirals.contains(&a) { ends.insert(b, id); }
            if self.spirals.contains(&b) { ends.insert(a, id); }
        }
        for (id, [a, b]) in self.joints {
            if let (Some(&left), Some(&right)) = (ends.get(&a), ends.get(&b)) { indoor.extend([left, id, right]); }
        }
    }
}

fn basement_level(level: &str) -> bool {
    level.parse::<f64>().is_ok_and(|l| l.is_finite() && l < 0.)
}

/// Tube walls across a basement's aisles would block all its crossings.
/// A negative layer may also be a street underpass. Require an actual
/// floor number or the entire aisle inside an underground parking area.
fn basement(f: &Feature, nodes: &[(u64, P)], areas: &[([P; 2], Shape)]) -> bool {
    if !f.is("service", "parking_aisle") || !f.is("tunnel", "yes") { return false; }
    if f.tag("level").is_some_and(basement_level) { return true; }
    areas.iter().any(|([lo, hi], area)| {
        if !nodes.iter().all(|n| n.1.cmpge(*lo).all() && n.1.cmple(*hi).all()) { return false; }
        let line: Vec<_> = nodes.iter().map(|n| n.1).collect();
        area.clip(&line, false).is_empty() && !area.clip(&line, true).is_empty()
    })
}

/// A parking point can identify the room inside a closed roundabout,
/// but says nothing about how far the garage extends along its arms.
/// Keep the arms because they can also serve a surface lot.
fn basement_circle(inputs: &Inputs, f: &Feature, nodes: &[(u64, P)]) -> bool {
    if !f.is("junction", "roundabout") || nodes.len() < 4 || nodes.first() != nodes.last() { return false; }
    let Some(layer) = f.tag("layer").filter(|s| s.parse::<i32>().is_ok_and(|l| l < 0)) else { return false };
    let headroom = |g: &Feature| g.tag("maxheight").and_then(|h| tags::metres(h, 1.5, 2.6));
    let Some(height) = headroom(f) else { return false };
    // Layer orders overlapping roads. A mapped floor is separate evidence.
    let level = f.tag("level");
    if level.is_some_and(|l| !basement_level(l)) { return false; }
    let same = |g: &Feature| g.is("layer", layer) && g.tag("level") == level && headroom(g) == Some(height);
    let aisle = |g: &Feature| g.is("service", "parking_aisle") && g.is("tunnel", "yes") && same(g);
    if !aisle(f) { return false; }
    let ring: Vec<_> = nodes.iter().map(|n| n.1).collect();
    let metre = inputs.frame.metre(ring[0]);
    if geom::length(&ring) > super::WHOLE * metre { return false; }
    // A point on the road can mark the entrance instead. Exclude the
    // boundary on either side of the small errors from projection.
    if !inputs.features.iter().any(|g| matches!(g.geometry, Geometry::Point(p)
        if g.is("amenity", "parking") && g.is("parking", "underground") && same(g)
            && geom::ring_contains(&ring, p) && geom::project(&ring, p).1 > 0.001 * metre)) {
        return false;
    }

    // A street passing underneath the point can have its own roundabout.
    // Require separate aisles ending on the circle, all on this floor.
    let circle: HashSet<_> = nodes.iter().map(|n| n.0).collect();
    let mut arms = HashSet::new();
    for g in &inputs.features {
        let Geometry::Line(line) = &g.geometry else { continue };
        if g.id == f.id || !tags::drivable(&g.tags) { continue; }
        let mut joins = line.iter().enumerate().filter(|(_, n)| circle.contains(&n.0));
        let Some((i, &(node, _))) = joins.next() else { continue };
        if line.len() < 2 || i != 0 && i + 1 != line.len() || joins.next().is_some() { return false; }
        if !candidate(g) || tags::set(&g.tags, "junction") || !aisle(g) { return false; }
        arms.insert(node);
    }
    arms.len() >= 2
}

pub(super) fn indoor(inputs: &Inputs) -> HashSet<Id> {
    let mut indoor = HashSet::new();
    let garages: Vec<_> = inputs.features.iter().filter_map(garage).collect();
    let basements: Vec<_> = inputs.features.iter().filter(|f| f.is("parking", "underground")).filter_map(|f| {
        let Geometry::Area(p) = &f.geometry else { return None };
        Some((p.bounds(), Shape::from(p.clone())))
    }).collect();

    let mut usage = HashMap::<u64, usize>::new();
    let mut services = vec![];
    for f in inputs.features.iter().filter(|f| tags::drivable(&f.tags)) {
        let Geometry::Line(nodes) = &f.geometry else { continue };
        if nodes.len() < 2 || nodes.iter().any(|n| !n.1.is_finite()) { continue; }
        for &(id, _) in nodes { *usage.entry(id).or_default() += 1; }
        if candidate(f) {
            if tags::set(&f.tags, "junction") {
                if basement_circle(inputs, f, nodes) { indoor.insert(f.id); }
            } else if basement(f, nodes, &basements) { indoor.insert(f.id); }
            else if !garages.is_empty() { services.push((f, nodes)); }
        }
    }
    for garage in garages {
        let bounds = garage.bounds();
        let footprint = Shape::from(garage.clone());
        let mut floors = Floors::default();
        let mut ramps = Ramps::default();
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
                    floors.aisles.extend(pair);
                    indoor.insert(f.id);
                    continue;
                }
                // Layer alone can mean an open road over a tunnel. Look
                // for a parking aisle making nearly a full turn inside.
                let raised = aisle && f.tag("layer").and_then(|l| l.parse::<i32>().ok()).is_some_and(|l| l > 0)
                    && turn(&line) > 270.;
                if raised {
                    ramps.branches.extend(middle.iter().map(|n| n.0));
                    indoor.insert(f.id);
                    continue;
                }
                if spiral(garage, &line, m) {
                    ramps.spirals.extend(pair);
                    indoor.insert(f.id);
                    continue;
                }
            }
            // Only follow unbranched, short pieces, never a whole chain.
            if !one_way || middle.iter().any(|n| usage[&n.0] != 1) { continue; }
            let length = geom::length(&line) / m;
            let low = f.tag("maxheight").and_then(|h| tags::metres(h, 1.5, 2.6)).is_some();
            if tunnel {
                if length <= 30. {
                    for (inner, door) in [(first, last), (last, first)] {
                        if usage[&inner.0] != 2 { continue; }
                        if full || length > 1.5 && usage[&door.0] >= 2 && at_door(&outside, door.1, m) {
                            ramps.bores.push((f.id, inner.0, full && aisle && low));
                        }
                    }
                }
                // Check at most two such lengths, within the input margin.
                if full && aisle && length <= super::WHOLE / 2. && turn(&line) > 180. {
                    for n in pair { if usage[&n] == 2 { floors.bends.insert(n, f.id); } }
                }
                continue;
            }
            if pair.iter().any(|n| usage[n] != 2) { continue; }
            if full && length <= 30. {
                if bridge {
                    ramps.spans.push((f.id, pair));
                } else if low {
                    ramps.joints.push((f.id, pair));
                }
            } else if deck && !bridge && length <= super::WHOLE / 2.
                && garage.rings[0].contains(&first.1) && garage.rings[0].contains(&last.1)
                && footprint.clip(&line, true).is_empty() && footprint.buffer(6. * m).clip(&line, false).is_empty() {
                floors.returns.push((f.id, pair));
            }
        }
        floors.connect(&mut indoor);
        ramps.connect(&mut indoor);
    }
    indoor
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph;
    use map_core::{fixture, Evidence, Frame, Kind, Structure};

    fn add(inputs: &mut Inputs, text: &str, geometry: Geometry) -> Id {
        let kind = if matches!(geometry, Geometry::Point(_)) { Kind::OsmNode } else { Kind::OsmWay };
        let id = Id::new(kind, inputs.features.len() as u64 + 1);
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

    #[test]
    fn underground_parking_aisles_end_at_the_door() {
        let mut inputs = place("amenity=parking parking=underground", Polygon::rectangle([P::splat(-10.), P::splat(10.)]));
        let aisle = "highway=service service=parking_aisle tunnel=yes";
        let inside = way(&mut inputs, aisle, &[[-5., 0.], [5., 0.]]);
        let below = way(&mut inputs, &format!("{aisle} level=-2"), &[[-5., 15.], [5., 15.]]);
        way(&mut inputs, aisle, &[[-20., 0.], [-7., 0.], [-5., 0.]]);
        way(&mut inputs, aisle, &[[-6., 4.], [0., 13.], [6., 4.]]);
        way(&mut inputs, &format!("{aisle} level=0"), &[[-3., 16.], [3., 16.]]);
        way(&mut inputs, &format!("{aisle} layer=-1"), &[[-4., 17.], [4., 17.]]);
        way(&mut inputs, "highway=service service=driveway tunnel=yes", &[[-6., 2.], [6., 2.]]);
        way(&mut inputs, "highway=service service=parking_aisle", &[[-6., 3.], [6., 3.]]);
        assert_eq!(indoor(&inputs), HashSet::from([inside, below]));
    }

    #[test]
    fn only_the_roundabout_inside_the_basement_is_indoor() {
        let mut inputs = place("building=retail", Polygon::rectangle([P::splat(-40.), P::splat(40.)]));
        let aisle = "highway=service service=parking_aisle tunnel=yes layer=-1 maxheight=2.2";
        let circle = way(&mut inputs, &format!("{aisle} junction=roundabout"),
            &[[0., 5.], [5., 10.], [0., 15.], [-5., 10.], [0., 5.]]);
        let south = way(&mut inputs, aisle, &[[0., -30.], [0., 5.]]);
        let north = way(&mut inputs, aisle, &[[0., 15.], [0., 50.], [0., 65.]]);
        let gate = way(&mut inputs, aisle, &[[-30., 50.], [0., 50.]]);
        let lot = way(&mut inputs, "highway=service service=parking_aisle", &[[0., 65.], [0., 90.]]);
        let motorway = way(&mut inputs, "highway=motorway tunnel=yes layer=-2", &[[-60., 25.], [60., 25.]]);
        assert!(indoor(&inputs).is_empty());
        let parking = "amenity=parking parking=underground layer=-1 maxheight=2.2";
        add(&mut inputs, parking, Geometry::Point(P::new(0., 10.)));
        for seen in across_edge(&inputs) {
            assert_eq!(indoor(&seen), HashSet::from([circle]));
            let net = graph::build(&seen);
            let ids = |structure| net.roads.iter().filter(|r| r.structure == structure).map(|r| r.id).collect::<Vec<_>>();
            assert_eq!(ids(Structure::Tunnel), [south, north, north, gate, motorway]);
            assert_eq!(ids(Structure::Ground), [lot]);
            let fork = net.roads.iter().find(|r| r.id == gate).unwrap().to;
            assert_eq!(net.arms[&fork].len(), 3);
        }

        // An entrance near a circle, or a garage on another floor, does not own it.
        inputs.features.pop();
        add(&mut inputs, parking, Geometry::Point(P::new(4., 14.)));
        add(&mut inputs, parking, Geometry::Point(P::new(-5., 10.)));
        add(&mut inputs, parking, Geometry::Point(P::new(-2.5, 7.5)));
        add(&mut inputs, "amenity=parking_entrance parking=underground layer=-1 maxheight=2.2", Geometry::Point(P::new(0., 10.)));
        add(&mut inputs, "amenity=parking parking=underground layer=-2 maxheight=2.2", Geometry::Point(P::new(0., 10.)));
        assert!(indoor(&inputs).is_empty());
        add(&mut inputs, parking, Geometry::Point(P::new(0., 10.)));
        for arm in ["highway=motorway_link tunnel=yes layer=-1", "highway=service tunnel=yes name=Durchfahrt",
            "highway=service service=parking_aisle", &format!("{aisle} access=yes")] {
            way(&mut inputs, arm, &[[5., 10.], [40., 10.]]);
            assert!(indoor(&inputs).is_empty(), "{arm}");
            inputs.features.pop();
        }
        inputs.features.retain(|f| f.id != south);
        assert!(indoor(&inputs).is_empty());
    }

    #[test]
    fn matching_layers_do_not_overrule_floor_numbers() {
        for (floor, marker, arm, expected) in [
            ("-1", "-1", "-1", true), ("-1", "-2", "-1", false),
            ("-1", "-1", "-2", false), ("0", "0", "0", false),
        ] {
            let mut inputs = fixture::town();
            inputs.features.clear();
            let aisle = "highway=service service=parking_aisle tunnel=yes layer=-1 maxheight=2.2";
            let circle = way(&mut inputs, &format!("{aisle} junction=roundabout level={floor}"),
                &[[0., -6.], [6., 0.], [0., 6.], [-6., 0.], [0., -6.]]);
            way(&mut inputs, &format!("{aisle} level={floor}"), &[[0., -50.], [0., -6.]]);
            way(&mut inputs, &format!("{aisle} level={arm}"), &[[0., 6.], [0., 50.]]);
            add(&mut inputs, &format!("amenity=parking parking=underground layer=-1 maxheight=2.2 level={marker}"), Geometry::Point(P::ZERO));
            assert_eq!(indoor(&inputs).contains(&circle), expected, "{floor} {marker} {arm}");
        }
    }

    #[test]
    fn a_through_aisle_cannot_supply_both_arms_of_a_parking_circle() {
        let mut inputs = fixture::town();
        inputs.features.clear();
        let aisle = "highway=service service=parking_aisle tunnel=yes layer=-1 maxheight=2.2";
        way(&mut inputs, &format!("{aisle} junction=roundabout"), &[[0., -6.], [6., 0.], [0., 6.], [-6., 0.], [0., -6.]]);
        add(&mut inputs, "amenity=parking parking=underground layer=-1 maxheight=2.2", Geometry::Point(P::new(2., 0.)));
        way(&mut inputs, aisle, &[[0., -50.], [0., -6.], [0., 6.], [0., 50.]]);
        assert!(indoor(&inputs).is_empty());
        inputs.features.pop();
        way(&mut inputs, aisle, &[[0., -50.], [0., -6.], [0., -5.]]);
        way(&mut inputs, aisle, &[[0., 6.], [0., 50.]]);
        assert!(indoor(&inputs).is_empty());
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

        inputs.features.reverse();
        assert_eq!(indoor(&inputs), HashSet::from([bore, up, span, joint, next, down]));
        // The short bore alone is not evidence, even in a garage.
        inputs.features.retain(|f| f.id != up);
        assert_eq!(indoor(&inputs), HashSet::from([down]));
    }

    #[test]
    fn keep_an_access_bridge_and_a_curved_underpass_to_the_door() {
        let mut inputs = tower();
        let ramp = way(&mut inputs, SERVICE, &[[-8., 0.], [0., 8.], [8., 0.], [0., -8.]]);
        let access = way(&mut inputs, "highway=service oneway=yes bridge=yes layer=1", &[[0., -8.], [0., -30.]]);
        way(&mut inputs, "highway=motorway_link oneway=yes", &[[0., -30.], [0., -60.]]);
        let under = way(&mut inputs, "highway=service service=parking_aisle oneway=yes tunnel=yes access=private",
            &[[-30., -12.], [18., -12.], [18., 15.], [-15., 15.], [-30., 8.]]);
        // Around the courtyard, too far from its core to be a spiral.
        way(&mut inputs, SERVICE, &[[-18., 0.], [0., -20.], [20., 0.], [0., 20.]]);
        assert_eq!(indoor(&inputs), HashSet::from([ramp]));
        let net = graph::build(&inputs);
        assert!(net.roads.iter().any(|r| r.id == access && r.structure == Structure::Bridge));
        assert!(net.roads.iter().any(|r| r.id == under && r.structure == Structure::Tunnel));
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

    fn across_edge(inputs: &Inputs) -> [Inputs; 2] {
        let origin = inputs.frame;
        let mut tile = origin.tile;
        tile.y -= 1;
        [origin, Frame::new(tile)].map(|frame| {
            let mut seen = inputs.clone();
            seen.frame = frame;
            let there = |p: &mut P| {
                let (lat, lon) = origin.unproject(*p + P::new(-27., origin.side / 2. - 10.));
                *p = frame.project(lat, lon);
            };
            for f in &mut seen.features {
                match &mut f.geometry {
                    Geometry::Area(a) => a.rings.iter_mut().flatten().for_each(there),
                    Geometry::Line(nodes) => nodes.iter_mut().for_each(|n| there(&mut n.1)),
                    Geometry::Point(p) => there(p),
                }
            }
            seen
        })
    }

    #[test]
    fn a_half_turn_stays_a_half_turn_across_the_edge() {
        let mut inputs = tower();
        way(&mut inputs, SERVICE, &[[-8., 0.], [0., 8.], [8., 0.]]);
        for seen in across_edge(&inputs) { assert!(indoor(&seen).is_empty()); }
    }

    #[test]
    fn the_far_end_of_a_long_indoor_ramp_needs_no_neighbouring_features() {
        let mut inputs = tower();
        let Geometry::Area(p) = &mut inputs.features[0].geometry else { panic!() };
        p.rings[0] = Polygon::rectangle([P::splat(-30.), P::new(30., 340.)]).rings.remove(0);
        let ramp = way(&mut inputs, SERVICE, &[[-8., 332.], [-8., 0.], [0., -8.], [8., 0.], [0., 8.]]);
        for seen in across_edge(&inputs) { assert_eq!(indoor(&seen), HashSet::from([ramp])); }
    }
}
