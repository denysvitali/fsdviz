//! Parking structures with a building footprint. A surface lot, carport
//! or garage row alone says nothing about multiple decks.
use crate::{buildings::thick, index::Blocks, tags::yes};
use map_core::{geom, Bore, Building, Evidence, Feature, Geometry, Ground, Inputs, Polygon, Roads, Roof, Shape, Structure, Tags, P};

pub(super) fn below_ground(f: &Feature) -> bool {
    let parking = |v| matches!(v, Some("parking" | "parking_garage"));
    (parking(f.tag("building")) || parking(f.tag("building:part")) || f.is("parking", "multi-storey"))
        && (f.is("parking", "underground") || f.is("building:levels", "0"))
}

fn upper(value: &str) -> Option<u32> {
    value.split(';').filter_map(|v| v.trim().parse::<u32>().ok()).filter(|l| (1..=15).contains(l)).max()
}

/// An aisle number is a lower bound, starting at ground level zero. Read
/// the source ways: the road graph need not include indoor circulation.
fn highest_aisle(inputs: &Inputs, polygon: &Polygon) -> Option<u32> {
    let bounds = polygon.bounds();
    let home = Shape::from(polygon.clone());
    inputs.features.iter().filter_map(|f| {
        let level = f.tag("level")?;
        if !f.is("highway", "service") || !f.is("service", "parking_aisle")
            || yes(f, "tunnel") || yes(f, "bridge") || yes(f, "ramp") || f.is("location", "underground") { return None; }
        let level = upper(level)?;
        let Geometry::Line(nodes) = &f.geometry else { return None };
        if !geom::overlaps(bounds, geom::bounds(nodes.iter().map(|n| &n.1))) { return None; }
        let path: Vec<_> = nodes.iter().map(|n| n.1).collect();
        let inside: f64 = home.clip(&path, true).iter().map(|line| geom::length(line)).sum();
        (inside >= 4. && inside >= geom::length(&path) * 0.75).then_some(level)
    }).max()
}

/// Only for a missing height *and* missing building levels, including
/// register entries. A low clearance sign on a ramp is neither.
pub(super) fn guess(inputs: &Inputs, polygon: &Polygon, tags: &Tags) -> f64 {
    let above = ["max_level", "level"].iter().find_map(|key| upper(tags.get(*key)?));
    let small = polygon.area() < 150. && tags.get("parking").is_none_or(|t| t != "multi-storey");
    let floors = above.map_or(if small { 1 } else { 3 }, |l| l + 1);
    f64::from(floors.max(highest_aisle(inputs, polygon).map_or(0, |l| l + 1)))
}

/// A building stands on its lowest corner. On a hillside that may be
/// several storeys below the road at the other end.
fn foot(ground: &Ground, polygon: &Polygon) -> f64 {
    polygon.rings[0].iter().map(|&p| ground.at(p)).fold(f64::INFINITY, f64::min)
}

/// Include changes of grade along long straight walls.
fn range(area: &Shape, height: impl Fn(P) -> f64) -> [f64; 2] {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for ring in area.0.iter().flat_map(|p| &p.rings) {
        for (i, &p) in ring.iter().enumerate() {
            let q = ring[(i + 1) % ring.len()];
            let steps = (p.distance(q) / 2.).ceil().max(1.);
            for k in 0..steps as u32 {
                let z = height(p.lerp(q, f64::from(k) / steps));
                lo = lo.min(z);
                hi = hi.max(z);
            }
        }
    }
    [lo, hi]
}

/// Keep through streets and flyovers outside the building. A mapped
/// passage or a garage access can run under the actual upper floors,
/// provided there is room. Resolve everything at absolute road heights.
pub(super) fn place<'a>(b: Building, roads: &Roads, ground: &Ground, blocks: &Blocks, gates: impl Iterator<Item = (&'a Shape, f64)>, out: &mut Vec<Building>) {
    let floor = foot(ground, &b.polygon);
    let bottom = floor + if b.min_height > 0. { b.min_height } else { -0.3 };
    let top = floor + b.height;
    let home = Shape::from(b.polygon.clone());
    let [lo, hi] = home.bounds();
    let reach = [lo - 1., hi + 1.];
    let (mut outside, mut access) = (Shape::default(), Shape::default());
    let mut underside = bottom;
    let mut reserve = |area: &Shape, level: [f64; 2], clearance: f64, covered: bool| {
        let head = level[1] + clearance;
        if head <= bottom || level[0] > top + 1. || area.is_empty() { return; }
        if covered && head < top - b.roof_height - 0.5 {
            underside = underside.max(head);
            access = access.or(area);
        } else {
            outside = outside.or(area);
        }
    };
    let mut drive = home.and(&blocks.near(reach));
    for (shape, clear) in gates {
        let part = home.and(shape);
        reserve(&part, range(&part, |p| ground.floor(p)), clear, true);
        drive = drive.minus(shape);
    }
    if !drive.is_empty() {
        // At a junction the street takes precedence over the access lane.
        let (mut aisles, mut streets) = (vec![], vec![]);
        for r in roads.roads.iter().filter(|r| r.structure == Structure::Ground) {
            let half = r.width / 2. + 1.;
            if !geom::overlaps([lo - half, hi + half], geom::bounds(&r.line)) { continue; }
            // A rounded end cap often reaches just past the door. Set
            // that edge back; do not split the entire building in two.
            let enters = r.class == "service" && home.clip(&r.line, true).iter().any(|line| geom::length(line) > 1.);
            let lanes = if enters { &mut aisles } else { &mut streets };
            lanes.extend(geom::stroke(&r.line, half * 2., geom::Cap::Round).0);
        }
        let service = drive.and(&Shape::union(aisles)).minus(&Shape::union(streets));
        let street = drive.minus(&service);
        reserve(&service.buffer(0.5), range(&service, |p| ground.floor(p)), Bore::SERVICE.low + 0.2, true);
        reserve(&street.buffer(0.5), range(&street, |p| ground.floor(p)), Bore::STREET.inside, false);
    }
    for deck in roads.decks.iter().filter(|d| geom::overlaps(reach, d.outline.bounds())) {
        let part = home.and(&deck.outline.buffer(0.5));
        let level = range(&part, |p| deck.height(p));
        let tunnel = deck.structure == Structure::Tunnel;
        let service = !deck.roads.is_empty() && deck.roads.iter().all(|&i| roads.roads[i].class == "service");
        let bore = if tunnel { deck.bore } else if service { Bore::SERVICE } else { Bore::STREET };
        reserve(&part, level, bore.inside, tunnel || service);
    }
    if outside.is_empty() && access.is_empty() { return out.push(b); }
    let pieces = if outside.is_empty() { vec![b.polygon.clone()] } else { thick(home.minus(&outside)) };
    for polygon in pieces {
        let piece = Shape::from(polygon.clone());
        let cut = underside - foot(ground, &polygon);
        if cut <= b.min_height || piece.and(&access).is_empty() {
            out.push(Building { polygon, ..b.clone() });
            continue;
        }
        let supports = thick(piece.minus(&access));
        if cut > b.height - b.roof_height - 0.5 {
            out.extend(supports.into_iter().map(|polygon| Building { polygon, ..b.clone() }));
            continue;
        }
        // Recompute the support heights from their own corners so the
        // roof stays continuous and no downhill wall blocks the entrance.
        for pier in supports {
            let height = underside - foot(ground, &pier) + 0.02;
            if height < b.min_height + 0.2 { continue; }
            out.push(Building {
                polygon: pier, height, levels: ((height - b.min_height) / 3.).round() as u32,
                height_evidence: Evidence::Inferred, levels_evidence: Evidence::Inferred,
                roof: Roof::Flat, roof_height: 0., ..b.clone()
            });
        }
        out.push(Building { polygon, min_height: cut, ..b.clone() });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Deck, Id, Kind};

    fn feature(id: u64, tags: &str, geometry: Geometry) -> Feature {
        let tags = tags.split_whitespace().filter_map(|s| s.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
        Feature { id: Id::new(Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped, tags, geometry }
    }

    fn block(tags: &str) -> Feature {
        feature(1, tags, Geometry::Area(Polygon::rectangle([P::ZERO, P::new(60., 30.)])))
    }

    fn aisle(id: u64, tags: &str, y: f64) -> Feature {
        let line = vec![(id * 2, P::new(0., y)), (id * 2 + 1, P::new(60., y))];
        feature(id, &format!("highway=service service=parking_aisle {tags}"), Geometry::Line(line))
    }

    fn buildings(features: Vec<Feature>) -> Vec<map_core::Building> {
        let inputs = Inputs { features, ..fixture::town() };
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        crate::build(&inputs, &Roads::default(), &mut ground).buildings
    }

    #[test]
    fn upper_aisles_count_inside_the_garage_only() {
        let b = buildings(vec![
            block("building=yes amenity=parking parking=multi-storey"),
            aisle(2, "level=1;4", 4.), aisle(3, "level=6 bridge=yes", 6.),
            aisle(4, "level=7 tunnel=yes", 10.), aisle(5, "level=9", 32.),
            aisle(6, "layer=5", 14.), aisle(7, "level=20", 18.),
        ]);
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].usage, "parking");
        assert_eq!((b[0].roof, b[0].levels, b[0].levels_evidence), (Roof::Flat, 5, Evidence::Inferred));
        assert_eq!(b[0].height, 15.4);
    }

    #[test]
    fn measured_sizes_and_other_building_uses_win() {
        let mut register = feature(2, "survey:register=building building:levels=2", Geometry::Point(P::splat(3.)));
        register.evidence = Evidence::Surveyed;
        let b = buildings(vec![block("building=parking height=7.1 maxheight=2.2"), register, aisle(3, "level=4", 5.)]);
        assert_eq!((b[0].levels, b[0].levels_evidence), (2, Evidence::Surveyed));
        assert_eq!((b[0].height, b[0].height_evidence), (7.1, Evidence::Mapped));
        let row = buildings(vec![block("building=garages"), aisle(2, "level=4", 5.)]);
        assert_eq!((row[0].usage.as_str(), row[0].levels), ("garages", 0));
        let mall = buildings(vec![block("building=retail parking=multi-storey")]);
        assert_eq!(mall[0].usage, "retail");
        for tags in ["amenity=parking parking=multi-storey", "building=parking parking=underground", "building=parking building:levels=0"] {
            assert!(buildings(vec![block(tags)]).is_empty(), "{tags}");
        }
    }

    fn crossing(building: &str, highway: &str) -> (Inputs, Roads, Ground) {
        let road = feature(2, highway, Geometry::Line(vec![(3, P::new(-20., 15.)), (4, P::new(80., 15.))]));
        let mut inputs = Inputs { features: vec![block(building), road], ..fixture::town() };
        inputs.terrain.heights.fill(400.);
        let (roads, ground) = map_roads::build(&inputs);
        (inputs, roads, ground)
    }

    #[test]
    fn a_service_passage_keeps_its_roof_and_matches_the_uphill_entrance() {
        let (inputs, roads, mut ground) = crossing("building=parking building:levels=4 height=12.5", "highway=service");
        for i in 0..ground.heights.len() {
            ground.heights[i] = 400. + 0.05 * ground.node(i).x;
        }
        let all = crate::build(&inputs, &roads, &mut ground).buildings;
        assert_eq!(all.len(), 3);
        let deck = all.iter().find(|b| b.polygon.contains(P::new(30., 15.))).unwrap();
        assert_eq!((deck.height, deck.levels, deck.height_evidence), (12.5, 4, Evidence::Mapped));
        assert_eq!(deck.polygon.area(), 1800.);
        let underside = foot(&ground, &deck.polygon) + deck.min_height;
        assert!(underside >= 403. + Bore::SERVICE.low);
        for support in all.iter().filter(|b| b.min_height == 0.) {
            assert!(roads.asphalt.and(&support.polygon.clone().into()).is_empty());
            assert!((foot(&ground, &support.polygon) + support.height - underside).abs() < 0.05);
        }
    }

    #[test]
    fn streets_remain_in_the_open_and_a_low_roof_cannot_swallow_a_ramp() {
        for (tags, road) in [
            ("building=parking", "highway=motorway_link"),
            ("building=yes parking=multi-storey", "highway=residential"),
            ("building=parking height=2.3", "highway=service"),
        ] {
            let (inputs, roads, mut ground) = crossing(tags, road);
            let all = crate::build(&inputs, &roads, &mut ground).buildings;
            assert_eq!(all.len(), 2, "{road}");
            assert!(all.iter().all(|b| b.min_height == 0. && roads.asphalt.and(&b.polygon.clone().into()).is_empty()));
        }
    }

    #[test]
    fn a_garage_entrance_cannot_bridge_the_street_it_joins() {
        let (mut inputs, ..) = crossing("building=parking", "highway=service");
        inputs.features.push(feature(3, "highway=primary", Geometry::Line(vec![
            (5, P::new(30., -5.)), (6, P::new(30., 35.)),
        ])));
        let (roads, mut ground) = map_roads::build(&inputs);
        let all = crate::build(&inputs, &roads, &mut ground).buildings;
        assert!(all.iter().all(|b| !b.polygon.contains(P::new(30., 15.))));
        assert!(all.iter().any(|b| b.min_height >= 2.4 && b.polygon.contains(P::new(10., 15.))));
    }

    #[test]
    fn a_drive_ending_at_the_door_only_sets_the_wall_back() {
        let (mut inputs, ..) = crossing("building=parking height=9.4 building:levels=3", "highway=service");
        inputs.features[1].geometry = Geometry::Line(vec![(3, P::new(-20., 15.)), (4, P::new(0.2, 15.))]);
        let (roads, mut ground) = map_roads::build(&inputs);
        let all = crate::build(&inputs, &roads, &mut ground).buildings;
        assert_eq!(all.len(), 1);
        let garage = &all[0];
        assert_eq!((garage.min_height, garage.height, garage.levels), (0., 9.4, 3));
        assert!((1750.0..1800.).contains(&garage.polygon.area()));
        assert!(roads.asphalt.and(&garage.polygon.clone().into()).is_empty());
    }

    #[test]
    fn only_decks_at_a_conflicting_elevation_affect_the_building() {
        let (inputs, mut roads, mut ground) = crossing("building=parking height=10 min_height=1", "highway=motorway");
        let asphalt = std::mem::take(&mut roads.asphalt);
        let mut draw = |structure: Structure, level: f64| {
            let r = &mut roads.roads[0];
            r.structure = structure;
            r.heights.fill(level);
            roads.decks = vec![Deck {
                structure, layer: 1, line: r.line.clone(), heights: r.heights.clone(),
                outline: asphalt.buffer(0.4), asphalt: asphalt.clone(), roads: vec![0], bore: Bore::STREET,
            }];
            crate::build(&inputs, &roads, &mut ground).buildings
        };
        for (structure, level) in [(Structure::Bridge, 415.), (Structure::Tunnel, 390.)] {
            let all = draw(structure, level);
            assert_eq!(all.len(), 1);
            assert_eq!((all[0].min_height, all[0].height, all[0].polygon.area()), (1., 10., 1800.));
        }
        let split = draw(Structure::Bridge, 404.);
        assert_eq!(split.len(), 2);
        assert!(split.iter().all(|b| asphalt.and(&b.polygon.clone().into()).is_empty()));
        let over = draw(Structure::Tunnel, 398.);
        assert_eq!(over.len(), 3);
        let deck = over.iter().find(|b| b.polygon.contains(P::new(30., 15.))).unwrap();
        assert!(deck.min_height >= 3.19 && deck.height == 10.);
    }
}
