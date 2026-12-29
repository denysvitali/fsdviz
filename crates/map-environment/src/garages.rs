//! Parking structures with a building footprint. A surface lot, carport
//! or garage row alone says nothing about multiple decks.
use crate::tags::yes;
use map_core::{geom, Feature, Geometry, Inputs, Polygon, Shape, Tags};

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

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Evidence, Ground, Id, Kind, Roads, Roof, P};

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
}
