//! Two carriageways can share one tunnel. The road builder partitions
//! their overlapping asphalt between decks. Place the centre stripes
//! relative to both axes, independently of which deck owns that asphalt.
use crate::{lines::Line, Marking, Scene};

/// ASTRA 24 000, Tunnel / Geotechnik (2026, pp. 91 and 177).
/// The paired safety line separates opposing traffic even when OSM
/// represents both directions with a single road in the bore.
pub fn double(scene: &Scene, i: usize) -> bool {
    let road = &scene.roads.roads[i];
    scene.countries[i] == map_core::Country::CH && road.structure == map_core::Structure::Tunnel
        && crate::rules::fast(road) && !road.oneway && scene.feature(road.id).is_some_and(|f| {
            f.is("tunnel", "yes") && !["overtaking", "overtaking:forward", "overtaking:backward"].iter()
                .any(|k| f.tag(k).is_some_and(|v| v != "no"))
        })
}

pub fn inner(line: &Line) -> bool {
    line.kind == Marking::Edge && line.left > 0.
}

/// Opposite deck and shift of the dividing line from the left edge of
/// this carriageway. At a split, use the part actually beside the point.
pub fn opposite(scene: &Scene, i: usize, s: f64) -> Option<(usize, f64)> {
    let track = scene.tracks[i].as_ref()?;
    let p = track.at(s, 0.);
    let direction = track.along(s);
    let roads = &scene.roads.roads;
    scene.roads.shared_bores.iter().filter_map(|&[a,b]| {
        let j = if a == i { b } else if b == i { a } else { return None };
        let deck = scene.decks[j]?;
        let other = scene.tracks[j].as_ref()?;
        let (t, separation) = other.locate_extended(p);
        let at = t.clamp(0., other.length());
        let beyond = (at - t).abs();
        let half = 0.5 * (roads[i].width + roads[j].width);
        if beyond > 4. || direction.dot(other.along(at)) > -0.96
            || !(0.68 * half..=half + 1.).contains(&separation) { return None; }
        Some((beyond, deck, 0.5 * (separation - half)))
    }).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, deck, shift)| (deck, shift))
}

pub fn offset(scene: &Scene, i: usize, s: f64, line: &Line, ordinary: f64) -> f64 {
    if !inner(line) && line.kind != Marking::Lane { return ordinary; }
    let Some((_, shift)) = opposite(scene, i, s) else { return ordinary };
    let width = scene.roads.roads[i].width;
    if inner(line) {
        // Leave a narrow unpainted gap. When the axes separate, keep
        // both edge lines on pavement, clear of any strip in between.
        return width * 0.5 + shift.min(0.) - 0.16;
    }
    // Keep the outer edge fixed and share the narrowing across lanes.
    ordinary + shift.min(0.) * (0.5 + ordinary / width)
}

#[cfg(test)]
mod tests {
    use map_core::{fixture, Evidence, Feature, Geometry, Id, Kind, Marking, Shape, P};

    #[test]
    fn a_two_way_swiss_highway_bore_has_a_continuous_pair_on_one_deck() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(405.);
        inputs.photo = None;
        let way = |id, line| Feature {
            id: Id::new(Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped, geometry: Geometry::Line(line),
            tags: [("highway", "trunk"), ("oneway", "no"), ("lanes", "2"), ("tunnel", "yes"), ("layer", "-1")]
                .map(|(k, v)| (k.into(), v.into())).into(),
        };
        inputs.features = vec![
            way(1, vec![(1, P::new(-120., 0.)), (2, P::ZERO)]),
            way(2, vec![(2, P::ZERO), (3, P::new(120., 0.))]),
        ];
        let markings = |inputs: &map_core::Inputs| {
            let (roads, _) = map_roads::build(inputs);
            let paint = crate::build(inputs, &roads);
            Shape::union(paint.paint.iter().filter(|p| p.kind == Marking::Lane && p.deck.is_some()).map(|p| p.polygon.clone()))
        };
        let pair = markings(&inputs);
        for x in -108..108 {
            let at = |y| P::new(f64::from(x) + 0.25, y);
            assert!(pair.contains(at(-0.16)) && pair.contains(at(0.16)), "broken pair at {x}");
            assert!(!pair.contains(at(0.)), "no gap at {x}");
        }
        for f in &mut inputs.features { f.tags.insert("lane_markings".into(), "no".into()); }
        assert!(markings(&inputs).is_empty());
        for f in &mut inputs.features {
            f.tags.remove("lane_markings");
            f.tags.insert("oneway".into(), "yes".into());
        }
        let dashes = markings(&inputs);
        assert!(!dashes.is_empty());
        assert!(dashes.clip(&[P::new(-105., 0.), P::new(105., 0.)], true).len() > 4);
    }

    #[test]
    fn a_double_centre_line_survives_an_uneven_partition_and_a_way_split() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(405.);
        inputs.photo = None;
        let way = |id, line| Feature {
            id: Id::new(Kind::OsmWay, id),
            source: 0, evidence: Evidence::Mapped, geometry: Geometry::Line(line),
            tags: [("highway","trunk"), ("lanes","2"), ("oneway","yes"), ("tunnel","yes"),
                ("layer","-1"), ("name","Town"), ("maxspeed","60")].map(|(k,v)| (k.into(), v.into())).into(),
        };
        inputs.features = vec![
            way(1, vec![(1, P::new(-170., 0.)), (2, P::new(185., 0.))]),
            way(2, vec![(3, P::new(185., 5.2)), (4, P::new(40., 5.5))]),
            way(3, vec![(4, P::new(40., 5.5)), (5, P::new(-170., 5.2))]),
        ];
        let (roads, _) = map_roads::build(&inputs);
        assert_eq!(roads.shared_bores.len(), 2);
        let paint = crate::build(&inputs, &roads);
        let edges = Shape::union(paint.paint.iter().filter(|m| m.kind == Marking::Edge && m.deck.is_some()).map(|m| m.polygon.clone()));
        for x in -140..158 {
            let x = f64::from(x) + 0.25;
            let half = 2.75 - 0.15 * (x - 40.).abs() / if x > 40. { 145. } else { 210. };
            let point = |y| P::new(x, y);
            assert!(edges.contains(point(half - 0.16)) && edges.contains(point(half + 0.16)), "missing pair at {x}");
            assert!(!edges.contains(point(half)), "no gap at {x}");
            assert_eq!(edges.clip(&[point(0.5), point(4.8)], true).len(), 2, "extra edge at {x}");
            assert!(edges.contains(point(-3.10)) && edges.contains(point(2. * half + 3.10)), "outer edges at {x}");
        }
    }
}
