//! Points, lines and areas from OpenStreetMap's nodes, ways and relations.
use map_core::geom::ring_contains;
use map_core::world::{Id, Kind};
use map_core::{Evidence, Feature, Frame, Geometry, Polygon, Tags, MARGIN, P};
use std::collections::BTreeMap;

/// Latitude and longitude in degrees.
pub type Place = [f64; 2];
type Nodes = Vec<(u64, Place)>;

#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Point(Place),
    Line(Nodes),
    /// An outer ring and its holes, open.
    Area(Vec<Vec<Place>>),
}

/// A [`Feature`] that isn't on a unit's plane yet.
#[derive(Clone, Debug, PartialEq)]
pub struct Item {
    pub id: Id,
    pub tags: Tags,
    pub shape: Shape,
    /// Smallest and largest latitude and longitude.
    bounds: [Place; 2],
}

/// Bits of a relation's number. The number of the ring is above.
const RELATION: u32 = 40;

impl Item {
    pub fn new(id: Id, tags: Tags, shape: Shape) -> Self {
        let mut bounds = [[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]];
        let mut grow = |p: &Place| for i in 0..2 {
            bounds[0][i] = bounds[0][i].min(p[i]);
            bounds[1][i] = bounds[1][i].max(p[i]);
        };
        match &shape {
            Shape::Point(p) => grow(p),
            Shape::Line(line) => line.iter().for_each(|n| grow(&n.1)),
            Shape::Area(rings) => rings.iter().flatten().for_each(grow),
        }
        Self { id, tags, shape, bounds }
    }

    pub fn point(id: u64, tags: Tags, at: Place) -> Self {
        Self::new(Id::new(Kind::OsmNode, id), tags, Shape::Point(at))
    }

    pub fn way(id: u64, tags: Tags, mut nodes: Nodes) -> Option<Self> {
        nodes.dedup_by_key(|n| n.0);
        if nodes.len() < 2 { return None; }
        let closed = nodes.len() > 3 && nodes[0].0 == nodes[nodes.len() - 1].0;
        let shape = if closed && is_area(&tags) {
            nodes.pop();
            Shape::Area(vec![nodes.into_iter().map(|n| n.1).collect()])
        } else {
            Shape::Line(nodes)
        };
        Some(Self::new(Id::new(Kind::OsmWay, id), tags, shape))
    }

    /// One area for each outer ring, since a hole belongs to one of them and
    /// later stages want simple outlines. The first keeps the relation's id.
    /// Others have their rank above bit 40, by the ring's smallest node.
    /// Rings nest by where they lie: roles are often wrong. Also returns
    /// whether every ring was closed.
    pub fn relation(id: u64, tags: Tags, members: &[(Nodes, bool)]) -> (Vec<Self>, bool) {
        let (mut rings, whole) = rings(members);
        rings.sort_by_key(|r| r.nodes.iter().map(|n| n.0).min());
        let flat: Vec<Vec<P>> = rings.iter().map(|r| r.nodes.iter().map(|n| P::new(n.1[1], n.1[0])).collect()).collect();
        let boxes: Vec<_> = flat.iter().map(map_core::geom::bounds).collect();
        let areas: Vec<f64> = flat.iter().map(|r| map_core::geom::ring_area(r).abs()).collect();
        // Rings may touch in a node: look at one that isn't shared.
        let within = |i: usize, j: usize| {
            areas[j] > areas[i] && map_core::geom::overlaps(boxes[i], boxes[j]) && {
                let own = rings[i].nodes.iter().position(|n| rings[j].nodes.iter().all(|m| m.0 != n.0));
                ring_contains(&flat[j], own.map_or_else(|| (flat[i][0] + flat[i][1]) / 2., |k| flat[i][k]))
            }
        };
        let around: Vec<Vec<usize>> = (0..rings.len()).map(|i| (0..rings.len()).filter(|&j| j != i && within(i, j)).collect()).collect();
        // A ring marked as a hole that lies in nothing: what it is a hole of
        // is missing.
        let outer: Vec<bool> = (0..rings.len()).map(|i| around[i].len().is_multiple_of(2) && !rings[i].inner).collect();
        let places = |i: usize| rings[i].nodes.iter().map(|n| n.1).collect::<Vec<_>>();
        let mut out: Vec<Self> = vec![];
        for i in (0..rings.len()).filter(|&i| outer[i]) {
            let holes = (0..rings.len()).filter(|&h| {
                !outer[h] && around[h].len() % 2 == 1 && around[h].iter().copied().filter(|&j| outer[j]).min_by(|&a, &b| areas[a].total_cmp(&areas[b])) == Some(i)
            });
            let shape = Shape::Area(std::iter::once(i).chain(holes).map(places).collect());
            let id = Id::new(Kind::OsmRelation, (out.len() as u64) << RELATION | id);
            out.push(Self::new(id, tags.clone(), shape));
        }
        (out, whole)
    }

    /// On the unit's plane, if any of it lies within the margin.
    pub fn feature(&self, frame: &Frame, source: u32, evidence: Evidence) -> Option<Feature> {
        self.with_margin(frame, source, evidence, MARGIN)
    }

    pub fn with_margin(&self, frame: &Frame, source: u32, evidence: Evidence, margin: f64) -> Option<Feature> {
        let reach = frame.side / 2. + margin;
        let area = [P::splat(-reach), P::splat(reach)];
        let project = |p: &Place| frame.project(p[0], p[1]);
        let corners = [project(&self.bounds[0]), project(&self.bounds[1])];
        if !map_core::geom::overlaps(corners, area) { return None; }
        let geometry = match &self.shape {
            Shape::Point(p) => Geometry::Point(project(p)),
            Shape::Line(line) => Geometry::Line(line.iter().map(|n| (n.0, project(&n.1))).collect()),
            Shape::Area(rings) => Geometry::Area(Polygon::new(rings.iter().map(|r| r.iter().map(project).collect()).collect())),
        };
        let inside = match &geometry {
            Geometry::Point(_) => true,
            Geometry::Line(line) => line.windows(2).any(|w| crosses(w[0].1, w[1].1, reach)),
            Geometry::Area(polygon) => polygon.contains(P::ZERO)
                || polygon.rings.iter().any(|r| (0..r.len()).any(|i| crosses(r[i], r[(i + 1) % r.len()], reach))),
        };
        inside.then(|| Feature { id: self.id, source, evidence, tags: self.tags.clone(), geometry })
    }
}

/// Whether a segment touches the square within `reach` of the origin.
pub(crate) fn crosses(a: P, b: P, reach: f64) -> bool {
    let (mut from, mut to) = (0_f64, 1_f64);
    for (a, d) in [(a.x, b.x - a.x), (a.y, b.y - a.y)] {
        if d == 0. {
            if a.abs() > reach { return false; }
        } else {
            let (s, t) = ((-reach - a) / d, (reach - a) / d);
            from = from.max(s.min(t));
            to = to.min(s.max(t));
        }
    }
    from <= to
}

struct Ring {
    /// Open.
    nodes: Nodes,
    /// All of it was marked as a hole.
    inner: bool,
}

/// Joins ways end to end. False if some don't close.
fn rings(members: &[(Nodes, bool)]) -> (Vec<Ring>, bool) {
    let mut ends: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    let mut used = vec![false; members.len()];
    for (i, (way, _)) in members.iter().enumerate() {
        match (way.first(), way.last()) {
            (Some(a), Some(b)) if way.len() > 1 => for n in [a.0, b.0] { ends.entry(n).or_default().push(i); },
            _ => used[i] = true,
        }
    }
    let (mut out, mut whole) = (vec![], true);
    for start in 0..members.len() {
        if std::mem::replace(&mut used[start], true) { continue; }
        let (mut nodes, mut inner) = members[start].clone();
        while nodes[0].0 != nodes[nodes.len() - 1].0 {
            let end = nodes[nodes.len() - 1].0;
            let Some(&next) = ends[&end].iter().find(|&&i| !used[i]) else { break };
            used[next] = true;
            inner &= members[next].1;
            let way = &members[next].0;
            if way[0].0 == end { nodes.extend(&way[1..]) } else { nodes.extend(way.iter().rev().skip(1)) }
        }
        if nodes.len() > 3 && nodes[0].0 == nodes[nodes.len() - 1].0 {
            nodes.pop();
            out.push(Ring { nodes, inner });
        } else {
            whole = false;
        }
    }
    (out, whole)
}

/// Whether a closed way is a surface. A road or path goes around in circles
/// unless it says otherwise. A fence around a garden is that garden, with
/// its `barrier` tag.
fn is_area(tags: &Tags) -> bool {
    let tag = |k: &str| tags.get(k).map_or("", String::as_str);
    match tag("area") {
        "yes" => return true,
        "no" => return false,
        _ => {}
    }
    if !matches!(tag("highway"), "" | "platform" | "rest_area" | "services" | "elevator") { return false; }
    tags.iter().any(|(k, v)| v != "no" && match k.as_str() {
        "building" | "building:part" | "landuse" | "amenity" | "shop" | "tourism" | "historic" | "place" | "office" | "craft" | "healthcare"
        | "emergency" | "area:highway" | "club" | "military" | "golf" | "cemetery" | "water" | "allotments" | "landcover" => true,
        "highway" => true,
        "leisure" => !matches!(v.as_str(), "track" | "slipway"),
        "natural" => !matches!(v.as_str(), "coastline" | "cliff" | "ridge" | "arete" | "tree_row" | "valley" | "gorge" | "earth_bank"),
        "man_made" => !matches!(v.as_str(), "cutline" | "embankment" | "dyke" | "pipeline" | "goods_conveyor"),
        "waterway" => matches!(v.as_str(), "riverbank" | "dock" | "boatyard" | "dam" | "fuel"),
        "railway" => matches!(v.as_str(), "platform" | "station" | "turntable" | "roundhouse" | "depot"),
        "aeroway" => !matches!(v.as_str(), "taxiway" | "runway" | "jet_bridge" | "parking_position"),
        "power" => matches!(v.as_str(), "plant" | "substation" | "generator" | "transformer"),
        "public_transport" => matches!(v.as_str(), "platform" | "station"),
        "indoor" => matches!(v.as_str(), "room" | "area" | "corridor"),
        _ => false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tags(text: &str) -> Tags {
        text.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect()
    }

    fn ring(first: u64, x: f64, side: f64) -> Nodes {
        [[0., 0.], [0., 1.], [1., 1.], [1., 0.], [0., 0.]].iter().enumerate()
            .map(|(i, p)| (first + i as u64 % 4, [x + p[0] * side, x + p[1] * side])).collect()
    }

    #[test]
    fn closed_ways() {
        let area = |t| matches!(Item::way(1, tags(t), ring(1, 0., 1.)).unwrap().shape, Shape::Area(_));
        for t in ["building=yes", "highway=pedestrian area=yes", "area:highway=primary", "landuse=grass barrier=fence", "highway=platform", "natural=water"] {
            assert!(area(t), "{t}");
        }
        for t in ["highway=pedestrian", "junction=roundabout highway=primary", "barrier=hedge", "building=no", "natural=cliff", "amenity=x area=no", "name=x"] {
            assert!(!area(t), "{t}");
        }
        let Shape::Line(line) = Item::way(1, tags("barrier=wall"), ring(1, 0., 1.)).unwrap().shape else { panic!() };
        assert_eq!(line.len(), 5);
    }

    #[test]
    fn multipolygons_nest() {
        let split = |r: Nodes| [r[..3].to_vec(), r[2..].iter().rev().copied().collect()];
        let [a, b] = split(ring(10, 0., 10.));
        // A wood, a lake in it, an island in that, and a second wood.
        let members = vec![(a, false), (ring(20, 1., 5.), true), (ring(30, 2., 1.), true), (b, false), (ring(40, 20., 1.), false)];
        let (items, whole) = Item::relation(7, tags("natural=wood"), &members);
        assert!(whole);
        let rings = |i: &Item| match &i.shape { Shape::Area(r) => r.len(), _ => 0 };
        // The island is mislabelled as a hole, and dropped rather than wood.
        assert_eq!(items.iter().map(rings).collect::<Vec<_>>(), [2, 1]);
        assert_eq!(items.iter().map(|i| i.id.number()).collect::<Vec<_>>(), [7, 1 << 40 | 7]);
        // Without its outer ring, a hole isn't a wood.
        let (items, whole) = Item::relation(7, tags("natural=wood"), &members[..2]);
        assert!(!whole && items.is_empty());
    }

    #[test]
    fn keeps_what_reaches_the_unit() {
        let frame = Frame::new(map_format::TileId::containing(47.377_f64.to_radians(), 8.54_f64.to_radians(), 14));
        let at = |x: f64, y: f64| { let (a, b) = frame.unproject(P::new(x, y)); [a, b] };
        let line = |a, b| Item::way(1, tags("highway=service"), vec![(1, a), (2, b)]).unwrap();
        let far = frame.side;
        assert!(line(at(-far, 0.), at(far, 0.)).feature(&frame, 0, Evidence::Mapped).is_some());
        // Its bounding box does, but it cuts the corner.
        assert!(line(at(-1.5 * far, 0.), at(0., 1.5 * far)).feature(&frame, 0, Evidence::Mapped).is_none());
        let around = Item::new(Id::new(Kind::OsmWay, 2), Tags::new(), Shape::Area(vec![vec![at(-far, -far), at(far, -far), at(far, far), at(-far, far)]]));
        let feature = around.feature(&frame, 0, Evidence::Mapped).unwrap();
        let Geometry::Area(polygon) = feature.geometry else { panic!() };
        assert!((polygon.area() / (4. * far * far) - 1.).abs() < 1e-6);
    }
}
