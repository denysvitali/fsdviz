//! Made-up places and what must hold in all of them.
#![allow(dead_code)]
use map_core::{geom, *};
use map_format::TileId;
use std::collections::BTreeMap;

pub struct Place {
    pub frame: Frame,
    pub features: Vec<Feature>,
    pub height: fn(P) -> f64,
    next: u64,
}

pub fn frame() -> Frame {
    Frame::new(TileId::containing(47.377_f64.to_radians(), 8.54_f64.to_radians(), 14))
}

pub fn id(x: f64, y: f64) -> u64 {
    ((x * 10.).round() as i64 + 100_000) as u64 * 1_000_000 + ((y * 10.).round() as i64 + 100_000) as u64
}

fn tags(text: &str) -> Tags {
    text.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect()
}

impl Place {
    pub fn new(height: fn(P) -> f64) -> Self {
        Self { frame: frame(), features: vec![], height, next: 0 }
    }

    fn add(&mut self, id: Id, text: &str, geometry: Geometry) -> &mut Self {
        self.features.push(Feature { id, source: 0, evidence: Evidence::Mapped, tags: tags(text), geometry });
        self
    }

    pub fn way(&mut self, text: &str, points: &[[f64; 2]]) -> &mut Self {
        self.next += 1;
        let nodes = points.iter().map(|&[x, y]| (id(x, y), P::new(x, y))).collect();
        self.add(Id::new(Kind::OsmWay, self.next), text, Geometry::Line(nodes))
    }

    pub fn node(&mut self, text: &str, x: f64, y: f64) -> &mut Self {
        self.add(Id::new(Kind::OsmNode, id(x, y)), text, Geometry::Point(P::new(x, y)))
    }

    pub fn area(&mut self, text: &str, corners: &[[f64; 2]]) -> &mut Self {
        self.next += 1;
        let ring = corners.iter().map(|&c| P::from(c)).collect();
        self.add(Id::new(Kind::OsmWay, self.next), text, Geometry::Area(Polygon::new(vec![ring])))
    }

    /// What another unit sees of this place.
    pub fn inputs_for(&self, frame: Frame) -> Inputs {
        let there = |p: P| { let (lat, lon) = self.frame.unproject(p); frame.project(lat, lon) };
        let back = |p: P| { let (lat, lon) = frame.unproject(p); self.frame.project(lat, lon) };
        let reach = frame.side / 2. + MARGIN;
        let limits = [P::splat(-reach), P::splat(reach)];
        let mut features: Vec<Feature> = self.features.iter().filter_map(|f| {
            let geometry = match &f.geometry {
                Geometry::Point(p) => Geometry::Point(there(*p)),
                Geometry::Line(l) => Geometry::Line(l.iter().map(|n| (n.0, there(n.1))).collect()),
                Geometry::Area(p) => Geometry::Area(Polygon { rings: p.rings.iter().map(|r| r.iter().map(|&p| there(p)).collect()).collect() }),
            };
            let bounds = match &geometry {
                Geometry::Point(p) => [*p, *p],
                Geometry::Line(l) => geom::bounds(l.iter().map(|n| &n.1)),
                Geometry::Area(p) => p.bounds(),
            };
            geom::overlaps(bounds, limits).then(|| Feature { geometry, ..f.clone() })
        }).collect();
        features.sort_by_key(|f| f.id);
        // As from map-ingest: 300 m more than the rest, on places that all
        // units share.
        let step = frame.side / 512.;
        let half = ((reach + 300.) / step).ceil() as i64;
        let columns = (2 * half + 1) as usize;
        let origin = P::splat(-half as f64 * step);
        let heights = (0..columns * columns).map(|i| (self.height)(back(origin + P::new((i % columns) as f64, (i / columns) as f64) * step)) as f32).collect();
        Inputs {
            frame, country: Country::CH, borders: vec![], features, terrain: Terrain { origin, step, columns, heights },
            bore_heights: Default::default(), photo: None, sources: vec!["synthetic".into()],
        }
    }

    pub fn build(&self) -> (Roads, Ground) {
        let inputs = self.inputs_for(self.frame);
        let (roads, ground) = map_roads::build(&inputs);
        check(&roads, &ground);
        (roads, ground)
    }
}

/// What must hold anywhere.
pub fn check(roads: &Roads, ground: &Ground) {
    assert!(ground.heights.iter().all(|h| h.is_finite()));
    let shapes = [&roads.asphalt, &roads.sidewalk, &roads.island];
    for (i, a) in shapes.iter().enumerate() {
        for polygon in &a.0 { assert!(polygon.rings.iter().flatten().all(|p| p.is_finite())); }
        for b in &shapes[i + 1..] {
            // Rounding to the overlay grid along kilometres of kerb.
            let shared = a.and(b).area();
            assert!(shared < 0.5, "surfaces overlap by {shared} m²");
        }
    }
    let mut nodes: BTreeMap<u64, (P, f64)> = BTreeMap::new();
    for road in &roads.roads {
        assert_eq!(road.line.len(), road.heights.len());
        assert!(road.line.len() > 1 && road.from != road.to);
        assert!(road.line.iter().chain([&P::ZERO]).all(|p| p.is_finite()) && road.heights.iter().all(|h| h.is_finite()));
        assert!(road.line.windows(2).all(|w| w[0].distance(w[1]) > 1e-7));
        for (node, k) in [(road.from, 0), (road.to, road.line.len() - 1)] {
            let (p, h) = *nodes.entry(node).or_insert((road.line[k], road.heights[k]));
            assert!(p.distance(road.line[k]) < 1e-6);
            assert!((h - road.heights[k]).abs() < 0.01, "a step of {} m at node {node}, {p}", h - road.heights[k]);
        }
    }
    for deck in &roads.decks {
        assert_eq!(deck.line.len(), deck.heights.len());
        assert!(deck.heights.iter().all(|h| h.is_finite()) && !deck.roads.is_empty() && !deck.asphalt.is_empty());
        assert!(deck.asphalt.minus(&deck.outline).area() < 0.1);
    }
    for site in &roads.sites { assert!(site.road < roads.roads.len() && site.station <= geom::length(&roads.roads[site.road].line) + 1e-6); }
}
