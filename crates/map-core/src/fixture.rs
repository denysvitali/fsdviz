//! A made-up place in central Zurich for tests of every stage: a hillside
//! with a junction of a main road and a side street, a signalled zebra, a
//! roundabout, a bridge over a street, a tunnel, houses, trees, lamps, grass
//! and a pond. It spans several z16 tiles.
use crate::frame::{Frame, P};
use crate::geom::Polygon;
use crate::inputs::{Country, Feature, Geometry, Inputs, Terrain};
use crate::world::{Id, Kind};
use map_format::{proto::Evidence, TileId};
use std::f64::consts::TAU;

struct Town {
    features: Vec<Feature>,
    next: u64,
}

impl Town {
    fn add(&mut self, kind: Kind, tags: &str, geometry: Geometry) {
        self.next += 1;
        let tags = tags.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
        self.features.push(Feature { id: Id::new(kind, self.next), source: 0, evidence: Evidence::Mapped, tags, geometry });
    }

    /// Nodes at equal places get equal ids.
    fn way(&mut self, tags: &str, points: &[[f64; 2]]) {
        let nodes = points.iter().map(|&[x, y]| (node(x, y), P::new(x, y))).collect();
        self.add(Kind::OsmWay, tags, Geometry::Line(nodes));
    }

    fn node(&mut self, tags: &str, x: f64, y: f64) {
        self.add(Kind::OsmNode, tags, Geometry::Point(P::new(x, y)));
        // The id of a way's node at that place, as in OpenStreetMap.
        self.features.last_mut().unwrap().id = Id::new(Kind::OsmNode, node(x, y));
    }

    fn area(&mut self, tags: &str, corners: &[[f64; 2]]) {
        self.add(Kind::OsmWay, tags, Geometry::Area(Polygon::new(vec![corners.iter().map(|&c| P::from(c)).collect()])));
    }
}

fn node(x: f64, y: f64) -> u64 {
    ((x * 10.).round() as i64 + 100_000) as u64 * 1_000_000 + ((y * 10.).round() as i64 + 100_000) as u64
}

fn block(x: f64, y: f64, w: f64, d: f64) -> [[f64; 2]; 4] {
    [[x, y], [x + w, y], [x + w, y + d], [x, y + d]]
}

/// Sea level height of the made-up terrain.
pub fn height(p: P) -> f64 {
    408. + p.y * 0.03 + 4. * (p.x / 130.).sin() * (p.y / 170.).cos()
}

pub fn town() -> Inputs {
    let frame = Frame::new(TileId::containing(47.377_f64.to_radians(), 8.54_f64.to_radians(), 14));
    let mut t = Town { features: vec![], next: 0 };
    // West to east, through the junction at the origin and across a tile edge.
    t.way("highway=primary name=Seestrasse lanes=2 maxspeed=50 sidewalk=both", &[[-900., -30.], [-300., -10.], [-60., 0.], [-25., 0.], [0., 0.], [120., 0.], [300., 25.]]);
    t.way("highway=residential name=Hofweg maxspeed=30 sidewalk=both", &[[0., 0.], [0., 35.], [10., 140.], [60., 260.]]);
    t.way("highway=secondary name=Talweg lanes=3 turn:lanes:forward=left|through;right oneway=no sidewalk=both cycleway:right=lane", &[[0., 0.], [0., -150.], [-20., -300.]]);
    t.node("highway=crossing crossing=traffic_signals crossing:markings=zebra", -25., 0.);
    t.node("highway=crossing crossing=uncontrolled crossing_ref=zebra", 0., 35.);
    t.node("highway=crossing crossing=marked crossing:island=yes", 120., 0.);
    // A roundabout at (322, 25).
    let ring: Vec<_> = (0..=16).map(|i| { let a = TAU * (0.5 + f64::from(i % 16) / 16.); [322. + 22. * a.cos(), 25. + 22. * a.sin()] }).collect();
    t.way("highway=primary junction=roundabout name=Kreisel", &ring);
    t.way("highway=primary name=Ostring lanes=2", &[ring[8], [500., 40.], [900., 60.]]);
    // Over the side street on a bridge.
    t.way("highway=tertiary name=Hochbahn lanes=2", &[[-200., 150.], [-60., 152.]]);
    t.way("highway=tertiary name=Hochbahn lanes=2 bridge=yes layer=1", &[[-60., 152.], [70., 156.]]);
    t.way("highway=tertiary name=Hochbahn lanes=2", &[[70., 156.], [220., 160.]]);
    // Under everything, between two open ends.
    t.way("highway=secondary name=Tief lanes=2 oneway=yes", &[[-420., -200.], [-330., -198.]]);
    t.way("highway=secondary name=Tief lanes=2 oneway=yes tunnel=yes layer=-1", &[[-330., -198.], [-120., -196.]]);
    t.way("highway=secondary name=Tief lanes=2 oneway=yes", &[[-120., -196.], [-20., -194.], [0., -150.]]);
    t.way("highway=footway surface=asphalt", &[[-150., 20.], [-150., 120.]]);
    t.way("highway=motorway name=A3 lanes=2 oneway=yes maxspeed=100", &[[-900., 420.], [900., 460.]]);
    t.area("building=apartments building:levels=5 roof:shape=gabled roof:levels=1", &block(-70., 14., 34., 14.));
    t.area("building=house height=9 roof:shape=hipped", &block(18., 60., 12., 10.));
    t.area("building=retail building:levels=2 roof:shape=flat building:colour=#d8c8b0", &block(20., -50., 40., 28.));
    t.area("building=office height=31", &block(140., 18., 26., 22.));
    // An L across the tile edge.
    t.area("building=school building:levels=3", &[[-410., 40.], [-360., 40.], [-360., 55.], [-395., 55.], [-395., 90.], [-410., 90.]]);
    t.area("leisure=park", &block(-200., -120., 90., 70.));
    t.area("natural=water", &block(-180., -100., 40., 25.));
    t.area("landuse=forest leaf_type=needleleaved", &block(60., 200., 120., 90.));
    for i in 0..6 { t.node("natural=tree height=9", 40. + 12. * f64::from(i), 9.); }
    t.node("natural=tree leaf_type=needleleaved", -120., -130.);
    for i in 0..5 { t.node("highway=street_lamp", -260. + 40. * f64::from(i), -14.); }
    t.node("amenity=bench", -150., -52.);
    t.node("highway=bus_stop shelter=yes", 60., -7.);
    t.features.sort_by_key(|f| f.id);
    let step = 8.;
    let half = 150;
    let columns = 2 * half + 1;
    let origin = P::splat(-(half as f64) * step);
    let heights = (0..columns * columns).map(|i| height(origin + P::new((i % columns) as f64, (i / columns) as f64) * step) as f32).collect();
    Inputs {
        frame, country: Country::CH, borders: vec![], features: t.features,
        terrain: Terrain { origin, step, columns, heights }, deck_heights: Default::default(), photo: None, sources: vec!["synthetic".into()],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ways_connect_and_ids_are_unique() {
        let town = town();
        assert!(town.features.windows(2).all(|w| w[0].id < w[1].id));
        let ways: Vec<_> = town.features.iter().filter_map(|f| match &f.geometry { Geometry::Line(n) => Some(n), _ => None }).collect();
        assert_eq!(ways.iter().filter(|w| w.iter().any(|n| n.0 == node(0., 0.))).count(), 3);
        assert!((town.terrain.at(P::new(10., 20.)).unwrap() - height(P::new(10., 20.))).abs() < 0.1);
    }
}
