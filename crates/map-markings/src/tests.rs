use super::*;
use map_core::{fixture, geom, Divider, Evidence, Kind, Polygon, Road, Shape, Side, Site};

/// A two-lane street in town, 6.5 m wide.
pub fn road(line: &[[f64; 2]]) -> Road {
    let node = |p: [f64; 2]| ((p[0] + 5000.) * 1e8 + p[1] + 5000.) as u64;
    let line: Vec<P> = line.iter().map(|&p| P::from(p)).collect();
    Road {
        id: Id::new(Kind::OsmWay, 1), from: node(line[0].into()), to: node(line[line.len() - 1].into()), heights: vec![0.; line.len()], line,
        class: "tertiary".into(), name: String::new(), width: 6.5, width_evidence: Evidence::Inferred, lanes: 2, forward: 1, oneway: false,
        roundabout: false, layer: 0, structure: Structure::Ground, speed: 50, unpaved: false, divider: Divider::Dashed,
        left: Side::default(), right: Side::default(), turns: vec![], turns_back: vec![],
    }
}

pub fn site(road: usize, station: f64) -> Site {
    Site { id: Id::new(Kind::OsmNode, 1), road, station, zebra: true, signals: false, island: false }
}

pub fn town(roads: Vec<Road>, sites: Vec<Site>) -> Roads {
    let strokes = roads.iter().flat_map(|r| geom::stroke(&r.line, r.width, geom::Cap::Round).0);
    Roads { asphalt: Shape::union(strokes), roads, sites, ..Default::default() }
}

fn inputs(country: Country) -> Inputs {
    Inputs { country, features: vec![], ..fixture::town() }
}

fn of(m: &Markings, kind: Marking) -> Vec<&map_core::Paint> {
    m.paint.iter().filter(|p| p.kind == kind).collect()
}

/// No two polygons overlap and all lie on the asphalt.
fn check(m: &Markings, roads: &Roads) {
    for (i, a) in m.paint.iter().enumerate() {
        let shape = Shape::from(a.polygon.clone());
        let surface = a.deck.map_or(&roads.asphalt, |d| &roads.decks[d].asphalt);
        assert!(shape.minus(surface).area() < 0.01, "{a:?}");
        for b in &m.paint[i + 1..] {
            if a.deck != b.deck || !geom::overlaps(a.polygon.bounds(), b.polygon.bounds()) { continue; }
            assert!(shape.and(&Shape::from(b.polygon.clone())).area() < 0.005, "{a:?} {b:?}");
        }
    }
}

#[test]
fn a_crossing_has_the_countrys_paint() {
    let roads = town(vec![road(&[[-60., 0.], [60., 0.]])], vec![site(0, 60.)]);
    for (country, ink) in [(Country::CH, Material::PaintYellow), (Country::IT, Material::PaintWhite)] {
        let m = build(&inputs(country), &roads);
        check(&m, &roads);
        let bars = of(&m, Marking::Zebra);
        assert_eq!((bars.len(), m.crossings[0].stripes), (6, 6));
        assert!(bars.iter().all(|b| b.material == ink && (b.polygon.area() - 2.).abs() < 0.01 && b.evidence == Evidence::Inferred));
        assert!(of(&m, Marking::Lane).iter().all(|l| { let [lo, hi] = l.polygon.bounds(); hi.x < -2.3 || lo.x > 2.3 }));
    }
    let mut signalled = roads.clone();
    signalled.sites[0] = Site { zebra: false, signals: true, ..site(0, 60.) };
    let m = build(&inputs(Country::DE), &signalled);
    check(&m, &signalled);
    assert!(!m.crossings[0].zebra && of(&m, Marking::Zebra).iter().all(|b| b.polygon.centroid().x.abs() > 1.7));
    assert_eq!(of(&m, Marking::Stop).len(), 2);
}

#[test]
fn a_refuge_stays_clear() {
    let mut roads = town(vec![Road { width: 9.5, ..road(&[[-60., 0.], [60., 0.]]) }], vec![Site { island: true, ..site(0, 60.) }]);
    let island: Shape = Polygon::rectangle([P::new(-5., -0.75), P::new(5., 0.75)]).into();
    roads.asphalt = roads.asphalt.minus(&island);
    let m = build(&inputs(Country::DE), &roads);
    check(&m, &roads);
    assert_eq!(of(&m, Marking::Zebra).len(), 8);
    assert!(of(&m, Marking::Hatch).len() >= 2);
}

#[test]
fn dashes_count_from_the_roads_start() {
    let roads = town(vec![road(&[[-60., 0.], [60., 0.]])], vec![]);
    let m = build(&inputs(Country::CH), &roads);
    let lanes = of(&m, Marking::Lane);
    assert_eq!(lanes.len(), 14);
    assert!(lanes.iter().take(13).enumerate().all(|(i, l)| (l.polygon.bounds()[0].x + 60. - 9. * i as f64).abs() < 0.01));
}

#[test]
fn the_town_is_painted_without_overlaps() {
    let (roads, _) = map_roads::build(&fixture::town());
    let m = build(&fixture::town(), &roads);
    assert_eq!(m.crossings.len(), roads.sites.len());
    check(&m, &roads);
}
