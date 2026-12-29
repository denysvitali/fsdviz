//! What the Map Inspector shows on top: where tiles end, what the map knows
//! and how it knows it.
use map_runtime::ground::Ground;
use glam::DVec3;
use map_format::proto::{DebugTile, Evidence, Line, Marking, Material, Polygon, SemanticTile, Structure};
use map_format::{geo, TileId, SEMANTIC_EXTENT, UNIT};
use map_render::Segment;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Layers {
    pub borders: bool,
    pub roads: bool,
    /// Outlines of paint, buildings and crossings by how they are known.
    pub evidence: bool,
    pub notes: bool,
}

/// Text at a place: latitude, longitude and height.
pub struct Label {
    pub at: DVec3,
    pub text: String,
}

/// Metres around the viewer.
const REACH: f64 = 350.;

pub fn colour(e: Evidence) -> [u8; 4] {
    match e {
        Evidence::Surveyed => [46, 204, 113, 235],
        Evidence::Measured => [26, 188, 196, 235],
        Evidence::Mapped => [70, 140, 255, 235],
        Evidence::Detected => [255, 176, 32, 235],
        Evidence::Inferred => [232, 84, 214, 235],
        Evidence::Procedural => [240, 72, 60, 235],
        Evidence::Unknown => [150, 150, 150, 235],
    }
}

/// Coordinates of a unit's semantic and debug tile.
struct Unit(TileId);

impl Unit {
    fn at(&self, [x, y]: [i32; 2]) -> (f64, f64) {
        self.0.at(f64::from(x) / SEMANTIC_EXTENT, f64::from(y) / SEMANTIC_EXTENT)
    }

    /// Metres east and south of a place.
    fn local(&self, p: [i32; 2], (lat, lon): (f64, f64)) -> [f64; 2] {
        let ([u, v], metres) = (self.0.fraction(lat, lon), self.0.metres());
        [(f64::from(p[0]) / SEMANTIC_EXTENT - u) * metres, (f64::from(p[1]) / SEMANTIC_EXTENT - v) * metres]
    }
}

struct Pen<'a> {
    ground: &'a Ground,
    eye: (f64, f64),
    out: Vec<Segment>,
}

impl Pen<'_> {
    fn point(&self, unit: &Unit, p: [i32; 2], lift: f64) -> DVec3 {
        let (lat, lon) = unit.at(p);
        geo::ecef(lat, lon, self.ground.top(lat, lon).unwrap_or(0.) + lift)
    }

    fn line(&mut self, unit: &Unit, points: &[[i32; 2]], lift: f64, rgba: [u8; 4], width: f32) {
        for w in points.windows(2) {
            let [a, b] = [w[0], w[1]].map(|p| unit.local(p, self.eye));
            let near = |p: [f64; 2]| p[0].hypot(p[1]) < REACH;
            if !near(a) && !near(b) && !near([(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.]) { continue; }
            // Follow the ground between far points.
            let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / 12.).ceil().max(1.) as i32;
            let at = |i: i32| [0, 1].map(|k| w[0][k] + ((i64::from(w[1][k] - w[0][k]) * i64::from(i)) / i64::from(n)) as i32);
            for i in 0..n { self.out.push(Segment { ends: [self.point(unit, at(i), lift), self.point(unit, at(i + 1), lift)], rgba, width }); }
        }
    }

    fn outline(&mut self, unit: &Unit, polygon: &Option<Polygon>, lift: f64, rgba: [u8; 4], width: f32) {
        for ring in polygon.iter().flat_map(|p| &p.rings) {
            let mut points: Vec<_> = ring.points().collect();
            if let Some(first) = points.first().copied() { points.push(first); }
            self.line(unit, &points, lift, rgba, width);
        }
    }
}

fn unit(x: u32, y: u32) -> Unit {
    Unit(TileId { z: UNIT, x, y })
}

pub struct Overlay {
    pub lines: Vec<Segment>,
    pub labels: Vec<Label>,
}

pub fn overlay(layers: Layers, eye: (f64, f64), ground: &Ground, drawn: &[TileId], semantic: &[impl AsRef<SemanticTile>], debug: &[impl AsRef<DebugTile>]) -> Overlay {
    let mut pen = Pen { ground, eye, out: vec![] };
    let mut labels = vec![];
    if layers.borders {
        for id in drawn {
            let rgba = match id.z { 16 => [60, 220, 120, 230], 14 => [255, 190, 40, 230], _ => [255, 80, 60, 230] };
            let at = |u: f64, v: f64| {
                let (lat, lon) = id.at(u, v);
                geo::ecef(lat, lon, ground.top(lat, lon).unwrap_or(0.) + 0.6)
            };
            for i in 0..8 {
                let (s, t) = (f64::from(i) / 8., f64::from(i + 1) / 8.);
                for ends in [[at(s, 0.), at(t, 0.)], [at(0., s), at(0., t)], [at(s, 1.), at(t, 1.)], [at(1., s), at(1., t)]] {
                    pen.out.push(Segment { ends, rgba, width: 2.5 });
                }
            }
            labels.push(Label { at: at(0.5, 0.5), text: id.to_string() });
        }
    }
    for tile in semantic {
        let tile = tile.as_ref();
        let unit = unit(tile.x, tile.y);
        if layers.roads {
            for r in &tile.roads {
                let points: Vec<_> = r.line.iter().flat_map(Line::points).collect();
                let rgba = match r.structure() {
                    Structure::Bridge => [255, 150, 60, 235],
                    Structure::Tunnel => [150, 120, 255, 235],
                    Structure::Ground => colour(r.width_evidence()),
                };
                pen.line(&unit, &points, 0.25, rgba, if r.lanes > 0 { 4. } else { 2. });
            }
        }
        if layers.evidence {
            for p in &tile.paint { pen.outline(&unit, &p.polygon, 0.06, colour(p.evidence()), 2.); }
            for b in &tile.buildings { pen.outline(&unit, &b.polygon, 0.4, colour(b.height_evidence()), 3.); }
            for c in &tile.crossings {
                let rgba = colour(c.evidence());
                let (lat, lon) = unit.at([c.x, c.y]);
                let foot = pen.point(&unit, [c.x, c.y], 0.);
                pen.out.push(Segment { ends: [foot, foot + geo::axes(lat, lon)[1] * 4.], rgba, width: 5. });
            }
        }
    }
    if layers.notes {
        for tile in debug {
            let tile = tile.as_ref();
            let unit = unit(tile.x, tile.y);
            for n in &tile.notes {
                let [x, y] = unit.local([n.x, n.y], eye);
                if x.hypot(y) > REACH { continue; }
                let (lat, lon) = unit.at([n.x, n.y]);
                let (foot, up) = (pen.point(&unit, [n.x, n.y], 0.), geo::axes(lat, lon)[1]);
                pen.out.push(Segment { ends: [foot, foot + up * 3.], rgba: [255, 255, 255, 220], width: 2. });
                labels.push(Label { at: foot + up * 3., text: format!("{}: {}", n.stage, n.text) });
            }
        }
    }
    Overlay { lines: pen.out, labels }
}

/// What was clicked.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Picked {
    pub kind: &'static str,
    pub id: u64,
    /// "osm way 123", for people and links.
    pub source: String,
    pub evidence: &'static str,
    pub confidence: u32,
    /// Index into the snapshot's sources.
    pub dataset: Option<u32>,
    pub facts: Vec<(String, String)>,
    /// Latitude, longitude and height of the click, degrees and metres.
    pub at: (f64, f64, f64),
    pub outline: Vec<Segment>,
}

impl Picked {
    pub fn osm(&self) -> Option<String> {
        let mut words = self.source.strip_prefix("osm ")?.split(' ');
        let (kind, number) = (words.next()?, words.next()?);
        (["node", "way", "relation"].contains(&kind) && number.parse::<u64>().is_ok()).then(|| format!("https://www.openstreetmap.org/{kind}/{number}"))
    }
}

fn contains(unit: &Unit, polygon: &Option<Polygon>, eye: (f64, f64)) -> bool {
    let mut inside = false;
    for ring in polygon.iter().flat_map(|p| &p.rings) {
        let points: Vec<_> = ring.points().map(|p| unit.local(p, eye)).collect();
        for i in 0..points.len() {
            let ([ax, ay], [bx, by]) = (points[i], points[(i + 1) % points.len()]);
            if (ay > 0.) != (by > 0.) && 0. < (bx - ax) * -ay / (by - ay) + ax { inside = !inside; }
        }
    }
    inside
}

fn distance(unit: &Unit, line: &Option<Line>, eye: (f64, f64)) -> f64 {
    let points: Vec<_> = line.iter().flat_map(Line::points).map(|p| unit.local(p, eye)).collect();
    points.windows(2).map(|w| {
        let (a, d) = (w[0], [w[1][0] - w[0][0], w[1][1] - w[0][1]]);
        let t = (-(a[0] * d[0] + a[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-9)).clamp(0., 1.);
        (a[0] + d[0] * t).hypot(a[1] + d[1] * t)
    }).fold(f64::INFINITY, f64::min)
}

/// The first thing along a ray: a building, else what lies where it meets the
/// ground, the smallest first.
pub fn pick(eye: DVec3, ray: DVec3, ground: &Ground, semantic: &[impl AsRef<SemanticTile>], debug: &[impl AsRef<DebugTile>]) -> Option<Picked> {
    let floor = ground.hit(eye, ray, 3000.);
    let reach = floor.map_or(600., |(lat, lon, h)| geo::ecef(lat, lon, h).distance(eye));
    let mut found = None;
    let tiles = || semantic.iter().map(|t| (t.as_ref(), unit(t.as_ref().x, t.as_ref().y)));
    let mut t = 1.;
    'march: while t < reach {
        let (lat, lon, h) = geo::geographic(eye + ray * t);
        for (tile, unit) in tiles() {
            let [u, v] = unit.0.fraction(lat, lon);
            if !(0. ..1.).contains(&u) || !(0. ..1.).contains(&v) { continue; }
            let above = h - ground.top(lat, lon).unwrap_or(h);
            for b in &tile.buildings {
                if above < f64::from(b.min_height_cm) * 0.01 || above > f64::from(b.height_cm) * 0.01 || !contains(&unit, &b.polygon, (lat, lon)) { continue; }
                let mut pen = Pen { ground, eye: (lat, lon), out: vec![] };
                pen.outline(&unit, &b.polygon, 0.4, [255, 255, 255, 255], 4.);
                found = Some(Picked {
                    kind: "building", id: b.id, evidence: b.height_evidence().as_str_name(), at: (lat, lon, h), outline: pen.out,
                    facts: facts(&[
                        ("use", b.r#use.clone()), ("height", format!("{:.1} m", f64::from(b.height_cm) * 0.01)), ("levels", b.levels.to_string()),
                        ("roof", b.roof().as_str_name().to_lowercase()), ("walls", format!("#{:06x}", b.wall_rgb)), ("tiles", format!("#{:06x}", b.roof_rgb)),
                    ]),
                    ..Default::default()
                });
                break 'march;
            }
        }
        t += (t * 0.01).clamp(0.4, 4.);
    }
    if found.is_none() {
        let (lat, lon, h) = floor?;
        let here = (lat, lon);
        let mut pen = Pen { ground, eye: here, out: vec![] };
        let mut best = f64::INFINITY;
        let mut offer = |size: f64, make: &mut dyn FnMut() -> Picked| if size < best {
            best = size;
            found = Some(Picked { at: (lat, lon, h), ..make() });
        };
        for (tile, unit) in tiles() {
            for p in &tile.props {
                let [x, y] = unit.local([p.x, p.y], here);
                let d = x.hypot(y);
                if d < 0.8 {
                    offer(d, &mut || Picked {
                        kind: "prop", evidence: p.evidence().as_str_name(),
                        facts: facts(&[("model", p.model().as_str_name().to_lowercase()), ("height", format!("{:.1} m", f64::from(p.height_mm) * 1e-3))]), ..Default::default()
                    });
                }
            }
            for p in tile.paint.iter().filter(|p| contains(&unit, &p.polygon, here)) {
                pen.out.clear();
                pen.outline(&unit, &p.polygon, 0.08, [255; 4], 4.);
                offer(1., &mut || Picked {
                    kind: "paint", evidence: p.evidence().as_str_name(), confidence: p.confidence, outline: pen.out.clone(),
                    facts: facts(&[
                        ("kind", Marking::as_str_name(&p.kind()).to_lowercase()),
                        ("material", p.material().as_str_name().to_lowercase()),
                        ("colour", if p.rgb == 0 { String::new() } else { format!("#{:06x}", p.rgb) }),
                    ]), ..Default::default()
                });
            }
            for c in &tile.crossings {
                let [x, y] = unit.local([c.x, c.y], here);
                if x.hypot(y) < 3. {
                    offer(2., &mut || Picked {
                        kind: "crossing", id: c.id, evidence: c.evidence().as_str_name(), confidence: c.confidence,
                        facts: facts(&[("zebra", c.zebra.to_string()), ("stripes", c.stripes.to_string()), ("signals", c.signals.to_string()), ("island", c.island.to_string())]), ..Default::default()
                    });
                }
            }
            for r in &tile.roads {
                let d = distance(&unit, &r.line, here);
                if d > (f64::from(r.width_cm) * 0.005).max(1.5) { continue; }
                pen.out.clear();
                pen.line(&unit, &r.line.iter().flat_map(Line::points).collect::<Vec<_>>(), 0.3, [255; 4], 5.);
                offer(10. + d, &mut || Picked {
                    kind: "road", id: r.id, evidence: r.width_evidence().as_str_name(), outline: pen.out.clone(),
                    facts: facts(&[
                        ("name", r.name.clone()), ("class", r.class.clone()), ("width", format!("{:.1} m", f64::from(r.width_cm) * 0.01)), ("lanes", format!("{} ({} ahead)", r.lanes, r.lanes_forward)),
                        ("speed", r.speed.to_string()), ("layer", r.layer.to_string()), ("structure", r.structure().as_str_name().to_lowercase()), ("oneway", r.oneway.to_string()),
                    ]),
                    ..Default::default()
                });
            }
            for a in tile.areas.iter().filter(|a| contains(&unit, &a.polygon, here)) {
                offer(1000., &mut || Picked { kind: "area", facts: facts(&[("material", Material::as_str_name(&a.material()).to_lowercase())]), ..Default::default() });
            }
        }
    }
    let mut found = found?;
    if found.id != 0 {
        if let Some(f) = debug.iter().flat_map(|d| &d.as_ref().features).find(|f| f.id == found.id) {
            found.source.clone_from(&f.source);
            found.dataset = Some(f.dataset);
            if found.confidence == 0 { found.confidence = f.confidence; }
            let mut tags: Vec<_> = f.tags.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
            tags.sort();
            found.facts.extend(tags);
        }
    }
    found.at = (found.at.0.to_degrees(), found.at.1.to_degrees(), found.at.2);
    Some(found)
}

fn facts(all: &[(&str, String)]) -> Vec<(String, String)> {
    all.iter().filter(|f| !f.1.is_empty() && f.1 != "0").map(|(k, v)| (k.to_string(), v.clone())).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_runtime::ground::sample::{slope, TILE};
    use map_format::proto::{Building, Feature, Note, Road};
    use std::sync::Arc;

    fn square(at: [i32; 2], half: i32) -> Option<Polygon> {
        let [x, y] = at;
        Some(Polygon { rings: vec![Line::new([[x - half, y - half], [x + half, y - half], [x + half, y + half], [x - half, y + half]])] })
    }

    /// Where the middle of the test's ground tile lies in its unit.
    fn middle(u: f64, v: f64) -> [i32; 2] {
        let unit = TILE.ancestor(14);
        let (lat, lon) = TILE.at(u, v);
        unit.fraction(lat, lon).map(|f| (f * SEMANTIC_EXTENT) as i32)
    }

    fn town() -> (Vec<Arc<SemanticTile>>, Vec<Arc<DebugTile>>) {
        let u = TILE.ancestor(14);
        let ([ax, ay], [bx, by]) = (middle(0.4, 0.5), middle(0.9, 0.5));
        let road = Road { id: 7, line: Some(Line::new([[ax, ay], [bx, by]])), width_cm: 800, lanes: 2, name: "Seestrasse".into(), ..Default::default() };
        let house = Building { id: 9, polygon: square(middle(0.6, 0.3), 1500), height_cm: 1200, ..Default::default() };
        let feature = Feature { id: 7, source: "osm way 123".into(), tags: [("highway".to_string(), "primary".to_string())].into(), ..Default::default() };
        let note = Note { x: ax, y: ay, stage: "roads".into(), text: "gave up".into() };
        (vec![Arc::new(SemanticTile { x: u.x, y: u.y, roads: vec![road], buildings: vec![house], ..Default::default() })],
         vec![Arc::new(DebugTile { x: u.x, y: u.y, features: vec![feature], notes: vec![note] })])
    }

    #[test]
    fn picks_roads_and_buildings_with_their_source() {
        let (g, (semantic, debug)) = (slope(), town());
        let from = |u: f64, v: f64, h: f64| { let (lat, lon) = TILE.at(u, v); (geo::ecef(lat, lon, h), geo::axes(lat, lon)) };
        let (eye, [_, up, _]) = from(0.7, 0.502, 320.);
        let road = pick(eye, -up, &g, &semantic, &debug).unwrap();
        assert_eq!((road.kind, road.id, road.osm().as_deref()), ("road", 7, Some("https://www.openstreetmap.org/way/123")));
        assert!(road.facts.contains(&("highway".into(), "primary".into())) && !road.outline.is_empty());
        let (eye, [_, up, _]) = from(0.6, 0.3, 330.);
        let house = pick(eye, -up, &g, &semantic, &debug).unwrap();
        assert_eq!((house.kind, house.id, house.osm()), ("building", 9, None));
        assert!((house.at.2 - 288.).abs() < 1.);
    }

    #[test]
    fn overlays_follow_the_switches() {
        let (g, (semantic, debug)) = (slope(), town());
        let show = |layers| overlay(layers, TILE.at(0.5, 0.5), &g, &[TILE], &semantic, &debug);
        assert!(show(Layers::default()).lines.is_empty());
        assert_eq!((show(Layers { borders: true, ..Default::default() }).lines.len()), 32);
        assert!(show(Layers { roads: true, ..Default::default() }).lines.len() > 10);
        assert_eq!(show(Layers { notes: true, ..Default::default() }).labels[0].text, "roads: gave up");
    }
}
