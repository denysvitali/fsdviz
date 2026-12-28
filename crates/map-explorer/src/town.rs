//! What a landing camera must know of the town: streets to stand on, and
//! walls and crowns to keep out of.
use map_runtime::ground::Ground;
use crate::roads::{drivable, lane, wrap};
use map_format::proto::{Building, Model, Prop, Road, SemanticTile, Structure};
use map_format::{TileId, SEMANTIC_EXTENT, UNIT};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

/// A place to stand, radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Site {
    pub lat: f64,
    pub lon: f64,
    pub heading: f64,
}

type P = [f64; 2];

struct Street {
    line: Vec<P>,
    /// Metres from the line to the lane on its right.
    lane: f64,
    oneway: bool,
    bridge: bool,
}

struct House {
    bounds: [P; 2],
    rings: Vec<Vec<P>>,
    /// Metres above the ground.
    from: f64,
    to: f64,
}

/// One unit, in metres east and south of its north-west corner.
pub struct Block {
    id: TileId,
    metres: f64,
    streets: Vec<Street>,
    houses: Vec<House>,
    /// Trees: where, and how far their crowns reach.
    crowns: Vec<(P, f64)>,
}

fn inside(rings: &[Vec<P>], [x, y]: P) -> bool {
    rings.iter().flat_map(|r| r.iter().zip(r.iter().cycle().skip(1)))
        .filter(|([ax, ay], [bx, by])| (*ay > y) != (*by > y) && x < (bx - ax) * (y - ay) / (by - ay) + ax).count() % 2 == 1
}

/// How far along a segment the point nearest to `p` is, 0 to 1.
fn nearest([ax, ay]: P, [bx, by]: P, [x, y]: P) -> f64 {
    let (dx, dy) = (bx - ax, by - ay);
    (((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy).max(1e-9)).clamp(0., 1.)
}

fn away(rings: &[Vec<P>], p: P) -> f64 {
    rings.iter().flat_map(|r| r.iter().zip(r.iter().cycle().skip(1))).map(|(&a, &b)| {
        let t = nearest(a, b, p);
        (a[0] + (b[0] - a[0]) * t - p[0]).hypot(a[1] + (b[1] - a[1]) * t - p[1])
    }).fold(f64::INFINITY, f64::min)
}

/// One may come down there.
fn open(road: &Road) -> bool {
    road.structure() != Structure::Tunnel && (drivable(road) || road.class == "pedestrian")
}

fn tree(prop: &Prop) -> bool {
    matches!(prop.model(), Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm)
}

/// Leaves what [`Block`] and a ride need. A whole tile takes longer to read
/// than a frame lasts.
pub fn trim(tile: &mut SemanticTile) {
    let all = std::mem::take(tile);
    let roads = all.roads.into_iter().filter(|r| drivable(r) || open(r)).map(|r| Road { name: String::new(), ..r }).collect();
    let buildings = all.buildings.into_iter()
        .map(|b| Building { polygon: b.polygon, height_cm: b.height_cm, min_height_cm: b.min_height_cm, ..Default::default() }).collect();
    let props = all.props.into_iter().filter(tree).map(|p| Prop { model: p.model, x: p.x, y: p.y, width_mm: p.width_mm, ..Default::default() }).collect();
    *tile = SemanticTile { x: all.x, y: all.y, roads, buildings, props, ..Default::default() };
}

impl Block {
    pub fn new(tile: &SemanticTile) -> Self {
        let id = TileId { z: UNIT, x: tile.x, y: tile.y };
        let metres = id.metres();
        let at = |[x, y]: [i32; 2]| [x, y].map(|v| f64::from(v) / SEMANTIC_EXTENT * metres);
        let streets = tile.roads.iter().filter(|r| open(r)).filter_map(|r| {
            Some(Street { line: r.line.as_ref()?.points().map(at).collect(), lane: if drivable(r) { lane(r) } else { 0. }, oneway: r.oneway, bridge: r.structure() == Structure::Bridge })
        }).collect();
        let houses = tile.buildings.iter().filter_map(|b| {
            let rings: Vec<Vec<P>> = b.polygon.as_ref()?.rings.iter().map(|r| r.points().map(at).collect()).collect();
            let points = || rings.iter().flatten();
            let bound = |k: usize, f: fn(f64, f64) -> f64, from: f64| points().map(|p| p[k]).fold(from, f);
            let bounds = [[0, 1].map(|k| bound(k, f64::min, f64::INFINITY)), [0, 1].map(|k| bound(k, f64::max, f64::NEG_INFINITY))];
            Some(House { bounds, from: f64::from(b.min_height_cm) * 0.01, to: f64::from(b.height_cm) * 0.01, rings })
        }).collect();
        let crowns = tile.props.iter().filter(|p| tree(p)).map(|p| (at([p.x, p.y]), f64::from(p.width_mm) * 0.5e-3 + 0.6)).collect();
        Self { id, metres, streets, houses, crowns }
    }

    fn local(&self, lat: f64, lon: f64) -> P {
        self.id.fraction(lat, lon).map(|v| v * self.metres)
    }

    fn near(&self, p: P, margin: f64) -> impl Iterator<Item = &House> {
        self.houses.iter().filter(move |h| (0..2).all(|k| p[k] > h.bounds[0][k] - margin && p[k] < h.bounds[1][k] + margin))
    }

    fn blocked(&self, p: P) -> bool {
        self.near(p, 0.4).any(|h| h.from < 3. && (inside(&h.rings, p) || away(&h.rings, p) < 0.4)) || self.crowns.iter().any(|(c, r)| (c[0] - p[0]).hypot(c[1] - p[1]) < *r)
    }

    /// The best place on a street within `best.0` of `p`.
    fn land(&self, p: P, heading: f64, ground: &Ground, best: &mut (f64, Option<Site>)) {
        for s in &self.streets {
            for w in s.line.windows(2) {
                let long = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                if long < 0.5 { continue; }
                let at = |t: f64| [0, 1].map(|k| w[0][k] + (w[1][k] - w[0][k]) * t);
                let gap = |q: P| (q[0] - p[0]).hypot(q[1] - p[1]);
                let t = nearest(w[0], w[1], p);
                if gap(at(t)) >= best.0 { continue; }
                let along = (w[1][0] - w[0][0]).atan2(w[0][1] - w[1][1]);
                let back = !s.oneway && wrap(along - heading).abs() > FRAC_PI_2;
                let along = if back { along + PI } else { along };
                // Beside the nearest point stands a tree at times.
                for i in 0..40 {
                    let step = f64::from((i + 1) / 2) * if i % 2 == 0 { 3. } else { -3. };
                    let u = t + step / long;
                    if !(0. ..=1.).contains(&u) { continue; }
                    let on = at(u);
                    if gap(on) >= best.0 { continue; }
                    let q = [on[0] + along.cos() * s.lane, on[1] + along.sin() * s.lane];
                    if self.blocked(q) { continue; }
                    let (lat, lon) = self.id.at(q[0] / self.metres, q[1] / self.metres);
                    // Under a viaduct one would come down on top of it.
                    if !s.bridge && ground.storeys(lat, lon) { continue; }
                    *best = (gap(on), Some(Site { lat, lon, heading: along.rem_euclid(2. * PI) }));
                    break;
                }
            }
        }
    }
}

/// The units around the viewer whose meaning has loaded.
#[derive(Default)]
pub struct Town {
    blocks: HashMap<TileId, (Arc<SemanticTile>, Block)>,
    /// Those still to come.
    waiting: Vec<TileId>,
}

/// Farther from a street one lands where one pointed.
const REACH: f64 = 700.;

impl Town {
    /// Keeps exactly these.
    pub fn follow(&mut self, tiles: &[Arc<SemanticTile>], waiting: Vec<TileId>) {
        self.waiting = waiting;
        let id = |t: &SemanticTile| TileId { z: UNIT, x: t.x, y: t.y };
        self.blocks.retain(|i, _| tiles.iter().any(|t| id(t) == *i));
        for t in tiles { self.blocks.entry(id(t)).or_insert_with(|| (t.clone(), Block::new(t))); }
    }

    pub fn tiles(&self) -> impl Iterator<Item = &SemanticTile> {
        self.blocks.values().map(|b| &*b.0)
    }

    /// Whether nothing more will be known about a place.
    pub fn knows(&self, lat: f64, lon: f64) -> bool {
        !self.waiting.contains(&TileId::containing(lat, lon, UNIT))
    }

    /// The nearest free spot on a street, looking along it.
    pub fn land(&self, lat: f64, lon: f64, heading: f64, ground: &Ground) -> Option<Site> {
        let mut best = (REACH, None);
        for (_, b) in self.blocks.values() { b.land(b.local(lat, lon), heading, ground, &mut best); }
        best.1
    }

    /// Whether something stands there `above` metres over the ground.
    pub fn solid(&self, lat: f64, lon: f64, above: f64) -> bool {
        self.blocks.values().any(|(_, b)| {
            let p = b.local(lat, lon);
            b.near(p, 0.3).any(|h| above < h.to + 0.5 && above > h.from - 2.2 && (inside(&h.rings, p) || away(&h.rings, p) < 0.3))
        })
    }

    /// Metres above the ground that clear all roofs, falling off beside them
    /// so that one glides over.
    pub fn roofs(&self, lat: f64, lon: f64) -> f64 {
        self.blocks.values().flat_map(|(_, b)| {
            let p = b.local(lat, lon);
            b.near(p, 25.).map(move |h| h.to + 3. - if inside(&h.rings, p) { 0. } else { 3. * (away(&h.rings, p) - 2.).max(0.) })
        }).fold(0., f64::max)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use map_runtime::ground::sample::slope;
    use map_format::proto::{Line, Polygon};

    /// The unit around the tests' ground: a street eastward through its
    /// middle, a house to the north of it and a tree on the lane.
    pub fn town() -> Town {
        let unit = map_runtime::ground::sample::TILE.ancestor(UNIT);
        let at = |u: f64, v: f64| {
            let (lat, lon) = map_runtime::ground::sample::TILE.at(u, v);
            unit.fraction(lat, lon).map(|v| (v * SEMANTIC_EXTENT).round() as i32)
        };
        let ring = [[0.4, 0.3], [0.6, 0.3], [0.6, 0.45], [0.4, 0.45]].map(|[u, v]| at(u, v));
        let [x, y] = at(0.7, 0.505);
        let mut tile = SemanticTile {
            x: unit.x, y: unit.y,
            roads: vec![Road { class: "residential".into(), line: Some(Line::new([at(0.02, 0.5), at(0.98, 0.5)])), width_cm: 800, lanes: 2, ..Default::default() }],
            buildings: vec![Building { polygon: Some(Polygon { rings: vec![Line::new(ring)] }), height_cm: 3000, ..Default::default() }],
            props: vec![Prop { model: Model::TreeBroadleaf as i32, x, y, width_mm: 7000, height_mm: 9000, ..Default::default() }],
            ..Default::default()
        };
        // As the browser gets it.
        trim(&mut tile);
        let mut town = Town::default();
        town.follow(&[Arc::new(tile)], vec![]);
        town
    }

    fn metres(site: &Site) -> P {
        map_runtime::ground::sample::TILE.fraction(site.lat, site.lon).map(|v| v * map_runtime::ground::sample::TILE.metres())
    }

    #[test]
    fn lands_in_the_lane_and_not_under_a_tree() {
        let (t, g) = (town(), slope());
        let tile = map_runtime::ground::sample::TILE;
        let land = |u: f64, v: f64, heading: f64| t.land(tile.at(u, v).0, tile.at(u, v).1, heading, &g).unwrap();
        // From the middle of the house to the street south of it, eastward.
        let s = land(0.5, 0.4, 1.2);
        let [x, y] = metres(&s).map(|v| v / tile.metres());
        assert!((s.heading - FRAC_PI_2).abs() < 0.01 && (x - 0.5).abs() < 1e-3, "{s:?}");
        assert!(((y - 0.5) * tile.metres() - 2.).abs() < 0.1);
        // The other way one keeps to the other side.
        assert!((metres(&land(0.5, 0.4, -1.2))[1] / tile.metres() - 0.5) < 0.);
        let clear = metres(&land(0.7, 0.5, 1.2));
        assert!((clear[0] - 0.7 * tile.metres()).abs() > 2.5);
        // On a bridge's ramp's underside there is no room.
        assert!(metres(&land(0.25, 0.5, 1.2))[0] > 0.3 * tile.metres());
    }

    #[test]
    fn knows_walls_and_roofs() {
        let t = town();
        let tile = map_runtime::ground::sample::TILE;
        let ((lat, lon), (a, b)) = (tile.at(0.5, 0.4), tile.at(0.5, 0.5));
        assert!(t.solid(lat, lon, 1.6) && !t.solid(lat, lon, 31.) && !t.solid(a, b, 1.6));
        assert_eq!(t.roofs(lat, lon), 33.);
        let beside = tile.at(0.5, 0.45 + 6. / tile.metres());
        assert!((t.roofs(beside.0, beside.1) - 21.).abs() < 0.2);
    }
}
