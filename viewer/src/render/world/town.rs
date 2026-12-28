//! What the map says of the streets around the car: the ways that a car can be
//! on, and the paint it can see. Not for drawing.
use super::track::{Kind, Way};
use crate::analysis::route::local_position;
use glam::{DVec2, Vec2};
use map_format::proto::{Marking, Model, SemanticTile, Structure};
use map_format::{geo, TileId, SEMANTIC_EXTENT, UNIT};
use std::collections::HashMap;
use std::sync::Arc;

/// Drops what nobody here asks for, in the worker.
pub fn trim(tile: &mut SemanticTile) {
    tile.roads.retain(|r| drivable(&r.class));
    tile.roads.iter_mut().for_each(|r| r.name.clear());
    tile.paint.retain(|p| lane(p.kind()) || mark(p.kind()).is_some());
    tile.props.retain(|p| p.model() == Model::Lamp);
    *tile = SemanticTile { x: tile.x, y: tile.y, roads: std::mem::take(&mut tile.roads), paint: std::mem::take(&mut tile.paint), props: std::mem::take(&mut tile.props), ..Default::default() };
}

fn drivable(class: &str) -> bool {
    matches!(class.trim_end_matches("_link"), "motorway" | "trunk" | "primary" | "secondary" | "tertiary" | "unclassified" | "residential" | "living_street" | "service" | "road" | "pedestrian")
}

fn lane(kind: Marking) -> bool {
    matches!(kind, Marking::Lane | Marking::Edge)
}

/// Paint that the car also reports as a thing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mark {
    Crossing,
    Stop,
    Arrow,
}

fn mark(kind: Marking) -> Option<Mark> {
    match kind {
        Marking::Zebra => Some(Mark::Crossing),
        Marking::Stop | Marking::GiveWay => Some(Mark::Stop),
        Marking::Arrow => Some(Mark::Arrow),
        _ => None,
    }
}

/// A closed outline and its bounds, metres east and north.
pub struct Outline {
    pub ring: Vec<Vec2>,
    lo: Vec2,
    hi: Vec2,
}

/// One unit. Metres are about its middle.
pub struct Town {
    pub id: TileId,
    pub ways: Vec<Way>,
    /// Lane lines.
    pub paint: Vec<Outline>,
    /// Other paint, by the middle of each piece.
    pub marks: Vec<(Vec2, Mark)>,
    /// Roundabouts and junctions: places, and how far around.
    pub busy: Vec<(Vec2, f32)>,
}

impl Town {
    pub fn new(id: TileId, tile: &SemanticTile) -> Self {
        let middle = id.at(0.5, 0.5);
        let place = |[x, y]: [i32; 2]| {
            let (lat, lon) = id.at(f64::from(x) / SEMANTIC_EXTENT, f64::from(y) / SEMANTIC_EXTENT);
            DVec2::from(local_position(middle, (lat, lon)))
        };
        let ways = tile.roads.iter().map(|r| {
            let half = if r.width_cm > 0 { f64::from(r.width_cm) / 200. } else { 2.7 };
            let half = half.clamp(1.2, 12.);
            let [all, along] = [r.lanes, r.lanes_forward.min(r.lanes)].map(|n| n.min(10) as u8);
            let guess = (half / 1.7).round().clamp(1., 6.) as u8;
            let lanes = match (r.oneway || r.roundabout, all) {
                (true, 0) => [guess, 0],
                (true, n) => [n, 0],
                // Room to pass each other, marked or not.
                (false, 0 | 1) => [1, 1],
                (false, n) if along == 0 => [n.div_ceil(2), n.div_ceil(2)],
                (false, n) => [along, (n - along).max(1)],
            };
            Way {
                line: r.line.iter().flat_map(|l| l.points()).map(place).collect(), half, lanes,
                kind: match r.structure() { Structure::Ground => Kind::Ground, Structure::Bridge => Kind::Bridge, Structure::Tunnel => Kind::Tunnel },
            }
        }).collect::<Vec<Way>>();
        let mut ends = HashMap::<u64, (u32, DVec2)>::new();
        let mut busy = vec![];
        for (r, w) in tile.roads.iter().zip(&ways).filter(|(r, _)| r.class != "service") {
            let (Some(a), Some(b)) = (w.line.first(), w.line.last()) else { continue };
            for (node, at) in [(r.from, a), (r.to, b)] { ends.entry(node).or_insert((0, *at)).0 += 1; }
            if r.roundabout { busy.extend(w.line.iter().map(|p| (p.as_vec2(), 20.))); }
        }
        busy.extend(ends.into_values().filter(|e| e.0 > 2).map(|e| (e.1.as_vec2(), 14.)));
        let marks = tile.paint.iter().filter_map(|p| {
            let ring = p.polygon.as_ref()?.rings.first()?;
            let (sum, count) = ring.points().fold((DVec2::ZERO, 0.), |(sum, n), q| (sum + place(q), n + 1.));
            Some(((sum / f64::max(count, 1.)).as_vec2(), mark(p.kind())?))
        }).collect();
        let paint = tile.paint.iter().filter(|p| lane(p.kind())).filter_map(|p| {
            let ring: Vec<Vec2> = p.polygon.as_ref()?.rings.first()?.points().map(|q| place(q).as_vec2()).collect();
            Some(Outline { lo: ring.iter().copied().reduce(Vec2::min)?, hi: ring.iter().copied().reduce(Vec2::max)?, ring })
        }).collect();
        Self { id, ways, paint, marks, busy }
    }

    pub fn middle(&self) -> (f64, f64) {
        self.id.at(0.5, 0.5)
    }

    /// Its paint within reach of a place.
    pub fn near(&self, at: Vec2, reach: f32) -> impl Iterator<Item = &Outline> {
        self.paint.iter().filter(move |o| (at + reach).cmpge(o.lo).all() && (at - reach).cmple(o.hi).all())
    }
}

/// The units around the car, as they arrive.
#[derive(Default)]
pub struct Towns(pub Vec<Arc<Town>>);

impl Towns {
    /// Asks for those within half a unit. True once the car's own is here, and
    /// whether another came.
    pub fn follow(&mut self, car: (f64, f64), mut ask: impl FnMut(TileId) -> Option<Arc<SemanticTile>>) -> (bool, bool) {
        let own = TileId::containing(car.0, car.1, UNIT);
        let [x, y] = geo::mercator(car.0, car.1, UNIT);
        let beside = |v: f64| if v.fract() < 0.5 { -1i64 } else { 1 };
        let ids: Vec<TileId> = [(0, 0), (beside(x), 0), (0, beside(y)), (beside(x), beside(y))].into_iter()
            .filter_map(|(dx, dy)| TileId::new(UNIT, u32::try_from(i64::from(own.x) + dx).ok()?, u32::try_from(i64::from(own.y) + dy).ok()?)).collect();
        // A little longer than needed, for a car that drives along an edge.
        self.0.retain(|t| ids.contains(&t.id) || t.id.x.abs_diff(own.x).max(t.id.y.abs_diff(own.y)) <= 1);
        let mut new = false;
        for id in ids {
            if self.0.iter().any(|t| t.id == id) { continue; }
            if let Some(tile) = ask(id) {
                self.0.push(Arc::new(Town::new(id, &tile)));
                new = true;
            }
        }
        (self.0.iter().any(|t| t.id == own), new)
    }

    /// All ways, about a place.
    pub fn ways(&self, middle: (f64, f64), reach: f64) -> Vec<Way> {
        self.0.iter().flat_map(|t| {
            let by = DVec2::from(local_position(middle, t.middle()));
            t.ways.iter().filter(move |w| w.line.windows(2).any(|l| {
                let (a, b) = (l[0] + by, l[1] + by);
                a.min(b).cmplt(DVec2::splat(reach)).all() && a.max(b).cmpgt(DVec2::splat(-reach)).all()
            })).map(move |w| Way { line: w.line.iter().map(|p| *p + by).collect(), ..w.clone() })
        }).collect()
    }
}
