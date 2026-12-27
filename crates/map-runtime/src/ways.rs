//! The roads of semantic tiles as a graph, to guess where a drive goes on.
use map_format::proto::{Road, SemanticTile};
use map_format::{TileId, UNIT};
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::f64::consts::{PI, TAU};
use std::hash::{BuildHasher, BuildHasherDefault, DefaultHasher};

/// Positions are in units of semantic tiles, counted around the whole world.
type At = [i64; 2];

const FINE: u8 = 18;
/// Ends that meet lie in the same or neighbouring cells of 2^6 units, 40 cm.
/// Units are rounded, and each tile cuts a road on its own.
const CELL: u8 = 6;
/// Farther from any road the car is off the map.
const OFF_ROAD: f64 = 40.;
/// Metres between spots along a road.
const STEP: f64 = 100.;
const UNLIKELY: f64 = 0.08;
/// Metres per second where the map knows no limit.
const SLOWEST: f64 = 8.;
const MAX_SPOTS: usize = 4000;

/// A place that may be reached.
#[derive(Clone, Copy, Debug)]
pub struct Spot {
    /// Of a world of size 1.
    pub at: [f64; 2],
    pub seconds: f64,
    pub chance: f64,
}

struct Way {
    line: Vec<At>,
    speed: f64,
    /// How much traffic such a road draws, up to 1.
    weight: f64,
    name: u64,
    oneway: bool,
}

/// Of one tile.
pub struct Ways {
    ways: Vec<Way>,
    ends: HashMap<At, Vec<(usize, bool)>>,
}

fn weight(road: &Road) -> Option<f64> {
    let link = if road.class.ends_with("_link") { 0.3 } else { 1. };
    let weight = match road.class.trim_end_matches("_link") {
        "motorway" | "trunk" => 1.,
        "primary" => 0.8,
        "secondary" => 0.6,
        "tertiary" => 0.45,
        "unclassified" | "residential" | "road" => 0.25,
        "living_street" | "service" => 0.08,
        _ => return None,
    };
    Some(weight * link)
}

fn cell(at: At) -> At {
    at.map(|v| v >> CELL)
}

fn turn(from: f64, to: f64) -> f64 {
    ((to - from + PI).rem_euclid(TAU) - PI).abs()
}

/// Clockwise from north.
fn bearing(a: At, b: At) -> f64 {
    ((b[0] - a[0]) as f64).atan2((a[1] - b[1]) as f64)
}

impl Ways {
    pub fn new(tile: &SemanticTile) -> Self {
        let corner = [tile.x, tile.y].map(|v| i64::from(v) << FINE);
        let names = BuildHasherDefault::<DefaultHasher>::default();
        let ways: Vec<_> = tile.roads.iter().filter_map(|road| {
            let line: Vec<At> = road.line.as_ref()?.points().map(|[x, y]| [corner[0] + i64::from(x), corner[1] + i64::from(y)]).collect();
            let name = if road.name.is_empty() { 0 } else { names.hash_one(&road.name) };
            (line.len() > 1).then_some(Way { line, speed: f64::from(road.speed) / 3.6, weight: weight(road)?, name, oneway: road.oneway })
        }).collect();
        let mut ends: HashMap<At, Vec<_>> = HashMap::new();
        for (i, way) in ways.iter().enumerate() {
            ends.entry(cell(way.line[0])).or_default().push((i, true));
            if !way.oneway {
                ends.entry(cell(way.line[way.line.len() - 1])).or_default().push((i, false));
            }
        }
        Self { ways, ends }
    }
}

/// One way of a tile, driven along its line or against it.
type Leg = (TileId, usize, bool);

/// Orders seconds in a heap.
fn key(seconds: f64) -> u64 {
    seconds.max(0.).to_bits()
}

/// The known tiles within so many units of a place.
fn touching(tiles: &HashMap<TileId, Ways>, at: At, reach: i64) -> impl Iterator<Item = (TileId, &Ways)> {
    let mut ids: Vec<_> = [[-1, -1], [1, -1], [-1, 1], [1, 1]].iter().map(|[x, y]| {
        let [x, y] = [at[0] + x * reach, at[1] + y * reach].map(|v| (v >> FINE).max(0) as u32);
        TileId { z: UNIT, x, y }
    }).collect();
    ids.sort();
    ids.dedup();
    ids.into_iter().filter_map(|id| Some((id, tiles.get(&id)?)))
}

/// The road the car is on: which way, the first point ahead, and the nearest
/// point on it.
fn nearest(tiles: &HashMap<TileId, Ways>, here: At, heading: f64, metres: f64) -> Option<(Leg, usize, At)> {
    let mut best: Option<(f64, (Leg, usize, At))> = None;
    for (id, tile) in touching(tiles, here, (OFF_ROAD / metres) as i64) {
        for (i, way) in tile.ways.iter().enumerate() {
            for (j, w) in way.line.windows(2).enumerate() {
                let [d, p] = [w[1], here].map(|p| [0, 1].map(|k| (p[k] - w[0][k]) as f64));
                let long = d[0] * d[0] + d[1] * d[1];
                if long == 0. {
                    continue;
                }
                let t = ((p[0] * d[0] + p[1] * d[1]) / long).clamp(0., 1.);
                let off = (p[0] - t * d[0]).hypot(p[1] - t * d[1]) * metres;
                let bend = turn(heading, bearing(w[0], w[1]));
                let forward = bend < PI / 2.;
                if off > OFF_ROAD || !forward && way.oneway {
                    continue;
                }
                let cost = off + 20. * if forward { bend } else { PI - bend };
                if best.as_ref().is_none_or(|b| cost < b.0) {
                    let at = [0, 1].map(|k| w[0][k] + (t * d[k]) as i64);
                    best = Some((cost, ((id, i, forward), if forward { j + 1 } else { way.line.len() - 1 - j }, at)));
                }
            }
        }
    }
    best.map(|b| b.1)
}

pub struct Start {
    pub at: [f64; 2],
    pub heading: f64,
    pub speed: f64,
    /// Metres around the world at this latitude.
    pub around: f64,
}

/// Where one may be within so many seconds, along each likely road.
/// Goes straight on where no road is known.
pub fn explore(tiles: &HashMap<TileId, Ways>, start: &Start, horizon: f64) -> Vec<Spot> {
    let scale = f64::from(1u32 << UNIT) * f64::from(1u32 << FINE);
    let metres = start.around / scale;
    let here = start.at.map(|v| (v * scale) as i64);
    let mut spots = vec![];
    let line = |(id, way, forward): Leg| {
        let line = &tiles[&id].ways[way].line;
        (0..line.len()).map(move |i| line[if forward { i } else { line.len() - 1 - i }])
    };
    let Some((first, index, along)) = nearest(tiles, here, start.heading, metres) else {
        let speed = start.speed.max(SLOWEST);
        let (sin, cos) = start.heading.sin_cos();
        return (0..=(horizon * speed / STEP) as usize).map(|i| {
            let way = i as f64 * STEP;
            // The chance to be there falls with every bend that may come.
            Spot { at: [start.at[0] + sin * way / start.around, start.at[1] - cos * way / start.around], seconds: way / speed, chance: 1. / (1. + way / 1000.) }
        }).take_while(|s| s.chance > UNLIKELY).collect();
    };
    let mut heap = BinaryHeap::from([(Reverse(key(0.)), first, 1f64.to_bits())]);
    let mut seen = HashSet::new();
    while let Some((Reverse(seconds), leg, chance)) = heap.pop() {
        let (mut seconds, chance) = (f64::from_bits(seconds), f64::from_bits(chance));
        if !seen.insert(leg) || spots.len() > MAX_SPOTS {
            continue;
        }
        let way = &tiles[&leg.0].ways[leg.1];
        let mut speed = if way.speed > 0. { way.speed } else { start.speed.max(SLOWEST) };
        let mut points: Vec<At> = line(leg).collect();
        if leg == first {
            speed = speed.max(start.speed);
            points.drain(..index);
            points.insert(0, along);
        }
        let mut spot = |at: [f64; 2], seconds| spots.push(Spot { at: at.map(|v| v / scale), seconds, chance });
        for w in points.windows(2) {
            let [a, b] = [w[0], w[1]].map(|p| p.map(|v| v as f64));
            let length = (b[0] - a[0]).hypot(b[1] - a[1]) * metres;
            for i in 0..(length / STEP).ceil() as usize {
                let t = i as f64 * STEP / length;
                spot([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], seconds + t * length / speed);
            }
            seconds += length / speed;
        }
        let end = points[points.len() - 1];
        spot(end.map(|v| v as f64), seconds);
        if seconds > horizon {
            continue;
        }
        let Some(before) = points.iter().rev().find(|p| **p != end) else { continue };
        let heading = bearing(*before, end);
        let mut next: Vec<(Leg, f64)> = vec![];
        for (id, tile) in touching(tiles, end, 1 << CELL) {
            for i in 0..9 {
                let c = cell(end);
                for &(j, forward) in tile.ends.get(&[c[0] + i % 3 - 1, c[1] + i / 3 - 1]).into_iter().flatten() {
                    let other = (id, j, forward);
                    if (id, j) == (leg.0, leg.1) {
                        continue;
                    }
                    let mut points = line(other);
                    let Some(from) = points.next() else { continue };
                    let Some(to) = points.find(|p| *p != from) else { continue };
                    let turn = turn(heading, bearing(from, to));
                    let to = &tile.ways[j];
                    let named = if to.name != 0 && to.name == way.name { 2. } else { 1. };
                    next.push((other, (-1.5 * turn).exp() * (to.weight / way.weight).min(1.) * named));
                }
            }
        }
        let sum: f64 = next.iter().map(|n| n.1).sum();
        for (leg, weight) in next {
            let chance = chance * weight / sum;
            if chance > UNLIKELY {
                heap.push((Reverse(key(seconds)), leg, chance.to_bits()));
            }
        }
    }
    spots
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::proto::Line;

    const TILE: TileId = TileId { z: UNIT, x: 8580, y: 5737 };
    const EDGE: i32 = 1 << FINE;

    fn tile(id: TileId, roads: &[(&str, bool, &[[i32; 2]])]) -> (TileId, Ways) {
        let roads = roads.iter().map(|(class, oneway, points)| Road {
            class: class.to_string(), oneway: *oneway, speed: 50, line: Some(Line::new(points.iter().copied())), ..Default::default()
        }).collect();
        (id, Ways::new(&SemanticTile { x: id.x, y: id.y, roads, ..Default::default() }))
    }

    fn start(u: f64, v: f64, heading: f64) -> Start {
        let n = f64::from(1u32 << UNIT);
        Start { at: [(f64::from(TILE.x) + u) / n, (f64::from(TILE.y) + v) / n], heading, speed: 14., around: TILE.metres() * n }
    }

    /// The chance to come within 10 m of a fraction of the tile.
    fn chance(spots: &[Spot], u: f64, v: f64) -> f64 {
        let n = f64::from(1u32 << UNIT);
        let near = |s: &&Spot| (s.at[0] * n - f64::from(TILE.x) - u).hypot(s.at[1] * n - f64::from(TILE.y) - v) * TILE.metres() < 60.;
        spots.iter().filter(near).map(|s| s.chance).fold(0., f64::max)
    }

    #[test]
    fn follows_the_road_over_tile_edges_and_weighs_turns() {
        let half = EDGE / 2;
        let next = TileId { x: TILE.x + 1, ..TILE };
        let tiles = HashMap::from([
            tile(TILE, &[
                ("primary", false, &[[0, half], [half, half]]),
                ("primary", false, &[[half, half], [EDGE, half]]),
                ("residential", false, &[[half, half], [half, EDGE]]),
                // One may not turn into its end, nor drive on a path.
                ("primary", true, &[[half, 0], [half, half]]),
                ("footway", false, &[[half, half], [EDGE, 0]]),
            ]),
            // Rounded otherwise by the neighbour.
            tile(next, &[("primary", false, &[[0, half + 1], [half, half], [EDGE, EDGE]])]),
        ]);
        let spots = explore(&tiles, &start(0.1, 0.501, PI / 2.), 300.);
        assert!(chance(&spots, 0.3, 0.5) == 1. && chance(&spots, 0.05, 0.5) == 0.);
        let (on, off) = (chance(&spots, 0.9, 0.5), chance(&spots, 0.5, 0.9));
        assert!(on > 0.9 && (0.01..0.1).contains(&(1. - on)) && off < 0.1, "{on} {off}");
        assert_eq!((chance(&spots, 0.5, 0.2), chance(&spots, 0.8, 0.2)), (0., 0.));
        assert!(chance(&spots, 1.75, 0.75) > 0.9);
        let far = spots.iter().map(|s| s.seconds).fold(0., f64::max);
        assert!((far - 1.96 * TILE.metres() / 13.9).abs() < 20., "{far}");
        // Back where it came from.
        let spots = explore(&tiles, &start(0.4, 0.5, -PI / 2.), 300.);
        assert!(chance(&spots, 0.05, 0.5) == 1. && chance(&spots, 0.9, 0.5) == 0.);
        // Off the road it can only be straight ahead.
        let spots = explore(&tiles, &start(0.2, 0.2, 0.), 300.);
        assert!(chance(&spots, 0.2, 0.) > 0.7 && chance(&spots, 0.2, 0.4) == 0.);
    }
}
