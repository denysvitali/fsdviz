use crate::decode::{Decoder, Done, Job};
use crate::load::Load;
use crate::map::What;
use crate::ways::{explore, Spot, Start, Ways};
use crate::{Build, Fetched, MapSource, RequestId, Tile};
use map_format::geo::mercator;
use map_format::proto::{Object, Snapshot};
use map_format::{TileId, LEVELS, SHARD, UNIT};
use std::collections::{HashMap, HashSet};

/// Plan anew after so long, ms, or so many metres.
const PLAN_MS: f64 = 1000.;
const JUMP: f64 = 150.;
/// How soon each level counts as needed, as a share of the time until one is
/// there: coarse tiles come first and reach farther.
const HASTE: [f64; 3] = [0.15, 0.4, 1.];
/// Metres to the sides for the two coarse levels.
const AROUND: [f64; 2] = [4000., 500.];
/// Below this only the coarsest tiles are fetched, and full detail only for
/// what is more likely than the second.
const CHANCE: f64 = 0.1;
const FINE_CHANCE: f64 = 0.25;
/// A route farther away than this isn't the one being driven, metres.
const OFF_ROUTE: f64 = 120.;
const TIMEOUT_MS: f64 = 60_000.;
/// Decoded road tiles and indices to keep.
const MAX_WAYS: usize = 96;
const MAX_SHARDS: usize = 9;

/// Angles are radians, heading clockwise from north.
#[derive(Clone, Copy, Debug)]
pub struct Trip<'a> {
    /// Latitude and longitude.
    pub place: (f64, f64),
    pub heading: f64,
    /// Metres per second.
    pub speed: f64,
    /// The way to come if it is known, as latitudes and longitudes: from
    /// navigation, or the rest of a recording. Without one the roads tell.
    pub route: Option<&'a [(f64, f64)]>,
}

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Bytes per second, on average.
    pub rate: f64,
    pub requests: usize,
    /// How far ahead the finest and the coarser levels reach, seconds.
    pub fine: f64,
    pub coarse: f64,
    /// Full detail this far to the sides, metres, in town and on a motorway.
    pub side: [f64; 2],
}

impl Default for Limits {
    fn default() -> Self {
        Self { rate: 400_000., requests: 2, fine: 150., coarse: 300., side: [200., 50.] }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Progress {
    /// Objects along the way, and those of them not at hand yet.
    pub wanted: usize,
    pub waiting: usize,
    /// Asked for since the start, and given up when the way changed.
    pub started: u64,
    pub cancelled: u64,
}

struct Shard {
    object: Object,
    tiles: Option<HashMap<TileId, [Option<Object>; 2]>>,
}

/// Fetches what a drive will need before the map asks for it, so that it comes
/// from a cache then. For a car and for a replay alike.
pub struct Ahead<T = Tile> {
    source: Box<dyn MapSource>,
    decoder: Decoder<T>,
    limits: Limits,
    shards: HashMap<TileId, Shard>,
    ways: HashMap<TileId, Ways>,
    at_hand: HashSet<What>,
    loads: HashMap<What, Load>,
    decoding: HashSet<What>,
    /// Most urgent first.
    wants: Vec<What>,
    running: HashMap<RequestId, (What, f64, f64, bool)>,
    /// The route is known: no need to read where the roads go.
    guided: bool,
    requests: u64,
    /// Bytes that may be asked for now. Below 0 it has to wait.
    credit: f64,
    updated: f64,
    planned: Option<(f64, [f64; 2])>,
    progress: Progress,
}

impl<T: Build> Ahead<T> {
    /// `snapshot` is the one the map has pinned ([`crate::Map::snapshot`]).
    pub fn new(source: Box<dyn MapSource>, decoder: Decoder<T>, snapshot: &Snapshot, limits: Limits) -> Self {
        let shards = snapshot.shards.iter().filter_map(|s| {
            Some((TileId::new(SHARD, s.x, s.y)?, Shard { object: s.index.clone().filter(Object::valid)?, tiles: None }))
        }).collect();
        Self {
            source, decoder, limits, shards,
            ways: HashMap::new(),
            at_hand: HashSet::new(),
            loads: HashMap::new(),
            decoding: HashSet::new(),
            wants: vec![],
            running: HashMap::new(),
            guided: false,
            requests: 0,
            credit: limits.rate,
            updated: f64::NEG_INFINITY,
            planned: None,
            progress: Progress::default(),
        }
    }

    /// Call it every frame or a few times a second. `busy` while the map
    /// itself waits for something ([`crate::Stats`]), `now` in milliseconds.
    pub fn update(&mut self, trip: &Trip, busy: bool, now: f64) -> Progress {
        let passed = (now - self.updated).clamp(0., 1000.);
        self.updated = now;
        let capacity = self.source.rate();
        // Leave the visible map most of the link. Until measured, don't
        // compete with the very first picture.
        let rate = capacity.map_or(self.limits.rate, |r| self.limits.rate.min(f64::from(r) / 3.));
        self.credit = (self.credit + rate * passed / 1000.).min(rate);
        let learnt = self.receive(now);
        let sane = [trip.place.0, trip.place.1, trip.heading, trip.speed].iter().all(|v| v.is_finite());
        if sane {
            let at = mercator(trip.place.0, trip.place.1, 0);
            let around = TileId::containing(trip.place.0, trip.place.1, SHARD).metres() * f64::from(1u32 << SHARD);
            let due = self.planned.is_none_or(|(then, from)| {
                now - then >= PLAN_MS || now < then || (at[0] - from[0]).hypot(at[1] - from[1]) * around > JUMP
            });
            if due || learnt {
                self.planned = Some((now, at));
                self.plan(trip, at, around);
            }
        }
        let most = match capacity {
            Some(0) => 0,
            None if busy => 0,
            Some(r) if r < 256 << 10 => usize::from(!busy),
            _ if busy => 1,
            _ => self.limits.requests,
        };
        self.start(most.min(self.limits.requests), now);
        self.progress
    }

    fn receive(&mut self, now: f64) -> bool {
        let mut done = vec![];
        self.source.poll(&mut done);
        if self.source.returned() {
            self.loads.values_mut().for_each(|l| l.hurry(now));
        }
        let hung: Vec<_> = self.running.iter().filter(|(_, r)| now - r.1 > TIMEOUT_MS).map(|r| *r.0).collect();
        for request in hung {
            self.source.cancel(request);
            done.push((request, Fetched::Failed));
        }
        for (request, fetched) in done {
            let Some((what, _, size, warm)) = self.running.remove(&request) else { continue };
            let load = self.loads.entry(what).or_default();
            match fetched {
                Fetched::Bytes(bytes) => {
                    load.arrived();
                    if warm {
                        self.at_hand.insert(what);
                        if bytes.is_empty() {
                            // It was here all along.
                            self.credit += size;
                        }
                    } else if let Some(object) = self.object(what).cloned() {
                        self.decoding.insert(what);
                        self.decoder.push(Job { what, object, bytes });
                    }
                }
                Fetched::Missing | Fetched::Failed => load.failed(now, fetched == Fetched::Missing),
            }
        }
        let mut outcomes = vec![];
        self.decoder.poll(|outcome| outcomes.push(outcome));
        let learnt = !outcomes.is_empty();
        for (what, outcome) in outcomes {
            self.decoding.remove(&what);
            match (what, outcome) {
                (What::Index(id), Ok(Done::Index(entries))) => {
                    let tiles = entries.into_iter().filter_map(|e| {
                        let tile = TileId::new(u8::try_from(e.z).ok()?, e.x, e.y)?;
                        Some((tile, [e.render, e.semantic].map(|o| o.filter(Object::valid))))
                    }).collect();
                    if let Some(shard) = self.shards.get_mut(&id) {
                        shard.tiles = Some(tiles);
                    }
                }
                (What::Semantic(id), Ok(Done::Semantic(tile))) => {
                    self.ways.insert(id, Ways::new(&tile));
                }
                _ => {
                    if let Some(path) = self.object(what).map(Object::path) {
                        self.source.distrust(&path);
                    }
                    self.loads.entry(what).or_default().damaged();
                }
            }
        }
        learnt
    }

    fn object(&self, what: What) -> Option<&Object> {
        let (id, kind) = match what {
            What::Index(id) => return self.shards.get(&id).map(|s| &s.object),
            What::Render(id) => (id, 0),
            What::Semantic(id) => (id, 1),
            _ => return None,
        };
        self.shards.get(&id.ancestor(SHARD))?.tiles.as_ref()?.get(&id)?[kind].as_ref()
    }

    fn done(&self, what: What) -> bool {
        match what {
            What::Index(id) => self.shards.get(&id).is_none_or(|s| s.tiles.is_some()),
            What::Semantic(id) if !self.guided => self.ways.contains_key(&id),
            _ => self.at_hand.contains(&what),
        }
    }

    fn plan(&mut self, trip: &Trip, at: [f64; 2], around: f64) {
        let start = Start { at, heading: trip.heading, speed: trip.speed.max(0.), around };
        let way = trip.route.and_then(|r| follow(r, &start, self.limits.coarse));
        self.guided = way.is_some();
        let spots = way.unwrap_or_else(|| explore(&self.ways, &start, self.limits.coarse));
        let [town, motorway] = self.limits.side;
        let side = town + (motorway - town) * ((trip.speed - 14.) / 16.).clamp(0., 1.);

        let mut wants: HashMap<What, f64> = HashMap::new();
        let mut want = |what, when: f64| {
            let known = wants.entry(what).or_insert(when);
            *known = known.min(when);
        };
        for spot in &spots {
            // Something unlikely can wait.
            let when = (spot.seconds + 1.) / spot.chance.max(0.01);
            for id in within(spot.at, UNIT, side, around) {
                want(What::Semantic(id), HASTE[0] * when);
            }
            if spot.seconds <= self.limits.fine && spot.chance >= FINE_CHANCE {
                within(spot.at, LEVELS[2], side, around).for_each(|id| want(What::Render(id), HASTE[2] * when));
            }
            within(spot.at, LEVELS[0], AROUND[0], around).for_each(|id| want(What::Render(id), HASTE[0] * when));
            if spot.chance >= CHANCE {
                within(spot.at, LEVELS[1], AROUND[1], around).for_each(|id| want(What::Render(id), HASTE[1] * when));
            }
        }
        let mut indices: HashMap<TileId, f64> = HashMap::new();
        for (what, when) in &wants {
            if let What::Render(id) | What::Semantic(id) = what {
                let known = indices.entry(id.ancestor(SHARD)).or_insert(*when);
                *known = known.min(*when);
            }
        }
        if self.shards.values().filter(|s| s.tiles.is_some()).count() > MAX_SHARDS {
            self.shards.iter_mut().filter(|(id, _)| !indices.contains_key(id)).for_each(|(_, s)| s.tiles = None);
        }
        if self.ways.len() > MAX_WAYS {
            self.ways.retain(|id, _| wants.contains_key(&What::Semantic(*id)));
        }
        if self.at_hand.len() > 1 << 14 {
            self.at_hand.retain(|what| wants.contains_key(what));
        }
        wants.retain(|what, _| self.object(*what).is_some());
        wants.extend(indices.into_iter().filter(|(id, _)| self.shards.contains_key(id)).map(|(id, when)| (What::Index(id), 0.5 * when)));
        self.loads.retain(|what, _| wants.contains_key(what));

        let gone: Vec<_> = self.running.iter().filter(|(_, r)| !wants.contains_key(&r.0)).map(|r| *r.0).collect();
        for request in gone {
            self.running.remove(&request);
            self.source.cancel(request);
            self.progress.cancelled += 1;
        }
        self.progress.wanted = wants.len();
        let mut order: Vec<_> = wants.into_iter().filter(|(what, _)| !self.done(*what)).collect();
        order.sort_by(|a, b| a.1.total_cmp(&b.1).then(place(a.0).cmp(&place(b.0))));
        self.wants.clear();
        self.wants.extend(order.into_iter().map(|w| w.0));
    }

    fn start(&mut self, most: usize, now: f64) {
        for i in 0..self.wants.len() {
            if self.running.len() >= most || self.credit <= 0. {
                break;
            }
            let what = self.wants[i];
            if self.done(what) || self.decoding.contains(&what) || !self.loads.entry(what).or_default().due(now) {
                continue;
            }
            let Some((path, size)) = self.object(what).map(|o| (o.path(), o.size)) else { continue };
            self.requests += 1;
            self.progress.started += 1;
            self.credit -= f64::from(size);
            // Where the roads go has to be known before anything else.
            let warm = match what {
                What::Render(_) => true,
                What::Semantic(_) => self.guided,
                _ => false,
            };
            if warm {
                self.source.warm(self.requests, &path, size);
            } else {
                self.source.start(self.requests, &path, size);
            }
            self.loads.entry(what).or_default().request = Some(self.requests);
            self.running.insert(self.requests, (what, now, size.into(), warm));
        }
        self.progress.waiting = self.wants.iter().filter(|w| !self.done(**w)).count();
    }
}

fn place(what: What) -> (u8, TileId) {
    match what {
        What::Index(id) => (0, id),
        What::Semantic(id) => (1, id),
        What::Render(id) | What::Debug(id) => (2, id),
        What::Channel | What::Snapshot => (3, TileId { z: 0, x: 0, y: 0 }),
    }
}

/// The tiles of a level within so many metres.
fn within(at: [f64; 2], z: u8, metres: f64, around: f64) -> impl Iterator<Item = TileId> {
    let n = f64::from(1u32 << z);
    let reach = metres / around * n;
    let at = at.map(|v| v * n);
    let [xs, ys] = at.map(|v| (v - reach).floor() as i64..=(v + reach).floor() as i64);
    ys.flat_map(move |y| xs.clone().map(move |x| (x, y))).filter_map(move |(x, y)| {
        let outside = |v: f64, t: i64| (v - t as f64 - 1.).max(t as f64 - v).max(0.);
        let near = outside(at[0], x).hypot(outside(at[1], y)) <= reach;
        TileId::new(z, x.rem_euclid(1 << z) as u32, u32::try_from(y).ok()?).filter(|_| near)
    })
}

/// Spots along a known route from the car on. None if it is elsewhere.
fn follow(route: &[(f64, f64)], start: &Start, horizon: f64) -> Option<Vec<Spot>> {
    const STEP: f64 = 100.;
    let points: Vec<[f64; 2]> = route.iter().filter(|p| p.0.is_finite() && p.1.is_finite()).map(|p| mercator(p.0, p.1, 0)).collect();
    let mut best: Option<(f64, usize, f64)> = None;
    for (i, w) in points.windows(2).enumerate() {
        let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
        let p = [start.at[0] - w[0][0], start.at[1] - w[0][1]];
        let long = d[0] * d[0] + d[1] * d[1];
        if long == 0. {
            continue;
        }
        let t = ((p[0] * d[0] + p[1] * d[1]) / long).clamp(0., 1.);
        let off = (p[0] - t * d[0]).hypot(p[1] - t * d[1]) * start.around;
        // A way that is taken twice counts where it goes in our direction.
        let against = d[0] * start.heading.sin() - d[1] * start.heading.cos() < 0.;
        let cost = off + if against { 30. } else { 0. };
        if off < OFF_ROUTE && best.is_none_or(|b| cost < b.0) {
            best = Some((cost, i, t));
        }
    }
    let (_, first, mut t) = best?;
    let speed = start.speed.max(8.);
    let (mut spots, mut seconds) = (vec![], 0.);
    for w in points[first..].windows(2) {
        let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
        let length = d[0].hypot(d[1]) * start.around;
        while t < 1. && length > 0. && seconds <= horizon {
            spots.push(Spot { at: [w[0][0] + d[0] * t, w[0][1] + d[1] * t], seconds, chance: 1. });
            let step = (STEP / length).min(1. - t);
            seconds += step * length / speed;
            t += step;
        }
        t = 0.;
    }
    Some(spots)
}

#[cfg(test)]
mod tests;
