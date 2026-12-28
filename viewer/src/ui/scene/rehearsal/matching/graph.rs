//! The roads of a map store as a graph, straight from its semantic tiles.
//! Shares nothing with the viewer's own matcher, which it helps to judge.
use glam::DVec2;
use map_format::object::{MAX_RAW, MAX_SIZE};
use map_format::proto::{self, Channel, SemanticTile, Snapshot, Structure, TileIndex};
use map_format::{Message, TileId, SEMANTIC_EXTENT, SHARD, UNIT};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};

/// Metres between the lines of the index, and between two cuts of one road at
/// a tile's edge.
const CELL: f64 = 32.;
const CUT: f64 = 1.;

/// Metres east and north of a place.
#[derive(Clone, Copy)]
pub struct Plane {
    origin: (f64, f64),
    metres: DVec2,
}

impl Plane {
    pub fn new(origin: (f64, f64)) -> Self {
        // Radii of the WGS84 ellipsoid there.
        let (a, e2) = (6_378_137., 0.006_694_38);
        let w = 1. - e2 * origin.0.sin().powi(2);
        Self { origin, metres: DVec2::new(a / w.sqrt() * origin.0.cos(), a * (1. - e2) / w.powf(1.5)) }
    }

    /// From radians.
    pub fn at(&self, (lat, lon): (f64, f64)) -> DVec2 {
        DVec2::new(lon - self.origin.1, lat - self.origin.0) * self.metres
    }

    pub fn geographic(&self, p: DVec2) -> (f64, f64) {
        let d = p / self.metres;
        (self.origin.0 + d.y, self.origin.1 + d.x)
    }
}

pub struct Road {
    pub line: Vec<DVec2>,
    /// Metres along the line at each of its points.
    along: Vec<f64>,
    /// From the middle to the kerb.
    pub half: f64,
    /// Along the line and against it. None against a one-way street.
    pub lanes: [u8; 2],
    /// The map says how many there are.
    pub counted: bool,
    pub structure: Structure,
    /// Which passes over which, where two cross.
    pub rank: i32,
    /// Yards, car parks and drives.
    pub minor: bool,
    nodes: [usize; 2],
}

/// A road the way it is driven.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Edge {
    pub road: usize,
    pub back: bool,
}

impl Edge {
    pub fn turned(self) -> Self {
        Self { back: !self.back, ..self }
    }
}

/// The nearest place on a road, for who drives along it.
#[derive(Clone, Copy, Debug)]
pub struct Spot {
    /// Metres from where the edge begins.
    pub s: f64,
    /// Metres right of the middle, and beyond the road's end.
    pub right: f64,
    pub beyond: f64,
    /// Unit vector of travel.
    pub ahead: DVec2,
}

pub struct Graph {
    pub plane: Plane,
    pub roads: Vec<Road>,
    /// Edges that begin at a node.
    out: Vec<Vec<Edge>>,
    cells: HashMap<[i32; 2], Vec<usize>>,
    /// Railways on bridges.
    rails: Vec<Vec<DVec2>>,
}

fn cell(p: DVec2) -> [i32; 2] {
    (p / CELL).floor().to_array().map(|v| v as i32)
}

/// All semantic tiles near some places, in radians. `get` reads a file of the store.
pub fn tiles(places: impl IntoIterator<Item = (f64, f64)>, mut get: impl FnMut(&str, u32) -> Option<Vec<u8>>) -> Vec<SemanticTile> {
    /// Of a tile, so that roads beside its edge are there as well.
    const MARGIN: f64 = 0.15;
    let ids: BTreeSet<TileId> = places.into_iter().flat_map(|(lat, lon)| {
        let [x, y] = map_format::geo::mercator(lat, lon, UNIT);
        [-MARGIN, MARGIN].into_iter().flat_map(move |dx| [-MARGIN, MARGIN].map(|dy| TileId { z: UNIT, x: (x + dx) as u32, y: (y + dy) as u32 }))
    }).collect();
    let mut whole = |path: &str| get(path, MAX_SIZE);
    let channel = Channel::decode(&whole("channels/rolling.pb").expect("the store's channel")[..]).expect("a channel");
    let snapshot = Snapshot::decode(&whole(&format!("snapshots/{}.pb", channel.snapshot)).expect("the store's snapshot")[..]).expect("a snapshot");
    let mut open = |object: &proto::Object| {
        assert!(object.raw <= MAX_RAW);
        whole(&object.path())
    };
    let shards: BTreeSet<TileId> = ids.iter().map(|id| id.ancestor(SHARD)).collect();
    let mut out = vec![];
    for shard in snapshot.shards.iter().filter(|s| shards.contains(&TileId { z: SHARD, x: s.x, y: s.y })) {
        let Some(object) = &shard.index else { continue };
        let index: TileIndex = object.open(&open(object).expect("an index")).expect("a whole index");
        for tile in index.tiles.iter().filter(|t| t.z == u32::from(UNIT) && ids.contains(&TileId { z: UNIT, x: t.x, y: t.y })) {
            let Some(object) = &tile.semantic else { continue };
            out.push(object.open(&open(object).expect("a tile")).expect("a whole tile"));
        }
    }
    out
}

/// One tile's part of a road.
struct Part<'a> {
    road: &'a proto::Road,
    line: Vec<DVec2>,
    /// Whether the tile's edge cuts it at its first and last point.
    cut: [bool; 2],
}

/// Puts together again what tiles' edges cut.
fn joined(mut parts: Vec<Part>) -> Vec<Part> {
    while let Some((i, j)) = (0..parts.len()).flat_map(|i| (0..parts.len()).map(move |j| (i, j))).find(|&(i, j)| {
        let (a, b) = (&parts[i], &parts[j]);
        i != j && a.cut[1] && b.cut[0] && a.line[a.line.len() - 1].distance(b.line[0]) < CUT
    }) {
        let next = std::mem::take(&mut parts[j].line);
        parts[i].line.extend(next.into_iter().skip(1));
        parts[i].cut[1] = parts[j].cut[1];
        parts.swap_remove(j);
    }
    parts
}

impl Graph {
    pub fn new(origin: (f64, f64), tiles: &[SemanticTile]) -> Self {
        let plane = Plane::new(origin);
        let on = |tile: &SemanticTile, line: &proto::Line| -> Vec<DVec2> {
            let id = TileId { z: UNIT, x: tile.x, y: tile.y };
            let mut line: Vec<DVec2> = line.points().map(|[x, y]| plane.at(id.at(f64::from(x) / SEMANTIC_EXTENT, f64::from(y) / SEMANTIC_EXTENT))).collect();
            line.dedup_by(|a, b| a.distance(*b) < 0.02);
            line
        };
        let mut whole = BTreeMap::<(u64, u64, u64), Vec<Part>>::new();
        for tile in tiles {
            for road in &tile.roads {
                let class = road.class.trim_end_matches("_link");
                if matches!(class, "busway" | "pedestrian" | "footway" | "cycleway" | "path" | "steps" | "track") { continue; }
                let Some(raw) = &road.line else { continue };
                let line = on(tile, raw);
                if line.len() < 2 { continue; }
                let edge = |p: Option<[i32; 2]>| p.is_some_and(|p| p.iter().any(|v| *v <= 1 || *v >= SEMANTIC_EXTENT as i32 - 1));
                let cut = [edge(raw.points().next()), edge(raw.points().last())];
                whole.entry((road.id, road.from, road.to)).or_default().push(Part { road, line, cut });
            }
        }
        let mut graph = Self { plane, roads: vec![], out: vec![], cells: HashMap::new(), rails: vec![] };
        graph.rails = tiles.iter().flat_map(|t| t.tracks.iter().filter(|r| r.bridge).filter_map(move |r| Some(on(t, r.line.as_ref()?)))).collect();
        let mut names = HashMap::<u64, usize>::new();
        for ((_, from, to), parts) in whole {
            for part in joined(parts) {
                let nodes = [(from, part.cut[0]), (to, part.cut[1])].map(|(id, cut)| {
                    // Where the loaded tiles end nothing leads on.
                    let known = if cut { None } else { names.get(&id).copied() };
                    known.unwrap_or_else(|| {
                        graph.out.push(vec![]);
                        if !cut { names.insert(id, graph.out.len() - 1); }
                        graph.out.len() - 1
                    })
                });
                graph.add(part.road, part.line, nodes);
            }
        }
        graph
    }

    fn add(&mut self, r: &proto::Road, line: Vec<DVec2>, nodes: [usize; 2]) {
        let half = if r.width_cm > 0 { f64::from(r.width_cm) / 200. } else { 2.7 }.clamp(1.4, 15.);
        let oneway = r.oneway || r.roundabout;
        let all = r.lanes.min(12) as u8;
        let forward = (r.lanes_forward.min(12) as u8).min(all);
        let guess = (2. * half / 3.4).floor().clamp(1., 6.) as u8;
        let (lanes, counted) = match (oneway, all, forward) {
            (true, 0, _) => ([guess, 0], false),
            (true, n, _) => ([n, 0], true),
            (false, 0 | 1, _) => ([1, 1], false),
            (false, n, 0) if n % 2 == 0 => ([n / 2, n / 2], true),
            (false, n, 0) => ([n.div_ceil(2), n / 2], false),
            (false, n, f) if f == n => ([n, 1], false),
            (false, n, f) => ([f, n - f], true),
        };
        let mut along = vec![0.];
        for w in line.windows(2) { along.push(along[along.len() - 1] + w[0].distance(w[1])); }
        let structure = r.structure();
        let rank = if r.layer != 0 { r.layer } else { match structure { Structure::Bridge => 1, Structure::Tunnel => -1, Structure::Ground => 0 } };
        let road = self.roads.len();
        self.out[nodes[0]].push(Edge { road, back: false });
        if !oneway { self.out[nodes[1]].push(Edge { road, back: true }); }
        let mut cells = BTreeSet::new();
        for w in line.windows(2) {
            let steps = (w[0].distance(w[1]) / (CELL / 2.)).ceil().max(1.) as i32;
            cells.extend((0..=steps).map(|i| cell(w[0].lerp(w[1], f64::from(i) / f64::from(steps)))));
        }
        for c in cells { self.cells.entry(c).or_default().push(road); }
        self.roads.push(Road { line, along, half, lanes, counted, structure, rank, minor: r.class == "service", nodes });
    }

    pub fn length(&self, road: usize) -> f64 {
        *self.roads[road].along.last().unwrap()
    }

    pub fn oneway(&self, road: usize) -> bool {
        self.roads[road].lanes[1] == 0
    }

    /// The ways that a road may be driven.
    pub fn edges(&self, road: usize) -> impl Iterator<Item = Edge> {
        [false, true].into_iter().take(if self.oneway(road) { 1 } else { 2 }).map(move |back| Edge { road, back })
    }

    pub fn start(&self, e: Edge) -> usize {
        self.roads[e.road].nodes[usize::from(e.back)]
    }

    pub fn end(&self, e: Edge) -> usize {
        self.start(e.turned())
    }

    pub fn leaving(&self, node: usize) -> &[Edge] {
        &self.out[node]
    }

    /// Lanes of an edge and those that come towards it.
    pub fn lanes(&self, e: Edge) -> [u8; 2] {
        let [a, b] = self.roads[e.road].lanes;
        if e.back { [b, a] } else { [a, b] }
    }

    /// Metres across a lane. What is wider has parked cars, or a verge.
    pub fn lane(&self, road: usize) -> f64 {
        let road = &self.roads[road];
        (2. * road.half / f64::from(road.lanes[0] + road.lanes[1])).min(3.75)
    }

    /// Metres right of the road's middle, where the own lanes begin.
    pub fn divide(&self, e: Edge) -> f64 {
        let [own, other] = self.lanes(e).map(f64::from);
        self.lane(e.road) * (other - own) / 2.
    }

    /// Roads that may be within `reach` of a place, at most a cell.
    pub fn near(&self, p: DVec2, reach: f64) -> Vec<usize> {
        let (lo, hi) = (cell(p - reach.min(CELL)), cell(p + reach.min(CELL)));
        let mut out: Vec<usize> = (lo[0]..=hi[0]).flat_map(|x| (lo[1]..=hi[1]).map(move |y| [x, y])).filter_map(|c| self.cells.get(&c)).flatten().copied().collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    pub fn spot(&self, e: Edge, p: DVec2) -> Spot {
        let road = &self.roads[e.road];
        let mut best = (f64::INFINITY, Spot { s: 0., right: 0., beyond: 0., ahead: DVec2::X });
        for (i, w) in road.line.windows(2).enumerate() {
            let length = road.along[i + 1] - road.along[i];
            let ahead = (w[1] - w[0]) / length;
            let to = p - w[0];
            let s = to.dot(ahead);
            let held = s.clamp(0., length);
            let far = (to - ahead * held).length_squared();
            if far >= best.0 { continue; }
            let right = to.dot(DVec2::new(ahead.y, -ahead.x));
            // Beside a corner it is as far as it is, on that side.
            let inner = i > 0 && s < 0. || i + 2 < road.line.len() && s > length;
            let (right, beyond) = if inner { (far.sqrt().copysign(right), 0.) } else { (right, s - held) };
            best = (far, Spot { s: road.along[i] + held, right, beyond: beyond.abs(), ahead });
        }
        let spot = best.1;
        if e.back { Spot { s: self.length(e.road) - spot.s, right: -spot.right, ahead: -spot.ahead, ..spot } } else { spot }
    }

    /// A place on an edge, so far right of its middle, and the way it runs.
    pub fn at(&self, e: Edge, s: f64, right: f64) -> (DVec2, DVec2) {
        let road = &self.roads[e.road];
        let s = if e.back { self.length(e.road) - s } else { s };
        let i = road.along.partition_point(|a| *a <= s).clamp(1, road.line.len() - 1);
        let (a, b) = (road.line[i - 1], road.line[i]);
        let ahead = (b - a).normalize() * if e.back { -1. } else { 1. };
        let k = (s - road.along[i - 1]) / (road.along[i] - road.along[i - 1]);
        (a.lerp(b, k) + DVec2::new(ahead.y, -ahead.x) * right, ahead)
    }

    /// Nodes within `limit` metres of one, how far, and the edge that leads there.
    pub fn reach(&self, node: usize, limit: f64) -> HashMap<usize, (f64, Option<Edge>)> {
        let mut out = HashMap::from([(node, (0., None))]);
        let mut heap = BinaryHeap::from([Reverse((0u64, node))]);
        while let Some(Reverse((mm, at))) = heap.pop() {
            let far = out[&at].0;
            if mm > (far * 1000.) as u64 { continue; }
            for &e in &self.out[at] {
                let (next, d) = (self.end(e), far + self.length(e.road));
                if d <= limit && out.get(&next).is_none_or(|o| d < o.0) {
                    out.insert(next, (d, Some(e)));
                    heap.push(Reverse(((d * 1000.) as u64, next)));
                }
            }
        }
        out
    }

    /// Edges between two others on the shortest way, if there is one so long.
    pub fn between(&self, a: Edge, b: Edge, limit: f64) -> Option<Vec<Edge>> {
        if a == b { return Some(vec![]); }
        let (from, mut at) = (self.end(a), self.start(b));
        let reach = self.reach(from, limit);
        let mut out = vec![];
        reach.get(&at)?;
        while let Some(e) = reach[&at].1 {
            out.push(e);
            at = self.start(e);
        }
        out.reverse();
        Some(out)
    }

    /// Whether the road is the upper of two surfaces at a place on it. None
    /// where the map doesn't say what the other one is.
    pub fn upper(&self, road: usize, p: DVec2) -> Option<bool> {
        let own = &self.roads[road];
        let (mut above, mut below) = (false, false);
        for i in self.near(p, 16.) {
            let other = &self.roads[i];
            // The next piece of our own isn't another storey.
            if i == road || other.rank == own.rank || other.nodes.iter().any(|n| own.nodes.contains(n)) { continue; }
            let spot = self.spot(Edge { road: i, back: false }, p);
            if spot.right.abs() > other.half + 1. || spot.beyond > 1. { continue; }
            if other.rank > own.rank { above = true } else { below = true }
        }
        above |= own.rank <= 0 && self.rails.iter().any(|line| line.windows(2).any(|w| {
            let d = w[1] - w[0];
            let k = ((p - w[0]).dot(d) / d.length_squared()).clamp(0., 1.);
            (w[0] + d * k).distance(p) < 2.5
        }));
        match (above, below, own.structure) {
            (true, false, _) | (false, false, Structure::Tunnel) => Some(false),
            (false, true, _) | (false, false, Structure::Bridge) => Some(true),
            _ => None,
        }
    }
}
