use crate::decode::{Build, Decoder, Done, Job};
use crate::eye::Eye;
use crate::load::Load;
use crate::node::{insert, kids, parent, Node, Phase};
use crate::source::is_id;
use crate::{Fetched, MapSource, RequestId, Tile};
use glam::{DVec3, DVec4};
use map_format::object::{snapshot_id, Error, MAX_SIZE};
use map_format::proto::{Channel, DebugTile, Object, SemanticTile, Snapshot};
use map_format::{Message, TileId, FORMAT, LEVELS, SHARD, UNIT};
use std::cmp::Reverse;
use std::collections::{BTreeSet, BinaryHeap, HashMap, VecDeque};
use std::ops::Range;
use std::sync::Arc;

/// Indices held at once, nearest first. About half a megabyte each.
const MAX_SHARDS: usize = 64;
const MAX_CHANNEL: u32 = 64 << 10;
const TIMEOUT_MS: f64 = 60_000.;
/// Those that come first may keep the others waiting for so long.
const ALONE_MS: f64 = 4000.;
/// Failures in a row that mean the connection is gone.
const OFFLINE: u32 = 3;
/// A finer tile stays up to this much farther away.
const HYSTERESIS: f64 = 1.15;
/// Memory a decoded object may take, relative to its raw size.
const EXPANSION: u64 = 8;

#[derive(Clone, Debug, PartialEq)]
pub enum Select {
    Channel(String),
    Snapshot(String),
}

/// Limits in bytes. Indices come on top, at most about 40 MB.
#[derive(Clone, Copy, Debug)]
pub struct Budget {
    pub gpu: u64,
    /// Downloads, decoded tiles waiting for upload, semantic and debug tiles.
    /// A tile that might need more than half of it is never loaded.
    pub cpu: u64,
    pub requests: usize,
}

impl Default for Budget {
    fn default() -> Self {
        Self { gpu: 256 << 20, cpu: 128 << 20, requests: 8 }
    }
}

/// Where the camera is. Earth-centred metres.
#[derive(Clone, Debug)]
pub struct View {
    pub eye: DVec3,
    /// Unit vector. Tiles ahead load first.
    pub forward: DVec3,
    /// A point p is inside where `n.dot(p) + d >= 0` for all (n, d) of unit n.
    /// Only the draw list is culled. Empty draws all around.
    pub planes: Vec<DVec4>,
    /// Draw nothing beyond, metres.
    pub far: f64,
    /// 1 shows full detail up to 300 m away and houses 2.5 km, 2 twice as far.
    pub detail: f64,
    /// Places in radians whose tiles come before all others, coarse to fine and
    /// however far. Without any, those at the camera.
    pub first: Vec<(f64, f64)>,
}

impl View {
    pub fn new(eye: DVec3, forward: DVec3) -> Self {
        Self { eye, forward, planes: vec![], far: 15_000., detail: 1., first: vec![] }
    }
}

/// What to do this frame, in this order.
#[derive(Clone, Debug)]
pub struct Selection<T = Tile> {
    /// Free these. May name one that is still to be uploaded: skip it then.
    pub evicted: Vec<TileId>,
    /// Upload these. Each comes once.
    pub ready: Vec<Arc<T>>,
    /// Draw these, nearest first. They were all uploaded. Where one lies in
    /// another, the finer one replaces that sixteenth.
    pub draw: Vec<TileId>,
}

impl<T> Default for Selection<T> {
    fn default() -> Self {
        Self { evicted: vec![], ready: vec![], draw: vec![] }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Loading,
    Ready,
    /// The store needs a newer viewer.
    Incompatible,
    /// The store answers but has no map, still asking.
    Absent,
    /// No map yet, still trying.
    Unavailable,
}

#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub gpu_bytes: u64,
    pub cpu_bytes: u64,
    /// Tiles known from loaded indices.
    pub known: usize,
    pub drawn: usize,
    /// Tiles this view needs that aren't uploaded yet.
    pub waiting: usize,
    /// All the tiles this view needs.
    pub needed: usize,
    /// Nearby indices not read yet. With `waiting`, 0 once all is there.
    pub indexing: usize,
    pub requests: usize,
    // Since the start.
    pub started: u64,
    pub cancelled: u64,
    pub failed: u64,
    pub corrupt: u64,
    pub decoded: u64,
    pub downloaded_bytes: u64,
}

impl Stats {
    /// Before the first index arrives the tile queue is still empty.
    pub fn busy(&self) -> bool {
        self.waiting > 0 || self.indexing > 0 || self.requests > 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum What {
    Channel,
    Snapshot,
    Index(TileId),
    Render(TileId),
    Semantic(TileId),
    Debug(TileId),
}

struct Shard {
    object: Object,
    load: Load,
    indexed: bool,
}

enum Value {
    Semantic(Arc<SemanticTile>),
    Debug(Arc<DebugTile>),
}

/// A semantic or debug tile somebody asked for.
struct Detail {
    object: Object,
    load: Load,
    value: Option<Value>,
    asked: u64,
}

struct Running {
    what: What,
    since: f64,
    size: u64,
}

pub struct Map<T = Tile> {
    source: Box<dyn MapSource>,
    select: Select,
    budget: Budget,
    state: State,
    snapshot: Option<Snapshot>,
    /// Snapshots to try, best first.
    candidates: VecDeque<String>,
    link: Load,
    requests: u64,
    running: HashMap<RequestId, Running>,
    failures: u32,
    decoder: Decoder<T>,
    /// What is being decoded, with the memory set aside for it.
    decoding: HashMap<What, u64>,
    shards: HashMap<TileId, Shard>,
    /// Of this view, nearest first.
    near: Vec<TileId>,
    nodes: HashMap<TileId, Node<T>>,
    /// Nodes that hold or await something.
    live: BTreeSet<TileId>,
    /// Wanted, not uploaded yet, most urgent first.
    queue: Vec<TileId>,
    /// Of `View.first`.
    first: Vec<TileId>,
    units: HashMap<TileId, [Option<Object>; 2]>,
    details: HashMap<What, Detail>,
    eye: Option<Eye>,
    frame: u64,
    /// GPU bytes seen for how many raw ones and decoded ones.
    learnt: [f64; 3],
    selection: Selection<T>,
    stats: Stats,
}

impl<T: Build> Map<T> {
    pub fn new(source: Box<dyn MapSource>, select: Select, budget: Budget, decoder: Decoder<T>) -> Self {
        Self {
            source, select, budget,
            state: State::Loading,
            snapshot: None,
            candidates: VecDeque::new(),
            link: Load::default(),
            requests: 0,
            running: HashMap::new(),
            failures: 0,
            decoder,
            decoding: HashMap::new(),
            shards: HashMap::new(),
            near: vec![],
            nodes: HashMap::new(),
            live: BTreeSet::new(),
            queue: vec![],
            first: vec![],
            units: HashMap::new(),
            details: HashMap::new(),
            eye: None,
            frame: 0,
            learnt: [1., 0.25, 1.],
            selection: Selection::default(),
            stats: Stats::default(),
        }
    }

    /// Call once per frame. `now` in milliseconds, on any clock.
    pub fn update(&mut self, view: &View, now: f64) -> &Selection<T> {
        self.frame += 1;
        self.selection.ready.clear();
        self.selection.evicted.clear();
        self.receive(now);
        if let Some(eye) = Eye::new(view) {
            self.eye = Some(eye);
        }
        if self.snapshot.is_none() {
            self.connect(now);
        } else if let Some(eye) = self.eye.take() {
            self.look_around(&eye);
            self.plan(&eye);
            self.start(now);
            self.decode();
            self.hand_over();
            self.draw(&eye);
            self.eye = Some(eye);
        }
        self.count();
        &self.selection
    }

    /// The renderer holds the tile now, in this many bytes.
    pub fn uploaded(&mut self, id: TileId, bytes: u64) {
        let Some(node) = self.nodes.get_mut(&id) else { return };
        let Phase::Uploading(held) = node.phase else { return };
        node.phase = Phase::Uploaded;
        node.gpu = Some(bytes);
        if let Some(o) = &node.object {
            for (sum, n) in self.learnt.iter_mut().zip([bytes, o.raw.into(), held]) {
                *sum += n as f64;
            }
        }
    }

    /// The graphics device and all it held are gone: load everything again.
    pub fn device_lost(&mut self) {
        for id in &self.live {
            if let Some(node) = self.nodes.get_mut(id).filter(|n| n.held()) {
                node.phase = Phase::Unloaded;
            }
        }
        self.selection = Selection::default();
    }

    /// Pinned from when it loaded: all tiles come from this one.
    pub fn snapshot(&self) -> Option<&Snapshot> {
        self.snapshot.as_ref()
    }

    pub fn state(&self) -> State {
        self.state
    }

    pub fn stats(&self) -> &Stats {
        &self.stats
    }

    /// A z14 tile's provenance, only near the camera. Keep asking each frame:
    /// the first call starts loading it.
    pub fn debug(&mut self, unit: TileId) -> Option<Arc<DebugTile>> {
        match self.detail(What::Debug(unit), unit, 1)? {
            Value::Debug(tile) => Some(tile.clone()),
            Value::Semantic(_) => None,
        }
    }

    /// Like [`Self::debug`].
    pub fn semantic(&mut self, unit: TileId) -> Option<Arc<SemanticTile>> {
        match self.detail(What::Semantic(unit), unit, 0)? {
            Value::Semantic(tile) => Some(tile.clone()),
            Value::Debug(_) => None,
        }
    }

    /// Whether the tile of a level at a place, or the index that knows it, is
    /// still to come.
    pub fn awaits(&self, lat: f64, lon: f64, z: u8) -> bool {
        let id = TileId::containing(lat, lon, z);
        self.snapshot.is_none() || self.shards.get(&id.ancestor(SHARD)).is_some_and(|s| !s.indexed && !s.load.dead)
            || self.nodes.get(&id).is_some_and(|n| !n.dead() && !n.uploaded())
    }

    /// Whether a unit has tiles of the finest level, or only land. None until
    /// that is known.
    pub fn detailed(&self, unit: TileId) -> Option<bool> {
        self.snapshot.as_ref()?;
        match self.shards.get(&unit.ancestor(SHARD)) {
            Some(s) if !s.indexed && !s.load.dead => None,
            _ => Some(unit.descendants(LEVELS[LEVELS.len() - 1]).any(|id| self.nodes.contains_key(&id))),
        }
    }

    /// Whether a semantic tile may still come.
    pub fn expects(&self, unit: TileId) -> bool {
        let shard = self.shards.get(&unit.ancestor(SHARD));
        if shard.is_some_and(|s| !s.indexed && !s.load.dead) { return true; }
        let known = self.units.get(&unit).is_some_and(|u| u[0].is_some());
        known && self.details.get(&What::Semantic(unit)).is_none_or(|d| d.value.is_none() && !d.load.dead)
    }

    fn detail(&mut self, what: What, unit: TileId, kind: usize) -> Option<&Value> {
        if !self.details.contains_key(&what) {
            let object = self.units.get(&unit)?[kind].clone()?;
            self.details.insert(what, Detail { object, load: Load::default(), value: None, asked: 0 });
        }
        let detail = self.details.get_mut(&what)?;
        detail.asked = self.frame;
        detail.value.as_ref()
    }

    fn request(&mut self, what: What, path: &str, max: u32, now: f64) -> RequestId {
        self.requests += 1;
        self.stats.started += 1;
        self.running.insert(self.requests, Running { what, since: now, size: max.into() });
        self.source.start(self.requests, path, max);
        self.requests
    }

    fn cancel(&mut self, request: RequestId) {
        if self.running.remove(&request).is_some() {
            self.source.cancel(request);
            self.stats.cancelled += 1;
        }
    }

    fn connect(&mut self, now: f64) {
        if self.state == State::Incompatible || !self.link.due(now) {
            return;
        }
        if self.candidates.is_empty() {
            match &self.select {
                Select::Snapshot(id) if is_id(id) => self.candidates.push_back(id.clone()),
                Select::Channel(name) if !name.is_empty() && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-') => {
                    let path = format!("channels/{name}.pb");
                    self.link.request = Some(self.request(What::Channel, &path, MAX_CHANNEL, now));
                    return;
                }
                _ => {
                    self.state = State::Unavailable;
                    return;
                }
            }
        }
        let path = format!("snapshots/{}.pb", self.candidates[0]);
        self.link.request = Some(self.request(What::Snapshot, &path, MAX_SIZE, now));
    }

    fn connected(&mut self, what: What, bytes: &[u8], now: f64) {
        self.link.arrived();
        if what == What::Channel {
            if let Ok(channel) = Channel::decode(bytes) {
                self.candidates = std::iter::once(channel.snapshot).chain(channel.previous).filter(|id| is_id(id)).take(8).collect();
            }
            if self.candidates.is_empty() {
                self.unavailable(now);
                // Some servers send a page for whatever they don't have.
                self.state = State::Absent;
            }
            return;
        }
        let Some(id) = self.candidates.front() else { return };
        if snapshot_id(bytes) != *id {
            self.stats.corrupt += 1;
            self.link.damaged();
            if self.link.dead {
                self.next_candidate(now);
            } else {
                self.source.distrust(&format!("snapshots/{id}.pb"));
            }
            return;
        }
        match Snapshot::decode(bytes) {
            Ok(s) if s.format == FORMAT => {
                self.shards = s.shards.iter().filter_map(|shard| {
                    let object = shard.index.clone().filter(Object::valid)?;
                    Some((TileId::new(SHARD, shard.x, shard.y)?, Shard { object, load: Load::default(), indexed: false }))
                }).collect();
                self.snapshot = Some(s);
                self.state = State::Ready;
            }
            Ok(_) => self.state = State::Incompatible,
            Err(_) => self.next_candidate(now),
        }
    }

    fn next_candidate(&mut self, now: f64) {
        self.candidates.pop_front();
        if self.candidates.is_empty() {
            self.unavailable(now);
        } else {
            self.link = Load::default();
        }
    }

    fn unavailable(&mut self, now: f64) {
        self.link.failed(now, false);
        self.link.dead = false;
        self.state = State::Unavailable;
    }

    fn load(&mut self, what: What) -> Option<&mut Load> {
        match what {
            What::Channel | What::Snapshot => Some(&mut self.link),
            What::Index(id) => self.shards.get_mut(&id).map(|s| &mut s.load),
            What::Render(id) => self.nodes.get_mut(&id).map(|n| &mut n.load),
            What::Semantic(_) | What::Debug(_) => self.details.get_mut(&what).map(|d| &mut d.load),
        }
    }

    fn object(&self, what: What) -> Option<&Object> {
        match what {
            What::Channel | What::Snapshot => None,
            What::Index(id) => self.shards.get(&id).map(|s| &s.object),
            What::Render(id) => self.nodes.get(&id)?.object.as_ref(),
            What::Semantic(_) | What::Debug(_) => self.details.get(&what).map(|d| &d.object),
        }
    }

    fn receive(&mut self, now: f64) {
        let mut done = vec![];
        self.source.poll(&mut done);
        if self.source.returned() {
            self.back_online(now);
        }
        let hung: Vec<_> = self.running.iter().filter(|(_, r)| now - r.since > TIMEOUT_MS).map(|(id, _)| *id).collect();
        for request in hung {
            self.source.cancel(request);
            done.push((request, Fetched::Failed));
        }
        for (request, fetched) in done {
            // Cancelled ones may still arrive.
            let Some(Running { what, .. }) = self.running.remove(&request) else { continue };
            match fetched {
                Fetched::Bytes(bytes) => {
                    self.stats.downloaded_bytes += bytes.len() as u64;
                    self.arrived(what, bytes, now);
                    if self.failures >= OFFLINE {
                        self.back_online(now);
                    }
                    self.failures = 0;
                }
                Fetched::Missing if what == What::Snapshot => self.next_candidate(now),
                Fetched::Missing | Fetched::Failed => {
                    let missing = fetched == Fetched::Missing;
                    self.failures += u32::from(!missing);
                    self.stats.failed += 1;
                    if let Some(load) = self.load(what) {
                        load.failed(now, missing);
                    }
                    if self.snapshot.is_none() {
                        // Keep trying, however long it takes.
                        self.link.dead = false;
                        self.state = if missing { State::Absent } else { State::Unavailable };
                    }
                }
            }
        }
    }

    fn arrived(&mut self, what: What, bytes: Vec<u8>, now: f64) {
        if matches!(what, What::Channel | What::Snapshot) {
            return self.connected(what, &bytes, now);
        }
        if let Some(load) = self.load(what) {
            load.arrived();
        }
        if let What::Render(id) = what {
            // Its turn comes in `decode`.
            if let Some(node) = self.nodes.get_mut(&id) {
                node.phase = Phase::Fetched(bytes);
            }
        } else if let Some(object) = self.object(what).cloned() {
            self.push(what, object, bytes);
        }
    }

    fn back_online(&mut self, now: f64) {
        self.link.hurry(now);
        self.shards.values_mut().for_each(|s| s.load.hurry(now));
        self.details.values_mut().for_each(|d| d.load.hurry(now));
        for id in &self.queue {
            if let Some(node) = self.nodes.get_mut(id) {
                node.load.hurry(now);
            }
        }
    }

    /// Finds the indices this view needs and forgets distant ones.
    fn look_around(&mut self, eye: &Eye) {
        let far = eye.view.far.max(0.);
        let reach = (far / eye.metres(SHARD)).ceil().clamp(1., 20.) as i64;
        let here = TileId::containing(eye.place.0, eye.place.1, SHARD);
        let n = 1i64 << SHARD;
        let mut near: Vec<_> = (-reach..=reach).flat_map(|dy| (-reach..=reach).map(move |dx| (dx, dy))).filter_map(|(dx, dy)| {
            let y = u32::try_from(i64::from(here.y) + dy).ok()?;
            let id = TileId::new(SHARD, (i64::from(here.x) + dx).rem_euclid(n) as u32, y)?;
            let d = eye.distance(id, None);
            (d <= far && self.shards.contains_key(&id)).then_some((d, id))
        }).collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        near.truncate(MAX_SHARDS);
        self.near.clear();
        self.near.extend(near.iter().map(|s| s.1));
        // Before `plan`: once read, their tiles count as waiting.
        self.stats.indexing = self.near.iter().filter(|id| !self.shards[*id].indexed && !self.shards[*id].load.dead).count();
        let mut others: Vec<_> = self.shards.iter().filter(|(id, s)| (s.indexed || s.load.request.is_some()) && !self.near.contains(id))
            .map(|(id, _)| (eye.distance(*id, None), *id)).collect();
        others.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (i, (d, id)) in others.into_iter().enumerate() {
            if d > far * 1.25 || self.near.len() + i >= MAX_SHARDS {
                self.forget(id);
            }
        }
    }

    fn forget(&mut self, shard: TileId) {
        let Some(s) = self.shards.get_mut(&shard) else { return };
        s.indexed = false;
        let mut requests: Vec<_> = s.load.request.take().into_iter().collect();
        for id in LEVELS.iter().flat_map(|z| shard.descendants(*z)) {
            let Some(node) = self.nodes.remove(&id) else { continue };
            self.live.remove(&id);
            requests.extend(node.load.request);
            if node.held() {
                self.selection.evicted.push(id);
            }
        }
        for unit in shard.descendants(UNIT) {
            self.units.remove(&unit);
            for what in [What::Semantic(unit), What::Debug(unit)] {
                requests.extend(self.details.remove(&what).and_then(|d| d.load.request));
            }
        }
        for request in requests {
            self.cancel(request);
        }
    }

    /// Chooses what to hold: coarse tiles all around and finer ones where they
    /// matter most, each for itself, for as long as the budget lasts. Never looks
    /// at the direction of view, so that turning around needs nothing new.
    fn plan(&mut self, eye: &Eye) {
        let per_raw = self.learnt[0] / self.learnt[1];
        let mut left = self.budget.gpu;
        let mut heap = BinaryHeap::new();
        for id in self.near.iter().flat_map(|shard| shard.descendants(LEVELS[0])) {
            let Some(node) = self.nodes.get(&id) else { continue };
            let d = eye.distance(id, Some(node.range));
            if d <= eye.view.far { heap.push(Reverse(((d / eye.metres(id.z) / 3.).to_bits(), id))); }
        }
        self.queue.clear();
        self.stats.needed = 0;
        let first = if eye.view.first.is_empty() { std::slice::from_ref(&eye.place) } else { &eye.view.first[..] };
        self.first = first.iter().flat_map(|&(lat, lon)| LEVELS.map(|z| TileId::containing(lat, lon, z))).collect();
        while let Some(Reverse((close, id))) = heap.pop() {
            let node = &self.nodes[&id];
            let cost = node.cost(per_raw);
            // What just fits would soon have to go again. The first is worth a
            // try when its size is only a guess.
            let first = left == self.budget.gpu;
            let spare = if first || !node.idle() { 0 } else { self.budget.gpu / 16 };
            if cost + spare > left && !(first && node.gpu.is_none()) { continue; }
            left = left.saturating_sub(cost);
            // One lost for good, or too large, is filled by all the finer ones.
            // Those of a unit are many: only close by.
            let whole = node.dead() && (id.z == LEVELS[0] || eye.distance(id, Some(node.range)) < eye.sharp());
            for k in kids(id, node.kids) {
                let kid = &self.nodes[&k];
                let near = eye.close(k, kid.range, if kid.wanted + 1 == self.frame { HYSTERESIS } else { 1. });
                if near.is_some() || whole || !eye.view.first.is_empty() && self.first.contains(&k) { heap.push(Reverse((near.unwrap_or(1.).to_bits(), k))); }
            }
            let node = self.nodes.get_mut(&id).unwrap();
            node.wanted = self.frame;
            self.stats.needed += usize::from(!node.dead());
            if node.dead() || node.uploaded() { continue; }
            // Full detail outward, then the rest.
            let close = f64::from_bits(close);
            let c = node.corners(id);
            let hidden = if eye.sees(c) { 0. } else { 0.5 };
            node.rank = if self.first.contains(&id) { 0. } else { close + 0.5 * eye.aside(c) + hidden + if id.z == LEVELS[2] { 0. } else { 2. } };
            self.queue.push(id);
        }
        // Nothing shows before its parent.
        for i in (0..self.queue.len()).rev() {
            let (rank, mut id) = (self.nodes[&self.queue[i]].rank, self.queue[i]);
            while let Some(up) = parent(id) {
                if let Some(node) = self.nodes.get_mut(&up) { node.rank = node.rank.min(rank); }
                id = up;
            }
        }
        let nodes = &self.nodes;
        self.queue.sort_by(|a, b| nodes[a].rank.total_cmp(&nodes[b].rank).then(a.cmp(b)));
        self.stats.waiting = self.queue.len();

        let mut requests = vec![];
        for id in &self.live {
            let Some(node) = self.nodes.get_mut(id).filter(|n| n.wanted != self.frame) else { continue };
            requests.extend(node.load.request.take());
            if matches!(node.phase, Phase::Fetched(_) | Phase::Ready(_)) {
                node.phase = Phase::Unloaded;
            }
        }
        for request in requests {
            self.cancel(request);
        }
        self.live.retain(|id| self.nodes.get(id).is_some_and(|n| !n.idle()));
    }

    fn draw(&mut self, eye: &Eye) {
        let mut drawn = vec![];
        for id in self.near.iter().flat_map(|shard| shard.descendants(LEVELS[0])) {
            if self.nodes.get(&id).is_some_and(|n| eye.distance(id, Some(n.range)) <= eye.view.far) { self.visit(id, eye, &mut drawn); }
        }
        for (_, id) in &drawn {
            self.nodes.get_mut(id).unwrap().used = self.frame;
        }
        drawn.retain(|(_, id)| eye.sees(self.nodes[id].corners(*id)));
        // Of those here the finest first: it hides the others.
        drawn.sort_by(|a, b| a.0.total_cmp(&b.0).then(b.1.cmp(&a.1)));
        self.selection.draw.clear();
        self.selection.draw.extend(drawn.into_iter().map(|d| d.1));
    }

    /// Whether the tile or finer ones can fill all of its area.
    fn covered(&self, id: TileId) -> bool {
        self.nodes.get(&id).is_some_and(|n| n.uploaded() || n.kids == u16::MAX && kids(id, n.kids).all(|k| self.covered(k)))
    }

    fn visit(&self, id: TileId, eye: &Eye, out: &mut Vec<(f64, TileId)>) {
        let Some(node) = self.nodes.get(&id) else { return };
        // Without this one, some of the finer is better than nothing.
        let mut finer = node.kids;
        if node.uploaded() {
            finer = kids(id, node.kids).filter(|k| self.nodes[k].wanted == self.frame && self.covered(*k)).fold(0, |all, k| all | k.slot());
            if finer != u16::MAX { out.push((eye.distance(id, Some(node.range)), id)); }
        }
        kids(id, finer).for_each(|k| self.visit(k, eye, out));
    }

    /// GPU bytes, downloaded and awaited bytes, all CPU bytes.
    fn usage(&self) -> [u64; 3] {
        let [mut gpu, mut fetched, mut other] = [0; 3];
        for node in self.live.iter().filter_map(|id| self.nodes.get(id)) {
            match &node.phase {
                Phase::Fetched(bytes) => fetched += bytes.len() as u64,
                Phase::Ready(tile) => other += tile.bytes(),
                Phase::Uploading(held) => (gpu, other) = (gpu + node.gpu.unwrap_or(0), other + held),
                Phase::Uploaded => gpu += node.gpu.unwrap_or(0),
                Phase::Unloaded | Phase::Decoding => {}
            }
        }
        fetched += self.running.values().filter(|r| matches!(r.what, What::Render(_))).map(|r| r.size).sum::<u64>();
        other += self.decoding.values().sum::<u64>() + self.detail_bytes();
        [gpu, fetched, fetched + other]
    }

    /// Of those loaded or loading.
    fn detail_bytes(&self) -> u64 {
        self.details.iter().filter(|(what, d)| d.value.is_some() || d.load.request.is_some() && !self.decoding.contains_key(what))
            .map(|(_, d)| reserve(&d.object)).sum()
    }

    fn start(&mut self, now: f64) {
        for id in self.near.clone() {
            let shard = &self.shards[&id];
            if !shard.indexed && shard.load.due(now) && !self.decoding.contains_key(&What::Index(id)) {
                if self.running.len() >= self.budget.requests {
                    return;
                }
                let (path, size) = (shard.object.path(), shard.object.size);
                let request = self.request(What::Index(id), &path, size, now);
                self.shards.get_mut(&id).unwrap().load.request = Some(request);
            }
        }
        // Side by side they would share the line, and all come late. So what
        // comes first has it for itself, level by level, but not for ever.
        for z in LEVELS {
            let first = self.queue.partition_point(|id| self.nodes[id].rank == 0. && id.z <= z);
            self.start_tiles(0..first, now);
            if self.queue[..first].iter().filter_map(|id| self.nodes[id].load.request).any(|r| now - self.running[&r].since < ALONE_MS) { return; }
        }
        self.start_details(now);
        self.start_tiles(0..self.queue.len(), now);
    }

    fn start_tiles(&mut self, which: Range<usize>, now: f64) {
        let [_, mut fetched, mut cpu] = self.usage();
        for i in which {
            let id = self.queue[i];
            if self.running.len() >= self.budget.requests {
                return;
            }
            let above = parent(id).and_then(|p| self.nodes.get(&p)).is_none_or(|p| p.dead() || !p.idle());
            let node = self.nodes.get_mut(&id).unwrap();
            if !above {
                // Can't be shown before its parent. Make room for that one.
                if let Phase::Fetched(bytes) = std::mem::take(&mut node.phase) {
                    fetched -= bytes.len() as u64;
                    cpu -= bytes.len() as u64;
                }
                continue;
            }
            let Some(object) = node.object.as_ref().filter(|_| node.idle() && node.load.due(now)) else { continue };
            let size = u64::from(object.size);
            if fetched + size > self.budget.cpu / 4 || cpu + size > self.budget.cpu {
                return;
            }
            (fetched, cpu) = (fetched + size, cpu + size);
            let (path, max) = (object.path(), object.size);
            let request = self.request(What::Render(id), &path, max, now);
            self.nodes.get_mut(&id).unwrap().load.request = Some(request);
            self.live.insert(id);
        }
    }

    fn start_details(&mut self, now: f64) {
        let limit = self.budget.cpu / 4;
        let mut asked: Vec<_> = self.details.iter().map(|(what, d)| (Reverse(d.asked), *what)).collect();
        asked.sort_by_key(|a| a.0);
        // Decoded ones first: the others wait until those are no longer asked for.
        let mut held = 0;
        for (Reverse(when), what) in asked {
            let d = &self.details[&what];
            let current = when + 2 >= self.frame;
            let fits = held + reserve(&d.object) <= limit;
            if !current && (!fits || d.value.is_none()) {
                if let Some(request) = self.details.remove(&what).and_then(|d| d.load.request) {
                    self.cancel(request);
                }
                continue;
            }
            if !fits {
                continue;
            }
            held += reserve(&d.object);
            if d.value.is_some() || !d.load.due(now) || self.decoding.contains_key(&what) || self.running.len() >= self.budget.requests
                || self.usage()[2] + reserve(&d.object) > self.budget.cpu {
                continue;
            }
            let (path, size) = (d.object.path(), d.object.size);
            let request = self.request(what, &path, size, now);
            self.details.get_mut(&what).unwrap().load.request = Some(request);
        }
    }

    fn push(&mut self, what: What, object: Object, bytes: Vec<u8>) {
        // Indices are counted apart.
        self.decoding.insert(what, if matches!(what, What::Index(_)) { 0 } else { reserve(&object) });
        self.decoder.push(Job { what, object, bytes });
    }

    fn decode(&mut self) {
        let mut cpu = self.usage()[2];
        for id in self.queue.clone() {
            let Some(node) = self.nodes.get(&id) else { continue };
            let (Phase::Fetched(bytes), Some(object)) = (&node.phase, &node.object) else { continue };
            // Coarse to fine, so that what is decoded can be handed over at once.
            if self.decoding.contains_key(&What::Render(id)) || !parent(id).and_then(|p| self.nodes.get(&p)).is_none_or(|p| p.dead() || p.uploaded()) {
                continue;
            }
            let after = cpu - bytes.len() as u64 + reserve(object);
            if after > self.budget.cpu {
                break;
            }
            cpu = after;
            let object = object.clone();
            if let Phase::Fetched(bytes) = std::mem::replace(&mut self.nodes.get_mut(&id).unwrap().phase, Phase::Decoding) {
                self.push(What::Render(id), object, bytes);
            }
        }
        let mut done = vec![];
        self.decoder.poll(|outcome| done.push(outcome));
        for (what, outcome) in done {
            self.decoding.remove(&what);
            self.decoded(what, outcome);
        }
    }

    fn decoded(&mut self, what: What, outcome: Result<Done<T>, Error>) {
        self.stats.decoded += 1;
        match (what, outcome) {
            (_, Err(_)) => {
                self.stats.corrupt += 1;
                if let Some(path) = self.object(what).map(Object::path) {
                    self.source.distrust(&path);
                }
                if let Some(load) = self.load(what) {
                    load.damaged();
                }
                if let What::Render(id) = what {
                    if let Some(node) = self.nodes.get_mut(&id) {
                        node.phase = Phase::Unloaded;
                    }
                }
            }
            (What::Index(id), Ok(Done::Index(mut entries))) => {
                let Some(shard) = self.shards.get_mut(&id).filter(|_| self.near.contains(&id)) else { return };
                shard.indexed = true;
                for e in &mut entries {
                    let details = [e.semantic.take(), e.debug.take()].map(|o| o.filter(Object::valid));
                    if let Some(unit) = TileId::new(UNIT, e.x, e.y).filter(|u| e.z == u32::from(UNIT) && u.ancestor(SHARD) == id) {
                        self.units.insert(unit, details);
                    }
                }
                let cpu = self.budget.cpu;
                insert(&mut self.nodes, id, entries, |o| u64::from(o.size) <= cpu / 4 && reserve(o) <= cpu / 2);
            }
            (What::Render(id), Ok(Done::Render(tile))) => {
                let Some(node) = self.nodes.get_mut(&id).filter(|n| matches!(n.phase, Phase::Decoding)) else { return };
                let expected = (tile.bytes() as f64 * self.learnt[0] / self.learnt[2]) as u64;
                node.gpu.get_or_insert(expected);
                node.phase = if node.wanted == self.frame { Phase::Ready(Arc::new(tile)) } else { Phase::Unloaded };
            }
            (_, Ok(done)) => {
                let Some(detail) = self.details.get_mut(&what) else { return };
                detail.value = match done {
                    Done::Semantic(tile) => Some(Value::Semantic(Arc::new(tile))),
                    Done::Debug(tile) => Some(Value::Debug(Arc::new(tile))),
                    Done::Index(_) | Done::Render(_) => None,
                };
            }
        }
    }

    fn hand_over(&mut self) {
        let mut gpu = self.usage()[0];
        let mut spare: Vec<_> = self.live.iter().filter_map(|id| {
            let node = &self.nodes[id];
            let held = node.held() && node.wanted != self.frame;
            // Children before their parent.
            held.then_some((Reverse(node.used), id.z, *id))
        }).collect();
        spare.sort();
        let mut room = |map: &mut Self, need: u64| {
            while gpu + need > map.budget.gpu {
                let Some((_, _, id)) = spare.pop() else { return false };
                let node = map.nodes.get_mut(&id).unwrap();
                node.phase = Phase::Unloaded;
                gpu -= node.gpu.unwrap_or(0);
                map.selection.evicted.push(id);
            }
            gpu += need;
            true
        };
        room(self, 0);
        for id in self.queue.clone() {
            let Some(Node { phase: Phase::Ready(tile), gpu, .. }) = self.nodes.get(&id) else { continue };
            let (tile, need) = (tile.clone(), gpu.unwrap_or(0));
            if room(self, need) {
                self.nodes.get_mut(&id).unwrap().phase = Phase::Uploading(tile.bytes());
                self.selection.ready.push(tile);
            }
        }
    }

    fn count(&mut self) {
        let [gpu, _, cpu] = self.usage();
        self.stats.gpu_bytes = gpu;
        self.stats.cpu_bytes = cpu;
        self.stats.known = self.nodes.len();
        self.stats.drawn = self.selection.draw.len();
        self.stats.requests = self.running.len();
    }
}

/// While decoding, both forms are in memory.
fn reserve(object: &Object) -> u64 {
    u64::from(object.size) + EXPANSION * u64::from(object.raw)
}
