use crate::decode::{Done, Job};
use crate::fixture::{publish, store};
use crate::map::What;
use crate::remote::{read, request};
use crate::*;
use glam::{DVec3, DVec4};
use map_format::geo::{axes, ecef};
use map_format::mesh::{Triangles, Vertex};
use map_format::proto::{Channel, Material, Object, RenderTile, Run, SemanticTile, Snapshot, TileEntry, TileIndex};
use map_format::{Message, TileId, FORMAT, LEVELS};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;
use std::sync::Arc;

const ZURICH: (f64, f64) = (47.37, 8.54);
const OSLO: (f64, f64) = (59.91, 10.75);
const FRAME: f64 = 1000. / 60.;

fn tile(id: TileId, vertices: usize) -> RenderTile {
    let mesh = Triangles {
        vertices: (0..vertices as i32).map(|i| Vertex { at: [i * 7919 % 65_536, i * 104_729 % 65_536, i * 31 % 9000], uv: [0; 2] }).collect(),
        indices: (0..vertices as u32 / 3 * 3).collect(),
        runs: vec![Run { vertices: vertices as u32, rgb: 0, ..Default::default() }],
    };
    RenderTile { z: id.z.into(), x: id.x, y: id.y, base_cm: 40_000, meshes: vec![mesh.encode(Material::Asphalt)], instances: vec![] }
}

fn at((lat, lon): (f64, f64)) -> (f64, f64) {
    (lat.to_radians(), lon.to_radians())
}

/// All levels of the z12 tiles up to `ring` around some places.
fn world(places: &[(f64, f64)], ring: u32) -> Memory {
    let mut roots = HashSet::new();
    for (lat, lon) in places.iter().map(|p| at(*p)) {
        let c = TileId::containing(lat, lon, 12);
        roots.extend((0..=2 * ring).flat_map(|y| (0..=2 * ring).map(move |x| TileId { z: 12, x: c.x + x - ring, y: c.y + y - ring })));
    }
    let tiles: Vec<_> = roots.iter().flat_map(|r| LEVELS.iter().flat_map(|z| r.descendants(*z))).map(|id| tile(id, 60)).collect();
    let units = roots.iter().flat_map(|r| r.descendants(14)).map(|u| SemanticTile { x: u.x, y: u.y, ..Default::default() });
    store(tiles, units)
}

#[derive(Default)]
struct Script {
    now: f64,
    latency: f64,
    /// Nothing answers.
    offline: bool,
    hung: bool,
    missing: HashSet<String>,
    corrupt: HashSet<String>,
    /// Damaged only until distrusted.
    cached: HashSet<String>,
    asked: HashMap<String, u32>,
    running: usize,
    most: usize,
}

struct Fake {
    files: Memory,
    script: Rc<RefCell<Script>>,
    running: Vec<(f64, RequestId, String)>,
}

impl MapSource for Fake {
    fn start(&mut self, request: RequestId, path: &str, _: u32) {
        let mut s = self.script.borrow_mut();
        self.running.push((s.now + s.latency, request, path.to_owned()));
        *s.asked.entry(path.to_owned()).or_default() += 1;
        s.most = s.most.max(self.running.len());
    }

    fn cancel(&mut self, request: RequestId) {
        self.running.retain(|r| r.1 != request);
    }

    fn poll(&mut self, done: &mut Vec<(RequestId, Fetched)>) {
        let mut s = self.script.borrow_mut();
        let (ready, rest) = std::mem::take(&mut self.running).into_iter().partition(|r| r.0 <= s.now && !s.hung);
        self.running = rest;
        s.running = self.running.len();
        done.extend(Vec::into_iter(ready).map(|(_, id, path)| (id, match self.files.files.get(&path) {
            _ if s.offline => Fetched::Failed,
            Some(_) if s.missing.contains(&path) => Fetched::Missing,
            None => Fetched::Missing,
            Some(bytes) => {
                let mut bytes = bytes.clone();
                if s.corrupt.contains(&path) || s.cached.contains(&path) {
                    *bytes.last_mut().unwrap() ^= 1;
                }
                Fetched::Bytes(bytes)
            }
        })));
    }

    fn distrust(&mut self, path: &str) {
        self.script.borrow_mut().cached.remove(path);
    }
}

impl Wire for Tile {
    fn write(&self, out: &mut Vec<u8>) {
        let encode = |m: &(Material, Triangles)| m.1.encode(m.0);
        let instances = self.instances.iter().map(|(m, c)| map_format::proto::Instances::new(*m, c)).collect();
        let tile = RenderTile { z: self.id.z.into(), x: self.id.x, y: self.id.y, base_cm: self.base_cm, meshes: self.meshes.iter().map(encode).collect(), instances };
        out.extend(tile.encode_to_vec());
    }

    fn read(bytes: Vec<u8>) -> Option<Self> {
        let tile = RenderTile::decode(&bytes[..]).ok()?;
        Tile::new(TileId::new(tile.z as u8, tile.x, tile.y)?, tile).ok()
    }

    fn trim(tile: &mut SemanticTile) {
        tile.props.clear();
    }
}

/// A map, and a renderer that checks all it is told.
struct Drive {
    map: Map,
    script: Rc<RefCell<Script>>,
    budget: Budget,
    held: HashMap<TileId, u64>,
    uploads: Vec<Arc<Tile>>,
    draw: Vec<TileId>,
    view: View,
    /// Uploads per frame.
    speed: usize,
}

fn looking((lat, lon): (f64, f64), height: f64, heading: f64) -> View {
    let [east, _, south] = axes(lat, lon);
    let mut view = View::new(ecef(lat, lon, height), east * heading.sin() - south * heading.cos());
    // 90 degrees wide.
    let right = view.forward.cross(axes(lat, lon)[1]);
    view.planes = [view.forward - right, view.forward + right].map(|n| {
        let n = n.normalize();
        n.extend(-n.dot(view.eye))
    }).to_vec();
    view
}

fn budget() -> Budget {
    Budget::default()
}

impl Drive {
    fn new(files: &Memory, budget: Budget, place: (f64, f64)) -> Self {
        let script = Rc::new(RefCell::new(Script { latency: 50., ..Default::default() }));
        let source = Fake { files: files.clone(), script: script.clone(), running: vec![] };
        let map = Map::new(Box::new(source), Select::Channel("stable".into()), budget, Decoder::inline(1e9));
        Self { map, script, budget, held: HashMap::new(), uploads: vec![], draw: vec![], view: looking(at(place), 450., 0.), speed: 8 }
    }

    fn frame(&mut self) {
        let now = {
            let mut s = self.script.borrow_mut();
            s.now += FRAME;
            s.now
        };
        let selection = self.map.update(&self.view, now);
        for id in &selection.evicted {
            let queued = self.uploads.len();
            self.uploads.retain(|t| t.id != *id);
            assert!(self.held.remove(id).is_some() || self.uploads.len() < queued, "{id} freed twice");
        }
        for tile in &selection.ready {
            assert!(!self.held.contains_key(&tile.id) && self.uploads.iter().all(|t| t.id != tile.id), "{} twice", tile.id);
            self.uploads.push(tile.clone());
        }
        self.draw.clone_from(&selection.draw);
        let drawn: HashSet<_> = self.draw.iter().copied().collect();
        assert_eq!(drawn.len(), self.draw.len());
        for id in &self.draw {
            assert!(self.held.contains_key(id), "{id} drawn but not uploaded");
            let finer = LEVELS.iter().find(|z| **z > id.z).map_or(0, |z| id.descendants(*z).filter(|k| drawn.contains(k)).count());
            assert!(finer < 16, "{id} is drawn for nothing");
        }
        for tile in self.uploads.drain(..self.speed.min(self.uploads.len())) {
            self.map.uploaded(tile.id, tile.bytes());
            self.held.insert(tile.id, tile.bytes());
        }
        assert!(self.held.values().sum::<u64>() <= self.budget.gpu);
        let stats = self.map.stats();
        assert!(stats.gpu_bytes <= self.budget.gpu && stats.cpu_bytes <= self.budget.cpu, "{stats:?}");
        assert!(stats.requests <= self.budget.requests);
    }

    fn settle(&mut self) -> usize {
        (1..4000).find(|_| {
            self.frame();
            let s = self.map.stats();
            self.map.state() == State::Ready && s.waiting + s.indexing == 0
        }).unwrap_or_else(|| panic!("never settles: {:?} {:?}", self.map.state(), self.map.stats()))
    }

    /// How much of the z12 tile here is drawn, not looking at the frustum.
    fn cover(&mut self) -> f64 {
        let planes = std::mem::take(&mut self.view.planes);
        self.frame();
        self.view.planes = planes;
        let (lat, lon, _) = map_format::geo::geographic(self.view.eye);
        self.share(TileId::containing(lat, lon, 12))
    }

    fn share(&self, root: TileId) -> f64 {
        self.draw.iter().filter(|id| id.ancestor(12) == root && !LEVELS.iter().any(|z| *z < id.z && self.draw.contains(&id.ancestor(*z)))).map(|id| 0.25f64.powi(i32::from(id.z) - 12)).sum()
    }

    fn unculled(&mut self) {
        self.view.planes.clear();
    }

    /// Drives east at so many metres a second.
    fn go(&mut self, speed: f64, seconds: f64) {
        self.unculled();
        let mut lowest = usize::MAX;
        for _ in 0..(seconds * 60.) as usize {
            let (lat, lon, h) = map_format::geo::geographic(self.view.eye);
            let step = speed / 60. / (6_378_137. * lat.cos());
            self.view.eye = ecef(lat, lon + step, h);
            self.view.forward = axes(lat, lon)[0];
            self.frame();
            assert_eq!(self.share(TileId::containing(lat, lon, 12)), 1., "a hole at the car");
            lowest = lowest.min(self.draw.len());
        }
        assert!(lowest > 0);
    }

    fn finest(&self) -> u8 {
        self.draw.iter().map(|id| id.z).max().unwrap_or(0)
    }
}

#[test]
fn what_is_wanted_first_comes_first() {
    let files = world(&[ZURICH], 1);
    let mut d = Drive::new(&files, budget(), ZURICH);
    let (lat, lon) = at(ZURICH);
    // Two z16 tiles to the side, where others are nearer.
    let there = TileId::containing(lat, lon, 16);
    let there = TileId { x: there.x + 2, ..there };
    let place = there.at(0.5, 0.5);
    d.view.first = vec![place];
    d.script.borrow_mut().latency = 200.;
    let mut order = vec![];
    for _ in 0..4000 {
        d.frame();
        // Alone on the line.
        if d.map.stats().indexing == 0 && d.map.awaits(place.0, place.1, 14) { assert!(d.map.stats().requests <= 1, "{:?}", d.map.stats()); }
        for z in LEVELS { if !d.map.awaits(place.0, place.1, z) && !order.contains(&z) { order.push(z); } }
        if d.map.awaits(place.0, place.1, 16) { assert_ne!(d.finest(), 16, "another came first"); } else { break; }
    }
    assert_eq!(order, LEVELS);
    d.settle();
    let s = d.map.stats();
    assert!(s.needed > 20 && s.waiting == 0);
}

#[test]
fn a_parked_car_loads_once_and_rests() {
    let files = world(&[ZURICH], 1);
    let mut d = Drive::new(&files, budget(), ZURICH);
    d.settle();
    d.frame();
    let (lat, lon) = at(ZURICH);
    assert!(d.draw.contains(&TileId::containing(lat, lon, 16)));
    assert_eq!(d.cover(), 1.);
    let started = d.map.stats().started;
    for _ in 0..300 {
        d.frame();
    }
    assert_eq!(d.map.stats().started, started);
    let s = d.script.borrow();
    assert!(s.asked.values().all(|n| *n == 1) && s.most <= d.budget.requests);
    assert_eq!(d.map.stats().cpu_bytes, 0);
    let unit = TileId::containing(lat, lon, 14);
    drop(s);
    assert!(d.map.semantic(unit).is_none() && d.map.debug(unit).is_none());
    d.frame();
    let tile = (0..20).find_map(|_| { d.frame(); d.map.semantic(unit) }).expect("a semantic tile");
    assert_eq!((tile.x, tile.y), (unit.x, unit.y));
}

#[test]
fn town_and_motorway_have_no_holes() {
    let files = world(&[ZURICH], 2);
    for (speed, seconds) in [(14., 60.), (36., 120.)] {
        let mut d = Drive::new(&files, budget(), ZURICH);
        d.settle();
        d.go(speed, seconds);
        assert_eq!(d.finest(), 16);
        assert_eq!(d.map.stats().corrupt + d.map.stats().failed, 0);
    }
}

#[test]
fn full_detail_comes_first_and_without_its_neighbours() {
    let files = world(&[ZURICH], 1);
    let mut d = Drive::new(&files, budget(), ZURICH);
    let here = TileId::containing(at(ZURICH).0, at(ZURICH).1, 16);
    let path = &paths(&files)[&here];
    (0..200).find(|_| { d.frame(); d.script.borrow().asked.contains_key(path) }).expect("full detail");
    // Alone but for channel, snapshot, index and the two above it.
    d.frame();
    assert_eq!(d.map.stats().started, 6);
    (0..200).find(|_| { d.frame(); d.draw.contains(&here) }).expect("full detail");
    assert_eq!(d.draw, [here, here.ancestor(14), here.ancestor(12)]);
    d.settle();
    d.unculled();
    d.frame();
    // Around the camera and not by families.
    let fine: Vec<_> = d.draw.iter().filter(|id| id.z == 16).collect();
    assert!((4..=9).contains(&fine.len()) && fine.iter().all(|id| d.view.eye.distance(id.place(0.5, 0.5, 400.)) < 650.), "{fine:?}");
    // From high above no street is worth it, but houses are.
    d.view.eye = ecef(at(ZURICH).0, at(ZURICH).1, 1450.);
    d.settle();
    d.frame();
    assert_eq!(d.finest(), 14);
}

#[test]
fn a_budget_that_is_full_does_not_churn() {
    let files = world(&[ZURICH], 2);
    let one = Tile::new(TileId { z: 12, x: 0, y: 0 }, tile(TileId { z: 12, x: 0, y: 0 }, 60)).unwrap().bytes();
    let count = |gpu| {
        let mut d = Drive::new(&files, Budget { gpu, ..budget() }, ZURICH);
        d.settle();
        d.go(14., 60.);
        let most = d.script.borrow().asked.values().copied().max().unwrap();
        (d.map.stats().decoded, most)
    };
    let (tight, roomy) = (count(34 * one), count(1 << 28));
    assert!(tight.0 <= roomy.0 + 8 && tight.1 <= 2, "{tight:?} {roomy:?}");
}

#[test]
fn turning_around_needs_nothing_new() {
    let files = world(&[ZURICH], 1);
    let mut d = Drive::new(&files, budget(), ZURICH);
    d.settle();
    let started = d.map.stats().started;
    let (mut seen, all) = (HashSet::new(), d.held.len());
    for i in 0..240 {
        d.view = looking(at(ZURICH), 450., f64::from(i % 4) * 1.57);
        d.frame();
        assert!(!d.draw.is_empty() && d.draw.len() < all);
        seen.extend(d.draw.iter().copied());
    }
    assert_eq!(d.map.stats().started, started);
    d.unculled();
    d.frame();
    assert_eq!(seen, d.draw.iter().copied().collect(), "the views together show all");
}

#[test]
fn a_teleport_drops_the_old_country_first() {
    let files = world(&[ZURICH, OSLO], 1);
    let mut d = Drive::new(&files, budget(), ZURICH);
    d.settle();
    // Again half way through loading.
    for place in [OSLO, ZURICH, OSLO] {
        d.view = looking(at(place), 450., 0.);
        for _ in 0..12 {
            d.frame();
        }
        assert!(d.held.keys().all(|id| d.view.eye.distance(id.place(0.5, 0.5, 0.)) < 60_000.));
    }
    assert!(d.map.stats().cancelled > 0);
    d.settle();
    assert_eq!(d.cover(), 1.);
}

#[test]
fn an_interruption_is_survived_and_ends_at_once() {
    let files = world(&[ZURICH], 2);
    let mut d = Drive::new(&files, budget(), ZURICH);
    d.settle();
    d.script.borrow_mut().offline = true;
    d.go(36., 60.);
    let asked = d.map.stats().failed;
    assert!((3..400).contains(&asked), "{asked}");
    d.script.borrow_mut().offline = false;
    d.settle();
    assert_eq!(d.cover(), 1.);
    // A connection that swallows everything.
    d.script.borrow_mut().hung = true;
    d.go(36., 90.);
    d.script.borrow_mut().hung = false;
    d.settle();
    // Offline from the start.
    let mut d = Drive::new(&files, budget(), ZURICH);
    d.script.borrow_mut().offline = true;
    for _ in 0..600 {
        d.frame();
    }
    assert_eq!(d.map.state(), State::Unavailable);
    d.script.borrow_mut().offline = false;
    d.settle();
}

fn paths(files: &Memory) -> HashMap<TileId, String> {
    let mut out = HashMap::new();
    let snapshot = files.files.iter().find(|(p, _)| p.starts_with("snapshots/")).unwrap().1;
    for shard in Snapshot::decode(&snapshot[..]).unwrap().shards {
        let o = shard.index.unwrap();
        let index: TileIndex = o.open(&files.files[&o.path()]).unwrap();
        out.insert(TileId { z: 10, x: shard.x, y: shard.y }, o.path());
        out.extend(index.tiles.iter().map(|t| (TileId { z: t.z as u8, x: t.x, y: t.y }, t.render.as_ref().unwrap().path())));
    }
    out
}

#[test]
fn lost_and_damaged_files_leave_the_next_best() {
    let files = world(&[ZURICH], 1);
    let paths = paths(&files);
    let (lat, lon) = at(ZURICH);
    let tile = |z| TileId::containing(lat, lon, z);
    let drive = |edit: &dyn Fn(&mut Script)| {
        let mut d = Drive::new(&files, budget(), ZURICH);
        edit(&mut d.script.borrow_mut());
        for _ in 0..60 * 40 {
            d.frame();
        }
        assert_eq!(d.cover(), 1.);
        assert!(d.script.borrow().asked.values().all(|n| *n <= 6));
        d
    };
    // Its parent stands in for a broken fine tile.
    for broken in [Script::damage as fn(&mut Script, &str), Script::lose] {
        let d = drive(&|s| broken(s, &paths[&tile(16)]));
        assert!(d.draw.contains(&tile(14)));
        assert_eq!(d.map.stats().waiting, 0);
        // Finer ones do for a broken coarse one, also at the top.
        let d = drive(&|s| [14, 12].iter().for_each(|z| broken(s, &paths[&tile(*z)])));
        assert!(d.draw.contains(&tile(16)));
    }
    // All sixteen have to be there for it, so only close by.
    let away = TileId { y: tile(14).y - 1, ..tile(14) };
    let d = drive(&|s| s.damage(&paths[&away]));
    assert!(d.view.eye.distance(away.place(0.5, 1., 400.)) > 500. && d.held.keys().all(|id| id.z < 16 || id.ancestor(14) != away));
    // A stale cache costs one more request.
    let d = drive(&|s| { s.cached.insert(paths[&tile(14)].clone()); });
    assert_eq!((d.map.stats().corrupt, d.script.borrow().asked[&paths[&tile(14)]]), (1, 2));
    assert!(d.draw.contains(&tile(16)));
    // Without its index there is no map, and no end of the world.
    let mut d = Drive::new(&files, budget(), ZURICH);
    d.script.borrow_mut().damage(&paths[&tile(10)]);
    d.settle();
    assert_eq!(d.script.borrow().asked[&paths[&tile(10)]], 2);
}

impl Script {
    fn damage(&mut self, path: &str) {
        self.corrupt.insert(path.to_owned());
    }

    fn lose(&mut self, path: &str) {
        self.missing.insert(path.to_owned());
    }
}

#[test]
fn only_a_readable_snapshot_is_pinned() {
    let mut files = world(&[ZURICH], 0);
    let good = Channel::decode(&files.files["channels/stable.pb"][..]).unwrap().snapshot;
    let state = |files: &Memory| {
        let mut d = Drive::new(files, budget(), ZURICH);
        for _ in 0..600 {
            d.frame();
        }
        d.map.state()
    };
    let channel = |snapshot: &str, previous: &str| Channel { snapshot: snapshot.into(), previous: vec![previous.into()] }.encode_to_vec();
    assert_eq!(state(&files), State::Ready);
    // Falls back to the one before.
    files.files.insert("channels/stable.pb".into(), channel("00000000000000000000", &good));
    assert_eq!(state(&files), State::Ready);
    files.files.insert("channels/stable.pb".into(), channel("00000000000000000000", ""));
    assert_eq!(state(&files), State::Unavailable);
    // As from a server that sends its front page for what it doesn't have.
    for other in [channel("../../../../etc/pwd1", "x"), vec![], vec![255; 40], b"<!doctype html>".to_vec()] {
        files.files.insert("channels/stable.pb".into(), other);
        assert_eq!(state(&files), State::Absent);
    }
    files.files.remove("channels/stable.pb");
    assert_eq!(state(&files), State::Absent);
    publish(&mut files, &Snapshot { format: FORMAT + 1, ..Default::default() });
    assert_eq!(state(&files), State::Incompatible);
    // Later releases don't change a running session.
    let mut d = Drive::new(&world(&[ZURICH], 0), budget(), ZURICH);
    d.settle();
    let first = d.map.snapshot().cloned();
    d.go(5., 2.);
    assert_eq!(d.map.snapshot().cloned(), first);
}

#[test]
fn a_tiny_budget_still_draws_and_is_kept() {
    let files = world(&[ZURICH], 2);
    let one = Tile::new(TileId { z: 12, x: 0, y: 0 }, tile(TileId { z: 12, x: 0, y: 0 }, 60)).unwrap().bytes();
    // `frame` checks the limits.
    for (gpu, cpu) in [(one, 40_000), (3 * one, 20_000), (20 * one, 12_000), (45 * one, 1 << 20)] {
        let mut d = Drive::new(&files, Budget { gpu, cpu, ..budget() }, ZURICH);
        d.settle();
        assert_eq!(d.cover(), 1., "{gpu} {cpu}");
        d.unculled();
        let mut blank = 0;
        for i in 0..1200 {
            let (lat, lon) = at((ZURICH.0, ZURICH.1 + f64::from(i) * 5e-5));
            d.view.eye = ecef(lat, lon, 450.);
            d.frame();
            blank += usize::from(d.draw.is_empty());
        }
        // Swapping the only tile that fits takes its upload.
        assert!(blank <= 4, "{gpu} {cpu}: {blank}");
        d.settle();
        assert_eq!(d.cover(), 1.);
    }
    // Nothing fits at all: no map, no loop.
    let mut d = Drive::new(&files, Budget { gpu: one / 2, cpu: 1000, ..budget() }, ZURICH);
    for _ in 0..600 {
        d.frame();
    }
    assert!(d.draw.is_empty() && d.map.stats().started < 100, "{:?}", d.map.stats());
}

#[test]
fn hostile_indices_and_views_do_no_harm() {
    use map_format::object::seal;
    use map_format::proto::{Shard, TileEntry};
    let id = TileId::containing(at(ZURICH).0, at(ZURICH).1, 14);
    let shard = id.ancestor(10);
    let (object, bytes) = seal(&tile(id, 60));
    let entry = |z, x, y| TileEntry { z, x, y, render: Some(object.clone()), min_cm: i32::MAX, max_cm: i32::MIN, ..Default::default() };
    let mut broken = entry(16, id.x << 2, id.y << 2);
    broken.render.as_mut().unwrap().sha256.pop();
    // Real, elsewhere, off the map, at a level there is none of, not what it says.
    let tiles = vec![entry(14, id.x, id.y), entry(14, id.x, id.y), entry(14, 1, 1), entry(14, u32::MAX, 0), entry(200, 0, 0), entry(13, id.x / 2, id.y / 2), entry(12, id.x / 4, id.y / 4), broken];
    let mut files = Memory::default();
    files.files.insert(object.path(), bytes);
    let (index, bytes) = seal(&TileIndex { tiles });
    files.files.insert(index.path(), bytes);
    let shards = vec![Shard { x: shard.x, y: shard.y, index: Some(index) }, Shard { x: u32::MAX, y: 9, index: None }];
    publish(&mut files, &Snapshot { format: FORMAT, shards, ..Default::default() });
    let mut d = Drive::new(&files, budget(), ZURICH);
    d.settle();
    d.frame();
    assert_eq!(d.draw, [id]);
    let good = d.view.clone();
    for eye in [DVec3::NAN, DVec3::ZERO, DVec3::splat(f64::INFINITY), DVec3::new(0., 0., 6.4e6), DVec3::splat(1e200)] {
        d.view = View { eye, far: 1e12, detail: 1e9, planes: vec![DVec4::NAN], ..good.clone() };
        d.frame();
    }
    d.view = good;
    d.settle();
    d.frame();
    assert_eq!(d.draw, [id]);
    d.map.device_lost();
    d.held.clear();
    d.settle();
    d.frame();
    assert_eq!(d.draw, [id]);
}

#[test]
fn a_worker_answers_like_this_thread() {
    let id = TileId::containing(at(ZURICH).0, at(ZURICH).1, 16);
    let (object, bytes) = map_format::object::seal(&tile(id, 300));
    let ask = |what, object: &Object, bytes: &[u8]| read::<Tile>(what, answer::<Tile>(&request(&Job { what, object: object.clone(), bytes: bytes.to_vec() }, true)));
    let expected = Tile::new(id, tile(id, 300)).unwrap();
    assert!(matches!(ask(What::Render(id), &object, &bytes), Ok(Done::Render(t)) if t == expected));
    let unit = TileId { z: 14, x: 5, y: 6 };
    let full = SemanticTile { x: 5, y: 6, roads: vec![Default::default()], props: vec![Default::default()], ..Default::default() };
    let (whole, packed) = map_format::object::seal(&full);
    assert!(matches!(ask(What::Semantic(unit), &whole, &packed), Ok(Done::Semantic(t)) if t.roads.len() == 1 && t.props.is_empty()));
    let mut bad = bytes.clone();
    bad[9] ^= 1;
    assert!(ask(What::Render(id), &object, &bad).is_err());
    let index = TileIndex { tiles: vec![TileEntry { z: 16, x: id.x, y: id.y, ..Default::default() }] };
    let (object, bytes) = map_format::object::seal(&index);
    assert!(matches!(ask(What::Index(id), &object, &bytes), Ok(Done::Index(tiles)) if tiles == index.tiles));
    assert!(read::<Tile>(What::Render(id), vec![]).is_err() && answer::<Tile>(&[1, 2]).is_empty());
}

#[test]
fn threads_and_folders_work_together() {
    let root = std::env::temp_dir().join(format!("map-store-{}", std::process::id()));
    for (path, bytes) in world(&[ZURICH], 0).files {
        let file = root.join(path);
        std::fs::create_dir_all(file.parent().unwrap()).unwrap();
        std::fs::write(file, bytes).unwrap();
    }
    let mut map = Map::<Tile>::new(Box::new(Folder::new(&root)), Select::Channel("rolling".into()), Budget::default(), Decoder::threads(2));
    let view = looking(at(ZURICH), 450., 0.);
    let start = std::time::Instant::now();
    loop {
        let ready = map.update(&view, start.elapsed().as_secs_f64() * 1000.).ready.clone();
        ready.iter().for_each(|t| map.uploaded(t.id, t.bytes()));
        if map.state() == State::Ready && map.stats().waiting + map.stats().indexing == 0 {
            break;
        }
        assert!(start.elapsed().as_secs() < 30, "{:?}", map.stats());
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert!(map.update(&view, 1e6).draw.iter().any(|id| id.z == 16));
    assert!(map.debug(TileId { z: 14, x: 0, y: 0 }).is_none());
    std::fs::remove_dir_all(root).unwrap();
}

/// `cargo test --release -p map-runtime -- --ignored --nocapture`, with
/// FSDVIZ_MAPS for a real store at MAP_AT=lat,lon.
#[test]
#[ignore = "a benchmark"]
fn benchmark() {
    use std::time::Instant;
    let id = TileId::containing(at(ZURICH).0, at(ZURICH).1, 16);
    let raw = tile(id, 200_000);
    let (object, bytes) = map_format::object::seal(&raw);
    let start = Instant::now();
    for _ in 0..10 {
        Tile::new(id, object.open::<RenderTile>(&bytes).unwrap()).unwrap();
    }
    let seconds = start.elapsed().as_secs_f64() / 10.;
    let decoded = Tile::new(id, raw).unwrap().bytes();
    println!("decode: {} KB stored, {} KB raw, {} KB decoded in {:.1} ms, {:.0} MB/s raw", object.size / 1024, object.raw / 1024, decoded / 1024, seconds * 1e3, f64::from(object.raw) / 1e6 / seconds);

    let mut d = Drive::new(&world(&[ZURICH], 2), budget(), ZURICH);
    d.settle();
    d.unculled();
    let mut frames: Vec<f64> = (0..2000).map(|i| {
        d.view.eye += axes(at(ZURICH).0, at(ZURICH).1)[0] * 0.6;
        let start = Instant::now();
        d.map.update(&d.view, 1e6 + f64::from(i) * FRAME);
        start.elapsed().as_secs_f64() * 1e3
    }).collect();
    frames.sort_by(f64::total_cmp);
    println!("update: {} tiles drawn, median {:.3} ms, p99 {:.3} ms", d.map.stats().drawn, frames[1000], frames[1980]);

    let Ok(root) = std::env::var("FSDVIZ_MAPS") else { return };
    let place = std::env::var("MAP_AT").ok().and_then(|p| { let (a, b) = p.split_once(',')?; Some((a.parse().ok()?, b.parse().ok()?)) }).unwrap_or(ZURICH);
    let mut map = Map::<Tile>::new(Box::new(Folder::new(root)), Select::Channel("rolling".into()), Budget::default(), Decoder::threads(2));
    let view = looking(at(place), 450., 0.);
    let (start, mut first, mut slowest) = (Instant::now(), None, 0f64);
    let mut bytes = 0;
    loop {
        let before = Instant::now();
        let selection = map.update(&view, start.elapsed().as_secs_f64() * 1e3);
        slowest = slowest.max(before.elapsed().as_secs_f64() * 1e3);
        if !selection.draw.is_empty() {
            first.get_or_insert(start.elapsed());
        }
        for tile in selection.ready.clone() {
            bytes += tile.bytes();
            map.uploaded(tile.id, tile.bytes());
        }
        let s = map.stats();
        if map.state() == State::Ready && s.waiting + s.indexing == 0 || start.elapsed().as_secs() > 60 {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    println!("store: {:?}, first tile after {first:?}, all after {:?}, {} MB decoded, slowest update {slowest:.1} ms\n{:?}", map.state(), start.elapsed(), bytes >> 20, map.stats());
}
