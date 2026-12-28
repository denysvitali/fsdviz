use super::*;
use crate::fixture::store;
use crate::Memory;
use map_format::geo::unmercator;
use map_format::proto::{Channel, Line, RenderTile, Road, SemanticTile};
use map_format::Message;
use std::cell::RefCell;
use std::rc::Rc;

const TOWN: TileId = TileId { z: 14, x: 8580, y: 5736 };
const EDGE: i32 = 1 << 18;

/// Streets along the middle of each z14 tile, east to west and north to south.
fn grid(around: u32) -> Memory {
    let units: Vec<_> = (0..=2 * around).flat_map(|y| (0..=2 * around).map(move |x| TileId { z: 14, x: TOWN.x + x - around, y: TOWN.y + y - around })).collect();
    let road = |class: &str, a: [i32; 2], b: [i32; 2]| Road { class: class.into(), speed: 50, line: Some(Line::new([a, b])), ..Default::default() };
    let half = EDGE / 2;
    let semantic = units.iter().map(|u| SemanticTile {
        x: u.x, y: u.y,
        roads: vec![road("primary", [0, half], [half, half]), road("primary", [half, half], [EDGE, half]), road("service", [half, 0], [half, half]), road("service", [half, half], [half, EDGE])],
        ..Default::default()
    });
    let mut render: Vec<_> = units.iter().flat_map(|u| u.descendants(16).chain([*u])).chain(units.iter().map(|u| u.ancestor(12))).collect();
    render.sort();
    render.dedup();
    store(render.into_iter().map(|id| RenderTile { z: id.z.into(), x: id.x, y: id.y, ..Default::default() }), semantic)
}

#[derive(Default)]
struct Log {
    /// Paths in the order they were asked for.
    asked: Vec<String>,
    running: Vec<(RequestId, String)>,
    cancelled: usize,
    /// So many are answered per poll.
    pace: usize,
    rate: Option<u32>,
}

struct Fake(Memory, Rc<RefCell<Log>>);

impl MapSource for Fake {
    fn start(&mut self, request: RequestId, path: &str, _: u32) {
        let mut log = self.1.borrow_mut();
        log.asked.push(path.into());
        log.running.push((request, path.into()));
    }

    fn rate(&self) -> Option<u32> {
        self.1.borrow().rate
    }

    fn cancel(&mut self, request: RequestId) {
        let mut log = self.1.borrow_mut();
        log.running.retain(|r| r.0 != request);
        log.cancelled += 1;
    }

    fn poll(&mut self, done: &mut Vec<(RequestId, Fetched)>) {
        let mut log = self.1.borrow_mut();
        let n = log.pace.min(log.running.len());
        done.extend(log.running.drain(..n).map(|(id, path)| (id, Fetched::Bytes(self.0.files[&path].clone()))));
    }
}

struct Drive {
    files: Memory,
    ahead: Ahead,
    log: Rc<RefCell<Log>>,
    names: HashMap<String, (u8, TileId)>,
    now: f64,
}

impl Drive {
    fn new(limits: Limits) -> Self {
        let files = grid(5);
        let id = Channel::decode(&files.files["channels/stable.pb"][..]).unwrap().snapshot;
        let snapshot = Snapshot::decode(&files.files[&format!("snapshots/{id}.pb")][..]).unwrap();
        let mut names = HashMap::new();
        for index in snapshot.shards.iter().filter_map(|s| s.index.as_ref()) {
            let index: map_format::proto::TileIndex = index.open(&files.files[&index.path()]).unwrap();
            for t in index.tiles {
                let id = TileId::new(t.z as u8, t.x, t.y).unwrap();
                names.extend([t.render, t.semantic].into_iter().enumerate().filter_map(|(i, o)| Some((o?.path(), (i as u8, id)))));
            }
        }
        let log = Rc::new(RefCell::new(Log { pace: 9, ..Default::default() }));
        let ahead = Ahead::new(Box::new(Fake(files.clone(), log.clone())), Decoder::inline(1e9), &snapshot, limits);
        Self { files, ahead, log, names, now: 0. }
    }

    /// Until all is there.
    fn settle(&mut self, trip: &Trip) -> Vec<(u8, TileId)> {
        for i in 0.. {
            self.now += 100.;
            let p = self.ahead.update(trip, false, self.now);
            if i > 3 && p.waiting == 0 && self.log.borrow().running.is_empty() {
                break;
            }
            assert!(i < 5000, "{p:?}");
        }
        self.tiles()
    }

    fn tiles(&self) -> Vec<(u8, TileId)> {
        self.log.borrow().asked.iter().filter_map(|p| self.names.get(p).copied()).collect()
    }
}

fn fast() -> Limits {
    Limits { rate: 1e9, requests: 8, ..Default::default() }
}

fn at(x: f64, y: f64) -> (f64, f64) {
    unmercator([f64::from(TOWN.x) + x, f64::from(TOWN.y) + y], 14)
}

const EAST: f64 = std::f64::consts::FRAC_PI_2;

fn fine(tiles: &[(u8, TileId)]) -> HashSet<TileId> {
    tiles.iter().filter(|t| t.1.z == 16).map(|t| t.1.ancestor(14)).collect()
}

#[test]
fn follows_the_street_coarse_first() {
    let mut d = Drive::new(fast());
    let trip = Trip { place: at(0.2, 0.5), heading: EAST, speed: 14., route: None };
    let tiles = d.settle(&trip);
    let ahead = |n: u32| TileId { x: TOWN.x + n, ..TOWN };
    let row = fine(&tiles);
    assert!(row.contains(&TOWN) && row.contains(&ahead(1)) && !row.contains(&ahead(4)), "{row:?}");
    // Nobody turns into a service road, and nobody drives backwards.
    assert!(row.iter().all(|t| t.y == TOWN.y && t.x >= TOWN.x), "{row:?}");
    let first = |want: (u8, TileId)| tiles.iter().position(|t| *t == want).unwrap_or(usize::MAX);
    let last = tiles.iter().rposition(|t| t.1.z == 16).unwrap();
    assert!(first((0, ahead(1))) < last && first((0, ahead(3))) < usize::MAX, "coarse ones reach farther");
    let unique: HashSet<_> = d.log.borrow().asked.iter().cloned().collect();
    assert_eq!(unique.len(), d.log.borrow().asked.len(), "nothing twice");
    let started = d.ahead.progress.started;
    d.settle(&trip);
    assert_eq!(d.ahead.progress.started, started, "parked, it rests");
}

#[test]
fn a_route_overrules_the_roads_and_a_turn_cancels() {
    let north: Vec<_> = (0..40).map(|i| at(0.5, 0.5 - f64::from(i) * 0.1)).collect();
    let mut d = Drive::new(fast());
    let trip = Trip { place: at(0.5, 0.5), heading: EAST, speed: 14., route: Some(&north) };
    let row = fine(&d.settle(&trip));
    assert!(row.contains(&TileId { y: TOWN.y - 1, ..TOWN }) && row.iter().all(|t| t.x == TOWN.x && t.y <= TOWN.y), "{row:?}");
    // Elsewhere the route says nothing.
    let trip = Trip { place: at(-1.5, 2.5), heading: EAST, speed: 14., route: Some(&north) };
    assert!(fine(&d.settle(&trip)).contains(&TileId { z: 14, x: TOWN.x - 2, y: TOWN.y + 2 }));

    // A jump while much is on its way.
    let mut d = Drive::new(fast());
    let mut trip = Trip { place: at(-4., 0.5), heading: EAST, speed: 14., route: None };
    for _ in 0..3 {
        d.now += 100.;
        d.ahead.update(&trip, false, d.now);
    }
    d.log.borrow_mut().pace = 0;
    d.now += 100.;
    d.ahead.update(&trip, false, d.now);
    assert!(!d.log.borrow().running.is_empty());
    trip.place = at(4., 0.5);
    d.now += 100.;
    d.ahead.update(&trip, false, d.now);
    assert!(d.log.borrow().cancelled > 0);
    d.log.borrow_mut().pace = 9;
    assert!(fine(&d.settle(&trip)).contains(&TileId { x: TOWN.x + 4, ..TOWN }));
}

#[test]
fn a_motorway_needs_a_narrower_strip() {
    // Near the edge of a tile a wide strip takes the next one along.
    let south: Vec<_> = (0..60).map(|i| at(0.95, 0.5 + f64::from(i) * 0.1)).collect();
    let row = |speed| fine(&Drive::new(fast()).settle(&Trip { place: south[0], heading: 2. * EAST, speed, route: Some(&south) }));
    let (town, motorway) = (row(14.), row(33.));
    assert!(town.contains(&TileId { x: TOWN.x + 1, ..TOWN }) && motorway.iter().all(|t| t.x == TOWN.x), "{town:?} {motorway:?}");
    assert!(motorway.len() > 2);
}

#[test]
fn it_keeps_to_its_budget_and_yields() {
    let trip = Trip { place: at(0.1, 0.5), heading: EAST, speed: 14., route: None };
    let mut d = Drive::new(Limits { rate: 5_000., ..fast() });
    let mut bytes = 0;
    for i in 1..=300 {
        d.now += 100.;
        d.ahead.update(&trip, false, d.now);
        let sizes: Vec<_> = d.log.borrow().asked.iter().map(|p| d.files.files[p].len()).collect();
        bytes = sizes.iter().sum();
        // One object may go over it, then the others wait.
        assert!(bytes <= 500 * i + 5_000 + sizes.iter().max().unwrap(), "{bytes}");
    }
    assert!(d.log.borrow().asked.len() > 20, "{bytes}");
    let mut d = Drive::new(fast());
    d.log.borrow_mut().pace = 0;
    for _ in 0..50 {
        d.now += 100.;
        d.ahead.update(&trip, true, d.now);
        assert!(d.log.borrow().running.len() <= 1);
    }
    // Nonsense from a sensor.
    for bad in [f64::NAN, f64::INFINITY] {
        d.ahead.update(&Trip { place: (bad, 0.), heading: bad, speed: bad, route: Some(&[(bad, bad)]) }, false, d.now);
    }
}

#[test]
fn on_a_slow_link_the_map_goes_first_and_ahead_uses_only_spare_time() {
    let mut d = Drive::new(fast());
    let trip = Trip { place: at(0.1, 0.5), heading: EAST, speed: 14., route: None };
    d.log.borrow_mut().rate = Some(125_000);
    d.ahead.update(&trip, true, 0.);
    assert!(d.log.borrow().asked.is_empty());
    d.ahead.update(&trip, false, 100.);
    assert_eq!(d.log.borrow().asked.len(), 1);
    d.ahead.update(&trip, true, 200.);
    assert_eq!(d.log.borrow().asked.len(), 1);
    d.log.borrow_mut().rate = Some(4_000_000);
    d.ahead.update(&trip, false, 300.);
    assert!(d.log.borrow().running.len() > 1);
}
