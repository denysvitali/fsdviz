use super::*;
use crate::fixture::server::Server;
use crate::fixture::{publish, store, Temp};
use crate::Memory;
use map_format::proto::{RenderTile, SemanticTile, TileIndex};

const PLACE: (f64, f64) = (0.8267, 0.149);
const LONG: Duration = Duration::from_secs(20);

fn town(base_cm: i32) -> Memory {
    let unit = TileId::containing(PLACE.0, PLACE.1, 14);
    // One tile differs between two versions, the others are shared.
    let tiles = unit.descendants(16).enumerate().map(|(i, id)| RenderTile { z: 16, x: id.x, y: id.y, base_cm: if i == 0 { base_cm } else { 7 }, ..Default::default() });
    store(tiles, [SemanticTile { x: unit.x, y: unit.y, ..Default::default() }])
}

fn serve(files: &Arc<Mutex<Memory>>) -> Server {
    let files = files.clone();
    Server::new(move |path| files.lock().unwrap().files.get(path).cloned())
}

struct Place {
    dir: Temp,
    files: Arc<Mutex<Memory>>,
    server: Server,
}

impl Place {
    fn new(name: &str) -> Self {
        let files = Arc::new(Mutex::new(town(1)));
        Self { dir: Temp::new(name), server: serve(&files), files }
    }

    fn config(&self) -> Config {
        Config { cache: Some(self.dir.0.join("cache")), url: Some(self.server.url.clone()), ..Default::default() }
    }

    fn objects(&self) -> Vec<String> {
        let mut all: Vec<_> = self.files.lock().unwrap().files.keys().filter(|p| p.starts_with("objects/")).cloned().collect();
        all.sort();
        all
    }

    fn asked(&self) -> u32 {
        self.server.script().asked.values().sum()
    }
}

fn is(fetched: &Fetched) -> bool {
    matches!(fetched, Fetched::Bytes(_))
}

fn eventually(what: &str, mut done: impl FnMut() -> bool) {
    let start = Instant::now();
    while !done() {
        assert!(start.elapsed() < LONG, "{what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

#[test]
fn folder_then_cache_then_network() {
    let p = Place::new("layers");
    let objects = p.objects();
    let installed = p.dir.0.join("installed");
    std::fs::create_dir_all(installed.join(&objects[0][..10])).unwrap();
    std::fs::write(installed.join(&objects[0]), &p.files.lock().unwrap().files[&objects[0]]).unwrap();
    let config = Config { folder: Some(installed), ..p.config() };
    let depot = Depot::open(config.clone()).unwrap();
    for path in objects.iter().chain(&["channels/stable.pb".to_owned()]) {
        assert!(is(&depot.get(path, MAX_SIZE)), "{path}");
    }
    assert_eq!(p.asked() as usize, objects.len());
    assert!(!p.server.script().asked.contains_key(&objects[0]));
    {
        // Nothing about the car.
        let s = p.server.script();
        let names: Vec<_> = s.request.lines().skip(1).filter_map(|l| l.split_once(':')).map(|l| l.0.to_ascii_lowercase()).collect();
        assert!(names.iter().all(|n| ["host", "user-agent", "accept", "accept-encoding"].contains(&n.as_str())), "{names:?}");
        assert!(s.connections <= CONNECTIONS as u32);
    }
    // Another start, without any network.
    p.server.script().offline = true;
    let before = p.asked();
    let depot = Depot::open(config).unwrap();
    assert!(objects.iter().all(|path| is(&depot.get(path, MAX_SIZE))) && is(&depot.get("channels/stable.pb", MAX_CHANNEL)));
    assert_eq!(p.asked(), before);
    depot.clear().unwrap();
    assert_eq!(depot.get(&objects[1], MAX_SIZE), Fetched::Failed);
}

#[test]
fn bad_answers_are_never_kept() {
    let p = Place::new("bad");
    let objects = p.objects();
    let depot = Depot::open(p.config()).unwrap();
    p.server.script().tampered.insert(objects[0].clone());
    p.server.script().truncated.insert(objects[1].clone());
    p.server.script().missing.insert(objects[2].clone());
    for _ in 0..6 {
        assert_eq!(depot.get(&objects[0], MAX_SIZE), Fetched::Failed);
    }
    assert_eq!(p.server.script().asked[&objects[0]], WRONG, "left alone");
    assert_eq!(depot.get(&objects[1], MAX_SIZE), Fetched::Failed);
    assert_eq!(depot.get(&objects[2], MAX_SIZE), Fetched::Missing);
    // Too large for whoever asked.
    assert_eq!(depot.get(&objects[3], 3), Fetched::Failed);
    p.server.script().truncated.clear();
    assert!(is(&depot.get(&objects[1], MAX_SIZE)));
    // Damaged on the disk afterwards.
    std::fs::write(p.dir.0.join("cache").join(&objects[1]), b"").unwrap();
    assert!(is(&depot.get(&objects[1], MAX_SIZE)));
    assert!(["http://example.com/maps", "ftp://x", ""].iter().all(|url| Depot::open(Config { url: Some(url.to_string()), ..Default::default() }).is_err()));
}

#[test]
fn offline_it_rests_and_comes_back() {
    let p = Place::new("offline");
    let objects = p.objects();
    let depot = Depot::open(p.config()).unwrap();
    assert!(is(&depot.get(&objects[0], MAX_SIZE)));
    let mut source = depot.source();
    p.server.script().offline = true;
    let (before, start) = (p.asked(), Instant::now());
    while start.elapsed() < Duration::from_secs(3) {
        assert_eq!(depot.get(&objects[1], MAX_SIZE), Fetched::Failed);
        // What is cached doesn't suffer.
        assert!(is(&depot.get(&objects[0], MAX_SIZE)));
        std::thread::sleep(Duration::from_millis(1));
    }
    assert!(!depot.online() && (2..12).contains(&(p.asked() - before)), "{}", p.asked() - before);
    p.server.script().offline = false;
    eventually("back online", || is(&depot.get(&objects[1], MAX_SIZE)));
    assert!(depot.online() && source.returned() && !source.returned());
    // Roaming.
    depot.cached_only(true);
    let before = p.asked();
    assert!(is(&depot.get(&objects[1], MAX_SIZE)) && depot.get(&objects[2], MAX_SIZE) == Fetched::Failed);
    assert_eq!(p.asked(), before);
    depot.cached_only(false);
    assert!(is(&depot.get(&objects[2], MAX_SIZE)));
}

#[test]
fn what_is_needed_now_goes_first_and_nothing_comes_twice() {
    let p = Place::new("order");
    let objects = p.objects();
    p.server.script().latency = Duration::from_millis(300);
    let depot = Depot::open(p.config()).unwrap();
    let (mut now, mut later) = (depot.source(), depot.source());
    for (i, path) in objects[..8].iter().enumerate() {
        later.warm(i as u64, path, MAX_SIZE);
    }
    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(p.asked() as usize, AHEAD);
    // One that is on its way, one that waits, and a new one.
    let started: Vec<_> = objects.iter().filter(|o| p.server.script().asked.contains_key(*o)).cloned().collect();
    let waiting = objects[..8].iter().find(|o| !started.contains(o)).unwrap().clone();
    for (i, path) in [&started[0], &waiting, &objects[9]].into_iter().enumerate() {
        now.start(i as u64, path, MAX_SIZE);
    }
    let (start, mut done) = (Instant::now(), vec![]);
    eventually("three", || {
        now.poll(&mut done);
        done.len() == 3
    });
    assert!(start.elapsed() < Duration::from_millis(550) && done.iter().all(|d| matches!(&d.1, Fetched::Bytes(b) if !b.is_empty())));
    // Given up while they wait: never asked for.
    (0..8).for_each(|i| later.cancel(i));
    std::thread::sleep(Duration::from_millis(700));
    assert!((3..8).contains(&p.asked()) && p.server.script().asked.values().all(|n| *n == 1));
    // At hand already.
    later.warm(9, &objects[9], p.files.lock().unwrap().files[&objects[9]].len() as u32);
    let mut done = vec![];
    eventually("at hand", || {
        later.poll(&mut done);
        done.iter().any(|d| *d == (9, Fetched::Bytes(vec![])))
    });
}

#[test]
fn a_new_map_waits_until_it_can_replace_the_old() {
    let p = Place::new("update");
    let depot = Depot::open(p.config()).unwrap();
    let channel = |depot: &Depot| match depot.get("channels/stable.pb", MAX_CHANNEL) {
        Fetched::Bytes(b) => Channel::decode(&b[..]).unwrap().snapshot,
        other => panic!("{other:?}"),
    };
    let old = channel(&depot);
    let objects = p.objects();
    assert!(is(&depot.get(&format!("snapshots/{old}.pb"), MAX_SIZE)));
    assert!(objects.iter().all(|o| is(&depot.get(o, MAX_SIZE))));
    // Checked just now.
    depot.refresh("stable", PLACE, false);

    let newer = town(2);
    let index = |files: &Memory| {
        let id = Channel::decode(&files.files["channels/stable.pb"][..]).unwrap().snapshot;
        let snapshot = Snapshot::decode(&files.files[&format!("snapshots/{id}.pb")][..]).unwrap();
        (id, snapshot.shards[0].index.clone().unwrap())
    };
    let (new, shard) = index(&newer);
    assert!(new != old && TileIndex::decode(&shard.unpack(&newer.files[&shard.path()]).unwrap()[..]).unwrap().tiles.len() == 17);
    // The old snapshot is gone from the host, its objects aren't.
    let mut all = p.files.lock().unwrap().clone();
    all.files.remove(&format!("snapshots/{old}.pb"));
    all.files.extend(newer.files);
    *p.files.lock().unwrap() = all;
    std::thread::sleep(Duration::from_millis(200));
    assert_eq!((channel(&depot), p.server.script().asked["channels/stable.pb"]), (old.clone(), 1));

    p.server.script().missing.insert(shard.path());
    depot.refresh("stable", PLACE, true);
    eventually("asks for the index", || p.server.script().asked.contains_key(&shard.path()));
    std::thread::sleep(Duration::from_millis(200));
    assert_eq!(channel(&depot), old);
    p.server.script().missing.clear();
    depot.refresh("stable", PLACE, true);
    eventually("the new map", || channel(&depot) == new);
    // Only what changed: the snapshot, its index and one tile.
    let before = p.asked();
    assert!(p.objects().iter().all(|o| is(&depot.get(o, MAX_SIZE))));
    assert_eq!(p.asked(), before + 1);
    // A channel that names a map the host lost: the one before is cached.
    let mut files = p.files.lock().unwrap();
    let lost = publish(&mut files, &Snapshot { format: FORMAT, ..Default::default() });
    files.files.remove(&format!("snapshots/{lost}.pb"));
    drop(files);
    depot.refresh("stable", PLACE, true);
    eventually("asks for the lost one", || p.server.script().asked.contains_key(&format!("snapshots/{lost}.pb")));
    std::thread::sleep(Duration::from_millis(200));
    assert_eq!(channel(&depot), new);
}

#[test]
fn closing_never_waits() {
    let p = Place::new("close");
    p.server.script().hung = true;
    let depot = Depot::open(p.config()).unwrap();
    let mut source = depot.source();
    source.start(1, &p.objects()[0], MAX_SIZE);
    std::thread::sleep(Duration::from_millis(50));
    let start = Instant::now();
    drop((source, depot));
    assert!(start.elapsed() < Duration::from_millis(100));
    p.server.script().hung = false;
}

#[test]
fn release_ranges_survive_redirects_interruptions_and_a_warm_restart() {
    use map_format::pack::{layout, Position};
    let dir = Temp::new("ranges");
    let files = town(1);
    let packed = crate::fixture::packed(&files, "stable");
    let server = Server::new(move |path| packed.files.get(path.strip_prefix("cdn/")?).cloned());
    let config = Config { cache: Some(dir.0.join("cache")), url: Some(format!("{}/stable.fsdmap", server.url)), ..Default::default() };
    let id = Channel::decode(&files.files["channels/stable.pb"][..]).unwrap().snapshot;
    let snapshot = format!("snapshots/{id}.pb");
    let index = Snapshot::decode(&files.files[&snapshot][..]).unwrap().shards[0].index.clone().unwrap();
    let tiles = index.open::<TileIndex>(&files.files[&index.path()]).unwrap();
    let frames = layout(&index, &tiles).unwrap();
    let asset = Position::default().file(&index);
    let cdn = format!("cdn/{asset}");
    for file in ["stable.fsdmap".to_owned(), format!("snapshot-{id}.pb"), asset] {
        server.script().redirect.insert(file.clone(), format!("{}/cdn/{file}", server.url));
    }
    let open = || {
        let depot = Depot::open(config.clone()).unwrap();
        for path in ["channels/stable.pb", &snapshot, &index.path()] {
            assert_eq!(depot.get(path, MAX_SIZE), Fetched::Bytes(files.files[path].clone()));
        }
        depot
    };
    let get = |depot: &Depot, i: usize| depot.get(&frames[i].1.path(), frames[i].1.size);
    let bytes = |i: usize| Fetched::Bytes(files.files[&frames[i].1.path()].clone());
    let expected = |i: usize| {
        let (at, o) = frames[i];
        at.offset as usize..(at.offset + o.size) as usize
    };
    let depot = open();
    server.script().cut_once.insert(cdn.clone());
    let before = server.script().sent;
    assert_eq!(get(&depot, 7), bytes(7));
    let mut rest = expected(7);
    rest.start += rest.len() / 2;
    assert_eq!(server.script().ranges, [(cdn.clone(), expected(0)), (cdn.clone(), expected(7)), (cdn.clone(), rest)]);
    assert_eq!(server.script().sent - before, frames[7].1.size as u64);
    drop(depot);
    // The snapshot and index are now local. A different tile still needs
    // exactly one range, even if the caller doesn't know its precise size.
    let depot = open();
    assert_eq!(get(&depot, 7), bytes(7));
    assert_eq!(server.script().sent - before, frames[7].1.size as u64);
    assert_eq!(depot.get(&frames[3].1.path(), MAX_SIZE), bytes(3));
    assert_eq!(server.script().ranges.last(), Some(&(cdn, expected(3))));
    server.script().offline = true;
    let before = server.script().asked.clone();
    let depot = open();
    assert_eq!(get(&depot, 3), bytes(3));
    assert_eq!(server.script().asked, before);
}

#[test]
fn never_keeps_an_ignored_shifted_or_corrupt_range() {
    let p = Place::new("lying-ranges");
    let files = p.files.lock().unwrap().clone();
    *p.files.lock().unwrap() = crate::fixture::packed(&files, "stable");
    let depot = Depot::open(Config { url: Some(format!("{}/stable.fsdmap", p.server.url)), ..p.config() }).unwrap();
    let snapshot = files.files.keys().find(|p| p.starts_with("snapshots/")).unwrap();
    let index = Snapshot::decode(&files.files[snapshot][..]).unwrap().shards[0].index.clone().unwrap();
    assert!(is(&depot.get(snapshot, MAX_SIZE)));
    let asset = map_format::pack::Position::default().file(&index);
    let fetch = || depot.get(&index.path(), index.size);
    p.server.script().ignore_range = true;
    assert_eq!(fetch(), Fetched::Failed);
    p.server.script().ignore_range = false;
    p.server.script().shift_range = true;
    assert_eq!(fetch(), Fetched::Failed);
    p.server.script().shift_range = false;
    p.server.script().tampered.insert(asset);
    assert_eq!(fetch(), Fetched::Failed);
    assert!(!p.dir.0.join("cache").join(index.path()).exists());
    assert_eq!(p.server.script().ranges.len(), 3);
}

#[test]
fn adjacent_misses_share_a_range_without_crossing_gaps_priorities_or_files() {
    let mut q = Queue::default();
    for (i, (asset, start, rank)) in [("a", 30, 0), ("a", 0, 0), ("a", 20, 0), ("a", 50, 0), ("b", 40, 0), ("a", 40, 1)].into_iter().enumerate() {
        let mut job = Job { stage: Stage::Net, max: 10, span: Some(Span { asset: asset.into(), bytes: start..start+10 }), ..Default::default() };
        let w = Waiter { ticket: 0, request: 0, max: 10, done: mpsc::channel().0 };
        if rank == 0 { job.waiters.push(w); } else { job.warming.push(w); }
        q.jobs.insert(i.to_string(), job);
        q.lanes[Stage::Net as usize][rank].push_back(i.to_string());
    }
    let mut range = Span { asset: "a".into(), bytes: 10..20 };
    assert!(q.neighbours(&mut range, true, 0).is_empty());
    assert_eq!(q.neighbours(&mut range, true, 30).len(), 2);
    assert_eq!(range.bytes, 0..30);
    assert_eq!(q.neighbours(&mut range, true, 100).len(), 1);
    assert_eq!(range.bytes, 0..40);
}

#[test]
fn a_batch_seeks_past_cached_frames_and_splits_the_response_by_hash() {
    let p = Place::new("batch");
    let files = p.files.lock().unwrap().clone();
    *p.files.lock().unwrap() = crate::fixture::packed(&files, "stable");
    let depot = Depot::open(Config { url: Some(format!("{}/stable.fsdmap", p.server.url)), ..p.config() }).unwrap();
    let snapshot = files.files.keys().find(|p| p.starts_with("snapshots/")).unwrap();
    let index = Snapshot::decode(&files.files[snapshot][..]).unwrap().shards[0].index.clone().unwrap();
    let tiles = index.open(&files.files[&index.path()]).unwrap();
    let frames = map_format::pack::layout(&index, &tiles).unwrap();
    assert!(is(&depot.get(snapshot, MAX_SIZE)));
    for i in [0, 10] {
        assert!(is(&depot.get(&frames[i].1.path(), MAX_SIZE)));
    }
    let mut source = depot.source();
    // Occupy all connections while two consecutive runs are queued.
    p.server.script().hung = true;
    for (i, (_, o)) in frames.iter().enumerate().skip(1).take(CONNECTIONS) {
        source.start(i as u64, &o.path(), o.size);
        eventually("occupied", || p.asked() as usize == 3 + i);
    }
    for (i, (_, o)) in frames.iter().enumerate().skip(1 + CONNECTIONS) {
        source.start(i as u64, &o.path(), o.size);
    }
    eventually("disk checked", || depot.0 .0.lock().jobs.values().all(|j| j.stage == Stage::Net));
    p.server.script().hung = false;
    let mut done = Vec::new();
    eventually("all frames", || {
        source.poll(&mut done);
        done.len() == frames.len() - 1
    });
    for (i, fetched) in done {
        assert_eq!(fetched, Fetched::Bytes(files.files[&frames[i as usize].1.path()].clone()));
    }
    let start = |i: usize| frames[i].0.offset as usize;
    let mut ranges: Vec<_> = p.server.script().ranges.iter().skip(2).map(|r| r.1.clone()).collect();
    ranges.sort_by_key(|r| r.start);
    let (last, o) = frames.last().unwrap();
    assert_eq!(ranges[CONNECTIONS..], [start(1 + CONNECTIONS)..start(10), start(11)..(last.offset + o.size) as usize]);
}

#[test]
fn without_storage_or_while_roaming_there_is_no_speculative_traffic() {
    let p = Place::new("no-prefetch");
    let depot = Depot::open(Config { cache: None, ..p.config() }).unwrap();
    assert_eq!(depot.source().rate(), Some(0));
    let cached = Depot::open(p.config()).unwrap();
    assert_eq!(cached.source().rate(), None);
    cached.cached_only(true);
    assert_eq!(cached.source().rate(), Some(0));
}
