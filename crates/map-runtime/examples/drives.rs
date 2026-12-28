//! Drives over a made-up map on a server of this machine, in real time, and
//! tells what the cache and the look-ahead are worth (docs/hosting.md).
//! Seconds per drive, and a part of the names of those to do:
//! `--example drives -- 240 motorway`. Add `--packed` to test release assets.
use map_format::geo::{axes, ecef, unmercator};
use map_format::mesh::{Triangles, Vertex};
use map_format::object::hash;
use map_format::proto::*;
use map_format::{Message, TileId, FORMAT, LEVELS, SHARD};
use map_runtime::fixture::server::Server;
use map_runtime::fixture::{publish, Temp};
use map_runtime::{clock, Ahead, Budget, Config, Decoder, Depot, Limits, Map, Memory, Select, Tile, Trip, View};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

const WEST: TileId = TileId { z: 12, x: 2144, y: 1434 };
/// Of z14 tiles, from the west: the drive goes along the middle of row 2.
const ROW: f64 = 2.5;

/// Numbers that hardly compress.
fn noise(seed: u32) -> impl FnMut(i32) -> i32 {
    let mut state = seed.wrapping_mul(2_654_435_769) | 1;
    move |n| {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        (state % n as u32) as i32
    }
}

/// About so large when stored.
fn mesh(seed: u32, bytes: usize) -> Mesh {
    let mut random = noise(seed);
    let count = bytes * 10 / 69 / 3 * 3;
    Triangles {
        vertices: (0..count).map(|_| Vertex { at: [random(65_536), random(65_536), random(9000)], uv: [0; 2] }).collect(),
        indices: (0..count as u32).collect(),
        runs: vec![Run { vertices: count as u32, ..Default::default() }],
    }.encode(Material::Asphalt)
}

fn put(files: &mut Memory, message: &impl Message) -> Object {
    let raw = message.encode_to_vec();
    let bytes = zstd::bulk::compress(&raw, 1).unwrap();
    let object = Object { sha256: hash(&bytes).to_vec(), size: bytes.len() as u32, raw: raw.len() as u32 };
    files.files.insert(object.path(), bytes);
    object
}

/// Bytes of a tile at z12, z14 and z16, and of a semantic one: a motorway in
/// the country, a town and central Zurich, as built in December 2026. The first
/// is from before z14 got lighter.
const MAPS: [(u32, [usize; 4]); 3] = [
    (4, [55_000, 400_000, 160_000, 300_000]),
    (4, [55_000, 750_000, 290_000, 500_000]),
    (2, [55_000, 1_000_000, 500_000, 900_000]),
];

/// So many tiles of z12 in a row.
fn world((count, sizes): (u32, [usize; 4])) -> Memory {
    let mut files = Memory::default();
    let mut shards: BTreeMap<TileId, TileIndex> = BTreeMap::new();
    let half = 1 << 17;
    let mut stored = [(0, 0); 4];
    for id in (0..count).flat_map(|i| LEVELS.iter().flat_map(move |z| TileId { x: WEST.x + i, ..WEST }.descendants(*z))) {
        let size = sizes[usize::from(id.z - 12) / 2];
        let render = RenderTile { z: id.z.into(), x: id.x, y: id.y, base_cm: 40_000, meshes: vec![mesh(id.x * 7919 + id.y, size)], instances: vec![] };
        let road = |class: &str, a, b| Road { class: class.into(), speed: 0, line: Some(Line::new([a, b])), ..Default::default() };
        let mut random = noise(id.x * 31 + id.y);
        let semantic = (id.z == 14).then(|| SemanticTile {
            x: id.x, y: id.y,
            roads: vec![
                road("primary", [0, half], [half, half]), road("primary", [half, half], [2 * half, half]),
                road("residential", [half, 0], [half, half]), road("residential", [half, half], [half, 2 * half]),
            ],
            // Stands for the paint, land and buildings of a real one.
            paint: vec![Paint { polygon: Some(Polygon { rings: vec![Line::new((0..sizes[3] / 5).map(|_| [random(1 << 18), random(1 << 18)]))] }), ..Default::default() }],
            ..Default::default()
        });
        let entry = TileEntry {
            z: id.z.into(), x: id.x, y: id.y, max_cm: 60_000,
            render: Some(put(&mut files, &render)), semantic: semantic.map(|s| put(&mut files, &s)), ..Default::default()
        };
        for (i, object) in [(usize::from(id.z - 12) / 2, &entry.render), (3, &entry.semantic)] {
            stored[i].0 += object.as_ref().map_or(0, |o| o.size);
            stored[i].1 += u32::from(object.is_some());
        }
        shards.entry(id.ancestor(SHARD)).or_default().tiles.push(entry);
    }
    println!("Mean KB at z12, z14, z16 and of semantic tiles: {:?}", stored.map(|(sum, n)| sum / n / 1000));
    let shards = shards.into_iter().map(|(id, index)| Shard { x: id.x, y: id.y, index: Some(put(&mut files, &index)) }).collect();
    publish(&mut files, &Snapshot { format: FORMAT, shards, ..Default::default() });
    files
}

#[derive(Clone, Copy)]
struct Plan {
    name: &'static str,
    /// Of [`MAPS`].
    map: usize,
    speed: f64,
    ahead: bool,
    /// The connection is gone between these shares of the drive.
    tunnel: [f64; 2],
    /// Jump this far at half time, z14 tiles.
    jump: f64,
    /// Of the connection, bytes per second.
    rate: f64,
}

const TOWN: Plan = Plan { name: "town, 14 m/s", map: 1, speed: 14., ahead: true, tunnel: [2., 2.], jump: 0., rate: 1_250_000. };
const ROAD: Plan = Plan { name: "motorway, 36 m/s", map: 0, speed: 36., ..TOWN };
const PLANS: [Plan; 15] = [
    TOWN,
    Plan { name: "town, no look-ahead", ahead: false, ..TOWN },
    Plan { name: "town, teleport of 13 km", jump: 8., ..TOWN },
    Plan { name: "city, 14 m/s", map: 2, ..TOWN },
    Plan { name: "city, no look-ahead", map: 2, ahead: false, ..TOWN },
    Plan { name: "city, 36 m/s", map: 2, speed: 36., ..TOWN },
    ROAD,
    Plan { name: "motorway, no look-ahead", ahead: false, ..ROAD },
    Plan { name: "motorway, tunnel", tunnel: [0.4, 0.73], ..ROAD },
    Plan { name: "motorway, tunnel, no look-ahead", ahead: false, tunnel: [0.4, 0.73], ..ROAD },
    Plan { name: "motorway, 1 Mbit/s", rate: 125_000., ..ROAD },
    Plan { name: "motorway, 1 Mbit/s, no look-ahead", rate: 125_000., ahead: false, ..ROAD },
    Plan { name: "town, second time", ..TOWN },
    Plan { name: "motorway, second time", ..ROAD },
    Plan { name: "motorway, second time, offline", tunnel: [-1., 2.], ..ROAD },
];
/// Which of the drives before left its cache.
const AGAIN: [(usize, usize); 3] = [(12, 0), (13, 6), (14, 7)];

/// In a process of its own, for its memory.
fn drive(plan: &Plan, url: String, cache: PathBuf, seconds: f64) {
    let depot = Depot::open(Config { cache: Some(cache), url: Some(url), ..Default::default() }).unwrap();
    let mut map = Map::<Tile>::new(Box::new(depot.source()), Select::Channel("stable".into()), Budget { requests: 16, ..Default::default() }, Decoder::threads(1));
    let mut ahead: Option<Ahead> = None;
    let (start, mut last) = (clock(), 0.);
    let (mut first, mut full) = (None, None);
    let (mut frames, mut sharp, mut hole, mut coarser, mut updates) = (0, 0, 0, 0, vec![]);
    let (mut x, mut before, mut metres, mut jumped) = (0.3, (0, 0), 0., false);
    // Once the way ahead is there.
    let mut filled = None;
    while last < seconds {
        let now = clock() - start;
        let t = now / 1000.;
        let tile = TileId { z: 14, x: WEST.x << 2, y: WEST.y << 2 };
        x += plan.speed * (t - last) / tile.metres();
        metres += plan.speed * (t - last);
        last = t;
        if t > seconds / 3. {
            filled.get_or_insert((metres, depot.traffic().bytes));
        }
        if plan.jump != 0. && !jumped && t > seconds / 2. {
            (x, jumped) = (x + plan.jump, true);
        }
        let (lat, lon) = unmercator([f64::from(tile.x) + x, f64::from(tile.y) + ROW], 14);
        let mut view = View::new(ecef(lat, lon, 402.), axes(lat, lon)[0]);
        // As the viewer in full quality, less at speed.
        view.detail = if plan.speed > 25. { 0.5 } else { 1. };
        let s = map.update(&view, now);
        let ready: Vec<_> = s.ready.iter().map(|t| (t.id, t.bytes())).collect();
        let place = TileId::containing(lat, lon, 16);
        let level = s.draw.iter().filter(|id| place.ancestor(id.z) == **id).map(|id| id.z).max().unwrap_or(0);
        ready.into_iter().for_each(|(id, bytes)| map.uploaded(id, bytes));
        let busy = map.stats().busy();
        if let Some(snapshot) = map.snapshot().filter(|_| plan.ahead) {
            ahead.get_or_insert_with(|| Ahead::new(Box::new(depot.source()), Decoder::threads(1), snapshot, Limits::default()))
                .update(&Trip { place: (lat, lon), heading: std::f64::consts::FRAC_PI_2, speed: plan.speed, route: None }, busy, now);
        }
        updates.push(clock() - start - now);
        if level > 0 { first.get_or_insert(now); }
        if level == 16 { full.get_or_insert((now, depot.traffic().bytes)); }
        if full.is_some() {
            frames += 1;
            sharp += usize::from(level == 16);
            hole += usize::from(level == 0);
            // In one place the picture never gets worse.
            coarser += usize::from(level < before.1 && place.x == before.0);
        }
        before = (place.x, level);
        std::thread::sleep(Duration::from_secs_f64(1. / 30.));
    }
    let (t, filled) = (depot.traffic(), filled.unwrap_or_default());
    let ms = |v: Option<f64>| v.map_or("never".into(), |v| format!("{:.1} s", v / 1000.));
    let share = |n: usize| 100. * n as f64 / frames.max(1) as f64;
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let peak = status.lines().find_map(|l| l.strip_prefix("VmHWM:")?.trim().strip_suffix(" kB")?.parse::<u64>().ok()).unwrap_or(0) >> 10;
    updates.sort_by(f64::total_cmp);
    let of = |share: f64| updates[((updates.len() - 1) as f64 * share) as usize];
    println!(
        "| {} | {:.1} | {:.1} | {:.1} | {:.0} % | {:.0} % | {coarser} | {:.0} % | {} | {} | {:.1} | {:.1} / {:.1} / {:.0} | {peak} |",
        plan.name, metres / 1000., t.bytes as f64 / 1e6, (t.bytes - filled.1) as f64 / 1e3 / (metres - filled.0), share(sharp), share(hole),
        100. * t.hits as f64 / (t.hits + t.fetched).max(1) as f64, ms(first), ms(full.map(|f| f.0)), full.map_or(0., |f| f.1 as f64 / 1e6), of(0.5), of(0.99), of(1.),
    );
}

fn main() {
    let mut args: Vec<String> = std::env::args().collect();
    let packed = args.iter().any(|a| a == "--packed");
    args.retain(|a| a != "--packed");
    if let [_, plan, url, cache, seconds] = &args[..] {
        return drive(&PLANS[plan.parse::<usize>().unwrap()], url.clone(), cache.into(), seconds.parse().unwrap());
    }
    let seconds: f64 = args.get(1).and_then(|a| a.parse().ok()).unwrap_or(60.);
    let only = args.get(2);
    let include = |i: usize| only.is_none_or(|o| PLANS[i].name.contains(o));
    let maps: Vec<_> = MAPS.iter().enumerate().map(|(map, &m)| {
        if !(0..PLANS.len()).any(|i| include(i) && PLANS[i].map == map) { return Arc::default(); }
        let files = world(m);
        let files = if packed { map_runtime::fixture::packed(&files, "stable") } else { files };
        Arc::new(files.files.into_iter().map(|(k, v)| (k, Arc::<[u8]>::from(v))).collect::<BTreeMap<_, _>>())
    }).collect();
    let dir = Temp::new("drives");
    let run = |i: usize| {
        let (plan, files) = (&PLANS[i], maps[PLANS[i].map].clone());
        let cache = AGAIN.iter().find(|a| a.0 == i).map_or(i, |a| a.1);
        let server = Server::shared(move |path| files.get(path).cloned());
        {
            let mut s = server.script();
            // One request in 50 is lost.
            (s.latency, s.rate, s.lose) = (Duration::from_millis(80), Some(plan.rate), Some(50));
            s.hung = plan.tunnel[0] < 0.;
        }
        let url = if packed { format!("{}/stable.fsdmap", server.url) } else { server.url.clone() };
        let args = [i.to_string(), url, dir.0.join(cache.to_string()).display().to_string(), seconds.to_string()];
        let started = Instant::now();
        let mut child = std::process::Command::new(std::env::current_exe().unwrap()).args(args).spawn().unwrap();
        for (at, hung) in plan.tunnel.into_iter().zip([true, false]).filter(|t| (0. ..1.).contains(&t.0)) {
            std::thread::sleep(Duration::from_secs_f64(seconds * at).saturating_sub(started.elapsed()));
            server.script().hung = hung;
        }
        assert!(child.wait().unwrap().success());
        let s = server.script();
        eprintln!("{}: {} GETs, {} ranges, {} bytes", plan.name, s.asked.values().sum::<u32>(), s.ranges.len(), s.sent);
    };
    println!("| Drive | km | MB | MB/km after a third | Full detail | Hole | Got coarser | Cache hits | First picture | Full detail after | MB by then | Update p50 / p99 / max, ms | Peak memory, MB |");
    println!("|{}", " --- |".repeat(13));
    for round in [0..12, 12..15] {
        std::thread::scope(|s| round.filter(|i| include(*i)).for_each(|i| drop(s.spawn({ let run = &run; move || run(i) }))));
    }
}
