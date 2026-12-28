use super::*;
use map_format::proto::{Region, RenderTile, SemanticTile, Source, TileEntry};
use map_runtime::fixture::{server::Server, Temp};
use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpListener;
use std::sync::{Arc, Mutex};

const LUGANO: TileId = TileId { z: 14, x: 8599, y: 5828 };

/// Two towns 20 km apart.
fn build(root: std::path::PathBuf, base_cm: i32) -> Store {
    let store = Store::new(root);
    let far = TileId { y: LUGANO.y + 12, ..LUGANO };
    let mut tiles = vec![];
    for id in [LUGANO, far].iter().flat_map(|u| u.descendants(16).chain([*u, u.ancestor(12)])) {
        let render = store.put(&RenderTile { z: id.z.into(), x: id.x, y: id.y, base_cm: if id == LUGANO { base_cm } else { 0 }, ..Default::default() }).unwrap();
        let semantic = (id.z == 14).then(|| store.put(&SemanticTile { x: id.x, y: id.y, ..Default::default() }).unwrap());
        tiles.push(TileEntry { z: id.z.into(), x: id.x, y: id.y, render: Some(render), semantic: semantic.clone(), debug: semantic, ..Default::default() });
    }
    let index = store.put(&TileIndex { tiles }).unwrap();
    let sources = BTreeMap::from([("made-up".to_string(), Source::default())]);
    let snapshot = store.assemble(vec![(Region { id: "a".into(), index: Some(index), ..Default::default() }, vec!["made-up".into()])], &sources).unwrap();
    store.point("rolling", &store.put_snapshot(&snapshot).unwrap()).unwrap();
    store
}

#[test]
fn pulls_a_part_and_goes_on_after_an_interruption() {
    let dir = Temp::new("pull");
    let root = build(dir.0.join("all"), 1).root;
    let server = Server::new(move |path| std::fs::read(root.join(path)).ok());
    let to = Store::new(dir.0.join("car"));
    let (lat, lon) = LUGANO.at(0.5, 0.5);
    let near = [Area::Around([lat.to_degrees(), lon.to_degrees(), 0.5])];
    let pull = |areas: &[Area], dry| pull(&server.url, &to, "rolling", areas, 3, dry);
    pull(&near, true).unwrap();
    assert!(to.channel("rolling").unwrap().is_none());
    // One tile never arrives: no channel yet.
    let all = Store::new(dir.0.join("all"));
    let tiles = all.tiles(&all.snapshot(&all.channel("rolling").unwrap().unwrap().snapshot).unwrap()).unwrap();
    let bad = tiles[&LUGANO.descendants(16).nth(5).unwrap()].render.clone().unwrap().path();
    server.script().missing.insert(bad.clone());
    assert!(pull(&near, false).unwrap_err().to_string().contains(&bad) && to.channel("rolling").unwrap().is_none());
    server.script().missing.clear();
    pull(&near, false).unwrap();
    to.snapshot(&to.channel("rolling").unwrap().unwrap().snapshot).unwrap();
    let there: Vec<_> = tiles.into_iter().filter(|(_, e)| to.has(e.render.as_ref().unwrap())).map(|t| t.0).collect();
    assert_eq!(there.len(), 14, "the two parents and twelve children: {there:?}");
    assert!(there.iter().all(|id| near[0].touches(*id)));
    assert!(server.script().asked.iter().filter(|(p, _)| p.starts_with("objects/") && **p != bad).all(|(_, n)| *n == 1), "nothing twice");
    assert!(pull(&[Area::Box([0., 0., 1., 1.])], false).is_err());
    let parse = |kind, value| Area::parse(kind, value).is_ok();
    assert!(parse("--around", "46, 8.9,20") && !parse("--around", "46,8.9") && parse("--area", "8,45,9,46") && !parse("--area", "9,45,8,46"));
}

type Files = Arc<Mutex<BTreeMap<String, (Vec<u8>, String)>>>;

/// Enough of an object store, with pages of 5. Every tenth request fails.
fn host(files: Files, log: Arc<Mutex<Vec<String>>>) -> String {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let url = format!("http://{}", listener.local_addr().unwrap());
    std::thread::spawn(move || for mut stream in listener.incoming().flatten() {
        let (files, log) = (files.clone(), log.clone());
        std::thread::spawn(move || {
            let mut input = BufReader::new(stream.try_clone().unwrap());
            loop {
                let mut head = String::new();
                while !head.ends_with("\r\n\r\n") {
                    if input.read_line(&mut head).unwrap_or(0) == 0 { return; }
                }
                let field = |name: &str| head.lines().find_map(|l| l.split_once(": ").filter(|h| h.0.eq_ignore_ascii_case(name))).map_or("", |h| h.1).to_owned();
                let mut body = vec![0; field("content-length").parse().unwrap_or(0)];
                input.read_exact(&mut body).unwrap();
                let (method, target) = head.split_once(' ').map(|(m, rest)| (m.to_owned(), rest.split(' ').next().unwrap().to_owned())).unwrap();
                let path = target.split('?').next().unwrap().trim_start_matches("/bucket").trim_start_matches('/').to_owned();
                let count = { let mut log = log.lock().unwrap(); log.push(format!("{method} {path}")); log.len() };
                let mut files = files.lock().unwrap();
                let (status, answer) = if count.is_multiple_of(10) {
                    (503, vec![])
                } else if !field("authorization").contains("Credential=key/") || field("x-amz-content-sha256") != hex(&hash(&body)) {
                    (403, vec![])
                } else if method == "PUT" {
                    files.insert(path, (body, field("cache-control")));
                    (200, vec![])
                } else if let Some((_, query)) = target.split_once('?') {
                    let get = |name: &str| query.split('&').find_map(|q| q.strip_prefix(name)).unwrap_or("").replace("%2F", "/");
                    let (prefix, from) = (get("prefix="), get("continuation-token="));
                    let found: Vec<_> = files.iter().filter(|(k, _)| k.starts_with(&prefix) && **k > from).collect();
                    let items: String = found.iter().take(5).map(|(k, v)| format!("<Contents><Key>{k}</Key><Size>{}</Size></Contents>", v.0.len())).collect();
                    let more = if found.len() > 5 { format!("<IsTruncated>true</IsTruncated><NextContinuationToken>{}</NextContinuationToken>", found[4].0) } else { String::new() };
                    (200, format!("<ListBucketResult>{items}{more}</ListBucketResult>").into_bytes())
                } else {
                    files.get(&path).map_or((404, vec![]), |f| (200, f.0.clone()))
                };
                drop(files);
                let _ = stream.write_all(format!("HTTP/1.1 {status} X\r\nContent-Length: {}\r\n\r\n", answer.len()).as_bytes()).and_then(|_| stream.write_all(&answer));
            }
        });
    });
    url
}

#[test]
fn uploads_only_what_is_missing_and_the_channel_last() {
    let dir = Temp::new("upload");
    let store = build(dir.0.join("store"), 1);
    let (files, log) = (Files::default(), Arc::<Mutex<Vec<String>>>::default());
    let url = host(files.clone(), log.clone());
    let bucket = s3::Bucket::new("bucket/maps", agent(4), &url, "auto".into(), ["key".into(), "secret".into()], None).unwrap();
    send(&store, "rolling", &bucket, 4, true).unwrap();
    assert!(files.lock().unwrap().is_empty(), "a dry run sends nothing");
    send(&store, "rolling", &bucket, 4, false).unwrap();
    let first = store.channel("rolling").unwrap().unwrap().snapshot;
    let all = files.lock().unwrap().clone();
    for (path, (bytes, cache)) in &all {
        assert_eq!(*bytes, std::fs::read(store.root.join(path.strip_prefix("maps/").unwrap())).unwrap());
        assert_eq!(cache, if path.contains("channels/") { CHECKED } else { FOREVER });
    }
    assert!(log.lock().unwrap().last().unwrap().ends_with("PUT maps/channels/rolling.pb"));
    // A new version shares all but a tile, its index and the snapshot. One
    // object was cut off on the host.
    let store = build(dir.0.join("store"), 2);
    let cut = all.keys().find(|k| k.contains("objects/")).unwrap().clone();
    files.lock().unwrap().get_mut(&cut).unwrap().0.pop();
    log.lock().unwrap().clear();
    send(&store, "rolling", &bucket, 4, false).unwrap();
    let put: BTreeSet<_> = log.lock().unwrap().iter().filter_map(|l| l.strip_prefix("PUT ").map(str::to_owned)).collect();
    assert!((4..=6).contains(&put.len()) && put.contains(&cut), "{put:?}");
    let channel = Channel::decode(&files.lock().unwrap()["maps/channels/rolling.pb"].0[..]).unwrap();
    assert_eq!((channel.snapshot, channel.previous), (store.channel("rolling").unwrap().unwrap().snapshot, vec![first]));
    let other = |endpoint| s3::Bucket::new("b", agent(1), endpoint, "auto".into(), ["k".into(), "s".into()], None).is_err();
    assert!(other("http://example.com") && other("example.com") && other("https://example.com/path"));
}

#[test]
fn release_assets_restore_both_snapshots_and_pull_only_the_requested_area() {
    use crate::archive::{transfer, Direction::*};
    let dir = Temp::new("packed-pull");
    let all = build(dir.0.join("all"), 1);
    let old = all.channel("rolling").unwrap().unwrap().snapshot;
    let all = build(all.root, 2);
    let channel = all.channel("rolling").unwrap().unwrap();
    assert_eq!(channel.previous, std::slice::from_ref(&old));
    let assets = dir.0.join("assets");
    transfer(Pack, &all, &assets, "rolling").unwrap();
    let copy = Store::new(dir.0.join("restored"));
    transfer(Unpack, &copy, &assets, "rolling").unwrap();
    assert_eq!(copy.channel("rolling").unwrap().unwrap(), channel);
    for id in [&old, &channel.snapshot] {
        for object in copy.reachable(&copy.snapshot(id).unwrap()).unwrap() {
            assert_eq!(std::fs::read(copy.root.join(object.path())).unwrap(), std::fs::read(all.root.join(object.path())).unwrap());
        }
    }
    copy.point("rolling", &old).unwrap();

    let serve = assets.clone();
    let server = Server::new(move |path| std::fs::read(serve.join(path)).ok());
    let url = format!("{}/rolling.fsdmap", server.url);
    let car = Store::new(dir.0.join("car"));
    let (lat, lon) = LUGANO.at(0.5, 0.5);
    let near = [Area::Around([lat.to_degrees(), lon.to_degrees(), 0.5])];
    pull(&url, &car, "rolling", &near, 4, true).unwrap();
    assert_eq!(server.script().ranges.len(), 1, "only the nearby index");
    pull(&url, &car, "rolling", &near, 4, false).unwrap();
    let snapshot = car.snapshot(&channel.snapshot).unwrap();
    let tiles = all.tiles(&snapshot).unwrap();
    assert_eq!(tiles.values().filter(|e| car.has(e.render.as_ref().unwrap())).count(), 14);
    let ranges = server.script().ranges.clone();
    assert!(ranges.iter().all(|(asset, _)| asset.starts_with("tiles-v1-")));
    pull(&url, &car, "rolling", &near, 4, false).unwrap();
    assert_eq!(server.script().ranges, ranges);
    let file = assets.join(&ranges[0].0);
    std::fs::write(file, b"cut").unwrap();
    let broken = Store::new(dir.0.join("broken"));
    assert!(transfer(Unpack, &broken, &assets, "rolling").is_err());
    assert!(broken.channel("rolling").unwrap().is_none());
}
