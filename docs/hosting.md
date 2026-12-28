# Hosting and fetching maps

A map store ([maps.md](maps.md)) is a folder of files, and any static host can serve it. A viewer loads only the part around its drive. Nothing here depends on a provider: a host is one base address.

## Host

| Path | Changes | `Cache-Control` |
| --- | --- | --- |
| `objects/<ab>/<sha256>`, `snapshots/<id>.pb` | never | `public, max-age=31536000, immutable` |
| `channels/<name>.pb` | with each release | `no-cache` |

- Serve the files as they are: no `Content-Encoding`, `Content-Type: application/octet-stream`, and 404 (or 403) for what isn't there, not a page.
- Browsers on other sites need `Access-Control-Allow-Origin: *`. Requests are plain `GET`s without credentials or headers of ours, so there is no preflight.
- HTTPS. Plain HTTP is only accepted from this machine.
- `Cache-Control` is worth setting, but the viewers don't depend on it. In the browser they ask with `force-cache`, and the browser bounds its cache itself. [check-explore.mjs](../scripts/check-explore.mjs) tests that against a host that sends none.

### Upload

```sh
export AWS_ENDPOINT_URL=https://… AWS_ACCESS_KEY_ID=… AWS_SECRET_ACCESS_KEY=…   # AWS_REGION, default auto
map upload BUCKET/PREFIX --jobs 16 --dry-run     # `map` as in maps.md
map upload BUCKET/PREFIX --jobs 16
```

It speaks the S3 protocol, with the bucket in the path. It lists what is there, sends the missing objects, then the snapshot, then the channel. Readers see the old map or the new one. Run it again after an interruption. Keys come from the environment only: never write them into a file here.

It deletes nothing. Before removing old objects from a host remember that a running viewer has pinned its snapshot, and a parked car may come back with one that is weeks old.

## Fill a car at home

```sh
map pull https://maps.example/ch --to /media/usb/maps --around 46.0,8.95,30 --around 47.37,8.54,20
map pull https://maps.example/ch --to /media/usb/maps --area 8.8,45.8,9.1,46.1 --dry-run
```

The result is a folder for `FSDVIZ_MAPS`. It loads only what is missing and can be interrupted. Its snapshot also names tiles that it lacks, so `validate`, `merge` and `prune` don't work on it.

## In a viewer

[`Depot`](../crates/map-runtime/src/depot.rs) (feature `net` of `map-runtime`, native only) looks in the installed folder, then in its cache, then on the network. In the browser `Http` and the browser's cache do that.

| Variable | |
| --- | --- |
| `FSDVIZ_MAPS` | an installed store, only read |
| `FSDVIZ_MAPS_CACHE` | a directory for the cache, on a disk that keeps it |
| `FSDVIZ_MAPS_CACHE_MB` | its size, default 10000 |
| `FSDVIZ_MAPS_URL` | the host. Without it nothing is ever requested |

```rust
let depot = Depot::open(Config::from_env())?;
let mut map = Map::new(Box::new(depot.source()), Select::Channel("stable".into()), Budget { requests: 16, ..Default::default() }, Decoder::threads(2));
let mut ahead = None;
// Each frame. Angles are radians. A replay passes the rest of its path as `route`.
map.update(&view, now);
let busy = map.stats().waiting > 0;
if let Some(snapshot) = map.snapshot() {
    ahead.get_or_insert_with(|| Ahead::<Tile>::new(Box::new(depot.source()), Decoder::threads(1), snapshot, Limits::default()))
        .update(&Trip { place, heading, speed, route: None }, busy, now);
}
depot.refresh("stable", place, false); // looks for a new map at most once a day
depot.cached_only(roaming);
```

`depot.get(path, max)` is the blocking form, for a thread that decodes. `fsd-apviz` opens its depot in [native.rs](../viewer/src/render/world/native.rs).

- **Cache**: a file per object, named by its hash and checked whenever it is read. Files appear by renaming and aren't synced, except for the few a start needs: after a power cut a damaged one is dropped and loaded again. The least recently used go first, to a day. Processes may share it.
- **Offline**: after two failures nothing is asked for a second, then for longer, up to 16 s. Then a single request tries. What is cached isn't held up by that. `cached_only` asks for nothing at all, for roaming.
- **Look-ahead**: along the route, or along the roads of the semantic tiles, where each junction shares out the chance by class, name and angle. Coarse tiles 5 minutes ahead, full detail 2.5 minutes and near the road only. It takes 2 of the 4 connections and 400 KB/s at most, one request at a time while the map itself waits, and gives up what is no longer likely.
- **Coarser, never empty**: a tile shows until a finer one takes the place of its sixteenth ([Levels](maps.md#levels)). `View::detail` decides how far finer ones reach: at 1 full detail 300 m, and the houses of z14 2.5 km. Half of that is enough on a motorway.
- **Updates**: a map stays pinned while the viewer runs. The next start gets a newer one once its snapshot and its index nearby are in the cache. Unchanged objects are shared.

### In the car

The renderer fetches by itself, over HTTPS with the certificates compiled in. The alternative, more records through the controller, would have needed a new release of both sides for the same result. It adds about 1.6 MB to the compressed binary. The controller has to

- set the variables above, with the cache on a partition that survives updates,
- let `fsd-apviz` reach the network: DNS and TCP port 443,
- have the clock roughly right, for the certificates.

All of that is optional and leaves the [contract](car.md#contract) as it is.

## Privacy

Whoever runs the host sees the address of the car's connection and which tiles it asks for, so roughly where it is and, from the look-ahead, where it may be going. There is no position, trip or device identifier in a request, no cookie and no referrer. What is cached or installed isn't asked for.

The cache tells whoever can read the disk where the car has been, so only its owner may open it. `Depot::clear` or deleting the directory forgets it, also while a viewer runs.

## Measured

`cargo run --release -p map-runtime --features net,fixture --example drives -- 240` drives in real time over a made-up map on a straight road, from a server with 80 ms latency and 10 Mbit/s that loses one request in 50. The sizes of the tiles are those of [Scale](maps.md#scale) for a town and a motorway, and those of central Zurich as published in December 2026: 500 KB at z16, 2.9 MB at z14, 900 KB of semantics. Four minutes each, 3.4 km in town and 8.6 km on the motorway:

| Drive | MB | MB/km after a third | Full detail | Cache hits | First picture | Full detail after | Update p50 / p99 / max, ms | Peak memory, MB |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| town, 14 m/s | 50.5 | 2.5 | 100 % | 36 % | 0.8 s | 16.2 s | 0.1 / 0.4 / 7 | 38 |
| town, no look-ahead | 28.3 | 2.1 | 100 % | 0 % | 0.7 s | 15.8 s | 0.1 / 0.2 / 4 | 19 |
| town, teleport of 13 km | 90.4 | 20.4 | 93 % | 35 % | 0.7 s | 16.3 s | 0.1 / 0.4 / 6 | 40 |
| town, second time | 0.0 | 0.0 | 100 % | 100 % | 0.3 s | 0.7 s | 0.1 / 0.4 / 4 | 54 |
| city as published, 14 m/s | 129.7 | 26.7 | 100 % | 36 % | 0.7 s | 44.8 s | 0.1 / 0.4 / 6 | 82 |
| city as published, no look-ahead | 69.9 | 3.5 | 100 % | 0 % | 0.7 s | 43.9 s | 0.1 / 0.2 / 8 | 68 |
| motorway, 36 m/s | 52.8 | 2.6 | 100 % | 36 % | 0.7 s | 8.1 s | 0.1 / 0.8 / 7 | 34 |
| motorway, no look-ahead | 28.2 | 2.4 | 100 % | 0 % | 0.7 s | 7.8 s | 0.1 / 0.3 / 3 | 15 |
| motorway, 1 Mbit/s | 29.4 | 3.6 | 48 % | 37 % | 2.6 s | 111.7 s | 0.1 / 0.5 / 5 | 24 |
| motorway, 1 Mbit/s, no look-ahead | 24.7 | 2.7 | 33 % | 0 % | 2.5 s | 109.0 s | 0.1 / 0.3 / 4 | 13 |
| motorway, tunnel | 52.8 | 2.6 | 100 % | 36 % | 0.7 s | 8.1 s | 0.1 / 0.8 / 4 | 32 |
| motorway, tunnel, no look-ahead | 25.7 | 2.0 | 69 % | 0 % | 0.7 s | 7.8 s | 0.1 / 0.3 / 4 | 15 |
| motorway, second time | 0.0 | 0.0 | 100 % | 100 % | 0.3 s | 0.5 s | 0.1 / 0.8 / 5 | 35 |
| motorway, second time, offline | 0.0 | 0.0 | 100 % | 100 % | 0.3 s | 0.5 s | 0.1 / 0.6 / 3 | 34 |

- **Full detail** is the share of the time with z16 tiles below the car, from when they were first there.
- No drive ever had a hole, and none fell back to a coarser tile in one place.
- MB includes what the look-ahead fetched for the way not driven yet. A tunnel takes 80 s, 2.9 km.
- The memory is without tiles on the GPU, which this only counts.
- At 1 Mbit/s a motorway with these tiles takes more than the connection gives. The look-ahead helps, but can't make up for it.
- The published city takes 44 s until full detail at 10 Mbit/s: before the first z16 tile can show, all 16 z14 tiles of the z12 tile have to be there, 46 MB. Lighter z14 tiles would help most. The look-ahead then loads the next 46 MB whenever another z12 tile comes within 5 minutes.
