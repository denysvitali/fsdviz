# Hosting and fetching maps

A viewer loads only the part of a [map](maps.md) around its drive. A static host can serve the files individually. The native viewer, the browser (`?explore` and web replay) and `map pull` can also read compressed packs from GitHub Releases or any HTTPS host with byte ranges.

## Seekable releases

Point the native renderer at the channel file and give it a persistent cache. Without a URL it stays offline. Without a writable cache configured it skips speculative downloads.

```sh
export FSDVIZ_MAPS_URL=https://github.com/denysvitali/fsdviz/releases/download/maps/rolling.fsdmap
export FSDVIZ_MAPS_CACHE=/var/cache/fsdviz/maps
```

This URL covers all published regions. GitHub [limits each asset to less than 2 GiB and each release to 1,000 assets](https://docs.github.com/en/repositories/releasing-projects-on-github/about-releases#storage-and-bandwidth-quotas). A country can span many assets. The car reads only the local indices and the frames it needs.

- `rolling.fsdmap` contains the same channel message as `channels/rolling.pb`. It names `snapshot-<id>.pb`, also unchanged. Only the channel moves.
- For each z10 shard (about 27 km across in Switzerland), the first frame of `tiles-v1-<index SHA-256>-0.zst` is its compressed index. The snapshot gives the exact size. Adding the sizes in [pack.rs](../crates/map-format/src/pack.rs) gives the other offsets. Render tiles are grouped by level and ordered spatially in Morton order. Semantic and inspector frames follow. A frame that would exceed 512 MiB starts the next numbered part at offset zero.
- Each object is already a Zstandard frame. Preserve these bytes and serve files without HTTP content encoding. Specify both ends of a range, as in `Range: bytes=100-199`. GitHub's CDN has returned `501` for suffix ranges such as `bytes=-100`. The reader requires `206` with matching `Content-Range`, checks the length and verifies each object's SHA-256 before caching it. It rejects a whole-file `200` immediately. A cut transfer can resume once from the first missing byte. Redirect URLs are reused in memory for up to ten minutes.
- A worker can join consecutive requested frames of equal priority, up to roughly a second of data or 2 MiB. It never fills gaps or waits for a neighbour. Below 256 KiB/s it requests one object at a time. The disk cache still holds individual objects shared across versions and hosts.
- `regions-v1-*.zst` preserves the builder's region indices and objects hidden at overlaps. Only a full restore needs these. The release workflow also writes an inventory of checksums named by the channel hash.
- In the browser, pointing `?maps=` or `VITE_MAPS_URL` at `<channel>.fsdmap` reads `snapshot-<id>.pb` and byte ranges of `tiles-v1-*.zst` directly (`Http` requires `206` and checks the received length; it rejects a whole-file `200`). Cross-origin hosts must allow `Range` in CORS (`Access-Control-Allow-Origin: *` and `Access-Control-Allow-Headers: Range`).

To make or restore the assets locally, use the [map-builder commands](maps.md#build-a-region). Pack into an empty directory.

```sh
map pack --to /tmp/fsdviz-assets
map unpack /tmp/fsdviz-assets --store /tmp/fsdviz-restored
map validate --store /tmp/fsdviz-restored
```

## Host individual files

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

### Deploying with external hosting

GitHub Pages caps the site at 1 GB (and `maps-release.sh` caps `site.tar` at 700 MB). To host larger maps on S3, Cloudflare R2, or a CORS-enabled `.fsdmap` host:

- Set repository variable `MAPS_URL` (wired to `VITE_MAPS_URL` in [site.yml](../.github/workflows/site.yml)) to the public map URL (either a loose store root or a `<channel>.fsdmap` URL). When `MAPS_URL` is set, the site uses it as the default store instead of `./maps/` (still overridable with `?maps=`) and skips bundling `site.tar` into Pages.
- Optionally set secrets `MAPS_S3_BUCKET`, `AWS_ENDPOINT_URL`, `AWS_ACCESS_KEY_ID`, and `AWS_SECRET_ACCESS_KEY` (and optional variable `MAPS_AWS_REGION`, default `auto`) so [maps.yml](../.github/workflows/maps.yml) uploads each published snapshot to object storage with `map-builder upload`.

### Serving GitHub Releases to browsers with a free Cloudflare Worker

GitHub Releases (`release-assets.githubusercontent.com`) supports HTTP byte ranges but omits CORS headers. To serve the release packs directly to browsers with zero external storage, deploy the included Worker ([scripts/maps-proxy/worker.js](../scripts/maps-proxy/worker.js)) on Cloudflare's Free plan ($0 hard ceiling):

```sh
npx wrangler deploy -c scripts/maps-proxy/wrangler.toml
```

Then set repository variable `MAPS_URL` to `https://fsdviz-maps.<your-subdomain>.workers.dev/rolling.fsdmap` and re-run `site.yml`. The Worker only proxies valid map pack filenames, restricts CORS to `ALLOWED_ORIGINS` (plus `localhost`), caches signed GitHub redirects in memory for immutable packs, forwards byte ranges without content encoding, and enforces a soft per-isolate `DAILY_LIMIT` (default `10000`) inside Cloudflare Free's $0 hard daily cap.

## Fill a car at home

```sh
map pull "$FSDVIZ_MAPS_URL" --to /media/usb/maps --around 46.0,8.95,30 --around 47.37,8.54,20
map pull https://maps.example/ch --to /media/usb/maps --area 8.8,45.8,9.1,46.1 --dry-run
```

The result is a folder for `FSDVIZ_MAPS`. It loads missing objects whose tiles intersect the requested area and can be interrupted. Include a margin if you also want detail outside the area. Its snapshot also names tiles that it lacks, so `validate`, `merge` and `prune` don't work on it.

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
let mut map = Map::new(Box::new(depot.source()), Select::Channel("rolling".into()), Budget { requests: 16, ..Default::default() }, Decoder::threads(2));
let mut ahead = None;
// Each frame. Angles are radians. A replay passes the rest of its path as `route`.
map.update(&view, now);
let busy = map.stats().busy();
if let Some(snapshot) = map.snapshot() {
    ahead.get_or_insert_with(|| Ahead::<Tile>::new(Box::new(depot.source()), Decoder::threads(1), snapshot, Limits::default()))
        .update(&Trip { place, heading, speed, route: None }, busy, now);
}
depot.refresh("rolling", place, false); // looks for a new map at most once a day
depot.cached_only(roaming);
```

`depot.get(path, max)` is the blocking form, for a thread that decodes. `fsd-apviz` opens its depot in [native.rs](../viewer/src/render/world/native.rs).

- **Cache**: a file per object, named by its hash and checked whenever it is read. Files appear by renaming and aren't synced, except for the few a start needs: after a power cut a damaged one is dropped and loaded again. The least recently used go first, to a day. Processes may share it.
- **Offline**: after two failures nothing is asked for a second, then for longer, up to 16 s. Then a single request tries. What is cached isn't held up by that. `cached_only` asks for nothing at all, for roaming.
- **Look-ahead**: along the route, or along the roads of the semantic tiles, where each junction shares out the chance by class, name and angle. Coarse tiles 5 minutes ahead, full detail 2.5 minutes and near the road only. It gives up unlikely turns. It can use two of four connections and at most 400 KB/s on average. Once measured, a third of the shared download rate is the upper bound. On a slow connection it runs one request at a time and starts none while the visible map or its index is waiting.
- **Coarser, never empty**: a tile shows until a finer one takes the place of its sixteenth ([Levels](maps.md#levels)). `View::detail` decides how far finer ones reach: at 1 full detail 300 m, and the houses of z14 2.5 km. Half of that is enough on a motorway.
- **Updates**: a map stays pinned while the viewer runs. The next start gets a newer one once its snapshot and its index nearby are in the cache. Unchanged objects are shared.

### In the car

The renderer fetches by itself, over HTTPS with the certificates compiled in. The alternative, more records through the controller, would have needed a new release of both sides for the same result. It adds about 1.6 MB to the compressed binary. The controller has to

- set the variables above, with the cache on a partition that survives updates,
- let `fsd-apviz` reach the network: DNS and TCP port 443,
- have the clock roughly right, for the certificates.

All of that is optional and leaves the [contract](car.md#contract) as it is.

## Privacy

Whoever runs the host sees the address of the car's connection and which objects or ranges it asks for, so roughly where it is and, from the look-ahead, where it may be going. There is no position, trip or device identifier in a request, no cookie and no referrer. What is cached or installed isn't asked for.

The cache tells whoever can read the disk where the car has been, so only its owner may open it. `Depot::clear` or deleting the directory forgets it, also while a viewer runs.

## Measured

Run `cargo run --release -p map-runtime --features net,fixture --example drives -- 240 motorway --packed` for the range server. Two four-minute runs on the synthetic motorway at 1 Mbit/s, including the adaptive prefetch budget, gave these results.

| With look-ahead | Earlier reader | Packed reader |
| --- | ---: | ---: |
| Completed downloads | 25.2 MB | 16.8–17.1 MB |
| First full detail | 8.4 s | 6.0 s |
| Frames at full detail after that | 93% | 95–96% |

The server sent 17.4–17.8 MB including interrupted requests. On a 10 Mbit/s link with an 80-second outage, the packed reader kept full detail for 100% of frames after the first detailed view, compared with 64% without look-ahead. Real outages, redirects and map density vary.

The following table is the earlier baseline with individual files.

`cargo run --release -p map-runtime --features net,fixture --example drives -- 240` drives in real time over a made-up map on a straight road, from a server with 80 ms latency and 10 Mbit/s that loses one request in 50. The sizes of the tiles: for a city those of central Zurich as built in December 2026, 1000 KB at z14 and 500 KB at z16. For a town 750 KB as in Lugano, with 290 KB at z16, now 410 there. The motorway's are from before z14 got lighter. Full detail reaches 300 m, on the motorway 150. Four minutes each, 3.4 km in town and 8.6 km on the motorway:

| Drive | MB | MB/km after a third | Full detail | Cache hits | First picture | Full detail after | MB by then | Update p50 / p99 / max, ms | Peak memory, MB |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| town, 14 m/s | 22.5 | 2.9 | 100 % | 31 % | 0.7 s | 2.0 s | 1.7 | 0.1 / 0.3 / 2 | 24 |
| town, no look-ahead | 14.9 | 2.3 | 100 % | 0 % | 0.6 s | 1.6 s | 1.1 | 0.1 / 0.2 / 2 | 20 |
| town, teleport of 13 km | 39.2 | 10.3 | 99 % | 25 % | 0.7 s | 2.0 s | 1.7 | 0.1 / 0.3 / 3 | 29 |
| town, second time | 0.0 | 0.0 | 100 % | 100 % | 0.3 s | 0.4 s | 0.0 | 0.1 / 0.3 / 4 | 30 |
| city, 14 m/s | 34.7 | 4.9 | 100 % | 32 % | 0.6 s | 2.7 s | 2.5 | 0.1 / 0.3 / 3 | 31 |
| city, no look-ahead | 22.0 | 3.5 | 100 % | 0 % | 0.6 s | 2.0 s | 1.6 | 0.1 / 0.2 / 3 | 26 |
| city, 36 m/s | 60.5 | 3.4 | 100 % | 35 % | 0.6 s | 2.6 s | 2.5 | 0.1 / 0.3 / 2 | 33 |
| motorway, 36 m/s | 26.3 | 1.7 | 100 % | 31 % | 0.6 s | 1.4 s | 1.0 | 0.1 / 0.4 / 2 | 18 |
| motorway, no look-ahead | 15.9 | 1.6 | 100 % | 0 % | 0.6 s | 1.3 s | 0.7 | 0.1 / 0.2 / 2 | 13 |
| motorway, 1 Mbit/s | 25.2 | 2.7 | 93 % | 28 % | 1.8 s | 8.4 s | 1.0 | 0.1 / 0.4 / 2 | 17 |
| motorway, 1 Mbit/s, no look-ahead | 14.8 | 1.5 | 96 % | 0 % | 1.3 s | 6.0 s | 0.7 | 0.1 / 0.2 / 2 | 14 |
| motorway, tunnel | 26.3 | 1.7 | 100 % | 30 % | 0.6 s | 1.4 s | 1.0 | 0.1 / 0.4 / 2 | 18 |
| motorway, tunnel, no look-ahead | 13.7 | 1.2 | 64 % | 0 % | 0.6 s | 1.3 s | 0.7 | 0.1 / 0.3 / 2 | 13 |
| motorway, second time | 0.3 | 0.1 | 100 % | 99 % | 0.3 s | 0.4 s | 0.0 | 0.1 / 0.4 / 3 | 15 |
| motorway, second time, offline | 0.0 | 0.0 | 100 % | 100 % | 0.3 s | 0.4 s | 0.0 | 0.1 / 0.3 / 2 | 15 |

- **Full detail** is the share of the time with z16 tiles below the car, from when they were first there.
- No drive ever had a hole, and none fell back to a coarser tile in one place.
- MB includes what the look-ahead fetched for the way not driven yet. A tunnel takes 80 s, 2.9 km.
- The memory is without tiles on the GPU, which this only counts.
- At 1 Mbit/s a competing look-ahead can delay the first picture. The current reader yields to the map on slow links.
- Before each tile came for itself, and with z14 three to four times as large, the city took 44 s and 46 MB until full detail and 26.7 MB/km with the look-ahead.
- In Chromium at 10 Mbit/s the explorer has central Zurich's first street after 5 s, of which 1.5 s go to the index, and 1.7 MB.
