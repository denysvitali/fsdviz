# Car build

The car's controller runs a released build of this viewer. It compiles none of it.

## Rolling builds

Car builds run one at a time on `main`. While one runs only the newest push waits, so a commit pushed in between gets no build. Rolling builds reuse cached tools and compiled Rust dependencies. Each release tag builds separately without those caches.

The tests run in [`site.yml`](../.github/workflows/site.yml): check that the commit passed there too. Download the `car` artifact from the corresponding [Car build run](https://github.com/denysvitali/fsdviz/actions/workflows/car.yml?query=branch%3Amain) within five days. It contains `fsdviz-car.tar.gz`. Rolling builds stay in GitHub Actions and never trigger a car update.

## Release

```sh
git tag v1.2.0 && git push origin v1.2.0
```

[`car.yml`](../.github/workflows/car.yml) tests, builds and publishes `fsdviz-car.tar.gz` with its SHA-256. Within the hour the controller's CI signs the latest release and offers it to cars, whose owner installs it from the dashboard. So a tag ships: test it first, and never replace a published file.

Run `mise exec -- pnpm run build:car` locally to generate `dist-car/`.
The dashboard and native renderer include compressed regional vectors from
`public/streets/index.json`. They decode only nearby tiles. The public browser
streams the same files. The controller needs no extra messages or file routes.
The dashboard and offline capture keep one named section per tile in the
compiled Wasm module. Workers share that module and copy only the compressed
tile they need into their own memory. Native builds put the tiles in the
executable and decode them on a background thread.

### Optional local street coverage

To add or refresh coverage independently on a native installation, publish
the vector layer into a separate local directory. The [street compiler](surfaces.md)
validates the source and installs the new index last.

```sh
python scripts/surfaces/publish_streets.py --vectors-only --out /srv/car-streets public/streets
```

Set `FSDVIZ_STREETS=/srv/car-streets` in the environment of `fsd-apviz`.
The worker opens the directory and pins one index per process. Restart the
renderer to pick up a new index, and retain old hashed files until readers
have restarted. Use real directories and files. The reader rejects symbolic
links, duplicate coordinates, indexes over 8 MiB and tiles over 4 MiB. An
unavailable or corrupt tile falls back to the embedded coverage.

### Optional map store

`FSDVIZ_MAPS=/srv/maps` points `fsd-apviz` at a store of the [map platform](https://github.com/denysvitali/many-town/blob/main/docs/maps.md).
On the 3D map the pane [draws it](map.md), channel
`rolling`, and pins the snapshot until it restarts. `FSDVIZ_MAPS_URL` and
`FSDVIZ_MAPS_CACHE` add a host and a cache, with a look-ahead along the road
([hosting.md](https://github.com/denysvitali/many-town/blob/main/docs/hosting.md)). For [GitHub Releases](https://github.com/denysvitali/many-town/blob/main/docs/hosting.md#seekable-releases),
set the URL to the full `rolling.fsdmap` address and allow HTTPS to GitHub and
its release asset CDN. The pane uses [lighter map settings](map.md) when frames run long.

### Heat

At about 92 °C the car's chip cuts its clocks and frames drop from 55 to 30 a second until it has cooled. From 88 °C in Drive [`heat.rs`](../viewer/src/ui/native/heat.rs) gives up full shadows, and after another 30 s the rest of them, or all at once from 91 °C: a drive can start that hot. Each step comes back after a minute under 80 °C. The resolution stays.

### Counters

Every five seconds `fsd-apviz` sends a record of counters ([`health.rs`](../viewer/src/ui/native/health.rs)). To find what makes a frame late:

- `drawn`, `late` (over 16.7 ms), `draw_mean`, and `slow_ms` with `slow_stage`, the stage that took most of the slowest frame.
- `stages`: the mean and the longest frame in ms of the eight [stages](performance.md#trace-a-frame) with the longest. `present` waits for the GPU and the display.
- `lighting` (3 full, 2 compact, 1 none, 0 fast), `scale` and `celsius`, the hottest sensor.

- `decode_max`, `rolls` and `input` for the work outside of a draw.

A turn of the loop that takes over 250 ms says so on stderr while it lasts, as in `Stalled for 500 ms in scene > buildings > street map` ([`stall.rs`](../viewer/src/ui/native/stall.rs)). The controller kills the pane after a second without a frame, which would take the counters with it. `submit` there is the driver: compiling a shader that nothing drew before the pane showed.

They also include `map_frames` (visible submissions in
Map or Hybrid outside the studio) and `map_shown` (those using many-town).
Both are cumulative. `map_state` describes the last such frame, including after
returning to Park. The store reports bytes received (`map_bytes`), failed
requests (`map_failed`) and corrupt data (`map_corrupt`) separately from the
older scenery cache. These counters contain no positions or tile IDs.

## Contents

- `viewer.js`, `viewer.css`, `viewer.d.ts`, `fsd_viewer.d.ts`, `fsd_viewer_bg.wasm`, `worker.js`, and the traffic models (`sedan.glb`, …) — an ES module for a dashboard. It finds all but the first four through `import.meta.url`. The website fetches its photos of sky, ground and façades, `viewer.js` holds them: a host needn't serve files its contract doesn't name.
- `contract` — the version of the contract below. `CONTRACT` in [`car.mjs`](../scripts/car.mjs).
- `fsd-apviz.gz` — the native renderer, Linux x86-64, glibc and EGL.

## Contract

Change these together with the controller. Cars run any release of their contract, so additions must be optional. For a breaking change, raise `CONTRACT`: cars get that release only after a controller update.

- `start()` loads the viewer and resolves to `mount(element, options)`. Pass `firmware: true` for the car's models, `{ name, follow }` for a recording, and `apiBase` and `token` for the API.
- Optional `LiveScene.set_preview(name)` selects a fixed synthetic scene in Zurich. Choose `park`, `sunset`, `garage`, `map` (parked overhead), `open`, `wall`, `supercharger`, `reverse` or `drive`. The viewer ignores live bytes and state polls during a preview. Stop capture first. Call `draw` periodically for late tiles and animation, and on gestures. Use `set_preview("live")` before starting a fresh stream. Background and lighting stay selected.
- `LiveScene` draws the live feed. `set_night(night)` and `set_background("map" | "hybrid" | "satellite")` switch its look while it runs. It starts in `satellite`. `set_terrain(true)` lets the road climb ([Hillsides](scenery.md#hillsides)), once the CSP allows `https://tiles.mapterhorn.com`. Optional.
- In **Map** and **Hybrid**, Park shows the local many-town scene behind the car. It keeps the street out of the car's depth buffer and uses a soft backdrop until tiles and a usable pose arrive. Satellite, Signals only and enclosed parking skip the outdoor map. Zoom out to see the full scene.
- Hosts with a map store can poll optional `LiveScene.loading_map()` for pending tiles and `map_credits()` for the visible map's source credits. The dashboard bundle uses its existing worker and includes the map textures. Without a store, it makes no many-town requests.
- Park uses the clock, last GPS fix and heading to aim the light. The display theme wins when the two disagree. A missing clock, fix or heading uses the display preset. At most 1,024 points from the current observation packet shade the sides. A low wall or a lone high return cannot put the car in a garage.
- The [Park demo](https://denysvitali.github.io/fsdviz/?park) runs the same `LiveScene`. It loads `highland-white.glb` from [many-town](https://denysvitali.github.io/many-town-superchargers/cars/) for that page only. The loading image shows the Sunset sample without map tiles. **Assist** loads the Reverse sample with a synthetic contour between parked cars. **Charge** loads the Supercharger sample. In the dashboard the car keeps its own model.
- Both live renderers read the optional [charger tag](format.md#source-tokens) on incoming FSD records. In Park, send the connected kind to show the charger and its cable, and `off` on unplug. The camera stays the same, under QtCar's fixed labels. For a known straight row, include the optional `;stalls` tag with each Supercharger update. Zooming out shows its bays. Where the stalls stand and how fast the current runs are illustrative: the tag says that a cable is in, not that it delivers.
- Both live renderers also read the optional `;lights=N` [source token](format.md#source-tokens) (DRL, parking/tail, low beams, high beams, front fog, rear fog) to mirror the car's actual exterior lights on the model, road pools and Park studio floor. Without it, the viewer falls back to illustrative running lights.
- Both live renderers show the weather of the optional `;weather=` [source token](format.md#source-tokens): clouds, rain, snow, wet streets. They never ask a weather service themselves.
- `globalThis.__FSDVIZ_MODEL__(name)` returns a model as an `ArrayBuffer`: `Model3`, `ModelY`, `Highland`, `Juniper`, and `walking_ped`. Other road users come with the bundle.
- `globalThis.__FSDVIZ_USB__` lists TeslaCam events for Time Machine. Optional.
- `globalThis.__FSDVIZ_GOOGLE_KEY__` is a Map Tiles API key. Set it before `start()`. Optional.
- `globalThis.__FSDVIZ_MAPS__` is the address of a map store, e.g. `./maps`. Set it before `start()`. The CSP must allow it. Optional.
- `globalThis.__FSDVIZ_MAP__` lends a worker and pictures to draw that map with, `MapHost` in [`viewer.ts`](../src/viewer.ts). Optional: without it there is no map.
- The dashboard's CSP blocks inline `style` attributes. Use Leptos `style:property=` or a class.
- `fsd-apviz` still reads the five traffic models on stdin, but draws its own. Send them empty (length 0) to save the time.
- `fsd-apviz` arguments and its stdin and stdout records: [`apviz.rs`](../viewer/src/apviz.rs), [`ui/native.rs`](../viewer/src/ui/native.rs), [`native/input.rs`](../viewer/src/ui/native/input.rs) and [the tile and background records](scenery.md#native-protocol).

[Viewer](viewer.md)
