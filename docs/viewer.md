# Viewer development

```sh
mise install && npm ci --ignore-scripts
mise exec -- npm run wasm    # viewer/ → viewer/pkg
mise exec -- npm run dev
```

- Checks: the commands in [`site.yml`](../.github/workflows/site.yml), with `mise exec --`.
- `viewer/` with `--features native` also builds `fsd-apviz`, the car's own renderer. [Car build](car.md).

## Models

- [`scripts/models.mjs`](../scripts/models.mjs) (`npm run models`, or `npm run models -- sedan van`) makes every model here from pinned CC0 downloads. Wheels and hinges are named nodes. A second texture marks paint, glass and lamps, and the colour of a lens says when it lights.
- Road users always use these models. [`src/viewer.ts`](../src/viewer.ts) serves them to every page through `__FSDVIZ_TRAFFIC__`, and the native renderer has them built in.
- [`render/assets.rs`](../viewer/src/render/assets.rs) asks the host for the recording car and the pedestrian by name through `__FSDVIZ_MODEL__`. With `firmware: true` it asks for the car's own model, which the host reads from `/usr/tesla/UI/assets/ap_visualization.zip` on the car. The native renderer gets it on stdin, and skips the vehicles its controller also sends (they may be empty). Never add those files here.
- **Use my own 3D model** ([`render/garage.rs`](../viewer/src/render/garage.rs)) — a visitor's `.glb`, up to 64 MB, kept in IndexedDB because local storage holds about 5 MB. It is scaled and turned to fit. Nodes named `Wheel_LF`, `Door_LF_Spatial` and so on move.
- `FSDVIZ_FIRMWARE_MODELS=<dir> cargo test -- --ignored firmware` checks the renderer against real firmware models.

## Graphics

- Browser preference — hardware WebGPU, WebGL2, software WebGPU.
- Car gestures and Park return — [`render/touch.rs`](../viewer/src/render/touch.rs), shared by the AP pane and browser (`attach_car`).

## Street View comparison

Download a 1024×576 JPEG facing along the first street of the synthetic Zurich demo. The Go utility uses no API key.

```sh
go run scripts/streetview.go -at 47.36607,8.533636 -heading 62 -image /tmp/view.jpg
```

`-at` takes latitude then longitude. Downloads search within 50 metres by default. Check the camera coordinates printed to stderr, since Google may pick a nearby road. Tighten the search with `-radius 10` or use `-pano "$PANO"` to request a specific panorama ID. Heading is clockwise from north, positive pitch points up and `-fov` sets the horizontal field of view in degrees.

For a full offline grid or one raw tile, use the same coordinates. Camera angles only affect `-image` and the [Google Maps link](https://developers.google.com/maps/documentation/urls/get-started).

```sh
go run scripts/streetview.go -at 47.36607,8.533636 -html > /tmp/streetview.html
go run scripts/streetview.go -at 47.36607,8.533636 -x 0 -y 0 -zoom 2 -tile /tmp/tile.jpg
go test scripts/streetview*.go
```

With no download flag, the utility prints links locally. Add `-open` to open Maps for coordinates or the raw tile for a panorama ID. Downloads use undocumented Google endpoints that may change. JPEG output requires a new file. Keep images and HTML outside the repo.

## Replay timing

- During visible playback the Car camera can draw on every display refresh, including above 60 Hz. Repeated missed refreshes at 60 Hz lower resolution. Live input and paused camera motion keep their 60 Hz limit.
- WebGPU replay waits asynchronously for each submitted frame before preparing another. If a completion never arrives, [replay switches to WebGL2](replay.md#check-playback-performance) on a fresh canvas. It keeps the decoded drive.
- A lost GPU also gets a fresh canvas (`Graphics` in [`timeline.rs`](../viewer/src/ui/timeline.rs)). Create filled buffers and copy images with the helpers in [`gpu.rs`](../viewer/src/render/gpu.rs): wgpu's own panic on a lost device, which freezes the page. `scripts/replay-recovery.mjs` crashes the GPU to check.
- During playback, the clock advances by at most 250 ms of wall time per rendered update, scaled by the playback rate. A slow render or a background tab could otherwise skip seconds of the recording.
- [Playback performance](replay.md#check-playback-performance) samples the main scene pass with WebGPU timestamps or the WebGL2 submission with an elapsed query. Only one query can be pending. The overlay refreshes twice a second when frames arrive.
- [Replay poses](../viewer/src/analysis/pose.rs) sample 24 ms behind the playhead, between packets up to 100 ms apart. When a packet came late they read the one after the playhead. On a gap the viewer holds the latest observation.
- [Traffic](../viewer/src/analysis/track_motion.rs) uses the same time for continuous matches. The current packet determines membership and lights. Live and **Signals only** bypass the replay buffer.
- Replay bridges road users that drop out for less than a second and return, keeps their paint under a new ID and eases jumps ([`continuity.rs`](../viewer/src/analysis/continuity.rs)). Nobody is extended who doesn't return. Live can't know, and inspecting shows the reports.
- Outside **Signals only**, [class and size](../viewer/src/analysis/settle.rs) use the last two seconds of compatible reports. Unknown boxes abstain while a positive class is fresh. Replay can extend a confirmed bus model back up to three seconds through a continuous run of matching unknown boxes. Unresolved boxes stay solid and unclassified.
- Replay holds the front of a stationary vehicle through ambiguous headings. Sustained motion can correct it. [Pedestrians](../viewer/src/analysis/velocity.rs) face the way they walk. Replay hides people reported inside a vehicle and second boxes on it (`traffic_body::drop_doubles`). Live shows them all.
- Close signal heads facing the same way move apart with their posts so both indications remain visible. **Signals only** keeps the reported positions.

## Screenshots

[Replay fixes, screenshots and regression tests](../TODO.md)

- Requires `npx playwright install chromium-headless-shell`, and the site served by `npm run preview`.
- Timestamps accept fractional seconds. Use `--shots=3` to check for drift at each paused timestamp. Repeats wait 700 ms between captures and add a numbered suffix.
- Set the Hybrid slider with `--hybrid --imagery=50` (0–100).
- `--layers="Road relief,-Aerial imagery"` ticks or (with `-`) unticks Layers checkboxes.
- `--light=Day` (or `Dusk`, `Night`) replaces the light recorded with the drive.

```sh
mise exec -- node scripts/replay-frames.mjs http://localhost:4173/ public/examples/zurich.fsdv2 /tmp/frames --full --auto 23 26.079
```

- `--view` — camera (default `Car`). `--phone` — portrait, at 2× unless `--scale=1` asks for a quick draft. `--full` — full detail. `--auto` — automatic graphics API. `--idle` — play until Car mode's overlays fade (`ui/chrome.rs`).
- Compare the same timestamps in **3D map** (default), `--hybrid` and `--satellite` with separate output directories.
- `--google` takes a key from the environment variable `FSDVIZ_GOOGLE_TILES_KEY`. It waits for imagery and requires successful Google Maps satellite tiles. Any SWISSIMAGE or Esri imagery fails the run. Nearby frames can reuse tiles. With `--full`, check the Overture range count too. It should increase in mapped cities. Verify the buildings visually because the count includes directory reads.
- Car mode keeps its top live detail (`?pin-detail`). Without it, slow SwiftShader frames drop resolution.

## Video

- Install the tools once with `mise exec -- npx playwright install chromium-headless-shell ffmpeg`.
- [`replay-video.mjs`](../scripts/replay-video.mjs) plays from one time to another and saves a video, plus a contact sheet as `.jpg`. It takes the same view flags as the screenshots.
- It runs the playback path on a fake clock, so a slow software renderer drops no frames. Tiles in flight hold the next frame for up to 3 s.
- It lists the times where the picture changed most between two frames. Layers that pop in or out show up there.

```sh
mise exec -- node scripts/replay-video.mjs http://localhost:4173/ public/examples/zurich.fsdv2 /tmp/drive.webm 20 30 --auto --full --fps=10
```

## Car mode

- [`ui/car.rs`](../viewer/src/ui/car.rs) — replay's **Car** camera: `Scene.state` from the recorded gear and openings.
- The look is `Renderer::live` (live detail, lighting, no sky or grass; [real scenery](scenery.md) shows). `Frame::live_edge` marks a rolling live window, so car mode still seeks.
- Road relief's walls come from raised 3D road edges. Returns off tracked road users don't count ([`barriers.rs`](../viewer/src/analysis/barriers.rs)).
- A road user between the chase camera and the car loses its body and keeps its footprint. Live, **Signals only** and track inspection still draw it.
- Layers with look-specific GPU state drop it when the look switches (`Renderer::remove_painter`).
- With **Park assist** on, Reverse raises the camera behind the car over 0.9 s. A shift back to Drive pans forward for up to 10 s at a crawl. The camera lowers as speed rises from 8 to 14 km/h. Gear and speed determine the view on seek (`clearance::park_view`, `CameraRig::frame_park`).
- Drag rotates around the car’s centre. The preset keeps the road ahead in view as you turn. Zooming in brings the car to the middle of the screen.
- The recording car uses softer paint and glass reflections. A custom finish still sets paint colour, metallic and roughness.

## Forecast ribbon

- **Layers → APE path ribbon** shows the recorded forecast.
- Engaged FSD defaults to **Satin**, a broad blue gradient. Enable **Layers → Display → Thin FSD path (Thread)** for a narrow luminous line along the same trajectory.
- Manual forecasts stay grey in both styles. The dashboard and AP pane add arrows.

## Park assist

- **Layers → Sensors & parking → Park assist** (on by default) — [`analysis/clearance.rs`](../viewer/src/analysis/clearance.rs), drawn by [`layers/clearance.rs`](../viewer/src/render/layers/clearance.rs) and [`park.wgsl`](../viewer/src/render/shaders/park.wgsl).
- Full in Reverse, at 8 km/h or slower, or when speed is unknown. Between 8 and 32 km/h only the contour and zone washes show, fading out (firmware `rb_vel_fade_*_kph`).
- Contour: a ground line on a dark casing, with a 40 cm gradient fence over near returns. The colour follows the firmware's stops: red to 30 cm, orange 64–88 cm, white from 112 cm, faded past 3 m.
- Distances use the car's own per-point clearance from type 15 (`log.proximity_cm`). Without it they fall back to the model's bounds: rounded corners, mirrors 12 cm proud.
- Points with the firmware flag clear are drawn as grey dashes and never measured. The firmware hides them, but recordings flag real obstacles that way too.
- Ten zones around the body. A closing zone gets a wash over the space left between body and nearest return, deepening towards it and never crossing it: orange within 1.12 m, red-orange within 64 cm, red within 30 cm (pulsing with replay time). Clear zones draw nothing.
- The nearest return gets a marker and a distance in cm, on red with **STOP** at 30 cm or less. If a side obstacle is closest, the leading bumper can show a second distance on the opposite side within 1.12 m.
- Chips keep their screen size and draw over everything (`Painter::overlay`). Their text is the shared stroke font (`lettering.rs`) drawn as anti-aliased capsules.
- In Drive, **NO DATA**, **NO RETURNS** and **UNCONFIRMED** appear only during a slow forward correction after Reverse. During parking, **NO DATA** means the contour is absent or at least 0.5 s old. A pending read shows no stale distance or missing-data label. **NO RETURNS** means every point is at the horizon. Empty space never reads as clear. Measured warnings stay active in ordinary traffic.
- In Drive or Reverse, two 3 m guide lines run from the leading bumper corners, with ticks at 1 m and 2 m. They redden towards a bar where the body would first touch a confirmed return. It uses the same bicycle model and 12:1 steering ratio as the wheel rig.
- Firmware reference (2026.44.3.2): `libApVizGodot` `colorFromRubberbandPoint` and `cluster/rb_*`, `ap_visualization.zip` `bev_sdf_volume_shader`, and the `ParkAssistP2*` camera poses.
- Recording to try it on: `FSDVIZ_PARK_OUT=/tmp/park.fsdv2 cargo test parking_fixture -- --ignored` (in `viewer/`), then capture [screenshots](#screenshots) with `--view=Car`.

### Stationary objects

- At up to 8 km/h, [parking_objects.rs](../viewer/src/analysis/parking_objects.rs) groups repeated type 2 tracks by class and position around the car. Local poses align up to 20 s of reports across ID changes.
- A silhouette can survive a dropped track only while a matching contour remains visible with confirmation in the last 0.5 s. Moving or warning tracks take priority. An oversized box can be refitted to the observed edge. Heading and class are estimates.
- **Signals only** and track inspection show the original reports. Clearance and warnings always use the recorded evidence.

## Assets

- Terrain — [DHM25/200](https://www.swisstopo.admin.ch/en/height-model-dhm25-200m) © swisstopo.
- Façades — made with OpenAI image generation.
- Vehicles — based on [Mint's free 3D models](https://mint.gg/free-3d-models/category/cars) (CC0). Cabin, trailer and pedestrian — made for this project.
- Real buildings and aerial imagery — [sources and credits](scenery.md).
- [Poly Haven textures (CC0)](https://polyhaven.com/license): [Golden Gate Hills](https://polyhaven.com/a/golden_gate_hills) by Dimitrios Savva and Jarod Guest, [Kiara 8 Sunset](https://polyhaven.com/a/kiara_8_sunset) and [Kloppenheim 06](https://polyhaven.com/a/kloppenheim_06) by Greg Zaal, [Asphalt 02](https://polyhaven.com/a/asphalt_02) by Rob Tuytel, [Grass Ground](https://polyhaven.com/a/grass_ground) and [Leafy Grass](https://polyhaven.com/a/leafy_grass) by Charlotte Baglioni.

[Replay](replay.md) · [Performance](performance.md)
