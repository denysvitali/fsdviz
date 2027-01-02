# Viewer development

```sh
mise install && mise exec -- pnpm install --frozen-lockfile --ignore-scripts
mise exec -- pnpm run wasm    # viewer/ → viewer/pkg
mise exec -- pnpm run dev
```

- Checks: the commands in [`site.yml`](../.github/workflows/site.yml), with `mise exec --`.
- `viewer/` with `--features native` also builds `fsd-apviz`, the car's own renderer. [Car build](car.md).
- [Audit random five-second intervals](audit.md) for unstable curbs, possible building overlaps and crossing disagreements.

## Models

- [`scripts/models.mjs`](../scripts/models.mjs) (`pnpm run models`, or `pnpm run models sedan van`) makes every model here from pinned CC0 downloads. Wheels and hinges are named nodes. A second texture marks paint, glass and lamps, and the colour of a lens says when it lights.
- Road users always use these models. [`src/viewer.ts`](../src/viewer.ts) serves them to every page through `__FSDVIZ_TRAFFIC__`, and the native renderer has them built in.
- Police cars, ambulances, fire engines, school buses, garbage trucks, sweepers and loaders have models of their own, with Swiss liveries but no crests or logos. A `coat`, `livery` and `words` over one of the bodies make a new one. They are rare, so [`traffic.rs`](../viewer/src/render/layers/traffic.rs) fetches each (`Asset::SERVICE`) when its class turns up. A recording is read ahead for them, and never shows another vehicle that then turns into one. Live draws the nearest vehicle until the model is there. Beacons stay dark, and so do other cars' brake lamps: no message tells. Parked vehicles have all their lamps off.
- Two-wheelers, animals, trams, trains, trailers, carts, scooters, wheelchairs and strollers are [procedural](../viewer/src/render/layers/riders.rs), and so are [cones and the other obstacles](../viewer/src/render/layers/obstacles.rs). Things the car doesn't name are [plain grey stand-ins](signals.md#things-without-a-name).
- [Signs](../viewer/src/render/layers/plates.rs) are drawn from their class. Where the car reports a class without its text or number, grey bars stand for it.
- The Zurich demo shows every class of road user, object, sign, marking and light the car can report. A test compares it with the enums. Place new ones in [`scripts/zurich.mjs`](../scripts/zurich.mjs).
- [`render/assets.rs`](../viewer/src/render/assets.rs) asks the host for the recording car and the pedestrian by name through `__FSDVIZ_MODEL__`. With `firmware: true` it asks for the car's own model, which the host reads from `/usr/tesla/UI/assets/ap_visualization.zip` on the car. The native renderer gets it on stdin, and skips the vehicles its controller also sends (they may be empty). Never add those files here.
- **Use my own 3D model** ([`render/garage.rs`](../viewer/src/render/garage.rs)) — a visitor's `.glb`, up to 64 MB, kept in IndexedDB because local storage holds about 5 MB. It is scaled and turned to fit. Nodes named `Wheel_LF`, `Door_LF_Spatial` and so on move.
- `FSDVIZ_FIRMWARE_MODELS=<dir> cargo test -- --ignored firmware` checks the renderer against real firmware models.

## Graphics

- Browser preference — hardware WebGPU, WebGL2, software WebGPU.
- The WebAssembly uses SIMD ([`.cargo/config.toml`](../.cargo/config.toml)): Chrome 91, Firefox 89 or Safari 16.4 at least.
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

## How the map lies

How well a drive stands on the detailed map, second by second and in all, without a GPU and without a place or a date in the output: `(cd viewer && FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_MAPS=DIR mise exec -- cargo test --locked --features native --lib how_the_map_lies -- --ignored --nocapture)`. `FSDVIZ_MAPS_URL` with `FSDVIZ_MAPS_CACHE` takes the maps from a host. It takes about half as long as the drive.

## Whether it is the right road

A judge that shares no code with the viewer's matcher ([matching.rs](../viewer/src/ui/scene/rehearsal/matching.rs)): it matches the whole drive at once to the store's roads, later records included, and holds what the viewer shows each second against that, where it is at least 95 % sure. `(cd viewer && FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_MAPS=DIR mise exec -- cargo test --locked --features native --lib the_right_road -- --ignored --nocapture)`, maps as above. Without a drive it makes one up. **The score** is the share of sure seconds that show the map with the car on the right road, in the right direction and on the right storey, where one in a wrong lane counts half. `FSDVIZ_MATCHING=after.json` keeps the result, `FSDVIZ_MATCHING_BEFORE=before.json` prints before → after and fails if the score fell by half a point, and `FSDVIZ_MATCHING_TABLE=1` lists every second. The output has no places, names or dates.

## Replay timing

- During visible playback the Car camera can draw on every display refresh, including above 60 Hz. Repeated missed refreshes at 60 Hz lower resolution, on WebGPU only when the GPU caused them. Fewer pixels don't help a busy main thread. Live input and paused camera motion keep their 60 Hz limit.
- WebGPU replay prepares the next frame while the GPU draws the last (`InFlight` in [`pacing.rs`](../viewer/src/ui/pacing.rs)): up to three on their way, but never more than the GPU finishes in 40 ms. Slower GPUs get one at a time. If a completion never arrives, [replay switches to WebGL2](replay.md#check-playback-performance) on a fresh canvas. It keeps the decoded drive.
- A lost GPU also gets a fresh canvas (`Graphics` in [`pacing.rs`](../viewer/src/ui/pacing.rs)). Create filled buffers and copy images with the helpers in [`gpu.rs`](../viewer/src/render/gpu.rs): wgpu's own panic on a lost device, which freezes the page. `scripts/replay-recovery.mjs` crashes the GPU to check.
- During playback, the clock advances by at most 250 ms of wall time per rendered update, scaled by the playback rate. A slow render or a background tab could otherwise skip seconds of the recording.
- [Playback performance](replay.md#check-playback-performance) samples all passes of a frame with WebGPU timestamps or the WebGL2 submission with an elapsed query. Only one query can be pending. The overlay refreshes twice a second when frames arrive.
- **Default replay uses only reports up to the playhead.** The renderer sets `Frame::live_edge` for both the car and default replay. Layers use `Frame::seekable` to distinguish the file from the car. Check road changes in default replay or with `pnpm run capture`.
- [Sampling](../viewer/src/analysis/pose.rs) keeps the live car on the latest report. In Drive and Reverse, live and replay compare travel with measured speed over the preceding 360 ms to space out repeated positions. Yaw rate adjusts the heading over the same correction, capped in live at 20 ms of travel. GPS and raw inspection modes bypass the correction and buffer.
- Default replay draws local motion 56 ms behind the playhead and interpolates between received packets up to 100 ms apart. When a late packet interrupts buffered travel, replay resumes at the held pose and catches up at 1.6× playback speed. Regularly sparse and heading-only reports keep their original timing. Longer gaps restart on the new side. After either kind of delay, a recorder can deliver a queue of positions a fraction of a millisecond apart. Replay follows their recorded path at about 1.6× measured speed. Seeking and playing use the same bounded history.
- [Traffic](../viewer/src/analysis/track_motion.rs) uses the same time for continuous matches. The current packet determines membership and lights. **Signals only** keeps the raw reports.
- Replay steadies a parked vehicle well outside the driving corridor with up to half a second of its own recent positions, aligned by local motion. This adjustment is capped at 18 cm and 0.06 radians. It tapers to zero on approach. Signals, warnings and selection still use the reported box.
- **Layers → Display → Smooth with later data** (`Layer::Hindsight`, off by default) uses a shorter 24 ms buffer and may finish an interval with one later packet. It also [lays the road once](scenery.md#replay-backgrounds), registers the map by the whole drive and bridges traffic dropouts.
- With hindsight, replay bridges road users that drop out for less than a second and return, keeps their paint under a new ID and eases jumps ([`continuity.rs`](../viewer/src/analysis/continuity.rs)). Others fade out into their last report and in from their first, as do [signs and obstacles](../viewer/src/analysis/landmark_hold.rs). Without hindsight only [parked vehicles](../viewer/src/analysis/parking_objects.rs) stay after a dropout. They must have been at rest for over a second and can stay for up to five seconds unless their ID turns up elsewhere or something else stands there. A new, stationary vehicle well outside the driving corridor fades in over 0.6 s in replay. Nearby vehicles, moving traffic, signals and alerts appear immediately. Inspecting shows the reports.
- Outside **Signals only**, [class and size](../viewer/src/analysis/settle.rs) use the last two seconds of compatible reports. Unknown boxes abstain while a positive class is fresh. Replay can extend a confirmed bus model back up to three seconds through a continuous run of matching unknown boxes. Unresolved boxes stay solid and unclassified. In the live view a box blocking the camera eases out unless it carries an alert.
- Replay holds the front of a stationary vehicle through ambiguous headings. Sustained motion can correct it. A specific body style can survive a generic passenger-car label for up to eight seconds when the ID, position, dimensions and axis still agree. [Pedestrians](../viewer/src/analysis/velocity.rs) face the way they walk. Every reported road user is drawn, also one inside another. In replay one in the camera's way turns see-through, never invisible.
- Close signal heads facing the same way move apart with their posts so both indications remain visible. **Signals only** keeps the reported positions.

## Capture the car view

Run `mise install` and `mise exec -- pnpm install --frozen-lockfile --ignore-scripts` once. The [CLI](../scripts/capture.mjs) builds its own viewer and installs Playwright's Chromium and video encoder as needed. No web server or API key is required. Only front-camera comparisons need a system FFmpeg with H.264 support.

```sh
# Nine PNGs spaced across the file
mise exec -- pnpm run capture /path/to/drive.fsdv2
# Each timestamped front-camera snapshot with the matching car view
mise exec -- pnpm run capture /path/to/drive.fsdv2 --roadcam /path/to/snapshots.mp4
# Specific stills, a short clip, camera comparisons and reference links
mise exec -- pnpm run capture public/examples/zurich.fsdv2 --at 20,22.75,25 --video 20:25 --streetview --links
# Inspect the driven bend from above, using only open vector tiles for rendering
mise exec -- pnpm run capture public/examples/zurich.fsdv2 --at 30,32 --background osm --path driven --streetview --links
# A smaller offline video
mise exec -- pnpm run capture public/examples/zurich.fsdv2 --video all --fps 5 --size 360x544 --offline
mise exec -- pnpm run capture --help
```

- Open the printed **index.html**. Click a still for full size. Choose **Seek** beside a still or click a video thumbnail to pause at that time. Step with ← and →. Append `#t=23.5` to the review URL to open at that recording time. The largest changes in different parts of the clip are useful places to look for a jump. **sheet.jpg** samples up to 16 shots. **clip.webm** is silent VP9. Timestamps are seconds from the first record.
- `--roadcam` uses the UTC clock in each RoadSnapshots MP4 fragment (`prft`) to select every overlapping frame. It enables offline rendering and defaults to the map. The viewer keeps advancing through long gaps between pictures to preserve registration and camera history. Add `--at 0` to start at the beginning of the log, or other times for extra stills. Click a front-camera picture and use ← and → to compare consecutive pairs. Ordinary constant-rate video lacks these per-picture clocks. Keep the export private, including the decoded images.
- `--at` accepts a comma-separated list of seconds and can be repeated. `--video 20:25` includes 20 and stops before 25. Video defaults to 10 fps at 714 × 1080. Software rendering can be much slower than playback. Try a few stills first.
- `--view car` uses the dashboard camera. `--view overview` looks down into a turn. Both draw the car's forecast as it was known at the time.
- For an overview with a longer curve, `--path driven` shows the actual path in a **labeled replay**. A separate reader uses at most the next 12 seconds of local poses and stops the ribbon at 36 m, a change of direction or a gap. The other layers still see only the current and earlier records. Without local poses the replay is labeled **no path**.
- Choose `--background satellite` (the car default), `map`, `hybrid` or `osm`. `map` uses no aerial imagery. `osm` is the same map without Overture: the only scenery service it contacts is [OpenFreeMap](https://openfreemap.org/), and Mapterhorn with `--hills`. The comparison options are independent. See [what comes from each source](scenery.md#the-live-road).
- The display switch isn't in the log. The CLI estimates night when the sun is more than 3° below the horizon, otherwise day. It uses the first block's first fix for the startup theme. Override with `--day` or `--night`.
- `--detail` pins one of the [AP lighting levels](../viewer/src/render/quality.rs) at the chosen resolution. `full` is the default. `compact` reduces shadow and scenery detail. `unshadowed` keeps nearby scenery only on Map and Hybrid. `fast` reproduces the software-renderer setting without online scenery. This setting is independent of `--streetview`.
- The [capture driver](../viewer/src/ui/scene/capture.rs) feeds checksummed FSDLOG v2 records through the car's live window up to each requested timestamp. It advances the camera, models and map for up to 2.4 s before each isolated shot. It waits for traffic models and surface paint to decode before advancing. Chromium uses public models and the native pane's scenery settings. Firmware assets, automatic changes of resolution and lighting, host input and network timing can differ.
- **Privacy** — the input stays local. The default destination is a fresh private temporary folder. Use `--out` for an empty directory outside the checkout. Keep all exports private. Online scenery requests reveal the area to tile providers. `--offline` disables them. Installing dependencies the first time can still require a network connection.
- **Side-by-side comparison** — `--streetview` runs the [Street View utility](#street-view-comparison) with Go (via mise if needed). It sends each still's position to Google and aims the camera along the registered local heading where reliable, using GPS course otherwise. Video-only captures sample up to 12 thumbnails. Click a Street View image to enlarge the pair. Use ← and → to browse the saved pairs and Esc to return to the same video frame. Check the camera offset, nearby side streets and the age of the imagery before treating a mismatch as a rendering error. Missing headings, no coverage within 25 m or requests that fail leave the capture intact. This option is incompatible with `--offline`.
- **Reference imagery** — `--links` writes GPS coordinates for stills and video frames into the local review page. **Compare satellite** pauses on the selected frame and requests the surrounding imagery from Esri. The blue dot marks the raw GPS fix. The white line points along the heading used for Street View, even with **North up** selected. With both flags the same dialog includes the downloaded Street View photo and marks its camera with an orange ring when in view. **Look around in Google Maps** opens that panorama so you can inspect the other side of the road. **Wider view** includes the next junction. In Switzerland select **SWISSIMAGE** for a closer look (about 10 cm per pixel). This requests tiles from swisstopo for the open comparison. The review makes no map requests until you ask. The [Street View and satellite links](https://developers.google.com/maps/documentation/urls/get-started) open the position in Google Maps. Frames without a recent fix have no links.

## Screenshots

[Replay fixes, screenshots and regression tests](../TODO.md)

Run the phone check from the repo root after setup.

```sh
mise exec -- pnpm run check:phone
```

The check installs headless Chromium if needed, rebuilds wasm and the site, then starts a local preview. It stops the server after capture. Inspect the four PNGs in the printed temporary directory. Compare `zoom-0/` and `zoom-4/` at 23 and 26.079 seconds. Both use the Zurich demo, 3D map and Car camera at 432 × 812. The script checks that Chromium selected WebGL2 and reports page and shader errors. Look for misplaced roads, missing models and clipped controls.

Online scenery can load after the first frame. If buildings are missing, repeat the capture with `--shots=3` in the custom command below to check for late tiles.

To repeat the same check without rebuilding, run `mise exec -- node scripts/check-phone.mjs` while `dist/` is current.

For custom frames, serve the built site with `mise exec -- pnpm run preview --port 4173 --strictPort`. In a second terminal, choose a fresh directory for each view to avoid overwriting earlier frames.

```sh
frames=$(mktemp -d) && mise exec -- node scripts/replay-frames.mjs http://localhost:4173/ \
  public/examples/zurich.fsdv2 "$frames" --phone --scale=1 --full --auto --zoom=4 23 26.079
```

- Timestamps accept fractional seconds. Use `--shots=3` to check for drift at each paused timestamp. Repeats wait 700 ms between captures and add a numbered suffix.
- Set the Hybrid slider with `--hybrid --imagery=50` (0–100).
- `--layers="Road relief,-Aerial imagery"` ticks or (with `-`) unticks Layers checkboxes.
- `--light=Day` (or `Dusk`, `Night`) replaces the light recorded with the drive.
- `--weather=Rain` (or `Sun`, `Snow`) replaces the weather of the drive. `pnpm run capture` takes `--weather rain`.
- `--view` — camera (default `Car`). `--zoom=4` resets the preset and zooms out four steps after each seek. `--phone` — portrait, at 2× unless `--scale=1` asks for a quick draft. `--full` — full detail. `--auto` — automatic graphics API. `--idle` — play until Car mode's overlays fade (`ui/chrome.rs`).
- Before taking a screenshot or starting a video, the scripts wait for 30 frames with no rendering or outstanding page requests. A warning after 90 seconds means the scene may still be loading.
- Compare the same timestamps in **3D map** (default), `--hybrid` and `--satellite` with separate output directories.
- `--google` (with `--hybrid` or `--satellite`) takes a key from the environment variable `FSDVIZ_GOOGLE_TILES_KEY`. It waits for imagery and requires successful Google Maps satellite tiles. Any SWISSIMAGE or Esri imagery fails the run. Nearby frames can reuse tiles. With `--full`, check the Overture range count too. It should increase in mapped cities. Verify the buildings visually because the count includes directory reads.
- Car mode keeps its top live detail (`?pin-detail`). Without it, slow SwiftShader frames drop resolution.

## Video

- Install the tools once with `mise exec -- pnpm exec playwright install chromium-headless-shell ffmpeg`.
- [`replay-video.mjs`](../scripts/replay-video.mjs) plays from one time to another and saves a video, plus a contact sheet as `.jpg`. It takes the same view flags as the screenshots.
- It runs the playback path on a fake clock, so a slow software renderer drops no frames. Tiles in flight hold the next frame for up to 3 s.
- It lists the times where the picture changed most between two frames. Layers that pop in or out show up there.

```sh
mise exec -- node scripts/replay-video.mjs http://localhost:4173/ public/examples/zurich.fsdv2 /tmp/drive.webm 20 30 --auto --full --fps=10
```

## Car mode

- [`ui/car.rs`](../viewer/src/ui/car.rs) — replay's **Car** camera: `Scene.state` from the recorded gear and openings.
- The look is `Renderer::live` with live detail, lighting and [real scenery](scenery.md). Car mode still seeks in a recording.
- Road relief's walls come from the [roadside memory](scenery.md#roadside-memory).
- In a replay a road user, sign or traffic light between the camera and the car turns to glass, its shadow too, and is gone before the camera is inside it ([`sight.rs`](../viewer/src/render/sight.rs)). Live, **Signals only** and track inspection still draw it. Fading models and hedges cast a full-size shadow with partial coverage in the depth map. Draw fading hedges after the ground so their depth cannot punch a hole through it.
- Leaves of the map's trees that hide the planned path open by 80 %, up to 40 m ahead and 4 m to each side (`parted` in [common.wgsl](https://github.com/denysvitali/many-town/blob/main/crates/map-render/src/shaders/common.wgsl)). Trunks and houses stay, and so does everything in the Driver view.
- Layers with look-specific GPU state drop it when the look switches (`Renderer::remove_painter`).
- With **Park assist** on, Reverse raises the camera behind the car over 0.9 s. A shift back to Drive pans forward. After 150 ms above 8 km/h or 10 s of crawling, the camera lowers once over 2.25 s. [Gear and speed history](../viewer/src/analysis/clearance.rs) give the same framing on a seek. Changing the framing preserves a manual rotation, tilt and zoom.
- **Junctions** — the live Follow view and the web page's Car camera pull out for a crossing or roundabout ahead, high enough to show all of it with the mouths of its roads, and come back after it. [`junctions.rs`](../viewer/src/render/layers/street_map/junctions.rs) finds them on the map: public roads that meet on our level, never driveways, paths, slip roads that merge or roads on a bridge. The road we meet decides how far. A small side street gets very little, and nothing happens at motorway speed. Neighbours within 45 m count as one, and the camera stays out between those less than 50 m apart. [`camera/junction.rs`](../viewer/src/render/camera/junction.rs) works out what it wants ten times a second of the drive from the poses and speeds up to then, and averages that over 3.2 s, so a seek gives the same view. It keeps a manual rotation, tilt and zoom, and gives way to parking. Without map tiles, or with reduced motion on the page, it stays as it is.
- Drag rotates around the car’s centre. The camera stays above roofs. Zooming in brings the car to the middle of the screen. A critically damped response follows the gesture ([`Lag`](../viewer/src/render/camera.rs)). On the road the return starts 3 s after release while driving and takes at least 2 s. Wide rotations take longer so the return stays below 60°/s. When leaving a parking manoeuvre, a drag toward the horizon counts towards the descent. Reduced motion disables the opening glide, turn anticipation and this automatic return in web replay.
- In web replay the Car camera averages local heading over the previous 320 ms and looks a little into a turn. A time gap restarts the average. Dragging still rotates the camera independently. The car [rides on its springs](../viewer/src/analysis/ride.rs) with the recorded accelerations, climbing a reported speed bump one axle at a time. The live pane omits both effects.
- Road users take an illustrative colour per ID from the palette of their class (`Palette` in `uniforms.rs`). **Signals only** and the car's pane use greys.
- The recording car uses softer paint and glass reflections than live traffic. A custom finish still sets paint colour, metallic and roughness.

## Forecast ribbon

- **Layers → APE path ribbon** shows the recorded forecast. Each plan covers the next 2.8 s. The car can swap between driving on and stopping several times a second, and the ribbon shortens and grows with it.
- On the page the strip spans the car's width and fades towards the endpoint. With an engaged, moving plan in Drive or Reverse, it traces the leading bumper along the recorded headings. It describes the plan and makes no claim about collision clearance. Amber shows planned braking. The strip climbs speed bumps in its way.
- Diagonal hatching flags a disagreement in the replay. [The check](../viewer/src/render/layers/ribbon/overlap.rs) compares successive bumper sections with the same wall panels being drawn, up to 16 m along the plan. It skips kerbs, edge brushes and spans shorter than 18 cm. **Plan crosses estimated wall** follows after 160 ms of disagreement during continuous playback, or immediately on inspection. This is a display diagnostic. **Park assist** still uses proximity returns, and recorded traffic warnings take priority.
- A bracket marks an explicit control target or a reported lead directly ahead. The estimated bumper gap uses the portion of its rear edge in front of our car. A closest-in-path flag on a vehicle parked sideways remains visible in the track inspector.
- The dashboard and AP pane draw the narrower **Satin** gradient with arrows, as Tesla does. **Layers → Display → Thin FSD path (Thread)** is a narrow luminous line along the same trajectory.
- Manual forecasts stay grey in every style. No message says how sure the car is of its plan, so nothing suggests it.

## Park assist

- **Layers → Sensors & parking → Park assist** (on by default) — [`analysis/clearance.rs`](../viewer/src/analysis/clearance.rs), drawn by [`layers/clearance.rs`](../viewer/src/render/layers/clearance.rs) and [`park.wgsl`](../viewer/src/render/shaders/park.wgsl).
- Full in Reverse, at 8 km/h or slower, or when speed is unknown. From there only the zone washes show, gone by 12 km/h. The firmware fades them until 32 (`rb_vel_fade_*_kph`), but without their distances they read as smeared road paint.
- The contour has a dark casing and a translucent band over confirmed returns. It rises from 16 cm to 52 cm as clearance shrinks. Its height indicates proximity. The colour follows the firmware's stops: red to 30 cm, orange 64–88 cm, white from 112 cm, faded past 3 m.
- Distances use the car's own per-point clearance from type 15 (`log.proximity_cm`). Without it they fall back to the model's bounds: rounded corners, mirrors 12 cm proud.
- The contour shows only while reversing, parked or correcting after Reverse. In ordinary traffic it would read as road paint, and the washes warn without it.
- Points with the firmware flag clear are drawn as grey dashes, only then, and never measured. The firmware hides them, but recordings flag real obstacles that way too.
- Ten zones around the body. A closing zone gets a wash over the space left between body and nearest return, deepening towards it and never crossing it: orange within 1.12 m, red-orange within 64 cm, red within 30 cm (pulsing with replay time). Clear zones draw nothing.
- The nearest return gets a marker and a distance in cm, on red with **STOP** at 30 cm or less. If a side obstacle is closest, the leading bumper can show a second distance on the opposite side within 1.12 m.
- Chips keep their screen size, shrink with the car once zoomed out, and draw over everything (`Painter::overlay`). Their text is the shared stroke font (`lettering.rs`) drawn as anti-aliased capsules.
- In Drive, **NO DATA** and **UNCONFIRMED** appear only during a slow forward correction after Reverse. During parking, **NO DATA** means the contour is absent or at least 0.5 s old. A pending read shows no stale distance or missing-data label. With every point at the horizon there is no label. Recordings show that beside real obstacles too, so nothing may call it clear. Measured warnings stay active in ordinary traffic. In the live Follow view these messages sit by the trailing bumper to keep the path visible. Distance and stop markers stay at the obstacle.
- When the recorded bumper path is showing, the steering guides appear only for a predicted contact with a confirmed return. Otherwise, in Drive or Reverse, two 3 m guide lines run from the leading bumper corners, with ticks at 1 m and 2 m. They redden towards a bar where the body would first touch a confirmed return. It uses the same bicycle model and 12:1 steering ratio as the wheel rig.
- Replay shows **Clearance unknown** with Park assist on in Reverse or in Drive up to 8 km/h when there is no fresh confirmed proximity segment. A warning reported by the vehicle takes priority. Proximity data can be partial. Map and roadside meshes never supply a warning or an all-clear.
- Firmware reference (2026.44.3.2): `libApVizGodot` `colorFromRubberbandPoint` and `cluster/rb_*`, `ap_visualization.zip` `bev_sdf_volume_shader`, and the `ParkAssistP2*` camera poses.
- Recording to try it on: `FSDVIZ_PARK_OUT=/tmp/park.fsdv2 cargo test parking_fixture -- --ignored` (in `viewer/`), then capture [screenshots](#screenshots) with `--view=Car`.

### Stationary objects

- At up to 8 km/h, [parking_objects.rs](../viewer/src/analysis/parking_objects.rs) groups repeated type 2 tracks by class and position around the car. Local poses align up to 20 s of reports across ID changes.
- A silhouette can survive a dropped track only while a matching contour remains visible with confirmation in the last 0.5 s. Moving or warning tracks take priority. An oversized box can be refitted to the observed edge. Heading and class are estimates.
- **Signals only** and track inspection show the original reports. Clearance and warnings always use the recorded evidence.

## Assets

- Terrain — [DHM25/200](https://www.swisstopo.admin.ch/en/height-model-dhm25-200m) © swisstopo.
- Road paint — [swissBOUNDARIES3D](https://www.swisstopo.admin.ch/en/landscape-model-swissboundaries3d) © swisstopo.
- Driving side — [Natural Earth map units](https://www.naturalearthdata.com/downloads/10m-cultural-vectors/10m-admin-0-details/). See [scenery](scenery.md#the-live-road) for the regional defaults.
- Façades and illustrative [shop interiors](https://github.com/denysvitali/many-town/blob/main/assets/landscape/shops.webp) — made with OpenAI image generation.
- Vehicles — based on [Mint's free 3D models](https://mint.gg/free-3d-models/category/cars) (CC0). Cabin, trailer, liveries, bodywork, loader, sweeper and pedestrian — made for this project.
- Real buildings and aerial imagery — [sources and credits](scenery.md).
- [Poly Haven textures (CC0)](https://polyhaven.com/license): [Golden Gate Hills](https://polyhaven.com/a/golden_gate_hills) by Dimitrios Savva and Jarod Guest, [Kiara 8 Sunset](https://polyhaven.com/a/kiara_8_sunset) and [Kloppenheim 06](https://polyhaven.com/a/kloppenheim_06) by Greg Zaal, [Asphalt 02](https://polyhaven.com/a/asphalt_02) by Rob Tuytel, [Grass Ground](https://polyhaven.com/a/grass_ground) and [Leafy Grass](https://polyhaven.com/a/leafy_grass) by Charlotte Baglioni.
- [Aerial Asphalt 01](https://polyhaven.com/a/aerial_asphalt_01) from Poly Haven, [Grass 006](https://ambientcg.com/view?id=Grass006) and [Ground 059](https://ambientcg.com/view?id=Ground059) from ambientCG (CC0).
- [Map surface scans](https://github.com/denysvitali/many-town/blob/main/docs/maps.md#how-it-is-drawn) from Poly Haven (CC0) include [Wood Textured Concrete](https://polyhaven.com/a/wood_textured_concrete) by Dimitrios Savva, [Brushed Concrete 2](https://polyhaven.com/a/brushed_concrete_2) by Dimitrios Savva and Dario Barresi and [Painted Plaster Wall](https://polyhaven.com/a/painted_plaster_wall) by Amal Kumar.

[Replay](replay.md) · [Map service](map-service.md) · [Performance](performance.md)
