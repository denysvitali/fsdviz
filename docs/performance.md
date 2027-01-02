# Performance

## Profile live input on a workstation

From `viewer/`, point `FSDVIZ_FSDLOG` at a recording outside the repo.

```sh
FSDVIZ_FSDLOG=/tmp/drive.fsdv2 mise exec -- cargo test --locked --lib --features native \
  --config 'profile.test.package.ruzstd.opt-level=3' \
  --config 'profile.test.package.crc32fast.opt-level=3' \
  --config 'profile.test.package.fsd-viewer.opt-level=3' \
  --config 'profile.test.package.fsd-viewer.overflow-checks=false' \
  benchmark_live_cpu -- --ignored --nocapture
```

- Tests check every sum for overflow unless told not to. That keeps loops out of vectors which are in them in the car.
- Compare three runs per clip. The test feeds 4 ms batches into the rolling live window and samples up to 1,800 frames at 60 Hz.
- Decode includes record checksums and window rollover. File reads and archive decompression are excluded.
- Layer timings cover poses, traffic, parking reconstruction and held landmarks. Counts total bodies, signs and obstacles across frames. Heap samples cover the current log every 30 frames.
- Use `live_window_parity` in place of `benchmark_live_cpu` to compare each rollover with the recording decoded up to the same record, including map registration and parking camera position. This matters for cones and posts, whose class in replay can depend on later reports. The test keeps the decoded history in memory.

`benchmark_live_frames` in place of `benchmark_live_cpu` plays the recording through every layer of the pane on a device that draws nothing. It lists each [stage](#trace-a-frame) with its mean, its longest frame and its part in the slowest hundredth of the frames, and the stages behind each frame over 16 ms. The car's processor takes several times as long.

- `FSDVIZ_START=300 FSDVIZ_SECONDS=60` picks the part, `FSDVIZ_LOOK=map` the map. Its tiles are synthetic: nothing asks for the area of the drive. `FSDVIZ_TILES=DIR` lays a city under any drive instead: a square of downloaded OpenFreeMap tiles named `14-X-Y.pbf`, e.g. 7 by 7 around central Zurich.
- It leaves out the driver and the GPU. `present` in the [car's counters](car.md#counters) shows those.

`benchmark_plans` in its place times planning the overpasses over each road bridge of `FSDVIZ_TILES`. The car does that every 90 metres, within a frame. Its digest covers every deck and the land below, so it must stay the same after an optimization.

## Profile replay on a workstation

From `viewer/`, use a local recording outside the repo.

```sh
FSDVIZ_FSDLOG=/tmp/drive.fsdv2 mise exec -- cargo test --locked --lib \
  --config 'profile.test.package."*".opt-level=3' \
  --config 'profile.test.package.fsd-viewer.opt-level=3' \
  --config 'profile.test.package.fsd-viewer.overflow-checks=false' \
  benchmark_streaming_timeline -- --ignored --nocapture
```

- Compare medians on the same file and machine. Decode excludes file reads. The benchmark refreshes the timeline after each 256 KiB read that adds records.
- Traffic time covers track smoothing, wheel travel and body selection at each recorded packet. For GPU timings use [browser replay](viewer.md#screenshots).
- `laid_cost` in place of `benchmark_streaming_timeline` times laying the road for every frame of a whole replay, best of three runs. WebAssembly takes about twice as long.
- The streaming reader reuses its Zstd decoder and borrows records from each expanded block. The block CRC covers every record, so record CRCs are only checked on live input and on packets read again from the file.
- Optimize every dependency as shown. With only `ruzstd` and the viewer optimized, a recording full of parking scans measured 21 s instead of 4 s.
- Journey highlights and light intervals resume from their last samples. The speed chart reuses group peaks only when the entire group fits one bin.

## Measure standalone frames

On Linux with X11 and EGL, build the native binary and use the local benchmark launcher. It opens a hidden window and supplies the generated car and pedestrian. With no recording the viewer animates eight vehicles. The benchmark runs without the controller or map service.

```sh
mise exec -- cargo build --locked --manifest-path viewer/Cargo.toml --profile apviz --features native --bin fsd-apviz
python3 scripts/benchmark-native.py
python3 scripts/benchmark-native.py --width 480 --height 720 --start 30 /tmp/drive.fsdv2
```

- Use `--night` for night lighting and `--binary PATH` to compare builds. Supply at least 20 seconds of continuous observations after the starting offset. The launcher streams the file through stdin.
- After four seconds of warm-up the viewer measures 15 seconds of playback, including decode, pacing and a final GPU drain. Divide `frames` by `seconds` for mean FPS. Check `slowest` (fewest frames in a rolling second) and `p95_ms` against the live clock's 60 Hz target.
- Native quality decisions count the wait for the next display slot and the yield to QtCar after slow draws. On hardware, Drive steps down when the trimmed average exceeds 17.17 ms over 24 frames. A single hitch is ignored. It waits for five windows under 15 ms before trying more detail, sooner below 13 ms. Failed attempts back off.
- Compare `smallest`, `native` (frames at window resolution) and `full` (those with full lighting) to spot adaptive quality changes. Check `adapter` and `software` before comparing machines. Xvfb with llvmpipe measures software rendering.

## Measure browser frames

Serve a build with `pnpm run preview`, then play a recording in Car mode at full detail.

```sh
node scripts/benchmark-frames.mjs http://localhost:4173/ public/examples/zurich.fsdv2 100 15
node scripts/benchmark-frames.mjs http://localhost:4173/ public/examples/zurich.fsdv2 100 15 --hybrid --hz=120
node scripts/benchmark-frames.mjs http://localhost:4173/ public/examples/zurich.fsdv2 100 15 --hybrid --realtime
node scripts/benchmark-frames.mjs http://localhost:4173/ public/examples/zurich.fsdv2 100 15 "--layers=Real ground height"
```

- The two numbers are the start and length in seconds. Each run uses a 360 × 560 portrait viewport and pins the detail level. Use `--fast` to test Fast rendering.
- By default the script clocks main-thread animation callbacks at a virtual 60 Hz. `--hz=N` simulates another refresh rate. The script counts WebGL calls, draws, vertex or index counts including instances, and uploads per callback, then drops those calls and hides the page, whose panels a software GPU would paint on every core. Compare `frames` with `callbacks` to spot skipped draws. Virtual playback measures CPU work only.
- On a shared machine, repeat both virtual runs with `--thread-time`. Chromium's trace timestamps count CPU time inside the callbacks and exclude time waiting for a core. This also changes the clock for the timing thresholds. Use the default clock for the CI check and `--realtime` for visible hitches.
- `--realtime` runs the WebGL calls and reports the renderer, FPS, intervals between browser frames containing draws and the average draws and vertices or indices per submitted frame. This includes stalls between frames. It cannot measure the final display scanout. SwiftShader runs on the CPU. Check [the playback overlay](replay.md#check-playback-performance) on the target hardware too.
- At 60 Hz each frame has 16.67 ms. At 90 Hz it has 11.11 ms and at 120 Hz, 8.33 ms. Compare `p95Ms` and `p99Ms` with the interval for the target display. The `over8Ms` and `over16Ms` counters always use 8 ms and 16.67 ms.
- `usage` samples CPU and resident memory twice a second during playback, for the page with its workers and for the GPU process. CPU is relative to the time played: 100% is one core. The GPU process reports CPU only with `--realtime`. A growing `endMB` over a long clip hints at a leak. `--max-mb=N` fails a run when the page's `heldMB` is above it: what three samples in a row reach, as garbage lifts single ones. CI allows 500.
- `wasmMB` is the main WebAssembly instance’s allocated memory at the end of the run, in MiB. This includes space freed for reuse and excludes workers and the GPU. The memory limit applies to the page’s resident size.
- WebGL2 copies upload bytes during `submit`. [The viewer](../viewer/src/render/gpu.rs) lets wgpu reuse that staging memory immediately so successive tile parts and mip chains fit in the same space. Keep mapped readbacks and queue completion callbacks on WebGPU. WebGL2 uses its own timer query to check GPU progress.
- Check that `mapTiles` is positive. Without network access the map costs nothing. Compare the same clip, mode and renderer across runs and check that similar amounts of scenery loaded.
- Hitches matter more than the mean: a few slow frames in a row lower the detail. `--max-p95=MS` and `--max=MS` fail a run above a limit.
- `slowestFps` is the rate that the slowest second's worth of consecutive frames could sustain. `--min-fps=N` fails a run below it. CI requires 60 on the demo ([`site.yml`](../.github/workflows/site.yml)). Its runners have no GPU, so this catches slow CPU work per frame but not slow shaders or overdraw. Check those with `--realtime` on real hardware.
- `--zoom=4` scrolls the camera out. `--tiles=DIR` keeps the map tiles in a folder, so later runs load the same ones.
- The page is told of a real GPU, so it starts in Full like a phone's and compiles its shaders once.
- `load` holds the time until the page is ready, then from choosing the recording to its first frame and to the end of loading. `load.drawnFrames` counts how often the scene drew during that interval. Compare it on a large file at a similar read speed.
- `--idle=5` measures five more seconds paused after warm-up. Check `idle.drawnFrames` and `idle.usage.page.cpuPercent` once assets have arrived. In virtual playback `idle.resumeWrites` counts WebGL buffer updates through the first drawing callback. Compare the same scene with two different waits to catch uploads accumulating while the picture is still.
- `seek` is the main-thread time of a jump on the paused timeline until the picture settles, over three jumps within the clip, and the longest frame of any.
- `--stages` lists the time in each [stage of a frame](#trace-a-frame), on average and at worst. It adds a little time to every frame, so leave it out when checking limits.
- `--profile` lists the costliest functions and WebGL calls, first per frame, then for the slow frames alone. Averages hide what causes a hitch. For function names, build without `wasm-opt` (last line of [`wasm.mjs`](../scripts/wasm.mjs)).

## Check memory while opening a file

- Add `--load-memory` to sample the browser renderer's resident memory every 200 ms during open. Compare `load.peakMB` on a long recording. `wasmMB` misses buffers waiting for garbage collection. The [reader](../viewer/src/ui/view/load.rs) can release a whole local file slice or a worker reply after copying it. Streams can reuse their buffers. A host decoder opts into this only with `transfersOutput: true` on its expansion function.
- Try **Cache locally** separately. Open the same file twice and check for **Saved replay cache** followed by **Restored cached replay**. Compare the timeline and seek near both ends. The [cache](../viewer/src/log/archive.rs) keeps each page under 64 MiB by splitting large point clouds at chunk boundaries. Preserve partial chunks because point indices include gaps. Uncheck the option afterwards to clear the stored copy.

## Compare two builds in CI

[`performance.yml`](../.github/workflows/performance.yml) times every push that changes the viewer against the commit before it. For any two commits, run it by hand: `gh workflow run performance.yml -f base=COMMIT -f head=COMMIT`.

- Small losses add up. [`performance-total.yml`](../.github/workflows/performance-total.yml) compares main with a fixed reference once a day, by hand, and whenever that file changes. It never fails. Both builds play today's demo, so what it counts is the code, not a busier recording.
- Read the tables in the `report` job, in its summary or its log. The `performance` artifact holds every run as JSON.
- Each scenario gets a runner of its own, where [`benchmark-compare.mjs`](../scripts/benchmark-compare.mjs) alternates between the two builds, six runs each after one that doesn't count. Runners differ, so compare base with head and never two reports.
- 🔺 and 🟢 mark medians whose ranges don't overlap. Anything else is noise. The run fails only when such a change also exceeds the limit in `METRICS`. Raise no limit to get past it: say in the commit what the cost buys. Undoing a saving trips it too.
- The builds share the map tiles, kept from the first run, so they draw the same map. The report warns when they didn't.
- The warm-up checks both builds for frame tracing. If either predates it, both run without the extra timing calls and the report omits the stages.
- Draws, vertices, GL calls and uploads hardly vary between runs. They show a change long before the milliseconds do.
- **3D map on a software GPU** draws every frame with SwiftShader. It follows the length of a shader and the pixels drawn, and doesn't tell the speed on a real GPU.
- **In a wood** is a more open stretch with `--wooded`: made-up tree heights over the whole map. The demo passes few trees, and leaves cost the most where they fill the screen.

The same comparison on your machine, with two copies of `dist`:

```sh
node scripts/benchmark-compare.mjs /tmp/before dist /tmp/map.json --scenario=map
node scripts/benchmark-compare.mjs --report /tmp/map.json
```

## Count GPU work

```sh
node scripts/gpu-census.mjs http://localhost:4173/ public/examples/zurich.fsdv2 --phone --scale=0.5 --full 30
```

- For one played frame, [`gpu-census.mjs`](../scripts/gpu-census.mjs) lists every shader program in each pass with its draws, vertices, shaded area in screens and length, and how many texture reads and `cloud_hash` calls a pixel really makes. Branches it doesn't take don't count. Naga drops the names of entry points: the last column shows what the vertex and the fragment stage call.
- The first line sums the scene pass per pixel of the screen. `overdraw` is the area it shades, in screens. Hidden and discarded pixels don't count: `run` adds the discarded ones, at most, since leaves of one draw also hide each other. `--cards` draws those one by one and counts exactly, in a minute or two per frame. The counts hold for any GPU, unlike SwiftShader's timings. They say nothing about milliseconds.
- It takes the view flags of `replay-frames.mjs` and enables full detail for the multisampled scene pass. Compare builds at the same second, near and with `--zoom=4`. Each seek resets the requested zoom and waits for pending draws and downloads. `--json=FILE` saves the numbers.

## Trace a frame

[`trace.rs`](../viewer/src/render/trace.rs) times every scene layer and the renderer's own steps: `instances`, `acquire`, `cull`, `encode` and `submit`. `street map` is the part of `buildings` that draws the next map, `overpasses` plans bridges, tunnels and the land below them, `house tiles` takes in map tiles, `house meshes` builds them, `house scans` holds them against the road scans, and `walls` and `facades` fit them to the road. `scene` and `player` hold what is left around the layers. Wrap other work in `trace::span("name")`. Stages count their own time without the spans inside them, so they add up to the frame.

- **In the viewer** — the [playback overlay](replay.md#check-playback-performance) names the stage behind a frame that missed 60 Hz.
- **In the console** — `traceFrames(true)`, then `JSON.parse(takeTrace())` for the milliseconds since the last call.
- **In Chromium's Performance panel** — `traceFrames(true)` in the console, then record. The spans show in the **fsdviz** track.

## Keep frames short

- Cull the camera and sun passes separately. Offscreen cars and buildings can cast visible shadows. Bounds include spinning tyres, moving building parts, raised ground and land below bridges. Keep neighbouring building draws together across short gaps in the index buffer.
- If every visible road user of one model casts a shadow, [upload those instances once](../viewer/src/render/layers/traffic.rs) and append the offscreen casters. Keep the same ranges across the body and all its axles.
- Keep mapped paint in blend order. [Cull consecutive runs](../viewer/src/render/layers/street_paint.rs) against the endpoint distance in `vs_street` before submitting them. Bridge short gaps to limit the number of draws.
- Draw what hides others first. Buildings nearer than the fade go before the ground and the sky (`Look` in [buildings_gpu.rs](../viewer/src/render/layers/buildings_gpu.rs)), whose shaders cost the most per pixel. Only what blends has to wait for them.
- Fit quads to what their shader keeps, since every discarded pixel ran it too. A spray of leaves has [a quad of its own shape](../viewer/src/render/shaders/canopy.wgsl). Trunks come after the leaves that hide them, narrow up to the first fork.
- Generated vehicle shells share vertices between two index lists. The sun pass uses the simpler silhouette, also for the website's own car. The camera pass switches when the projected 24 mm error at the nearest edge is under one display pixel. Inspection keeps the detailed mesh. Keep the simplification tolerance in `scripts/models.mjs` and the distance test in `traffic.rs` in sync.
- Put off heavy work with `Renderer::turn` ([turn.rs](../viewer/src/render/turn.rs)). The road goes first. One other job per frame gets a turn, and none waits for more than a few frames. Split a job into parts and loop while `turn.more()`: a paused replay then catches up within one time budget for all layers, a smaller one while someone drags the timeline. Don't test `Frame::moving` for this, Car mode always sets it.
- [Read ahead](../viewer/src/analysis/read_ahead.rs) up to three scans of an area or paint channel per idle frame. A seek completes any unfinished average before showing it. Car mode can prepare the road from the drivable area alone. The fitted road keeps its own crossing masks.
- At the live edge, [lane fitting](../viewer/src/render/layers/live_lanes.rs) gets 2,600 samples per frame at 60 Hz. Slower frames get a proportionate share of work, up to 7,800 samples at 20 Hz. A gap cannot accumulate extra work. The first fit and paused replay still finish immediately.
- A live scan closes 0.1 s after it came in, and every layer that reads it would work in that one frame. Spread them: the [road](../viewer/src/render/layers/road.rs) averages the scan in two parts, the [roadside](../viewer/src/analysis/barriers/memory.rs) fits its lines over the frames of its `LEAD`, and a [thread](../viewer/src/render/layers/barriers/worker.rs) paints its mask.
- Without a current scan, replay can [fit the next road section](../viewer/src/analysis/world.rs) over several frames. Only publish it at the usual tenth of a second, with the same pose prefix as an immediate seek. The street ahead gets its sections (`World::approach`) and the [roadside](../viewer/src/analysis/barriers/memory.rs) of the next scan its layout in the same way.
- The [street map](../viewer/src/render/layers/street_map/redraw.rs) builds a replacement while the old one stays visible. Each new tile gets a frame to be indexed for the sidewalks (`Town::learn`) and one to stitch its streets before they are projected. Draw road distances in bands, reusing the scratch space and sharing the work limit across bands. Filter the whole map at the end so kerbs cross band boundaries smoothly.
- In the browser, a [parking worker](../viewer/src/analysis/parking/worker.rs) decodes the JPEGs, accumulates the paint and returns the last result of each batch. A viewer gets its own worker on the first scan. After 15 seconds idle the next request rebuilds from retained scans. Hosts without the worker and browsers without OffscreenCanvas use the local tracer.
- While a file opens far ahead of a paused scene, [refresh the layers](../viewer/src/ui/timeline.rs) on substantial growth. A stall or the end of the load brings them up to date. Playback, the recording edge and following a recorder use every update.
- A paused [scene](../viewer/src/ui/scene.rs) checks for input and tile arrivals every refresh. After 250 ms without a draw it checks the other layers every 100 ms. Parking scans, traffic loading and map alignment keep updating at full cadence. Request a draw when the result changes. Unnecessary queue writes build up until the next submission.
- During replay a free [decoder](../src/pool.ts) can paint the [next roadside mask](../viewer/src/render/layers/barriers/worker.rs). A seek or map correction drops the pending result with its scan. If all decoders are busy, spread the work across frames locally. If a reply misses its frame, draw from the saved edges immediately.
- Planning the [overpasses](../viewer/src/render/layers/bridges.rs) costs the most on an elevated road among slip roads. Ask for the nearest point of a line with `foot_near`, which skips most of its pieces, and `Works::draft` tells where we drive without the land below.
- Don't prepare what the map hides (`unseen` in [road.rs](../viewer/src/render/layers/road.rs)).
- In WebAssembly `f32::min`, `max` and `round` are function calls ([ours](../viewer/src/wasm_math.rs)), and a cast from `f32` to `u8` stays out of vectors. In per-pixel loops compare, add a half, and cast through `u32`.
- Create pipelines with their layer, not when something first shows. Compiling a shader blocks the page, and lamps or a bridge can first come up mid-drive. The exception is what only a setting brings, such as the ground and walls of a display mode: `OnceCell`, and `Painter::warm` for the AP pane. The materials of vehicles are [`OnDemand`](../viewer/src/render/gpu.rs): a model prepares its own as it arrives, and the page never compiles the Park studio for a replay. Natively they are all built at once.
- wgpu 31 compiles the same shader again for every pipeline, even if only the culling differs (its `StageCompiler` gives each a new module, so the program cache never hits). Don't add variants lightly.
- The layers are compiled for recorded light or without it (`Shader` in [env_gpu.rs](../viewer/src/render/layers/env_gpu.rs)), so `recorded_light()` costs nothing there and the driver drops the other look. Painted models use separate fragment entry points. Keep their selection in sync with the frame light, including Park. Glass and lamps check the frame in `model.wgsl`.
- Ask for the sky (`heavens`), the shadow map or noise only where the result shows: on the glass of a wall, inside a contact shadow, before a pattern has faded.
- For shadows and distant riders, [merge procedural vertices](../viewer/src/render/layers/traffic_mesh.rs) by 5 cm cubes. The generated pedestrian supplies a finer silhouette with a 7 mm simplification budget. The camera switches both when 5 cm projects to less than a display pixel after scaling to the track.
- Every scenery layer parses `scene.wgsl`. Keep model-only functions and entry points in `model.wgsl`. The road painters share one paint module and all layers on the device share mip pipelines.
- The AP pane must build and draw every pipeline before it reports ready. The controller hands back to stock after a second without a frame, and compiling for the first map tiles took longer. Create it on the layer's first `update`, whatever that shows, and draw it once in `Painter::warm` or `warm_shadow`. A test runs the pane's start on wgpu's no-op device ([`ledger.rs`](../viewer/src/render/ledger.rs)): it fails if a model wasn't drawn by then, or if half a minute of the demo in every look compiles anything. Map tiles aren't part of it, nor what a painter draws, only what it compiles.
- In Park, live input still gets every frame. At rest a paused replay presents the nine [studio samples](../viewer/src/render/renderer/studio.rs) at full size and leaves the canvas alone until something changes. Live input repeats the finished picture at full size. Only motion feeds the adaptive resolution budget (`Renderer::telling`): the budget would take repeats for headroom, raise the resolution, then drop it for the slow samples that follow.
- What never rests in Park, such as the current in a charging cable, goes over the finished picture (`fs_current`) in a scissor around it. Drawn with the scene it would cost the whole scene in every frame. Reset the scissor before the pass ends: in GL it also cuts the copy to the screen.
- In a big shader look up what few pixels need only where they need it, and once (`route_at`, `map_ground`). SwiftShader runs both sides of every branch: its timings follow the length of a shader and don't show what a branch saves. Count texture reads instead.
- The road shader searches a span of path segments per 4 m cell. [Build the spans](../viewer/src/render/layers/aerial_gpu/segments.rs) four cells at a time. Keep every segment that can tie the nearest anywhere in the cell, in path order. A tie can decide which side of the road the pixel lies on.
- Sum in 16 bits where the whole box fits, and a box of its own for each texel: a running sum depends on the one before and stays out of vectors (`blur_rows` in [seen.rs](../viewer/src/render/layers/street_map/seen.rs)).
- Let leaves end and fade in samples (`Kit::soft_pipeline`, alpha to coverage). A pattern of discarded pixels costs as much and shows as dots. A crown with less than half a sample left goes in the vertex shader.
- Draw the nearest trees first (`Trees::sort`). Light leaf cards per vertex. Trim each batch to its fullest crown and skip zero-area cards before sampling shadows. Keep the last partially grown card in both the camera and sun passes.
- Take noise from the baked texture ([noise.rs](../viewer/src/render/noise.rs)): `cloud_noise`, `solid_noise` and `noise_octaves` cost one read each. Two octaves share one read.
- A shadow's edge needs no search for where it is: four taps on a rotated grid do nearly as well as nine (`penumbra` in scene.wgsl).
- Most of the screen is asphalt far inside a laid road. `midroad` in aerial.wgsl leaves early there. What can change such asphalt has to be part of that test.
- `pnpm run check:shaders` compiles every shader in Chrome, which rejects derivatives after a branch that WebGL accepts.
- Bind what all draws share in one group and only the rest per draw. In WebGL every bound texture costs five calls. An instance buffer costs four more per attribute whenever its offset or the pipeline changes: read a uniform array by instance index instead (`Instance` in model.wgsl), or by vertex index (`Leaf` in aerial.wgsl).
- A vehicle is one draw per material and one for its shadow, whatever turns or opens: `position.w` names the vertex's joint and the shader picks that instance of the copy. Don't split a model by what moves.
- Another vertex buffer costs four WebGL calls per attribute, so models and chunks of buildings lie in a few shared ones ([pages.rs](../viewer/src/render/pages.rs)). The shades under all vehicles are one draw: `Instance::reach` sizes the quad and its lamps name the cell of the texture.
- Overlays that fade in Car mode follow `State::hud`, not `time`. It holds while they are hidden. The driving readout stays and then changes five times a second (`glance` in [forecast.rs](../viewer/src/ui/forecast.rs)).
- Work at every GPS fix must not grow with the length of the drive.
- Search once per packet and only project per frame, as [held landmarks](../viewer/src/analysis/landmark_hold.rs) do.

## Tried without a gain

- Drawing the leaf cards of a crown front to back, clump by clump: no better than sorting whole trees.
- Leaving out the plain floor under a full map: it is the cheapest shader there is, and keeps the sky, which costs far more, from being drawn there.
- WGSL `override` constants for the two looks: naga 31 rejects its own output (`opened` in bridges.wgsl). The text of the shader carries them instead.
- Dropping wgpu's repeated WebGL calls in JavaScript: a third fewer calls, but the bookkeeping made `submit` slower.
- Searching a lane for its crossing with a station (`crossing` in [world.rs](../viewer/src/analysis/world.rs)): lines in the demo have at most 13 points, and walking along them is faster.
- Asking for shader errors only once the program links: the first frame came no sooner on SwiftShader.
- Link-time optimisation: `thin` makes the WebAssembly 12 % larger and no faster. `fat` needs more than 4 GB.

[Viewer](viewer.md)
