# Replay a drive

- Drop a `.fsdv2` file or choose a demo. **Real** drives retain the recorded route and traffic, with the ends trimmed, timestamps changed and destinations removed. **Zurich** is simulated. `?url=<file>` opens one from a server that allows it (CORS).
- **Layers → Car → Use my own 3D model** replaces the car with your own `.glb`. It stays in this browser.
- **Stop** preserves loaded data.

A replay shows the road and traffic as the car knew them at the time. **Layers → Display → Smooth with later data** also uses what came afterwards. That is steadier, but the car never showed it.

## Navigate

- **Space** — play or pause. **← / →** — step.
- Click the speed trace or route to seek.
- On phones, use the camera beside the clock for **Time Machine** and the car icon to choose the model. The header shows the UTC start time for recorder filenames.
- Select a vehicle to inspect or **Follow track**.
- **L** layers · **M** mode · **T** light · **H** hide · **Esc** restore.

## Check playback performance

- **Layers → Display → Frame rate & resources** shows a small overlay during playback. It stays visible when Car mode hides its controls. Use **H** to hide everything.
- **FPS** counts frames drawn over the last two seconds. **CPU** shows average time spent on the main thread preparing and submitting a frame, including any waits. It leaves out loading the map, updating the page and the browser's own graphics process. **GPU** shows sampled render time. The two overlap, so don't add them up. A dash means no recent measurement is available.
- **max** follows the CPU time when a frame of the last half second took more than 16.7 ms: how long, and the [stage](performance.md#trace-a-frame) that took most of it.
- **WASM** is the main viewer’s allocated WebAssembly memory. It can stay high when the viewer reuses space. It excludes JavaScript, workers and graphics memory.
- Replay switches to **Fast rendering** when slow frames (at least 250 ms each) add up to three seconds, or after six seconds without a frame during visible playback. One frame counts for at most a second, and smooth playback works the total off. You can switch it back under **Layers → Display**. The automatic switch runs once per opened recording.
- **Waiting for graphics…** means a WebGPU frame has taken over two seconds. After ten seconds in the foreground, replay tries WebGL2 once at the same position. This saves and stops any active video clip because it uses the old canvas. If WebGL2 is unavailable, replay pauses and shows an error.
- If the browser loses the GPU (a crash, a driver reset or low memory), replay restarts the graphics at the same position. A second loss within a minute switches to WebGL2. After a third, or if graphics can't restart, it pauses and shows an error.

## Camera

- Replay glides down into **Car** and fills the available space. Touch the scene to skip the glide. Park shows the studio, other gears follow behind.
- While **Car** plays, the controls fade after 3 s idle. Tap the scene, move the mouse, press a key or pause to bring them back. The timeline, [driving readout](#read-the-scene) and forecast stay visible.
- Drag rotates. Scroll or pinch zooms. Double-click resets. **Car** eases back after release, in Park sooner. The transition out of reverse keeps your angle and zoom.
- In **Car** while parked, pinch your fingers together or scroll out until the overhead map opens. This also works while charging. Drag to pan up to 180 m from the car. Pinch or scroll to zoom. The view stays put until you double-tap or leave Park. Scenery detail depends on nearby tiles.
- The camera can pull back to 260 m in Park or on the road.
- To reduce camera movement, turn on reduced motion on your device before opening a replay. **Car** skips the opening glide and follows the car’s heading without swinging into turns or automatically recentering after a drag on the road.
- Zoom out in **Car**, **Follow**, **Chase**, **Wide**, **Overhead** or **Orbit** to hold the viewing direction through turns. The camera keeps the car in view. Zoom back in to follow its heading again.
- **Director**, **Follow**, **Chase**, **Driver**, **Wide**, **Overhead**, **Orbit**, **Detail** and **Roadside** are replay presets. Drag to orbit or right-drag to pan.
- **Chase** rides low behind the car and looks into bends. For an unobstructed street view, turn off **APE path ribbon**, **Telemetry** and **Route map** in **Layers**, then press **H** to hide the controls.
- Mapped scenery works in **Car**. Choose a preset for golden hour. Pick a camera again to reset it.

## Read the scene

- **Layers → Light → Real** (default) shows the sun, moon and stars where they stood during the drive. **Day**, **Dusk** and **Night** override it.
- **Layers → Weather → Real** (default) shows the clouds, rain and snow of that place and hour, from [Open-Meteo](https://open-meteo.com/). It is a weather model's hourly estimate, so a single shower can be missing. **Sun**, **Rain** and **Snow** override it. [What is sent](scenery.md#privacy).
- After dark, headlights, tail lights and traffic lights glow and windows light up. **Headlights & tail lights** turns vehicle lamps off.
- **Layers → 3D map** (default) draws simplified streets, buildings and trees. **Satellite** shows the photo background.
- **Layers → Hybrid → Satellite imagery** blends the 3D map (0%) with satellite detail on land and roofs (up to 100%). Streets stay in 3D. Switching views keeps the setting. **Reset** restores 80% and selects **3D map**.
- Replay smooths the car and traffic between positions already reported. **Smooth with later data** also uses later reports and carries road users through dropouts of up to a second. **Signals only** keeps the recorded samples. **Estimated road** marks reconstructed pavement.
- After a large seek in **3D map** or **Hybrid**, the recorded street and traffic appear first. Surrounding scenery joins them once aligned. Playback never waits for tiles.
- [Real buildings and aerial imagery](scenery.md) need GPS and network.
- **Signals only** shows separate tracks and measured points. Press **M** again to restore your previous view.
- Beside the speed, a red ring shows the limit on [the car’s map](map-service.md) when available. An arrow shows the planned speed if it differs. Below are the driving mode, estimated gap to a vehicle directly ahead and **Braking**. The time gap assumes constant speed.
- The **APE plan** sweeps the leading bumper along the recorded forecast when the plan is active. Blue shows engagement, amber shows planned braking and grey shows a manual forecast. A bracket marks the control target or a reported lead directly ahead.
- **Plan** shows the distance the rear axle is expected to travel and how much time the forecast covers. Under manual control the label changes to **Forecast**. The numbers are approximate during playback. Pause or open the panel to see the current packet in tenths of a metre and a second.
- Diagonal hatching means the forecast and a reconstructed wall disagree. **Plan crosses estimated wall** appears if the disagreement persists or you pause. Neither estimate can establish actual clearance. At low speed **Clearance unknown** means there is no confirmed proximity reading. Recorded warnings take priority.
- **Layers → Traffic & signs** also has heading arrows, speeds and motion trails. Nothing predicts where others will go: the log doesn't say.
- **Path only** lacks timing. Compare timed forecasts with actual travel.
- **Sensors & parking → Jump to parking scans** shows bays and contours.
- [Door and panel states](format.md#source-tokens) expire after 2.5 s in replay.
- **Layers → Car** opens or closes each door, frunk, trunk (liftgate on Model Y) and charge port. A change overrides the recording until **Follow recording** (**Close all** on files without the tag). Doors swing in any view; the Car camera shows them best.

## Inspect the feed

- **Layers** shows the scene counts. With **Display → Telemetry** enabled, tap the steering wheel for lane-change availability. Active maneuvers and aborts stay visible when collapsed. Arrows describe APE state only. The reading expires after 0.5 s.
- Select a track for its warning, control target state, closest in-path status and nonzero lamp flags. Minivans, buses and animals have distinct shapes. Translucent boxes preserve unclassified geometry.
- **Road & scenery** — lane centers, recorded lines and 3D road edges. **Display → 5 m grid** gives scale.
- **Sensors & parking** — LAGU points, BEV3D voxels, planner points (cyan) and destination (pink). Planner dots do not imply a continuous path.
- Class 1 objects use mint diamonds. Furniture 5 and 23 use amber and violet. Their meaning is unknown.
- Raw point overlays expire after 0.5 s, or 0.1 s without pose data. [Signal notes](signals.md#unverified-fields)

## Find events

- Blue bands — FSD engaged.
- Red dots — FSD disengaged. Click for 3 s of lead-in.
- A blue wheel beside **Manual** — FSD was available.
- Purple dots — intervention counter increased (`9.55`). Hover for a fresh reason and whether FSD stayed on through the surrounding second.
- Brown diamonds — lane change aborted (`9.18`).
- Red bars — recorded vehicle warnings. Click to select the track at the first warning. Duration spans the first and last warning samples.
- Amber marks — traffic lights within 60 m ahead.
- [Missing data](signals.md#missing-road-scans)

## Save

- **Record clip** saves up to 60 s of the scene. The recorder copies completed frames at up to about 60 fps. The display can still run faster. **Layers → Display → Telemetry** includes speed, gear, brake and driving state, the approximate forecast horizon and travel distance when available, and a label identifying the estimated scene or **Signals only**. Turn it off for a clean recording. A recorded traffic warning takes precedence over **Clearance unknown**.
- **GPX** — loaded route with exact locations and UTC times.
- **Cache locally** — one drive up to 512 MiB. Off by default.
- Uncheck to delete. Keep originals for packets and parking images.

[Viewer development](viewer.md)
