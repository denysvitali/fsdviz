# Real scenery

Experimental. OSM streets and overpasses, 3D buildings and aerial imagery around the car in replay, the dashboard Live view and the native AP pane.

## Use

- **Layers → Road & scenery → Real buildings & bridges / Aerial imagery**. On by default.
- Needs GPS in the recording. Fades in once the GPS track and local poses agree.
- Real buildings replace the illustrative ones where their tiles loaded.
- Hidden in **Signals only** and the Park studio. **Car** mode shows them.
- Live, slow frames drop scenery before anything else, except in **3D map** and **Hybrid**: there it is the road, so it stays at `Near`. A replay keeps its scenery, light and shadows and lowers only the resolution, unless graphics [stall](replay.md) and it switches to **Fast rendering** (`SceneryDetail` in [`render/quality.rs`](../viewer/src/render/quality.rs)).

## Replay backgrounds

- In **Layers** choose **3D map** (default), **Hybrid** or **Satellite**. **M** toggles **Signals only** and restores the last background. Dashboard Live and the native AP pane start in **Satellite**. Their hosts [switch them](car.md#contract) while driving.
- **3D map** uses mapped footprints, a simplified palette and [ground roads](../viewer/src/render/layers/street_map.rs) from the buildings tiles. [Overture streets](../viewer/src/render/layers/street_map/tiles.rs) replace them where loaded. Unmapped widths follow the road class. Split ways join, coarse bends become splines and one-way loops become [true circles](../viewer/src/render/layers/street_map/network.rs). Bridges and tunnels join this surface only along the driven route, up to 45 m to the side, and not where the bridge is [overhead](#overpasses). Roads that pass over your tunnel, or below a deck on the ground, can't join it ([`underpass.rs`](../viewer/src/render/layers/underpass.rs)): service roads are hidden whole, larger roads are cut back with their paint. Junctions at the abutments stay.
- [Two maps](../viewer/src/render/layers/street_map.rs) of 512² cells follow the car: one of 0.75 m cells (384 m) and a coarse one of 2 m cells (1 km) that carries the roads and the land on into the haze. The first is drawn again every 48 m of driving, the other every 130 m, a part per frame. Both sit on the same tiles, and the shader blends one into the other over 19 m. They store signed distance to the nearest road edge, which keeps narrow roads whole in the coarse one. [Kerbs](../viewer/src/render/layers/street_map/raster.rs) round off where roads meet, and a second channel keeps roundabout islands open. The shader joins the measured street to this network. Lanes and lane paint the car saw are paved too ([`pavement.rs`](../viewer/src/render/layers/pavement.rs)), even before the tiles arrive, within a [smoothed outline](../viewer/src/render/layers/street_map/seen.rs). Near a mapped kerb, the map's edge wins. Live, their width tapers into the map where they end, over 70 m at the edge of view. A replay's road goes on into the haze. Registration, GPS and map coverage limit accuracy.
- At the end of a local street in town, the map checks for another road just beyond the endpoint. If the street ends there, [the renderer](../viewer/src/render/layers/street_map/land.rs) blends it into a paved area. Its extent is illustrative. Mapped ground cover takes priority.
- [Kerbs and sidewalks](../viewer/src/render/shaders/ground.wgsl) follow mapped streets. A wider lane can move the kerb if the mapped street continues beside it for 6 m each way. Inferred pavement blends into the ground, so driving forward through a lot leaves no kerb around the path. Service roads through inferred paving or commercial and industrial zones are treated as parking aisles. Explicit ground cover still takes priority.
- A replay [lays the road once](../viewer/src/render/layers/laid.rs), about 320 m ahead of the car. Every 12 m of the path gets its paint, crossings and width from what the car knew 14 m further on, then keeps them. Each band writes its distances into [one texture](../viewer/src/render/layers/laid/course.rs) that is fixed to the ground, 768 m wide, and wraps around, so no kerb moves as the car drives up and an even longer road would cost memory only. Trees and lamps keep clear of the same outline, of forecourts and of the vehicles beside the road. The work is spread over frames, a step each and more while road is missing. At a seam, two lines up to 0.9 m apart that are each other's nearest become one, leaning over along the whole stretch. An isolated solid line can match up to 1.45 m away when it runs parallel on both sides.
  - A short solid branch alongside a longer line needs support from a neighbouring scan. The filter leaves closely spaced double lines and diverging forks alone.
  - A line that only one of several scans traced is left out.
  - A line that parts from another starts on it. Traces keep the two apart only from about half a metre on.
  - APE's colour doesn't tell yellow from white: centre lines and left edges are "yellow" everywhere. A [painted bicycle](../viewer/src/render/layers/laid.rs) (marking 63) does. The line between it and the traffic, at most 1.3 m away, belongs to a cycle lane. To the left the road's centre line comes first, and stays white. Without one, most of the 50 m around needs a strip before the kerb. That isn't enough: edge lines and parking bays have one, too. The points must also have shown the line in [short dashes](../viewer/src/analysis/line_class.rs) at least a fifth of the time over the 80 m behind or ahead. In doubt a line stays white. A late kerb scan updates the affected paint without rebuilding the road.
  - Whether a line is dashed is decided by the scans that had it ahead. It reads as solid once the car has passed.
  - APE traces both ends of a crossing's bars as lines. Two such lines with the crosswalk mask between them become [bars](../viewer/src/analysis/crossings.rs) instead, as does a mask that two scans 12 m apart agree on. Both belong to **Road markings**. So does a mask within 9 m of a [mapped zebra](../viewer/src/render/layers/laid/zebras.rs) on our road, and where no scan saw that zebra it is drawn from the map: on one drive the scans missed half of them, and nine in ten mapped ones were there. Any other mask shows only with **Inferred crossings**.
- With **Road markings** on, the [remembered paint](#remembered-paint) replaces traced lanes and crossings wherever the surface scans have looked. **Parking scans** and **Signals only** show the latest scan as recorded.
- [Hatched ground](../viewer/src/render/layers/laid/hatch.rs) beside the lane: the car records two solid lines that close into a point, the bars are inferred. Not where the strip keeps a lane's width, the lane's line was partly traced in short dashes (a lane ends there) or the ground isn't drivable (channel 107).
- Its [kerbs](../viewer/src/render/layers/laid/kerb.rs) are widths along the path, so they follow the street. Lanes, lines and rows of parallel vehicles widen it. A gap up to 28 m in a row counts as road, and a widening shorter than 24 m does not create a lane, unless the car could drive (channel 107) all the way out to a line along the road, as in a bus bay. The [texture](../viewer/src/render/layers/laid/course.rs) keeps a local margin under fitted lines and repeatedly observed parked vehicles. Cross traffic alone never creates a road.
- [What lines those kerbs](../viewer/src/render/layers/laid/lined.rs), a wall, a raised kerb or nothing, is judged once per band by all the returns from 20 m before it until 14 m past its middle. Sidewalks go by that, so none disappears when the car gets near enough to measure a wall.
- [Its sidewalks](../viewer/src/render/layers/laid/walks.rs) ask the map once for each place 4 m apart, up to 480 m ahead, and stay once all that has a say in them is known: the map 154 m of road either way, and the kerbs measured there.
- [Forecourts](../viewer/src/render/layers/laid/court.rs): vehicles that stood beside the road are on paved ground if the car also saw the way there (channel 107, or a clear strip straight out from a vehicle between walls) and more than a meadow would show: half-open ground around the vehicle, returns off a wall beside it, or a row of three. One way in serves a whole row. The paving stops at those walls, at the street and at the lane driven. It shows only within about 60 m of a mapped building. Its shape is an estimate, its flagstones are illustrative. A wall, a garage and a bank give the same returns, up to 1.5 m high, so no garage is drawn.
- [While manoeuvring](../viewer/src/analysis/manoeuvre.rs) (12 s around a reverse, slowly) the 3D map ignores the lanes seen: they swing with the car. It paves the mapped road and a strip extending 2.8 m either side of the driven path. The kerb should never wrap around the parking path.
- [Mapped paint](../viewer/src/render/layers/street_map/strokes.rs) is illustrative: centre and lane dashes, edge lines on main roads, give-way lines at roundabouts and larger roads, plus mapped zebras and stop lines at signals. It stops at junctions and [disappears](../viewer/src/render/shaders/street_paint.wgsl) on lanes the car saw, where only recorded paint shows.
- [Recorded paint](../viewer/src/analysis/lane_fit.rs) pools up to five recent scans, continues each line 52 m behind the car from three earlier ones, bridges short holes, drops lone fragments and smooths each line. Up to 20 m from the car it stays within 12 cm of the current scan's trace averaged over 3 m, more beyond. The work is spread over frames ([budget](../viewer/src/analysis/lane_history.rs)). Recordings without scans use the lane estimate instead. Dash positions are illustrative and [follow the distance driven](../viewer/src/analysis/lane_strokes.rs). **Signals only**, the dashboard and the AP pane keep the plain trace.
- **Inferred barriers** adds the walls and the road edge of the [roadside memory](#roadside-memory). Without scans, [guard rails](../viewer/src/analysis/guard_rail.rs) at least 14 m long follow the lane estimate. Their profile is illustrative.
- **3D map** and **Hybrid** paint [OSM land use](../viewer/src/scenery/mvt/ground.rs) on the same grids ([`land.rs`](../viewer/src/render/layers/street_map/land.rs)): grass, woodland, fields, water, pitches, parking and pedestrian areas. Railway land is overgrown, with ballast only along the tracks at ground level (6 m wide, estimated). Their [rails and sleepers](../viewer/src/render/layers/street_map/strokes.rs) are strokes like the road paint: flush in a street and for trams, hidden where a mapped bridge carries the road over them. Ground-level lines tagged as paved footways, cycleways and pedestrian streets get narrow paved strips with estimated widths. Unclassified land is meadow in the country, gardens in suburbs and paved lots near buildings in dense or commercial blocks. It never depends on the photo.
- [`ground.wgsl`](../viewer/src/render/shaders/ground.wgsl) adds turf, gravel, asphalt and slab detail fixed to the ground, and cuts the blurred borders of the land grid into lines. Water mirrors a higher part of the sky than a still surface would, so a lake stays darker than the horizon, and runs on past the grid into the haze. Built-up streets get a kerb, gutter and 1.7 m sidewalk. [Which side of a street has one](../viewer/src/render/layers/street_map/walks.rs) is told per place by the map around it, never by where the car is: near houses or in a zone, every street with homes, a through road within 60 m of a mapped crossing or footway or between two of them, and a main road on the side where lots line it. None beside railway land, water or another carriageway. A break under 80 m is doubt and closes, but for walls and rails, and nothing under 40 m stays. An end tapers over 4 m. [Whole tiles](../viewer/src/render/layers/street_map/town.rs) are asked, not the part near the car, and a place whose tiles are still loading gets no answer yet. On a replay's road the kerbs measured there count too: past lots a lesser road needs a raised one. In photos of four drives 89 of 99 real sidewalks were told, and 13 of 64 sides without one got one. Elsewhere in town a road needs a kerb measured by the car. Yards, lots and service roads have none: the edge has to run along its street. A sidewalk runs on where the car measured no kerb, as most give no returns, but narrows away before a wall at the edge ([`footing`](../viewer/src/render/layers/barriers/verge.rs)). Country roads, motorways and trunk roads get a gravel shoulder and a verge. Sidewalks are illustrative, not mapped.
- **Hybrid** blends satellite pixels into the map beyond the measured road and the mapped kerb. **Satellite imagery** sets the strength from 0% (3D map) to 100% (full detail where GPS and tiles allow). Off-road photos may show parked cars. The asphalt uses only median brightness from five strips through the lanes.
- With **Fast rendering** off, Hybrid applies the roof mosaic to roof faces and samples a broad local tint for the walls. Windows, kerbs, bridge decks and road paint keep the 3D map style. Missing tiles leave the map visible. Turning **Aerial imagery** off pauses Hybrid detail until you turn it back on.
- **3D map** loads no aerial photos (`Layers::photos`): vector tiles and logged data only, in the replay, the dashboard and the car. **Real buildings & bridges** controls the vector tiles. **Satellite** shows photos, detailed facades and textured roofs.

## The live road

- The car uses the drivable area of the current [surface scan](../viewer/src/render/layers/pavement.rs) to keep mapped grass, kerbs and paint clear of the measured road in 3D map and Hybrid.
- A pair of stationary vehicles side by side can suggest a [paved apron](../viewer/src/render/layers/aerial/frontage.rs). A high continuous face can get a hedge where the photo is green behind it. The returns alone cannot tell a hedge from a fence or a bank, so on vectors only mapped hedges grow. Both decorations are illustrative. Hedges, garages, wall finishes and the slope of a driveway cannot be recovered reliably from a street centreline or a building footprint.
- Near the car the [remembered paint](#remembered-paint) decides, also where it shows bare road. Traced lines take [their class](../viewer/src/analysis/line_class.rs) from the packets of the last 8 s that saw them ahead: behind the car dashes turn solid and drift.
- Markings constrain the [ground under them](../viewer/src/render/layers/parking/paving.rs). A small distance field keeps paving under symbols, lines and crossings. A measured kerb can limit the margin. Without remembered paint, traced strokes from the current points packet support it on the live 3D map.
- Further ahead, the live pane accepts a [crosswalk mask](../viewer/src/analysis/crossings.rs) across the lane only after a second scan confirms it. During a turn, a crossing at a steeper angle needs at least eight confirmed bars and a heading change towards it. Confirmations vote on the count and place, near ones more, since those from 30 m are metres off. Bars stay fixed in the pose plane through gaps of up to two seconds, and while the car drives over them. Lanes traced across the bars or along their ends are left out. Their shape is illustrative. The optional diagnostic layer still shows unconfirmed detections.
- [Paint colours](../viewer/src/analysis/road_paint.rs) follow the current GPS fix. A mapped crossing's tagged colour wins. The [border](../assets/landscape/swiss-border.bin) is the union of the two national territories in [swissBOUNDARIES3D](https://www.swisstopo.admin.ch/en/landscape-model-swissboundaries3d) © swisstopo (2026, `tlm_landesgebiet`), simplified to 30 m in LV95 then reprojected to WGS84. Closed rings including holes use little-endian u16 pairs in 0.0001° from 5° E and 45° N, separated by zero pairs. Colours close to the border are approximate.
- The [driving side](../assets/landscape/traffic-left.bin) sets illustrative lane paint and lamp placement. It never changes measured positions. The land mask groups [left-driving territories](https://www.worldstandards.eu/cars/list-of-left-driving-countries/) in [Natural Earth 1:10m map units](https://www.naturalearthdata.com/downloads/10m-cultural-vectors/10m-admin-0-details/) v5.1.1. Offshore tile centres get a 0.08° margin except within 0.075° of other land. Rings simplified to 0.006° use little-endian u16 pairs, 180 units per degree east of 180° W and 360 per degree north of 90° S, both plus one. Zero pairs separate rings. Tile centres near borders and local exceptions can give the wrong side.

### Roadside memory

- [`memory.rs`](../viewer/src/analysis/barriers/memory.rs) sums what the car saw of the road's edges on 25 cm cells of the local pose plane, over the last 72 to 84 m driven. The car's view and Replay's 3D map (**Inferred barriers**, off by default) share its walls and road edge. What it knows depends only on the log and the time: playing, seeking and `npm run capture` agree exactly, and live windows hand it on. A replay asks for it 16 m further on (`further`), since high returns only come from beside the car. Live there is no such thing. A break in the poses clears it. A stop doesn't.
- The drivable area (channel 107, about 5 Hz) gives the [outline](../viewer/src/analysis/barriers/outline.rs), which side is land, and whole islands. Edge returns (about every 1.2 s) move it onto the lip and give its height. Closer views count more, for the height far more: from 9 m on often only the foot of a wall returns. Returns off vehicles don't count, nor those from a spot where one was seen parked at any time. Gaps of up to 16 m close where sparse returns still show the wall, such as behind a parked vehicle.
- Without returns the drivable area is a guess: it can open a yard or a driveway the map lacks, but the edge of a mapped road stays the map's. Loops too small or thin for an island don't count either.
- Kerbs are drawn as built, in straight pieces and plain bends: least total turning (`straighten`), which costs a wave but not a corner. Where the memory of one ends, it goes on beside the mapped kerb and closes in on it, 12 m along for each metre apart ([`onward.rs`](../viewer/src/render/layers/barriers/onward.rs)). It stops at a corner and where the car saw road going on.
- A face needs returns of its own over at least 6 m, at most a sixth of them at kerb height. So a driveway stays open, and people, bollards or a rail on a kerb make no wall. Bollards further ahead can pass for a low wall until their kerb shows. A kerb takes 8 m, or a loop of up to 30 m²: a paved refuge. A dense face over 1 m high can also stand up to 2.6 m behind the kerb, across a pavement or a bay.
- Under a mapped bridge above our road ([`Built`](../viewer/src/render/layers/barriers.rs)) a face over 1.3 m high is the wall that carries it and goes right up to the deck, also from up to 5.5 m behind the edge. High returns only come from beside the car, so from the metres known it goes straight on to both sides of the bridge. Where a wall goes on past the bridge it stays solid, as high as measured.
- Behind the front row the returns are a height map a metre apart. Where three quarters of a metre's returns are above 1.2 m, 1–5.5 m behind the edge and over 6 m along, something tall stands and is drawn as planting. In photos of 64 such places with no mapped house within 3 m, 40 were hedges, bushes or trees and 14 walls. Near a mapped house, along an expressway and without a map it is left out.
- The colour of a return is a class ([`Kind`](../viewer/src/analysis/barriers/memory.rs)). Nobody documents them, so these are from photos of some 130 faces: red is road users (dropped, tracked or not), green the road's own edge (kerbs, verges, guard rails), orange things of a building site, and beige whatever else stands there.
- A wall stands where the first of its tall returns are, in straight pieces with square ends. The drivable area alone would round its corners and bend its ends into the side street.
- A face along a mapped building's front and within 1.6 m of it, or at its foot, [is that building](../viewer/src/render/layers/barriers.rs) (`Built`) if 70 % of its returns are at the 1.5 m limit. It leaves no wall. The road still ends where it was measured. Any other face stays a wall, since the map can be metres off and put the house right on it. In photos of 18 faces that near a house none of the 8 walls and fences passed 67 %, but only 3 of the 10 fronts did: the others can get a low wall along them. Away from houses walls reach 90 %, so one can still pass for a front.
- The map's part in this doesn't depend on the order its tiles arrive in. A recording's goes by where its solution puts the map at rest, not by where it is drawn while it glides there (`Laid`). Live it follows the drawn one.
- **Returns stop at 1.5 m.** Taller faces all read 1.500 m, and the recordings seen so far carry no voxels. Where most of a face is at that limit and the map has a wall there, it is drawn half as high again (2.25 m). That is a rule of thumb.
- What a face is ([`Face`](../viewer/src/analysis/barriers/outline.rs), then [`Mapped`](../viewer/src/render/layers/barriers.rs)), the first that fits:
  - A mapped wall, fence, hedge or guard rail along it within 2.5 m. A mapped noise barrier is drawn from the map, 3.5 m high by rule of thumb, and tall returns along it are the barrier's.
  - A fence where at least 9 % of its returns are a building site's. Walls have next to none. A shorter stretch between two such parts is the same fence.
  - Along a mapped motorway or divided trunk road and lower than 1.2 m: a guard rail. The odd concrete parapet there turns to steel.
  - A guard rail where 70 % of its returns are 0.5–0.85 m high, the height of its beam: 10 of 33 rails in photos and none of 24 low walls, banks and beds. Or where it runs on for 30 m between 0.6 and 0.93 m high, since walls that low stop at gates and drives: 20 of 23 were rails. The rest of the rails still pass for low walls or for the road's edge.
  - Nothing where 70 % of its returns are the road's own edge. That also loses a few low walls behind a kerb.
  - Lower than 1.1 m on a strip of land 1.5–4.2 m wide between two roads: planting, unless it carries on a wall. A rail on a grass verge in town turns green.
  - The rest stand there, but masonry, hedges and fences beige alike: gaps, thickness and the spread of heights overlap. Up to 0.9 m it is drawn as a wall, higher as 0.7 m of wall with a railing (`footing`). Of 33 tall ones in photos 15 were a low wall with a railing, a fence or a hedge on it, 12 a wall all the way up and 6 a hedge or a fence.
- Mapped walls get rubble masonry above about a metre ([`wall`](../viewer/src/render/shaders/scene.wgsl)). The stones are cut from cells fixed to the ground (`Renderer::anchor`), so a new scan never moves them.
- The [ground mask](../viewer/src/render/layers/barriers/verge.rs) holds distance past the edge, confidence, height and whether it is a raised kerb on the same cells, 64 m square. Where the memory is sure it replaces the mapped and the estimated edge, even in Satellite. After a seek the replay first has to read the scans of the last 84 m from the file and shows the map until then. A new state eases in over 0.2 s of playback.
- `FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_RANGE=60..90 cargo test --release --features native --lib roadside_of_a_recording -- --ignored --nocapture` prints how far the outline moves per scan and what an update costs.

### Remembered paint

The [surface scans](format.md#parking-scans) arrive below about 13 km/h, ten different ones a second. One alone is blurred. [`analysis/parking/`](../viewer/src/analysis/parking) accumulates them in a grid fixed to the ground, reads the markings and draws those as shapes.

- [`feed.rs`](../viewer/src/analysis/parking/feed.rs) picks the scans from the log and the time alone: the current run, one scan every 40 cm or every second, at most the last 200. Playing, seeking and **Capture** fold the same scans in the same order. A pose gap or 25 m without a scan starts a new run. The live view keeps its list across [window rollovers](../viewer/src/ui/live.rs) and waits 50 ms for the poses around a scan.
- [`memory.rs`](../viewer/src/analysis/parking/memory.rs) holds the ink probability per 5 cm cell. A scan slides onto the paint already seen before it is added. Close views outweigh distant ones, scans without ink count against a marking, and ground under tracked vehicles is skipped. Scans place paint about 5 % too close to the car: the scale that makes them agree with odometry on two drives.
- Crossings ([`bars.rs`](../viewer/src/analysis/parking/bars.rs)): every scan votes on the spacing and both ends, because averaging would keep the rhythm of whichever scan came first.
- Lines ([`trace.rs`](../viewer/src/analysis/parking/trace.rs)): thinned to centrelines, joined through junctions and gaps, then cut where the ink stops. Three or more similar dashes in step become equal and evenly spaced. A wide line whose ink dips along the middle is a double line.
- [`marks.rs`](../viewer/src/analysis/parking/marks.rs) keeps markings steady. One changes only when several readings in a row agree, and never shrinks because the view got worse. Crisp paint of no known kind keeps its measured outline, until the car reports an arrow there and that is drawn instead. Smears are not drawn: distant lettering, and ovals that fill most of an ellipse, as no symbol does. Dashes that touch where two broken lines part are dashes.
- **Inferred, not measured:** the hollow middle of a give-way triangle. The number of give-way teeth where the scans merge them into a band: 50 cm teeth, 25 cm apart, between the measured ends, and only with a give-way triangle facing away from the band. Otherwise a band is a stop line.
- Colour: the points stream marks white centre lines yellow in Switzerland, so lines follow the [regional defaults](../viewer/src/analysis/road_paint.rs). A broken line is a yellow cycle lane where most kerb rasters show a strip of 0.9–2.6 m beside it.
- Add a synthetic junction to [`tests.rs`](../viewer/src/analysis/parking/tests.rs) for a new kind of marking.

## Imagery

[`render/layers/aerial.rs`](../viewer/src/render/layers/aerial.rs) (plan, mask, budget), `aerial_gpu.rs`, `shaders/aerial.wgsl`.

- Photos lie flat on the ground within 320 m (see § Haze), lit like it: sun, sky, night dimming. Slightly desaturated and flattened to sit with the viewer's muted look, with a mild clamped unsharp mask against bilinear softness (no halos); a −0.5 mip bias where the GPU has no anisotropic filtering.
- In **Satellite** the road keeps its tyre wear, recorded paint, shadows and traffic. Five strips across the lanes sample the local asphalt every 250 ms. Median brightness sets a translucent grey tint. Isolated highlights and shadows are excluded. The tint blends into the shaded median as the dark share rises from 40% to 80%, so moving under a shadow never switches the entire road in one step. Low-contrast greys contribute texture. This covers photographed cars and overhead roads. Imagery fades back in over 3–5 m beyond the perceived lane edges and 110–205 m from the car. Road relief stays under the photo, so raised verges can't hide it.
- In Full with a confident snap, narrow white strokes along the road can show through. The photo must be darker on both sides and bright along the stroke. In town, both adjoining lanes must also report the divider and the photo must support it over at least 15 m. The viewer fits a 15 cm line to the shared boundary, sampling the paint every metre. A three-sample majority removes speckles and closes small holes while preserving longer gaps. The viewer reserves 2.25 m on either side of recorded paint (1 m for fitted town dividers), including dash gaps, and draws that paint on top. **Signals only** and Fast skip photo stripes. Other roads and parking areas can still show photographed vehicles.
- The mask follows the driven path and eases into the recorded lane curve over 9 m. During a lane dropout it can reuse up to 0.4 s of earlier geometry, corrected for motion. Pose gaps stop this carryover. Edges within 20 m set its width. It fades over the final 13–38 m of the visible road. When lanes drop out above 20 km/h the mask still clears the driven lane. At lower speeds unmarked areas keep the photo except during a parking manoeuvre. A narrow strip along the driven path stays clear then, even when lane reports stop. **Layers → Perceived road** outlines the mask in cyan.
- Photo confidence combines tile coverage, GPS agreement and the road snap where markings are visible. It eases over ~0.6 s. At full confidence the surrounding photo keeps its own shadows.
- Fades with registration quality and from half to 90 % of its radius (160–288 m), so coverage never shows an edge. Where grazing views stretch a pixel past the sampler's 16× anisotropy, it dissolves into the haze instead of streaking. Where tiles are missing the illustrative ground stays.
- Zoom by screen density (`plan`, `View`): best first, the tile whose texels are largest on screen splits until a texel is about a screen pixel (16× anisotropy counted for grazing views), the provider's finest level (SWISSIMAGE and Google z20 ≈ 0.1 m/px, Esri z19) or the leaf cap. The phone's Car view gets z20 within ~100 m, z16–z18 beyond; a high top-down view z18–z19. z16 bases stay the fallback while finer tiles load; Fast stops at z18.
- Leaves: browser 112, AP pane 24 (the finest that fits near the car). Textures: browser 80 MiB, AP pane 16 MiB, least recently used out first; the roof photo's textures come out of it. Decoded off-thread in the browser, two per frame on the AP pane.
- The AP pane writes Esri's credit bottom-left while Esri tiles are drawn. 

## Town streets

- [Street alignment](../viewer/src/scenery/street.rs) uses the same tiles as buildings. Recordings match it along the [whole drive](#registration). Live it compares the mapped curve with the driven path behind and the recorded lane ahead every 5 m. The longest consistent fit spanning 20–40 m around the car sets the offset and heading. Two roads that fit about equally cancel each other. A bridge or tunnel counts only without a ground road.
- The [lanes beside the car](../viewer/src/scenery/section.rs) give a range for the centreline: a two-way road's middle, or a one-way carriageway of our lane with or without its neighbours. The map moves only when the held correction leaves that range, and follows a road that splits into carriageways.
- **3D map** and **Hybrid** match any road but service roads. **Satellite** and the AP pane match two-way streets near buildings below 75 km/h, which also get the kerbs below. Live alignment also accepts a minor one-way street with a single observed lane, a total road width up to 7.5 m, no oncoming queue and a correction up to 3.5 m. These streets get no inferred kerbs. On an engaged departure from reverse at 10 to under 18 km/h, the live satellite view can use the next 20 m before the previous path has straightened. The plan and both measured lane edges must agree with a single one-way street. The correction is limited to 3.5 m and 3°.
- Lane edges within 8 m over the last 0.6 s set the local width. A queue of oncoming vehicles or moving traffic observed near the car over the last 4.5 s can recover an omitted outer lane.
- The [road snap](#road-snap) follows the mapped street. Aerial paint may supply the dash pattern for a shared divider. It never shifts the street, buildings or greenery.
- On matched streets, live and in **Satellite**, [kerbs and parking](../viewer/src/render/layers/aerial/frontage.rs) follow both sides independently. Every 4 m the viewer checks vehicle widths and angles against the nearest road segment. A parallel queue can widen the street and extend a short lane by up to 25 m along its last heading. A gap over 10 m stops the extension. Angled parking gets a local apron. A crossing can widen the pavement by up to 2.5 m on each side where the surface scan reports bars past the lane. A quadratic spline rounds transitions between widths for both kerbs and tree clearance. In browser **Satellite** mode mapped streets extending across the full pavement open gaps in it.
- In **Satellite**, near the kerb, a local average of the aerial photo colours the paving. This softens photographed cars and roofs while retaining gardens. The effect fades between 30 and 60 m from the car. These adjustments leave measured lanes, tracks and forecasts unchanged.

## Overpasses

[`bridges.rs`](../viewer/src/render/layers/bridges.rs) plans the decks around the car from the building tiles (`lines.rs` decks, `ride.rs` ours or overhead, `ends.rs` ramps and columns, `hollow.rs` the land below ours, `mesh.rs`). [`bridges.wgsl`](../viewer/src/render/shaders/bridges.wgsl) and `bridges_gpu.rs` draw them.

- The road we drive stays at zero, also on a bridge. So does its other carriageway. A slip road's bridge that ours leads straight onto stays level too, unless it passes over us. A bridge with no road, railway, path of ours or lower deck below it, over a stream or a culvert, is a road on the ground. Every other deck stands above that, however it bends and at whatever angle it passes over us.
- Which deck is ours comes from [matching the whole route](../viewer/src/render/layers/bridges/ride.rs) to the map. We only change between roads that meet, so a street below a viaduct is not mistaken for the viaduct, even where it is nearer. On a loop that leads up to the deck it passes under, whichever comes sooner counts. Live reads the path so far and follows the mapped road ahead.
- On the 3D map the [land below our own bridge](../viewer/src/render/layers/bridges/hollow.rs) (`Hollow`) lies one level lower instead, with the tracks, roads, water, houses and plants on it. The plan is a field of depths, 768 m across in cells of 3 m, from the route and the map alone.
  - The low ground reaches 20–90 m to either side by the length of the bridge, and comes back up over 150 m. Our road runs up to the bridge on a bank. Other roads and tracks that meet it at grade, as at a level crossing, stay on its level there and come down from it as steeply as such a way can.
  - A bridge we also pass below, on the way up to it, starts out overhead. The land goes down between 25 and 65 % of the way from the bridge to the place below it (`Turn`), by metres driven, so a seek shows the same.
  - A house stands on the highest ground beside it, with at most 1.2 m of plinth. Walls and rails [measured](#roadside-memory) or mapped along the bridge give way to its parapet, which is illustrative.
- Decks follow their mapped line and end where it ends. Neighbours on one level share a structure, and a footway beside a road stays on its deck. A deck is one level above the highest it crosses. The map's own level numbers only order them.
  - Widths follow the road class. Of 18 decks that three drives passed under, most were drawn within about a metre of their real edges and three 2–4 m off, where a footway or a shoulder widens them. One is 9 m short: its carriageway has four lanes and a shoulder, and neither source maps lanes or a width there.
- Beyond the end the road comes down a ramp between walls, along the mapped road, once no other road and not our path is in the way. Without room it comes down before its end, or ends on an abutment. Columns stand clear of every road, of our path and of a wall [measured](#roadside-memory) to carry the deck (`carried`).
- From above, a deck opens around the car and leaves its edges, columns and shade. From below it is overhead. On the 3D map, decks leave a soft shade instead of a cast shadow, except our own. In Full, the shade also fills gaps outside the lanes from imagery on either side.
- The map gives centrelines and relative order. Width by road class, 6.5 m per level, ramps, columns and railings are illustrative. Never use these estimates for clearance.
- Up to 32 decks within 340 m, planned again every 90 m: at most 2.5 ms on a desktop in the densest interchange recorded, 3.7 ms live, and 32 k of 72 k vertices. Between plans a frame costs 0.02 ms, 0.06 ms live.
- Trees whose crown would grow into a deck and lamps below one are left out.
- [Galleries](../viewer/src/render/layers/bridges/gallery.rs), light roofs on posts against noise or snow, come from Overture roads marked as covered, so only the browser has them. The mark says nothing about what is above: in a sample of 339 such stretches 238 lie below a building, others below a viaduct or on a lower level. Only 100 m or more in the open become a gallery. It has slats towards houses and stands open towards a parallel through road. Its height and frames are illustrative. A 680 m one adds 30 k vertices at most.
- The Car skyline uses the existing swisstopo elevation grid with shaded detail.

## Buildings

[`render/layers/buildings.rs`](../viewer/src/render/layers/buildings.rs) (tiles, budget), `buildings_mesh.rs` (footprints → meshes), `buildings_fit.rs` (walls give way to the road), `buildings_gpu.rs`, `shaders/buildings.wgsl`.

- Each frame tests building meshes against the camera and the sun separately. Buildings outside the picture can still cast shadows.

- Full browser views, including replay’s Car mode, start with OpenFreeMap. A tile waits up to 3 s for its [Overture](#sources) buildings. A nonempty tile replaces the building set as a unit. A later answer still replaces the plain buildings within 15 s of their appearance, or at a pause or seek, so no block is swapped mid-drive. Streets, bridges, registration and the driven road still apply. Fast and the native AP pane need only OpenFreeMap: there **3D map** has no Overture streets, lamps or wider tree data, and its road widths follow the class.
- A mapped height wins, then a storey count: 3.1 m each plus up to 2.4 m for ground floor and roof, as measured. Attached parts replace parent outlines. Underground features are skipped. In a sample of 60 places more than half of all buildings have neither, in some regions nine in ten.
- For those [`storeys.rs`](../viewer/src/render/layers/buildings_mesh/storeys.rs) starts from what is typical for the footprint and the class, then multiplies by how much taller than typical the known buildings around are (Gaussian, 90 m, then the tile's average). Houses only learn from houses and blocks from blocks, and a tall one counts for at most twice the tile's middle. So the same outline is a bungalow in a suburb of Perth and seven storeys in Lisbon.
  - Overture fills many heights in from Microsoft's aerial model, which reads too low by a factor that depends on the region: about 1.2 in Chicago, 1.8 in the Alps. Each tile learns it from its buildings that also have a storey count. A model height can raise a building and its neighbours, but never lower them.
  - Checked on 60,656 buildings of known height: 17,700 in Switzerland against swisstopo's surface model, the rest in 48 places elsewhere, where we hid a third of the mapped and surveyed heights. Median error abroad 2.8 m (6.3 m with a guess by footprint alone), off by more than half or double 10% (37%). Low suburbs 0.8 m (3.7 m), Swiss blocks of 15–20 m 4.3 m (7.6 m), of 20–30 m 7.4 m (12.4 m): the tallest stay too low. Where only landmarks are mapped, as in Jakarta, it gets worse.
  - Blocks get flatter with height, from 30% flat roofs at 9 m to 90% at 22 m. Garages, sheds and kiosks keep one low storey.
- An [open roof](../viewer/src/render/layers/buildings_mesh/open_roof.rs) is a flat slab on posts in every view, and the car may drive under it. Overture names them (`class` `roof` or `carport`). OpenFreeMap doesn't, so there a building is one if it contains a fuel point, fills 90% of its box, covers 30–900 m² and has no mapped height. Of 84 such buildings in some 70 tiles worldwide Overture calls 68 a roof, and most of the others look like one from above. The building *nearest* to a fuel point is a home as often as not, so a station whose point lies beside its canopy stays closed on the car's pane.
  - Few have a mapped height. The rest get 2.8 m below 40 m², 3.4 m below 80 m², 8 m from 1500 m² and 4.9 m otherwise or within 25 m of a fuel point. Posts are illustrative and leave mapped lanes free.
- Buildings start with the mapped footprint, base and peak height. OpenFreeMap groups many buildings at its five-metre fallback height. We treat that group as unknown and keep individual five-metre tags. Footings extend 0.3 m below ground. Both meshers take their [ridges](../viewer/src/render/layers/buildings_mesh/roof.rs) from the same plan, so a house has the same roof in every view. Explicit flat roofs stay flat. These roofs sample the central 44% along each axis to keep adjacent lawns and pavement off the eaves. Other roofs stay flat and preserve courtyards.
- Wall finishes and openings are illustrative. OSM colours tint the palette by a quarter. Full fits whole rows of windows to each wall, varies glass, blinds and shutters, and adds an entrance on a long outer wall where space allows. Apartments can have projecting balconies, stores have wider glass and canopies, and warehouses have high windows. These details use spare vertices after the main geometry fits.
- **3D map** and **Hybrid** have [their own mesher](../viewer/src/render/layers/buildings_mesh/map.rs) and [materials](../viewer/src/render/shaders/buildings_map.wgsl). Mapped heights, storeys, roof shapes and colours win. The rest is illustrative and drawn from the position, so it survives a tile change.
  - Rectangular and L, T or U plans get gabled or hipped wings with eaves. A wing is as high as the ridge that ends in it. Shallow strips and porches get a low roof of their own. City blocks slope to a flat top. Other roofs are flat behind a parapet.
  - Shops go on taller buildings facing primary, secondary and tertiary roads. Chimneys, balconies, canopies and rooftop units use vertices left after every wall and roof fits.
  - Windows, tiles and gravel fade to their average before they get finer than a pixel. At night about a quarter of the windows are lit, always the same ones, on the car's display too.
  - Beyond 140 m chunks leave out extras, parapets and fascias. They gain them as the car approaches.
  - Switching to or from **Satellite** meshes the chunks again.
- Full **Satellite** views in the browser use an [embedded set of 16 façade panels](../assets/landscape/facades.webp) made with OpenAI image generation. The decoded texture with mipmaps uses 3 MiB. The native viewer and browsers without the texture draw windows procedurally.
- In **Satellite** at Full, roofs sample the aerial photo. Flat roofs mix in gravel to limit colour bleed. The aerial layer composites its drawn tiles into two textures (`orthophoto.rs`), near over the 3×3 z19 tiles around the car (≈ 160 m, 1024² ≈ 0.15 m/px in the browser, 512² on the AP pane) and far over 3×3 z17 tiles (≈ 625 m, 1024² / 512²), and places them each frame with the registration, snap and nudge included. Each level refreshes immediately on entering a new block. As tiles load, only changed levels refresh (≤ 5/s each, one per frame). Offscreen ground tiles still contribute to roofs and alignment. Roofs use the near one where it has the photo, else the far one. Our sun shadows still fall on buildings, never on the photo. Walls take the photo's average colour within ~12 m (a low mip) at the palette's brightness and mild saturation, keeping the darker foot and windows; never the photo itself (vertical smears). Slate and clay roof colours where imagery isn't loaded, in Fast, or with imagery off; both ease in with registration.
- Blended: they fade in with registration quality and out with distance (150–300 m), so hazed walls never stand against the sky.
- Within 320 m (Full) or 300 m (Near), nearest first. A footprint belongs to the tile holding its centroid.
- A mapped building stands until something was measured inside it. A wall [gives way](../viewer/src/render/layers/buildings_fit.rs) to the recording car's own body and 30 cm of air: it moves aside, square to the driving direction, by at most 3 m. What the car drove right through goes. A recording tests its whole route whenever its [registration](#registration) changes, each place as the car will pass it. So the same houses stand whichever tile came first and wherever the replay started. On three drives of 6–8 km that took 7–8 ms on a desktop, 2 to 7 times a drive, and no house went or came back within 100 m of the car. An outline also goes with open road under 40% of it in eight net scans within 35 m: houses below a viaduct, and canopies the map doesn't call one. Parts starting 4.5 m up (passages) and [open roofs](../viewer/src/render/layers/buildings_mesh/open_roof.rs) stay. Lane estimates move nothing. In a turn they swing across whole blocks: over three recorded drives they covered 115 buildings, and the car's body touched 6, never by more than 2 m.
- A recording tests its route 250 m ahead and behind, so every wall stands before the car gets there. Live tests the path so far, moving traffic within 30 m that stays in a wall for 0.8 s (a wall it drives deep inside goes after 3 s) and the first 12 m of an engaged plan. A wall keeps its place through later registration changes and live windows, and starts over with a seek.
- Walls move and fade over about half a second of replay time. A wall between the camera and the car opens around the line of sight, by the pixel, and the rest of the building stays.
- Fades with registration quality. The illustrative town and farmhouses step aside where a tile loaded, or where OSM has no buildings.
- Budget: decoded off the frame (AP pane worker thread, browser one tile per frame), ~32 k vertices meshed per frame, 640 k (Full) / 320 k (Near) resident, 28 B each. Central Paris: decode 3 ms, plan 3.6 ms, 212 k vertices in 64 chunks of ≤ 0.35 ms. **3D map** meshes ~16 k per frame. Central Paris holds 259 k of 640 k (Full) or 255 k of 320 k (Near), ≤ 2.9 ms per frame on a desktop (`city_centres_fit_the_vertex_budget`, `FSDVIZ_TILES`).

## Greenery

[`greenery.rs`](../viewer/src/render/layers/greenery.rs) (`plant.rs` placement, `grove.rs` chunks, `hedges.rs`), [`canopy.rs`](../viewer/src/render/layers/canopy.rs) and [`canopy.wgsl`](../viewer/src/render/shaders/canopy.wgsl).

- Mapped trees, hedges, walls, fences and guard rails stand where OSM has them. Sizes and species are illustrative. A mapped trunk may stand right at the kerb with its crown over the road.
- Few street trees are mapped. A recording shows their trunks: [narrow things](../viewer/src/render/layers/laid/trunks.rs) at least 1.5 m high, where returns stop. So are lamp posts, signs and gates, so it takes five or more in a row within 3 m of the kerb, evenly 4.5 to 12 m apart and away from mapped buildings. Each tree stands where its trunk was measured, and gaps stay open for driveways. On three drives that found two avenues, both real, and missed rows of up to four trees.
- A recorded guard rail replaces mapped rails within 5 m and other barriers within 2.5 m.
- Woodland fills on a jittered 6.5 m grid. Unmapped land within 18 m of a small house counts as its garden. Gardens and parks get scattered trees and bushes, in **Hybrid** and **Satellite** also where the photo is mottled green. In four Swiss places, trees over 3 m, mostly 9–16 m tall, stood in 22–47% of the 6.5 m cells around small houses (swisstopo's surface model). Our gardens stay a little barer to keep the road in view.
- Planted once per 100 m chunk from the map and the first photo, two chunks a frame. Zoom and time never move a tree.
- Clear of roads, footways and buildings. Nothing invented grows within about 4 m of a mapped road: kerbs, driveways and junction mouths are not on the map.
- What the drawn kerb, a recording's pavement or a vehicle standing beside its road covers goes for good, until a seek. Live, eight more [scans](../viewer/src/analysis/open_road.rs) within 35 m must find open road at a trunk than not (at least 1.6 s). One scan alone errs more often than not. Plants fade in and out, also when a photo or a better tile replaces them. Lane estimates and a lost street match hide nothing.
- **3D map** and **Hybrid** reach 250 m, 130 m in Fast. Woodland thins out with distance. **Satellite** keeps mapped and photo trees within 115 m.
- One template of leaf cards for every distance, 44 down to 5 by size on the screen. At most 2160 trees. Crowns between the camera and the car dissolve.
- In **Satellite** on the AP pane, only Full detail uses plants. It keeps those identified in the imagery within 95 m, with up to 18 cards each. It plants one chunk per frame and keeps contact shade.
- Sun shadows in Full only, except over the satellite photo on the AP pane.

## Hillsides

**Layers → Road & scenery → Real ground height**. Off by default, and no terrain is requested while off. Browser only, with **Real buildings & bridges**. [`hillside.rs`](../viewer/src/render/layers/hillside.rs) (the field), `hillside_gpu.rs`, [`lift.rs`](../viewer/src/render/lift.rs) (its texture), [`elevation.rs`](../viewer/src/scenery/elevation.rs) (tiles).

- The road we drive stays flat, also where it climbs, and heights count from it ([`roads.rs`](../viewer/src/render/layers/hillside/roads.rs)). The terrain around rises by its height above our road, so terraces, banks and the houses on them stand where they belong. Land below our road isn't lowered.
- Another road lies level at its own height, smoothed along its length, with its paint and the traffic on it. From 1 m above ours on, in full from 2.5 m: less than that is our other carriageway, or lanes the car itself paints at zero. Bridges and tunnels don't count. Between two roads the lower one keeps the ground level and the slope shows as a bank.
- One field of 256² cells of 1.5 m, on the street map's anchor. Differences under 0.4 m are ignored. Anchors keep to a lattice within a z14 tile (`lattice` in [`redraw.rs`](../viewer/src/render/layers/street_map/redraw.rs)), so the next map has the same cells. Rounded elsewhere every 48 m, a house between two roads could measure from the other one and jump by metres.
- Level on every mapped road, its kerb and 1.2–2.4 m beside it, on the road's [remembered edge](#roadside-memory), wherever we drove, where vehicles stood and on a recording's forecourts. From there it rises at most 1 : 1.5, from an exact line and not from cell to cell, and steps up only behind a measured wall, not behind a guard rail, a hedge or a house front. That wall is drawn at least as high as the land 2 m behind it, up to 4 m (`hold` in [`barriers.rs`](../viewer/src/render/layers/barriers.rs)): the scans stop at 1.5 m. On three walls that was within half a metre of the photos. A low wall with a steep bank behind it gets too high.
- A house keeps one height, the land's at its door, wherever the field lies. Its footings become a stone cellar down to the bank. At the kerb it stays down.
- `lift_at` in `scene.wgsl` raises the ground, plants and lamps in the vertex stage. It never rises into the view from the camera to the car. The ground is drawn a second time as a mesh where it rises. That mesh leaves the road and its paint out. Ground steeper than about 1 : 2.5 is grass, whatever the map paves there. On a bank only the map and the remembered edge say where there is road, never a lane estimate.
- A new field is worked out over a few frames and eases in over 0.8 s. Paused, it shows at once. A tile that is missing, late or refused leaves the ground flat.
- Only zoom 15 is used. It resolves a terrace and exists where a fine national survey is open, for example in Zurich, Munich, London, Tokyo and San Francisco. Milan, Amsterdam and Sydney had none in December 2026. Coarser tiles blur the road into the slope, or include the roofs.
- Known limits. Of 1,158 houses passed within 40 m on three hilly drives, 7 have ground over 2 m up their front and 12 stand on more than 4 m of bare cellar. Houses 150–200 m away change height about once a minute. A wall grows to its height only once the scans have seen it, about 25 m ahead, and never above 4 m. Labels and debug boxes stay on the flat ground.
- On those drives it cost 0.13–0.22 ms of main thread per frame on average, and up to 10 ms in the frame that shapes a new field (`benchmark-frames.mjs`, draws not run).

## Haze

[`render/haze.rs`](../viewer/src/render/haze.rs) (report, ease), `scene.wgsl` `scenery_haze`.

- The stock haze is complete at 106 m, which would hide scenery past it. Drawn scenery opens it toward complete at 320 m (`HAZE_END`).
- Each layer reports presence: 0 when off, in the Park studio or with nothing loaded. Otherwise registration quality × how near its content is. Buildings count fully within 150 m and not at all past 320 m; imagery counts its covered share of tiles.
- The renderer takes the strongest report and eases it at 1 per second. Frames keep drawing while it moves, so tiles arriving never pop.
- Never thicker than stock: with nothing drawn the look is unchanged. With the valley, the opened haze tops out at 82 %.

## Light

[`analysis/celestial.rs`](../viewer/src/analysis/celestial.rs) (positions), [`render/daylight.rs`](../viewer/src/render/daylight.rs) (palette), `scene.wgsl` `recorded_light`.

- Replay only. The log's UTC clock and GPS place the sun and moon, the heading aims the shadows. Without either, daylight. **Signals only**, raw rasters and golden-hour scenery keep their own light.
- The palette follows the sun's altitude in 0.1° steps, so the cached car body survives. Exposure drops as the sun climbs, or paving and plaster would bleach. The key light stays above 14° to keep shadows inside the map.
- `REPLAY` (`env_gpu.rs`) is false in the native build, which compiles these branches out. The dashboard keeps the display light.
- `glow.rs` blends halos and vehicle light pools in one instanced draw. Traffic and the car share `low_beam` (`scene.wgsl`): dipped, reaching farther to the right. `renderer/post.rs` adds bloom in Full only and stops when the frame budget drops shadows.
- [`lamps.rs`](../viewer/src/render/layers/lamps.rs) places street lamps in **3D map** and **Hybrid**: mapped ones, or illustrative rows along built-up streets with no mapped lamp within 120 m. Those stand behind the sidewalk, at least 20 m from a junction and never on a median or an island. Up to 160, off every carriageway and the driven path. Positions follow the tiles.
- Their pools are baked into a 256² ground texture (384 m) in the frame's bind group ([`street_light.rs`](../viewer/src/render/street_light.rs)), so one sample lights roads, walls, trees and cars. Rebuilt after 45 m or on new tiles. Masts on road the car saw are hidden until the next rebuild.
- The residential streets in the loaded tiles set the direction and strength of the glow on the night horizon.
- Asphalt is matte: no reflections. `road_maps.rs` turns the asphalt photo into a level, crack-free aggregate, because repeated cracks read as lane marks. The road and the map share it.

## Privacy

- Tile requests reveal the area you view to OpenFreeMap, Overture (Amazon S3), swisstopo, Esri, (with **Real ground height**) Mapterhorn and (with a key) Google: z14 street, building and bridge tiles are ~1.6 km wide, z13 land tiles ~3.3 km, z15 terrain tiles ~0.8 km, imagery tiles ~200 m. A replay asks for the streets and land along its next 500 m, too. They carry no cookies; no referrer except the browser's origin to Google (referrer-restricted keys need it).
- Mapterhorn [keeps addresses and tile paths](https://mapterhorn.com/privacy-policy) for up to 30 days.
- Turn both layers off to send no requests. The AP pane: `fsd viz ours --no-scenery`.
- Browsers keep OpenFreeMap and SWISSIMAGE tiles in the Cache API (64 MiB, oldest out first, HTTPS pages only). Overture, Esri and Google use memory and the browser HTTP cache only.
- The dashboard's CSP allows exactly these hosts in `connect-src`, except Mapterhorn. Its Live view never asks for terrain, and a replay opened there stays flat.

## Sources

| Layer | Where | Provider | Zoom |
| --- | --- | --- | --- |
| Buildings, streets and bridges | everywhere | [OpenFreeMap](https://openfreemap.org) vector tiles (OpenMapTiles `building`: `render_height`, `render_min_height`, `colour`, `hide_3d` and [`transportation`](https://openmaptiles.org/schema/#transportation) lines with `brunnel`, `class`, `oneway`, `ramp`, `layer`) | 14 |
| Building details | worldwide, Full browser views | [Overture Maps Buildings](https://docs.overturemaps.org/examples/overture-tiles/) via PMTiles | 14 |
| Trees, lamps, crossings, barriers, land use, water | Full browser views with a map | Overture `base` | 13 |
| Classified roads: width, direction, surface, structure, cover | Full browser views with a map | Overture `transportation` | 14 |
| Terrain | Browser with **Real ground height**, where zoom 15 exists | [Mapterhorn](https://mapterhorn.com) elevation, 512 px lossless WebP in Terrarium encoding | 15 |
| Imagery | everywhere | [Google Map Tiles API](https://developers.google.com/maps/documentation/tile/2d-tiles-overview) satellite (§ Google) | ≤ 20 |
| Imagery | fallback: tile wholly inside Switzerland | [SWISSIMAGE](https://www.swisstopo.admin.ch/en/orthoimage-swissimage-10) WMTS, EPSG:3857 | ≤ 20 |
| Imagery | fallback: elsewhere, or SWISSIMAGE missing | [Esri World Imagery](https://www.arcgis.com/home/item.html?id=10df2279f9684e4a9f6a7f08febac2a9) | ≤ 19 |

- The browser requests byte ranges from the pinned [Overture archives](../viewer/src/scenery/overture.js) for release `2026-12-16.0`. Reject non-range replies and tiles over 4 MiB compressed or decoded. Keep OpenFreeMap on missing, oversized or invalid tiles and network errors. Recheck the archives when updating the release.
- `base` and `transportation` tiles are mostly provenance (central Paris: 17 MB decoded). They may take 6 MiB compressed and 24 MiB decoded in the browser. `slim` drops unread layers, features and values in slices of 4 ms, and the viewer gets at most 4 MiB (Paris: 1.4 MB).
- Skip Overture's `land_cover` layer: ESA WorldCover is CC BY and not credited.
- OpenFreeMap's current build comes from its TileJSON (`https://tiles.openfreemap.org/planet`, `tiles[0]`), resolved once and again when a tile returns 404.
- Switzerland is a coarse outline drawn inside the border: SWISSIMAGE outside it is a blurred filler. Out-of-bounds tiles answer 400 → missing → Esri.
- Esri's grey "Map data not yet available" tile counts as missing.
- Credits, on the scene and in full in the Layers panel: © OpenStreetMap contributors (ODbL) · OpenFreeMap · OpenMapTiles; SWISSIMAGE © swisstopo; Esri, Vantor, Earthstar Geographics, and the GIS User Community (Esri asks for no offline tile export); © Mapterhorn with a link to its [national surveys](https://mapterhorn.com/attribution).
- Test tiles `base-13-4285-2879.pbf` and `transportation-14-8570-5759.pbf` — cut from Overture at a roundabout in Lucerne without provenance, © OpenStreetMap contributors, ODbL.
- Test tile [`14-8549-5810.pbf`](../viewer/src/scenery/testdata/14-8549-5810.pbf) — unmodified OpenFreeMap tile, © OpenStreetMap contributors, ODbL.

## Google

Optional, with the visitor's own [Map Tiles API](https://developers.google.com/maps/documentation/tile/2d-tiles-overview) key. The website has none built in. [`scenery/google.rs`](../viewer/src/scenery/google.rs).

- **Layers → Aerial imagery → Google API key**: kept in local storage, sent only to `tile.googleapis.com`, shown again by its last four characters. **Clear** removes it.
- A host can supply a key by setting `__FSDVIZ_GOOGLE_KEY__` before it starts the viewer, as the car's dashboard does. The visitor's own wins. None is ever compiled in.
- Without a usable key, over the daily cap or refused: SWISSIMAGE, then Esri.
- One session per key, renewed an hour before it expires and after a 400. 401 and 403 switch Google off for 15 min. 429 and unreachable sessions for 1 min, doubling to 30.
- Daily cap: tiles per UTC day, default 5 000. Set a quota in the Google console too.
- Tiles stay in memory for at most an hour, never in a disk or browser cache.
- Restrict a browser key to the Map Tiles API and to the site's address.

## Registration

The scene follows local poses; GPS only anchors and orients it.

- **Recordings** are solved as a whole ([`analysis/geo/drive.rs`](../viewer/src/analysis/geo/drive.rs)). Local poses barely drift: one rotation and one distance scale put 1.7 km of driving within about 3 m of its GPS fixes. The map therefore moves only as far as the odometry strayed, by distance driven, and stands still when the car does.
  - A knot every 10 m holds the car's place and rotation. Odometry ties neighbours (6 cm and 0.07° per knot). Bends loosen it, because the tyres slip outwards with the square of the speed and the gyro's scale is not exact. Fixes pull weakly, because a GPS error of 4–5 m can last for hundreds of metres.
  - [Mapped roads](#town-streets) pull across the driving direction only, and only outside the range the lanes beside the car allow. A short piece drawn metres off loses its vote. A road that disagrees for 100 m or more moves the map, even against GPS.
  - The [car's own map match](map-service.md#which-road), where recorded, picks among roads side by side or above each other. Live does the same.
  - Solving takes under 10 ms for a 4 minute drive. It runs again when a tile brings new roads or more of the file loads. It starts from GPS each time, so the order of the tiles makes no difference. What that changes near the car eases out over a few replay seconds, or at once while paused. Seeks land on the solution directly.
  - Pose gaps split the drive. Each part is solved alone.
- **Live** can't look ahead ([`analysis/geo.rs`](../viewer/src/analysis/geo.rs)). Once a second it compares up to 600 fixes from the last 60 s with local motion. Repeated coordinates count once at their first timestamp. Cauchy weights reduce the influence of GPS jumps. GPS headings contribute above 2 m/s. At rest they only orient a map, within about 4°.
  - A live window swap carries forward the fixes and poses needed by both knots, plus the current road snap. A stop can outlast several windows without losing its moving approach.
  - Heading and position are refitted with a 3.3 s time constant, blended back to the longer fit when recent motion gives a weak direction. Road snap handles residual lane offsets.
  - Frames blend the two knots before `t`: continuous and identical in a rolling window. The map fades in as the car moves and never fits across a pose gap.
- The distance scale is learned from GPS, favours 1× on short tracks and is capped at ±2%. It applies only to the car's displacement. Photos and buildings keep their geographic dimensions.
- `quality` (0–1) follows the expected error 200 m out (≤ 2 m → 1, ≥ 8 m → 0) and fades 10–60 s from the nearest fix. Photos use it. The 3D map uses `presence`: full up to 18 m, gone at 30 m or 60 s from a fix.
- Without local poses the pose plane is the GPS route's own: exact.
- Fixes lie ahead of the rear axle: 0.8 m, plus 40 ms of travel (`antenna` in [`geo.rs`](../viewer/src/analysis/geo.rs), recordings and live alike). Turns and changes of speed tell the two apart without a map: three drives gave 0.7–0.9 m and 30–50 ms. That is one car, so another model may differ by some decimetres.
- After that a drive's fixes still lie about 1.4 m off the map, the same way for the whole drive. That is probably the map's datum. Learning it from the roads gained recordings under 5 cm, and holding a live correction for longer than a minute gained nothing, so it stays.
- Measure movement and fit on a recording with [`registration_replay`](../viewer/src/render/layers/registration_replay.rs). It lists the map tiles it needs. Judge a change by the tail of the misfit and by buildings on the road, as well as by movement.


## Road snap

With **Real buildings & bridges** enabled, [street alignment](#town-streets) controls the placement of every layer, including in Satellite. If no street can be matched, the previous correction fades toward GPS. Imagery plays no role in this decision.

Only the standalone Satellite view with vector scenery explicitly disabled can [match against the photo](../viewer/src/scenery/snap.rs).

- Every 250 ms the viewer checks lane edges from 24 m behind to 64 m ahead against the original GPS photo. Each 8 m section votes for the brightest narrow paint, searching ±8 m in 12.5 cm steps and interpolating the peak. Paint must be darker 0.5 m and 1 m to both sides, so kerbs, verges and concrete strips never count. A rival peak over 1.5 m away within 20 % voids the section.
- Only edges the car reports as painted (solid or broken) vote; all edges when it reports no styles. Kerbs would otherwise pull the photo a lane over. The photo needs two distinct edges.
- Adjacent lanes share one vote for their common divider. The largest group that agrees within 50 cm determines lateral offset and yaw (±3°). Requires five sections spanning at least 20 m, and two edges showing paint at the result (±37.5 cm). A lane over, one usually lies on asphalt or grass.
- Otherwise each edge is pooled along its length and the edges summed per offset (each capped, so a bright rail can't win alone); two must show paint. Lateral only. Paint repeats every lane, so scores are weighted by a 4 m Gaussian around GPS: a lane-over alias needs clearly more paint.
- Replay a recording against cached tiles: `snap_replay` in `aerial_gpu.rs` (prints estimates and the lock, writes top-down PNGs).
- Photo-only alignment takes four agreeing estimates (~1 s) to lock and twelve (~3 s) to move a lock. After a miss, one estimate agreeing with the old lock resumes it. A confirmed street can lock immediately and follow bends. Shifts over 1.5 m still require repeated agreement. Manual nudges apply after matching.
- Luminance copies of z17+ tiles (64 KiB each, counted in the texture budget) feed it.
- With vector scenery enabled the snap eases out changes of a recording’s [solution](#registration).
- On a paused seek over 2 s, **3D map** and **Hybrid** clear the previous fit before positioning anything. The recorded road stays visible. The viewer surveys tiles every 40 ms when lane observations are available. It gives cached tiles 0.3 s to align and allows up to 1.8 s when nearby streets are still loading or drawing. The map and vegetation prepare together during this interval. After that the map shows by GPS and the first fix, up to 8 s later, glides it into place. So does any later tile that changes a recording's solution. All layers share one transform.
- Playback starts immediately. After placement, corrections advance only with replay time, capped at 0.7 m and about 0.5° per replay second. The overview camera compensates for gradual map rotation. Tiles can still load while paused.
- A standalone photo settles in about a second of wall time. All modes hold through gaps, fade over 30 s without estimates and start over after a large seek or lost registration.
- `Scenery::geo` applies it: imagery and buildings move together. Nothing measures along-track offsets. The correction stays fixed to the ground through a turn, so the previous street supplies one. It fades over 60 s.
- **Layers → Aerial imagery → Offset** nudges by hand on top (0.25 m, 0.25°), per recording in local storage, and shows the auto snap. The AP pane: auto only.

## Tiles

[`scenery/`](../viewer/src/scenery/) — API summary in `mod.rs`.

- Web Mercator math, providers, URLs and the Switzerland test — `tile.rs`.
- Layers ask for every wanted tile every frame, nearest first. Tiles no longer asked for never start.
- Cache — LRU by count and bytes, one fetch per tile, 30 s timeout, retry after 2 s doubling to 5 min, all fetches pause 5 s–2 min after four failures in a row. Missing tiles are never asked again while cached. Bodies over 4 MiB count as missing.

| | Tiles | Bytes | Concurrent |
| --- | --- | --- | --- |
| Browser | 384 | 64 MiB | 6 |
| AP pane | 192 | 32 MiB | 4 |

- Street details ([`nearby.rs`](../viewer/src/scenery/nearby.rs)) fill `Scenery::details` for the tree, lamp, road and ground layers. Two tiles load at a time after the car's street tile. One decode step runs per frame. Renderers get what lies within 500 m, cut again every 100 m. Without them every layer keeps its fallback.
- Features belong to the tile that holds them: points and lines stop at its edge. Underground features are skipped. Road attributes that cover part of a segment split it there. Where they lie on a segment that crosses tiles follows from its length, added up over them ([`segments.rs`](../viewer/src/scenery/mvt/segments.rs)); a tile decoded too early is read once more. Until then, or with an end out of reach, they apply when they cover over half of it.
- Overture has no roundabout flag. [`roundabouts.rs`](../viewer/src/scenery/mvt/roundabouts.rs) follows the drawn direction round a circle. A ring has one road class above service. Without one-way tags it needs two arms. Rings cut by the tile's buffer are missed.
- Crossings count as zebras only when tagged as marked. Without a colour tag they are yellow in Switzerland and white elsewhere.
- Overture and Mapterhorn failures retry after 2 s, doubling to 5 min, and never pause the other providers. A replay takes late buildings for only 15 s, so a long wait would leave the plain ones standing.
- MVT decoder (`mvt.rs`) — building outlines and holes with heights (1 Mi points and 256 Ki rings), bridge lines (8,192 points and 512 lines), streets (16,384 points and 2,048 lines).

## Native protocol

The AP pane asks the controller for tiles; the controller fetches them. Enabled by the renderer's trailing `--scenery` argument, then `--google` when the controller has a usable Google key. Rust — [`scenery/wire.rs`](../viewer/src/scenery/wire.rs). Little-endian.

Request, renderer stdout, 11 bytes, between frame replies (first byte 60) and counters (first byte 0):

| Bytes | Field |
| --- | --- |
| 0 | `1` |
| 1 | source: 0 OpenFreeMap, 1 SWISSIMAGE, 2 Esri, 3 Google |
| 2 | z (≤ 14, 20, 19, 20 per source) |
| 3–6 | x, u32 (< 2^z) |
| 7–10 | y, u32 (< 2^z) |

Response, renderer stdin, between FSD batches. Header shaped like a batch header, which always has width ≥ 200:

| Bytes | Field |
| --- | --- |
| 0–3 | `0` (width, height) |
| 4–7 | payload length, u32: 12 + body |
| 8 | flags `0x40` exactly |
| 9–14 | `0` |
| payload 0 | source |
| payload 1 | z |
| payload 2 | status: 0 ok, 1 missing, 2 failed, 3 refused (Google only) |
| payload 3 | `0` |
| payload 4–11 | x, y, u32 |
| payload 12– | body: 1 B–4 MiB when ok, empty otherwise |

- A background record is a header alone: flags `0x80` exactly, byte 9 = 0 **Satellite**, 1 **3D map** or 2 **Hybrid**, the rest `0`. It applies from the next batch, in any gear. Without one, and without `--scenery`, the pane shows **Satellite**.
- Any other width-0 header ends the stream.
- Answer every tile request once: ok, missing (404, 204, out of bounds, empty body), failed (network, 5xx, timeout, queue full) or, for Google, refused (no key, off, daily cap, 401/403/429): the renderer then draws the free sources for 5 min. Unanswered requests expire after 30 s.
- At most 4 requests are outstanding. Answers beyond 8 queued are dropped.

[Viewer](viewer.md)
