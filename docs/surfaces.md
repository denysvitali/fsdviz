# Regional street surfaces

The browser's full 3D map and Hybrid views stream additional ground polygons wherever the [catalog](../public/surfaces/index.json) has data. The existing road network supplies street classes and connectivity everywhere. Measured kerbs, traffic and paint still come from the recording. The [connected street regions](#connected-streets) also supply precomputed vectors to the native pane and capture mode.

## Exploring without a recording

[Open the explorer](https://denysvitali.github.io/fsdviz/?map) or choose **Explore the 3D map** on the welcome screen. The place menu accepts decimal latitude and longitude. Drag to move, scroll or pinch to zoom, and right-drag or use two fingers to tilt and rotate. **Fly** cruises forward until you pause, drag or press Escape. Use W/S to move, A/D to steer and Q/E to tilt. Copy the URL to share the camera position.

To compare the road shapes in Lugano, open **Layers**, turn off **Aerial imagery**, then toggle **Regional surfaces**. Zoom 14 and above uses the same packs as replay. Aerial imagery covers the vector ground layers. Outside the pilots the explorer still shows the general map.

The explorer uses [MapLibre GL JS](https://maplibre.org/) and WebGL2. It loads separately from the Rust viewer. The default view drapes SWISSIMAGE over terrain inside Switzerland and uses Esri imagery elsewhere. In vector mode the simplified building shapes and heights come from OpenFreeMap. The explorer draws individual trees at zoom 15 and above only in the Lugano area with clearance checks. See the [map providers and credits](scenery.md). Map requests reveal the area in view to providers. Published surface tiles reuse the replay cache when available, then the browser HTTP cache.

### Connected streets

Choose **Street** on the map and pick a city. From the [Lugano waterfront](https://denysvitali.github.io/fsdviz/?map&street#333), **Explore roads** carries the camera into the connected network. Ride to either end of the survey to continue automatically. Use the following controls on a connected street.

- Press **Ride** or Space. Move with W/S or the two hold buttons. Pick a turn with A/D or tap its name as you approach an intersection.
- Drag to look around, tap **Ahead** to align, or turn 180°. One-way connections constrain the suggested turns. This is a free camera, never a routing or driving aid.
- Tap the inset map to jump. Expand it to see the available area. Open the city menu to jump by street name. The URL stores latitude, longitude and heading.
- Use the Street View link to compare the camera position and heading. Google gets those coordinates when you follow the link. Only use Google for visual checks.

The [city catalogue](../public/streets/index.json) gives the current extent, combined road length and asset hashes. Each pilot spans 4,096 metres on each side. A coverage edge ends the available data. A dead end belongs to the road network. Each city keeps the largest connected component of the extracted street graph. Some restrictions, temporary layouts and private access may be missing.

The explorer and the car read two outputs from the same compiler. Three.js draws the detailed street meshes. The Rust renderer gets the roads, ground, paint outlines, trees, lamps and buildings as compact vectors and projects them into the car's coordinate frame. The car's own road observations have priority. Parked cars from the explorer never enter the live view. The native AP renderer, dashboard and offline capture bring the vector subset with them. The website requests nearby vectors on demand. Outside the pilot regions the existing scenery providers still apply.

#### Rebuilding a region

Install the [Python dependencies](../scripts/surfaces/requirements.txt), `osmctools` and `osmium-tool`. Run from the repository root. Use a dedicated cache outside the checkout and retain it to reproduce an input snapshot. Run one region at a time on small machines. The minimum build needs a PBF and Mapterhorn coverage. The supplementary inputs below improve accuracy.

```sh
cache=/tmp/fsdviz-map
out=/tmp/fsdviz-publish
tools=scripts/surfaces
python "$tools/network_extract.py" --cache "$cache" lugano
python "$tools/orthophotos.py" --out "$cache/photos" lugano
python "$tools/road_survey.py" --out "$cache/survey" lugano
python "$tools/canopy.py" --out "$cache/canopy" --nfi 2024 lugano
# Place the Ticino register archive in "$cache/gwr/ti.zip" or omit --gwr.
python "$tools/streets.py" --cache "$cache" --out "$out" --survey "$cache/survey" \
  --detail public/riva --gwr "$cache/gwr" --canopy "$cache/canopy" lugano
python "$tools/check_streets.py" "$out"
```

Use `--config` with the same JSON array in the extractor and compiler to add regions. Supply a local regional `.osm.pbf` with `--source` where the extractor has no default. The radius in metres is a multiple of 256. Keep city IDs unique and their z14 tile extents disjoint within a publication.

```json
[{"id":"zurich-east","name":"Zürich East","country":"CH","lat":47.38,"lon":8.64,"radius":1024}]
```

- `road_survey.py` stages public cadastral and road plans or reads a supplied export. A local `<city>.geojson` may also supply WGS84 polygons with `surface` (road, walk, island) or `kind` (crossing, bus).
- `tree_inventory.py` prepares municipal data for Como, Paris or Vienna. `canopy.py` supports `--meta` for CHMv2 or `--source` for vegetation heights above ground. The Swiss NFI years used here are 2024 for Lugano, 2022 for Zurich and 2021 for Bern. Swiss building archives use the canton filenames `ti.zip`, `zh.zip` and `be.zip`.
- The validator reads the actual published bytes, checks references, connectivity, road continuity at tile boundaries, surface and paint heights, trunk clearance, and the integrity and extent of the regional vector files. Compare the final renders with Street View in both directions, especially crossings, gaps, refuge islands and lane markings. Record disagreements and dates. Keep validation imagery out of the publication.

#### Measuring crossings across regions

The [regional compiler](../scripts/surfaces/streets.py) looks for staged images in `$cache/photos/<city>/` by default. Pass `--photos DIR` to select another snapshot. Compilation itself does not download orthophotos. Stage only the regions being rebuilt.

```sh
python "$tools/orthophotos.py" --out "$cache/photos" berlin stuttgart vienna ljubljana paris

# Around the Swiss–Italian border, keep the two national grids separate.
python "$tools/countries.py" --out "$cache/survey" --cache "$cache"
python "$tools/orthophotos.py" --out "$cache/photos" @como @lugano
python "$tools/orthophotos.py" --out "$cache/photos" --lombardy "$cache/survey/countries.geojson" @como @lugano
# Also pass --survey "$cache/survey" to streets.py for per-road country selection.
```

| Region | Aerial source |
| --- | --- |
| Berlin and Stuttgart | Geoportal Berlin TrueDOP and LGL-BW DOP20 respectively |
| Vienna | Stadt Wien MA 41 orthophoto sheets |
| Como and Lugano | SWISSIMAGE where available, then Ortofoto 2024 © MASAF, AgEA / Regione Lombardia in the Italian coverage area |
| Slovenia | [GURS DOF025](https://podatki.gov.si/dataset/ortofoto), 25 cm RGB, CC BY 4.0 |
| Metropolitan France | IGN BD ORTHO via [Géoplateforme](https://data.geopf.fr/wms-r/wms?SERVICE=WMS&REQUEST=GetCapabilities) |

For another region or an offline survey, use `orthophotos.py --out DIR --source mosaic.tif --credit "Provider and year" --license URL CITY` with a fresh output directory. Supply a north-up 8-bit RGB GeoTIFF or VRT with a projected metric EPSG code and pixels no larger than 25 cm. Use the same `--config` as the compiler for custom cities. Verify reuse rights for ground colours as well as paint and include credits when publishing.

1. [City roads](../scripts/surfaces/city_roads.py) starts at mapped crossings. Surveyed kerbs can refine the span. Explicit transverse lines, refuge islands, raised crossings and the detailed waterfront have separate handling.
2. [Aerial registration](../scripts/surfaces/ortho_paint.py) samples along and across the road every 10 cm. It fits repeated white bars, or yellow in Switzerland, and checks for a red background in Italy. The sampling interval does not increase the source resolution. A successful fit supplies the offset, angle, length, spacing and count for both explorer and car geometry.
3. Missing or ambiguous images leave the surveyed crossing footprint or [local marking rules](../scripts/surfaces/crossings.py) in control. Check the build log for missing tiles, empty patches and matches among eligible candidates. The match count measures detector fits before clipping. It does not count every crossing or prove the published geometry is correct. Validate the renders from both approaches with Street View before publishing.

#### Publication and format

Serve the completed directory as `streets/` under the application root. Serve the binary files as bytes without an additional Content-Encoding. Publish immutable objects before replacing the small, revalidated `index.json`. Keep older objects available through the client cache lifetime. For a repository release replace `public/streets` with a validated, clean build, then rebuild both viewers.

- The catalogue and compressed graph have versioned readers in [catalog.ts](../src/map/street/catalog.ts) and [network.ts](../src/map/street/network.ts). All coordinates refer to the city's local Mercator frame scaled to metres at its latitude. X increases east and Z south. Heights are relative to the datum. A graph has street names, directed edges with node identities and centimetre polylines, and a dictionary of cell indices to [pack hash, byte offset, length].
- An explorer pack groups up to 4 × 4 independent 256 m gzip members. A range request retrieves one member. A host returning HTTP 200 can serve the entire pack. The browser retains five full packs in memory and up to 256 validated compressed members in Cache Storage.
- [stream.ts](../src/map/street/stream.ts) reads a little-endian u32 JSON header length, the padded header, 33 × 33 int16 ground heights in centimetres, then meshes. Each mesh stores transposed, delta-encoded zigzag uint16 data with low bytes first, followed by indices in the same representation. Positions use 2 cm in X/Z relative to the cell centre and 1 cm in height relative to its base. Optional UVs use 1/64 units. Props use city coordinates.
- Each `live` record gives the Web Mercator z14 tile X, Y and hash of a checksummed Zstandard-compressed vector tile, extent 131072. The coverage rectangle allows the base map to fill partial tiles. The Rust build checks the catalogue, generates a sorted spatial index and embeds vectors only for offline clients. Updating the car's regions requires rebuilding its artifact.

#### Regional data credits

Derived OSM data in [public/streets](../public/streets/) is available under [ODbL 1.0](https://opendatacommons.org/licenses/odbl/1-0/). The compiler clips, reprojects, simplifies and classifies source features. It estimates omitted lane widths, markings, façade styles and some tree sites. The following sources contribute to the regional builds.

- © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright) via [Geofabrik](https://download.geofabrik.de/europe.html), [Mapterhorn](https://mapterhorn.com/attribution/) for elevation and landscape imagery.
- Switzerland uses SWISSIMAGE and swissSURFACE3D © swisstopo, [Swiss NFI vegetation heights](https://www.lfi.ch/) © WSL and FOEN, and the [Federal Register of Buildings and Dwellings](https://www.housing-stat.ch/) of the Swiss Federal Statistical Office. Misurazione ufficiale © Cantone Ticino. Amtliche Vermessung © GIS-ZH, Kanton Zürich. Amtliche Vermessung vereinfacht © Amt für Geoinformation des Kantons Bern.
- Como uses Regione Lombardia, [DBGT 2.0](https://www.geoportale.regione.lombardia.it/), road and tree data, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
- Berlin uses Straßenbefahrung 2014/2015 SenMVKU, Geoportal Berlin TrueDOP20RGBI 2026 and vegetation heights 2020, [dl-de/zero-2-0](https://www.govdata.de/dl-de/zero-2-0).
- Stuttgart uses LGL-BW (2026) Datenlizenz Deutschland - Namensnennung - Version 2.0, [www.lgl-bw.de](https://www.lgl-bw.de/), [dl-de/by-2-0](https://www.govdata.de/dl-de/by-2-0).
- [Ville de Paris](https://opendata.paris.fr/) provides the Plan de voirie and tree inventory under ODbL.
- Vienna uses FMZK, orthophotos and the tree inventory. Datenquelle: Stadt Wien – [data.wien.gv.at](https://data.wien.gv.at/), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
- [CHMv2](https://registry.opendata.aws/dataforgood-fb-forestsv2/) © Meta and World Resources Institute, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), for canopy height estimates in Como, Stuttgart and Ljubljana.

### Riva Vincenzo Vela street pilot

[Open the waterfront](https://denysvitali.github.io/fsdviz/?map&street) or select **Street** on the map. **Ride** moves along the street. Drag to look around, use the slider or scroll to move, or use W/S and A/D. **Google Street View** opens a separate page at the current position and heading. No Google images are included. The latest available panorama may differ from the survey.

The street viewer loads one precomputed corridor pack and shared textures on demand through the browser cache. It uses Three.js and WebGL2. The browser decompresses triangle data, places instances, projects shadows and moves the camera. It draws a frame only when something changes. Railing bars, louvres, cobbles and twigs are skipped beyond 60–130 m (`reach` in [instances.ts](../src/map/street/instances.ts)). The explorer, street pilot and Rust replay are separate renderers. Their coverage differs.

The offline build combines these open sources:

- The 2020 [swissSURFACE3D](https://www.swisstopo.admin.ch/en/height-model-swisssurface3d) laser scan © swisstopo gives ground heights, the shoreline, jetties, mooring posts, boats, lamps, parked cars and most trees. The kiosks and vaulted halls on the quay are measured in it too, as swissBUILDINGS3D leaves them out.
- The Ticino survey gives the kerbs, side streets, lawns and the lake.
- The 2024 aerial photo, SWISSIMAGE © swisstopo, is newer than the scan. It gives the colours of road, paving and leaves, the red benches, and which trees still stand. The clipped trees along the promenade changed after the scan, so their outlines come from the photo and only their heights from the scan. Railings, lanterns, chains, manhole covers, the signal gantry, pedal boats and the lake steamer are lists read off the photo by hand in `riva_furniture.py`, and the cobbled squares are outlines in `riva.py`.
- © OpenStreetMap contributors for bins, bus shelters, terraces, fountains, parks and more benches.
- The [Federal Register of Buildings and Dwellings](https://www.housing-stat.ch/) of the Swiss Federal Statistical Office gives storey counts and construction periods where matched.

The detailed strip runs 54 m into the town and about 120 m past the end of the ride. Beyond it the ground has plain colours and only follows the outlines of the survey.

Both the map and the street view use the resulting trees. Trunks stand at least a metre from surveyed roads and rendered asphalt. The tests read back the published files to check this. Branches can overhang the pavement. Markings, furniture and facade materials are approximate. Leaves are camera-facing cards placed on the scanned crown. `leaves.py` bakes their textures and cuts the broadleaf ones from a picture made with OpenAI image generation. The window interiors were made the same way. The road grain is [Asphalt 02](https://polyhaven.com/a/asphalt_02) (CC0) without its cracks, which would repeat. No recording is needed to rebuild.

Cars, the bus and people are invented. [traffic.ts](../src/map/street/traffic.ts) takes them from `assets/models`. Like the waves they move only while you ride or hold a key.

The route follows © OpenStreetMap contributors via OpenFreeMap, [ODbL 1.0](https://www.openstreetmap.org/copyright). The derived route and street data are available under that licence in [public/riva](../public/riva/). The distant terrain uses [Mapterhorn](https://mapterhorn.com/attribution) and SWISSIMAGE © swisstopo. See below for the building and street polygon sources.

#### How the waterfront zebra crossings are built

At [slider 375](https://denysvitali.github.io/fsdviz/?map&street#375), the camera is at 455 m along the reference route. The slider indexes one-metre samples starting at 80 m. The crossing ahead is at 466.5 m, with **11 yellow bars** about 1.10 m apart, centre to centre.

1. **Sample the road.** [`ortho.py`](../scripts/surfaces/ortho.py) packs the 2024 [SWISSIMAGE DOP10](https://www.swisstopo.admin.ch/en/orthoimage-swissimage-10) aerial survey © swisstopo into [local tiles](../public/ortho/). [`riva.py`](../scripts/surfaces/riva.py) follows the OSM centreline and finds road edges from the Ticino survey. [`markings.py`](../scripts/surfaces/markings.py) samples RGB every 10 cm along and across that curve, out to 6.5 m on each side.
2. **Find the pattern.** `crossings()` scores bright yellow pixels and looks for roughly metre-spaced peaks across the road that persist for several metres along it. At least five visible bars must support the fit. The compiler estimates the first bar, spacing, count and angle. Regular spacing lets it fill gaps in shadow. It rejects rows outside the road edges.
3. **Draw the bars.** `drape()` constructs 0.5 × 4 m bars, clips them to the asphalt and clears a 4.4 m gap in the other paint. It splits the polygons into triangles that follow the road grade, 12 mm above the surface. [The browser](../src/map/street/scene.ts) reads mesh counts from `street.json` and draws the yellow triangles from [`street.bin`](../public/riva/street.bin). Detection runs offline.
4. **Verify the result.** The build stops for review if the four crossings change in number or shift by more than a metre. [`test_published_markings`](../scripts/surfaces/test_build.py) reruns detection and checks the shipped triangles for 7, 7, 11 and 11 bars, with no white line through the rows. Run `PYTHONPATH=scripts/surfaces python -m unittest test_build.StreetTests.test_published_markings` from the repository root.

The surrounding lane transitions, bay outlines and symbols in [`riva_paint.py`](../scripts/surfaces/riva_paint.py) are hand-measured approximations from sheet 2717-1095, using 2021 imagery where the 2024 view was obscured. Their offsets are specific to this route. The camera follows the through lane.

**Connected streets** use a separate [crossing pipeline](../scripts/surfaces/city_roads.py). It starts with mapped crossings, uses survey polygons or [aerial measurements](../scripts/surfaces/ortho_paint.py) where available, and falls back to [local marking rules](../scripts/surfaces/crossings.py). With `--detail public/riva`, the [regional compiler](../scripts/surfaces/city_detail.py) replaces its paint inside the waterfront survey area with the pilot’s triangles converted back to polygons.

#### Checking and rebuilding the pilot

**Required visual check.** Open the built scene and use **Google Street View** to check the position, heading and approach on both sides of each crossing. Compare solid and broken lines, bus lane changes, markings through the bend, and starts and ends of hatching. Check the date and the actual panorama returned. Record unmatched views and any remaining differences. Keep Google imagery out of generation and publication.

| Slider position | Check |
|---|---|
| 100, 181, 260, 333 and 480, looking left | Building outlines, roof edges and storey counts |
| 65, reversed | Southern signal, stop line and zigzag. Street View can snap to the promenade here. |
| 181 and 219 reversed | Seven yellow bars and the change from broken to solid white |
| [333](https://denysvitali.github.io/fsdviz/?map&street#333) | White dashes on the left, yellow boundary on the right, bicycle and BUS beyond it |
| [375](https://denysvitali.github.io/fsdviz/?map&street#375) and 400 reversed | Eleven bars, white taper and yellow dashes beyond the crossing |
| 430, 488 and 525 reversed | Hatching gives way to the central BUS CITY lane and the signal crossing |
| 130, 181 and 260, looking right | Trunks and gaps between crowns, lanterns, railing, benches and jetties |
| 471 and 578, looking right | Vaulted halls at the two landing stages, a cabin on their left, and cobbles in front of the first |
| 560 reversed | Chained posts, plain railing at the water and the square behind the lanes |
| 613 | Next junction with two crossings, a hatched island and the signal gantry, clipped trees in two rows |
| 30 reversed | The lawn on the left, the curve to the roundabout and the arts centre on the right |

Known differences from the 2022 panoramas: autumn leaves, scooters and bicycles, hedges and flower beds, the scrolls of the railing, adverts, the building site beside 333, the chain that continues to 625, and the brick base and window band of the arts centre.

To rebuild, generate the building packs and ground pyramid below first. Extract sheets 2716-1095 and 2717-1095 from the [laser scan collection](https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swisssurface3d) into a temporary folder. The aerial photos are the GeoTIFFs described under Lugano aerial detail. Run in the Python environment below.

```sh
curl -fL 'https://public.madd.bfs.admin.ch/ti.zip' -o /tmp/ti.zip
python scripts/surfaces/riva_osm.py --out /tmp/osm.json
python scripts/surfaces/riva.py /tmp/laser/*.las --photos /tmp/dop/*.tif --osm /tmp/osm.json \
  --survey public/surfaces/*/8599-5828.pbf --ticino /tmp/av --gwr /tmp/ti.zip
python scripts/surfaces/horizon.py --cache /tmp/relief --out public/riva
python -m unittest discover scripts/surfaces
```

`riva.py` writes `public/riva` and the trees of the aerial view in `public/foliage`. The same inputs give the same files.

**Building fronts.** `facades.py` turns the surveyed solids into whole walls. It joins coplanar triangles, unrolls curved corners and splits where the roofline or an adjoining roof steps. `street.json` lists each wall's building, exposed base, eave, path and whether it stands on the ground, plus each building's roof type, median SWISSIMAGE roof colour, storeys and finish. The browser fits whole bays and storeys to each wall in [facades.ts](../src/map/street/facades.ts). Pitched roofs get plastered fronts with shutters and flat roofs get modern ones. The shader traces the window recesses and mirrors the sky. [ornament.ts](../src/map/street/ornament.ts) adds sills, shutters, balconies, cornices and awnings within 75 m of the route, using the same layout. Heights, outlines, storeys and roof types follow the survey and the register. Colours, windows, shops and balconies are invented, so expect them to differ from Street View. Don't copy them from it. For local evidence add an open source such as OSM `building:colour`.

`street.bin` is gzip-compressed. It starts with triangles as little-endian float32 XYZ and UV per vertex, material by material. For walls, U is metres along the wall and V is its number in `facades`. For roofs, U is the building's number. For the ground, U is metres to the right of the route and V metres along it. The colours in `ground.webp` and the baked sky light in `shade.webp` use the same frame. The leaf clumps of each tree follow as int16 centimetres: x, z, height and width. `street.json` gives the counts, trees, furniture as `[kind, x, y, z, heading, ...sizes]`, the camera's track and the paths of cars and people, a metre apart. The local frame has x east, y up from 272 m and z south. `frame` anchors it for `streets.py --detail`. Relief uses a 385 × 385 signed int16 grid with quarter-metre heights. Keep the whole pack together when deploying.

### Surveyed buildings in the aerial view

At zoom 16+ with terrain on, the explorer streams [swissBUILDINGS3D 3.0](https://www.swisstopo.admin.ch/en/landscape-model-swissbuildings3d-3-0-beta) © swisstopo in parts of Lugano, Pura and Malcantone. Roofs sample SWISSIMAGE © swisstopo. Windows, wall materials and foliage are illustrative. Surveys, aerial photos and terrain may differ in age and resolution. At street level expect some seams, objects baked into the imagery and missing details such as guardrails. Outside these samples the aerial view shows terrain and imagery.

To regenerate the pilot, download the 2024 CityGML ZIPs for sheets 1333-33, 1353-11, 1353-12, 1353-13 and 1353-21 from the [swisstopo collection](https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissbuildings3d_3_0). Use the environment below. Build into an empty directory and replace `public/buildings` with the result.

```sh
python scripts/surfaces/buildings.py /tmp/sheets/*.zip \
  --bbox 8.942 46.000 8.962 46.012 --bbox 8.855 45.98 8.88 45.996 \
  --bbox 8.846 46.015 8.866 46.028 --out /tmp/buildings
```

The building index maps zoom 16 XYZ tile coordinates to content hashes. Each gzip file contains little-endian records with a uint32 vertex count, a float32 floor elevation in metres and that many triangle vertices. Each vertex has signed int16 x and y in 8192 units per tile and a uint16 elevation in 5 cm steps. Buildings belong to the tile of their first vertex. The viewer keeps a 3 × 3 neighbourhood and drops GPU buffers and cancels pending requests on eviction.

### Lugano aerial detail

The waterfront pilot uses 2024 [SWISSIMAGE DOP10](https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissimage-dop10) © swisstopo. Download the 10 cm LV95 GeoTIFFs as `2716-1095.tif` and `2717-1095.tif`. Use fresh output directories. Build the ground pyramid before the street, and roof detail after the building packs.

```sh
python scripts/surfaces/ortho.py /tmp/dop/*.tif --out public/ortho \
  --tiles 34397-23314 34397-23315
python scripts/surfaces/detail.py /tmp/dop/*.tif --out public/detail \
  --tiles 34397-23314 34397-23315 34396-23314 34396-23315 34398-23314
```

- The ground pyramid has 170 WebP tiles of 512 pixels at zooms 16–19. Each zoom 16 key points to a PMTiles archive. Serve archives uncompressed with HTTP byte ranges. The explorer uses provider imagery for missing tiles. The four most recently opened archives retain their directories in memory.
- For each building solid, the compiler matches the roof silhouette to image gradients within six metres. The building file hash selects a 1024 px preview, a 4096 px atlas and a shadow height field computed from nearby roofs for a fixed sun angle. Only the camera's central tile gets a full atlas. Registration is approximate. Aerial imagery can show displaced trees, vehicles and roof edges on the ground.
- The foliage pack comes from the street build above and holds up to 44 leaf clusters per tree. Each gzip payload contains a little-endian u32 trunk count, four floats per trunk (tile x, y, reserved ground height, tree height) followed by 12-byte clusters. These store four signed 16-bit values (tile x, y, altitude and height in 5 cm units) and four bytes (RGB and radius in 1/80 m). Tile coordinates use extent 8192. The renderer keeps a 3×3 tile neighbourhood.
- Keep build batches small. Each command replaces its output index. For additional regions, merge disjoint staged indices and publish the hash-named files before the indices. Revalidate indices and cache the hash-named files immutably. The ground compiler accepts georeferenced RGB rasters. Building conversion, local coordinates, tree screening and survey inputs are currently Swiss-specific. New countries need compatible source adapters, redistribution rights, attribution and local registration checks.

## Coverage and credits

- Lugano, 25 tiles. [Misurazione ufficiale, Cantone Ticino](https://www4.ti.ch/dfe/de/ucr/prodotti-servizi/reperibilita-dati-mu), via [geodienste.ch](https://geodienste.ch/), MOpublic LCSF, © Cantone Ticino. The importer keeps only TI records. Roads and paths share one class. A hard surface may be a courtyard, parking space or paved apron.
- Small samples in Berlin, Milan, Paris and Vienna, eight tiles altogether. © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), [ODbL 1.0](https://opendatacommons.org/licenses/odbl/1-0/). The OSM-derived tile databases in [public/surfaces](../public/surfaces/) are available under that licence, separate from the Swiss survey. These use [area:highway](https://wiki.openstreetmap.org/wiki/Key:area:highway) polygons only. Many streets have none. Even a populated tile may contain only a few islands.
- Public map inputs only. Recordings are for local evaluation. Never select the publication boundary from a track or add locations, identifiers or telemetry from it to tiles.

## Build

Use Python 3.11 in a virtual environment. Run from the checkout root. Only the generated packs and catalog go under public. Keep raw inputs and the WFS cache outside it.

```sh
python3 -m venv /tmp/surface-tools
. /tmp/surface-tools/bin/activate
python -m pip install -r scripts/surfaces/requirements.txt
python -m unittest discover scripts/surfaces
python scripts/surfaces/build.py --ticino /tmp/ticino-cache \
  --bbox 8.91 45.98 8.99 46.03 --out public/surfaces
```

The box is west, south, east, north in degrees. The builder requests entire intersecting tiles in LV95, splits saturated WFS windows, unions duplicates, clips and simplifies polygons, then verifies the encoded geometry against the viewer's budgets. Use a new cache directory for a fresh survey. A repeat build from the same cached inputs should give the same pack ID.

For other countries use an OSM PBF extract with complete ways and multipolygons. Use regional extracts and prefilter big files, keeping referenced objects. For example, with the osmium CLI installed:

```sh
osmium tags-filter /data/region.osm.pbf wr/area:highway -o /tmp/areas.osm.pbf
python scripts/surfaces/build.py --osm /tmp/areas.osm.pbf \
  --bbox 13.399 52.517 13.409 52.524 --out /tmp/surface-preview
```

The pilot used small OSM XML map extracts with these input bounds. The same reader accepts PBF. For wider coverage build from bulk downloads.

| Sample | West | South | East | North |
|---|---:|---:|---:|---:|
| Berlin | 13.399 | 52.517 | 13.409 | 52.524 |
| Milan | 9.18 | 45.46 | 9.19 | 45.47 |
| Paris | 2.34 | 48.85 | 2.35 | 48.86 |
| Vienna | 16.36 | 48.20 | 16.37 | 48.21 |

To integrate another cadastral source, convert a regional extract to a WGS84 GeoJSON FeatureCollection and use `--geojson file.geojson`. Supply Polygon or MultiPolygon features with `properties.surface` equal to `road`, `walk`, `island` or `hard`. Exclude elevated and underground objects. Review redistribution terms and add attribution in the viewer and here before publishing.

## Delivery

Each pack has a content-derived directory name. Its catalog entry lists inclusive `[y, first_x, last_x]` runs at zoom 14. A tile is a standard Mapbox Vector Tile with extent 32768 at `surfaces/<pack>/<x>-<y>.pbf`. Layer names are the four surface values. No feature attributes or per-provider parser are needed. Coordinates run right and down. Serve as binary, optionally with HTTP compression.

- Build independent regions in staging, then publish serially. Jobs own whole tiles. A partial replacement of an existing pack is rejected. Use small, non-overlapping batches to bound memory and avoid invalidating distant caches.
- The site build copies the packs and embeds the row index in WASM. Run `mise exec -- pnpm run check:phone` after changing the catalog. A push to main publishes the site. For larger deployments, serve the same relative paths through a CDN with immutable caching on versioned directories. Upload the new packs before switching the viewer. Old viewers may still request earlier versions.
- The browser uses the existing bounded 64 MiB Cache API store on secure origins, plus in-memory eviction. Tile requests reveal the area to the site host. Outside indexed tiles there are no new network requests. A missing pack leaves the ordinary map available.
- The fine road grid uses signed fractional polygon coverage to adjust its distance field by at most 0.75 m near a street edge. The broad land cover is drawn first, then the regional surfaces. Unconnected paths get a surface without creating a new street. The renderer still estimates sidewalk widths and draws illustrative islands. It does not reconstruct grade separation from flat polygons.

## Check a recording offline

```sh
cd viewer
FSDVIZ_FSDLOG=/path/outside/checkout/file.fsdv2 mise exec -- cargo test --locked --features native --lib surface_replay -- --ignored --nocapture
```

The test reads local tiles through the detail loader and prints only counts. It samples GPS fixes at least five metres apart and reports how many are inside catalogued tiles and inside road/path polygons. GPS drift, tunnels, parking and incomplete mapping can all cause misses. This checks registration and coverage, not physical clearance or exact kerb positions.
