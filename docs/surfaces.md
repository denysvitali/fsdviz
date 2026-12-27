# Regional street surfaces

The browser's full 3D map and Hybrid views stream additional ground polygons wherever the [catalog](../public/surfaces/index.json) has data. The existing road network supplies street classes and connectivity everywhere. Measured kerbs, traffic and paint still come from the recording. The native pane and capture mode keep their existing sources.

## Exploring without a recording

[Open the explorer](https://denysvitali.github.io/fsdviz/?map) or choose **Explore the 3D map** on the welcome screen. The place menu accepts decimal latitude and longitude. Drag to move, scroll or pinch to zoom, and right-drag or use two fingers to tilt and rotate. **Fly** cruises forward until you pause, drag or press Escape. Use W/S to move, A/D to steer and Q/E to tilt. Copy the URL to share the camera position.

To compare the road shapes in Lugano, open **Layers**, turn off **Aerial imagery**, then toggle **Regional surfaces**. Zoom 14 and above uses the same packs as replay. Aerial imagery covers the vector ground layers. Outside the pilots the explorer still shows the general map.

The explorer uses [MapLibre GL JS](https://maplibre.org/) and WebGL2. It loads separately from the Rust viewer. The default view drapes SWISSIMAGE over terrain inside Switzerland and uses Esri imagery elsewhere. In vector mode the simplified building shapes and heights come from OpenFreeMap. The explorer draws individual trees at zoom 15 and above only in the Lugano area with clearance checks. See the [map providers and credits](scenery.md). Map requests reveal the area in view to providers. Published surface tiles reuse the replay cache when available, then the browser HTTP cache.

### Riva Vincenzo Vela street pilot

[Open the waterfront](https://denysvitali.github.io/fsdviz/?map&street) or select **Street** on the map. **Ride** moves along the street. Drag to look around, use the slider or scroll to move, or use W/S and A/D. **Google Street View** opens a separate page at the current position and heading. No Google images are included. The latest available panorama may differ from the survey.

The street viewer loads one precomputed corridor pack and shared textures on demand through the browser cache. It uses Three.js and WebGL2. The browser decompresses triangle data, places instances, projects shadows and moves the camera. The explorer, street pilot and Rust replay are separate renderers. Their coverage differs.

The offline build samples the 2020 [swissSURFACE3D](https://www.swisstopo.admin.ch/en/height-model-swisssurface3d) laser scan © swisstopo, using classified ground returns and vegetation peaks. It fits cross sections to the Ticino survey. Both the map and the street view read the resulting tree positions. The generator leaves a metre of clearance from both surveyed roads and rendered asphalt, including for inferred gaps in the promenade rows. The test reads back the published triangles to check this. Branches can overhang the pavement. Aerial photos can still contain shadows or trees. Markings, street furniture and facade materials are approximate. In the street viewer, trunks and branches support clusters of leaves fitted to the scan and supplemented from aerial imagery. The overhead view uses cutouts at a distance. The tree and window interior textures were made with OpenAI image generation. No recording is needed to rebuild.

The route follows © OpenStreetMap contributors via OpenFreeMap, [ODbL 1.0](https://www.openstreetmap.org/copyright). The derived route and street data are available under that licence in [public/riva](../public/riva/). The distant terrain uses [Mapterhorn](https://mapterhorn.com/attribution) and SWISSIMAGE © swisstopo. See below for the building and street polygon sources.

Road paint comes from [SWISSIMAGE](https://www.swisstopo.admin.ch/en/orthoimage-swissimage-10) © swisstopo. The compiler samples the published 2024 orthophoto at 10 cm intervals across the route. It detects transverse yellow stripes and estimates each crossing's position, angle, spacing and extent. A shift of over a metre from a reviewed crossing stops the build. The lane transitions, bay outlines and symbols in `riva_paint.py` are hand-measured approximations from sheet 2717-1095, using 2021 imagery where the 2024 view was obscured. These control points use distance along the route and lateral offset in metres. They need a new survey for another road. The camera follows the through lane.

**Required visual check.** Open the built scene and use **Google Street View** to check the position, heading and approach on both sides of each crossing. Compare solid and broken lines, bus lane changes, markings through the bend, and starts and ends of hatching. Check the date and the actual panorama returned. Record unmatched views and any remaining differences. Keep Google imagery out of generation and publication.

| Slider position | Check |
|---|---|
| 100, 181, 260, 333 and 480, looking left | Building outlines, roof edges and storey counts |
| 65, reversed | Southern signal, stop line and zigzag. Street View can snap to the promenade here. |
| 181 and 219 reversed | Seven yellow bars and the change from broken to solid white |
| [333](https://denysvitali.github.io/fsdviz/?map&street#333) | White dashes on the left, yellow boundary on the right, bicycle and BUS beyond it |
| [375](https://denysvitali.github.io/fsdviz/?map&street#375) and 400 reversed | Eleven bars, white taper and yellow dashes beyond the crossing |
| 430, 488 and 525 reversed | Hatching gives way to the central BUS CITY lane and the signal crossing |

To rebuild, generate the building packs and ground pyramid below first. Extract sheets 2716-1095 and 2717-1095 from the [laser scan collection](https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swisssurface3d) into a temporary folder. Run in the Python environment below. Rebuild the foliage pack after changes to the tree sites, then run the tests.

```sh
curl -fL 'https://public.madd.bfs.admin.ch/ti.zip' -o /tmp/ti.zip
curl -fL 'https://api.openstreetmap.org/api/0.6/map?bbox=8.9470,45.9980,8.9560,46.0053' -o /tmp/riva.osm
python scripts/surfaces/riva.py /tmp/laser/*.las --survey public/surfaces/*/8599-5828.pbf \
  --ticino /tmp/av --photos /tmp/dop/*.tif --gwr /tmp/ti.zip --osm /tmp/riva.osm --out public/riva
python scripts/surfaces/horizon.py --cache /tmp/relief --out public/riva
# Regenerate foliage as described under Lugano aerial detail.
python -m unittest discover scripts/surfaces
```

**Building fronts.** `facades.py` turns the surveyed solids into whole walls. It joins coplanar triangles, unrolls curved corners and splits where the roofline or an adjoining roof steps. `street.json` lists each wall's building, exposed base, eave and path, plus each building's roof type and median SWISSIMAGE roof colour. The browser fits whole bays and storeys to each wall in [facades.ts](../src/map/street/facades.ts). Pitched roofs get plastered fronts with shutters and flat roofs get modern ones. The shader traces the window recesses and mirrors the sky. [ornament.ts](../src/map/street/ornament.ts) adds sills, shutters, balconies, cornices and awnings within 75 m of the route, using the same layout. Heights, outlines and roof types follow the survey. The Swiss Federal Statistical Office’s [Federal Register of Buildings and Dwellings](https://www.housing-stat.ch/) supplies storey counts and construction periods where matched. Colours, windows, shops and balconies are invented, so expect them to differ from Street View. Don't copy them from it. For local evidence add an open source such as OSM `building:colour`.

The street mesh is gzip-compressed little-endian float32 XYZ and UV per vertex. For walls, U is metres along the wall and V is its number in `facades`. For roofs, U is the building's number. Material counts in `street.json` give the ordered ranges. The same file lists station frames and prop transforms. The local frame has x east, y up from 272 m and z south. Relief uses a 385 × 385 signed int16 grid with quarter-metre heights. Keep the whole pack together when deploying.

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

The waterfront pilot uses 2024 [SWISSIMAGE DOP10](https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissimage-dop10) © swisstopo. Download the 10 cm LV95 GeoTIFFs as `2716-1095.tif` and `2717-1095.tif`. Use fresh output directories. Build the ground pyramid before the street mesh, roof detail after the building packs, and foliage after the street mesh.

```sh
python scripts/surfaces/ortho.py /tmp/dop/*.tif --out public/ortho \
  --tiles 34397-23314 34397-23315
python scripts/surfaces/detail.py /tmp/dop/*.tif --out public/detail \
  --tiles 34397-23314 34397-23315 34396-23314 34396-23315 34398-23314
python scripts/surfaces/foliage.py --las /tmp/laser/*.las --photos /tmp/dop/*.tif \
  --survey public/surfaces/*/8599-5828.pbf --out public/foliage
```

- The ground pyramid has 170 WebP tiles of 512 pixels at zooms 16–19. Each zoom 16 key points to a PMTiles archive. Serve archives uncompressed with HTTP byte ranges. The explorer uses provider imagery for missing tiles. The four most recently opened archives retain their directories in memory.
- For each building solid, the compiler matches the roof silhouette to image gradients within six metres. The building file hash selects a 1024 px preview, a 4096 px atlas and a shadow height field computed from nearby roofs for a fixed sun angle. Only the camera's central tile gets a full atlas. Registration is approximate. Aerial imagery can show displaced trees, vehicles and roof edges on the ground.
- Foliage files use the street pilot's accepted trunk sites and nearby vegetation returns from swissSURFACE3D © swisstopo. Each gzip payload contains a little-endian u32 trunk count, four floats per trunk (tile x, y, reserved ground height, tree height) followed by 12-byte clusters. These store four signed 16-bit values (tile x, y, altitude and height in 5 cm units) and four bytes (RGB and radius in 1/80 m). Tile coordinates use extent 8192. The renderer keeps a 3×3 tile neighbourhood.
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
