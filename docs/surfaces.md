# Regional street surfaces

The browser's full 3D map and Hybrid views stream additional ground polygons wherever the [catalog](../public/surfaces/index.json) has data. The existing road network supplies street classes and connectivity everywhere. Measured kerbs, traffic and paint still come from the recording. The native pane and capture mode keep their existing sources.

## Exploring without a recording

[Open the explorer](https://denysvitali.github.io/fsdviz/?map) or choose **Explore the 3D map** on the welcome screen. The place menu accepts decimal latitude and longitude. Drag to move, scroll or pinch to zoom, and right-drag or use two fingers to tilt and rotate. **Fly** cruises forward until you pause, drag or press Escape. Use W/S to move, A/D to steer and Q/E to tilt. Copy the URL to share the camera position.

To compare the road shapes in Lugano, open **Layers** and toggle **Regional surfaces**. Zoom 14 and above uses the same packs as replay. Aerial imagery covers the vector ground layers. Outside the pilots the explorer still shows the general map.

The explorer uses [MapLibre GL JS](https://maplibre.org/) and WebGL2. It loads separately from the Rust viewer. Building shapes and heights come from OpenFreeMap, with illustrative roofs. Nearby trees at zoom 15 and above are estimates from canopy heights. The explorer shares the [map providers and credits](scenery.md) and canopy reader with replay. Map requests reveal the area in view to providers. Published surface tiles reuse the replay cache when available, then the browser HTTP cache.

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
