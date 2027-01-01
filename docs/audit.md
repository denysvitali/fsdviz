# Audit a folder of drives

On Linux, mount or download the Google Drive folder outside the checkout. Keep same-named files in separate subdirectories. Run from the repo root after the usual setup.

```sh
mise exec -- pnpm run audit "$HOME/recordings" --samples 4 --seed baseline
mise exec -- pnpm run audit "$HOME/recordings" --samples 4 --seed baseline --online --links
```

With a configured [rclone Google Drive remote](https://rclone.org/drive/) named `gdrive`, one way to stage a folder is below. Set `FOLDER_ID` privately. Use a fresh destination to avoid including stale files. A filesystem copy can collapse duplicate names, so check the listing first.

```sh
recordings=$(mktemp -d)
rclone copy gdrive: "$recordings" --drive-root-folder-id "${FOLDER_ID:?}" --include '*.fsdv2'
mise exec -- pnpm run audit "$recordings"
```

The command builds a native worker and recursively reads FSDLOG v2 files. The default skips network map lookups. A private temporary directory holds **index.html** for review and **audit.json** with filenames, frame coordinates, sample times, coverage and evidence. Keep both private. Use `--out` for an empty folder outside the checkout. A failed recording or map request gives a nonzero exit after writing the report.

- For a large batch, prefer `--pbf region.osm.pbf` with a local [Geofabrik extract](https://download.geofabrik.de/). Repeat the flag for adjacent regions. Install the `osmium` command from [Osmium Tool](https://osmcode.org/osmium-tool/) and Python packages `osmium` and `shapely` in your active environment. This clips the regions to padded sample areas in a private temporary directory. Allow several GB of free RAM. Features cut at the clip boundary can be missing.
- For a few windows, `--online` sends rounded, padded areas to [Overpass](https://dev.overpass-api.de/overpass-doc/en/preface/commons.html). Queries run serially, at least two seconds apart, up to 250 per run. A rate limit stops further requests.
- For repeatable offline comparisons, supply `--osm extract.json` with an Overpass JSON export covering the drives. Use `out geom;` on building ways and multipolygon relations, highway crossing nodes, footway and path crossing ways, and covered or tunnel highway ways. Check the extent and date of the extract. [OpenStreetMap contributors](https://www.openstreetmap.org/copyright) supply this data under ODbL.
- `--links` adds Google Street View and satellite links at the selected event. Opening them shares the position. Check the imagery date and viewpoint. [Street View can select a nearby panorama](https://developers.google.com/maps/documentation/urls/get-started). [SWISSIMAGE](https://www.swisstopo.admin.ch/en/orthoimage-swissimage-10) provides another aerial reference in Switzerland.

## Reading the report

The seed defaults to a fresh random value. The same seed, sample count and file bytes reproduce the same intervals, even after a rename. Identical files count once. Each time stratum gets a random five-second interval. Short drives get as many complete windows as fit. If the final block payload is truncated, the worker retries a temporary copy through the previous block and labels the result partial. The original stays untouched. Sampling includes stops and gaps.

The worker streams the same live window as capture and measures 50 frames per interval at 10 Hz, and the curbs at 60 Hz. No later packets enter the scene. The first second before a sample warms the lane history where available. The worker completes each lane fit without a GPU frame budget. It examines geometry before shading, occlusion and online map alignment.

- **Curbs** measure blended low roadside outlines across fixed sections in local pose coordinates. A jump is at least 0.5 m of lateral change from one 60 Hz step to the next, as on a display. Between scans an outline eases over in 0.2 s. At 10 Hz that would count as a jump. A reversal counts a return of at least 0.5 m after an excursion of at least 0.5 m. Counts are per frame across all probes. Expand a window to see the largest jump and first reversing section per flagged frame, plus the peak step even below threshold. Each plot shows displacement normal to the edge since first observation, ending at the event. Its scale and duration vary. Left/right and ahead/behind locate the section relative to the car at that instant. A lost edge, large displacement beyond the 2 m search or pose gap can break tracking. Check the frame and comparison counts.
- **Footprints** flag the registered axle at least 1 m inside a mapped building away from known passages. Overlaps within 4 m of a mapped road passage appear as passage evidence. A nearby tunnel within 10 m along at least 15 m of travel is noted separately on remaining hits. GPS drift, indoor parking, bridges and the viewer's wall adjustments can explain a hit. An illustrative house or a wall shifted into the street can escape this test.
- **Crossings** compare inferred stripe rows with mapped crossings within 8 m. Nearby marked paint supports location only. Check [marking tags](https://wiki.openstreetmap.org/wiki/Key:crossing:markings) for style. A mapped unmarked crossing is stronger counterevidence than an absent tag. Mapped paint within 3 m of the path without a corresponding row is flagged only with mask coverage. The check excludes parking paint and map-added stripes.

Inspect suspicious intervals with [capture](viewer.md#capture-the-car-view), e.g. `mise exec -- pnpm run capture "$file" --video 30:35 --offline`. For mapped buildings use `--background osm` instead of `--offline` if sharing the area is acceptable. Compare the same intervals before and after renderer changes.

## Local crossing detail for the car and capture

OpenFreeMap omits many crossing nodes. The car and capture can supplement its roads with a regional [OpenStreetMap](https://www.openstreetmap.org/copyright) extract. Use the same regional PBF as the audit and a recent Python osmium (4.x). Generate the file outside the checkout.

```sh
python3 scripts/audit-osm.py --crossings region.osm.pbf > "$HOME/crossings.json"
FSDVIZ_CROSSINGS="$HOME/crossings.json" mise exec -- pnpm run capture "$file" --background map --at 30
```

Set the same environment variable to a readable local file when starting the native viewer. The file contains marked crossing nodes as latitude and longitude pairs in degrees. Generate it again after map updates. Use a regional extract small enough to keep in memory. The viewer reads it once at startup and matches the points to loaded vector roads. It cannot supply a missing street or verify the current paint. The browser gets street detail separately from Overture. The audit continues to measure sensor rows on their own, so mapped paint cannot confirm itself.
