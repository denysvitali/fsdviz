# Map platform

A compiler in Rust turns open geodata into tiles that every viewer can load. It replaces `scripts/surfaces` step by step: see [Migration](#migration).

```mermaid
flowchart LR
  P[providers] --> I[map-ingest] --> R[map-roads]
  R --> M[map-markings] --> B[map-builder]
  R --> E[map-environment] --> B
  M -- detected paint --> E
  L[landmark catalogue] --> B
  B --> S[(objects + snapshot)]
  S --> T[map-runtime] --> D[map-render] --> X[Explore, Inspector, native]
  D --> C[replay, car pane]
  S -- semantics --> C
```

## Design

- **One renderer for everything.** The replay, the car and the explorer draw a tile's *render* object, triangles ready to upload, with [map-render](../crates/map-render). The replay and the car also read its *semantic* object, which says what is where, to match the drive to the map and to let what the car sees overrule it: the map gives way wherever live observations disagree. A third, *debug*, has provenance and is only fetched by the inspector.
- **Format**: [map.proto](../proto/fsdviz/map/v1/map.proto), Protocol Buffers in Zstandard frames, named by their SHA-256. A new snapshot shares every object that didn't change.
- **Unit of work**: one z14 tile with 250 m around it. Nothing farther away may influence it, so a tile is the same whichever region it was built with. Whatever a decision rests on has to be known in full to both units at an edge, and lengths must be true metres: a frame's differ between rows of tiles ([`Frame::metre`](../crates/map-core/src/frame.rs)). `cargo run --release -p map-roads --example seam REGION.toml CACHE` compares neighbours along their edge.
- **Placement**: tiles hang on their four corners on the WGS84 ellipsoid ([geo.rs](../crates/map-format/src/geo.rs)). Neighbours share corners, so there is no seam and no drift over any distance.
- **Ground**: heights on a global z22 grid. All that lies on the ground is cut along its triangles ([ground.rs](../crates/map-core/src/ground.rs)), so surfaces meet without cracks.
- **Cuts**: one height per node, some 7 m apart, can't hold two levels side by side. A road with a step beside it (a ramp, a terrace, a road under a wall) lies on a sheet of its own on the same nodes, and leaves a hole in the ground ([grade.rs](../crates/map-roads/src/grade.rs)). The builder puts walls between the two. Ask `Ground::floor` where one stands and `Ground::at` for the ground beside.
- **Tunnels**: whatever OpenStreetMap calls one (`tunnel`, `covered` below ground, `location=underground`) has a roof from mouth to mouth, unless `cutting` says open. A negative `layer` alone doesn't make one: it is often on the open road below a bridge. [`Bore`](../crates/map-core/src/world.rs) alone knows the room in a tunnel and what lies on it, for the roads as for the builder. Where the depth it asks for has no room, the ceiling comes down and then the roof shows above the ground. [headroom.rs](../crates/map-builder/src/headroom.rs) looks along every road of a finished tile for ground on it, missing roofs and walls in its way.
- **Dependencies**: `viewer/` keeps its own lockfile and may use `map-format`, `map-runtime` and `map-render`. The compiler's libraries can't reach the car.
- **Evidence**: every feature says whether it was surveyed, detected, mapped, inferred or made up. Don't show an inferred one as measured.

## Build a region

```sh
map() { mise exec -- cargo run --release -p map-builder -- "$@"; }
map fetch ch-lugano      # regions/ch/lugano.toml. Downloads and pins the sources
map build ch-lugano      # offline from here
map validate             # reads back every object
map inspect 16/34397/23314
```

Sources, earlier work and the store go to `~/.cache/fsdviz-maps`, or `FSDVIZ_MAP_CACHE`. Never keep them in the checkout. `map fixture` builds a made-up town without any download. A build redoes a unit when its sources or the compiler changed.

A region’s `regions/<id>/lock.json` pins the SWISSIMAGE and swissSURFACE3D sheets returned by [STAC](https://docs.geo.admin.ch/download-data/stac-api/overview.html). A runner that discarded the large photos can download the same files and verify their hashes without querying the catalogue again. Remove the lock to request newer flights.

If STAC is unavailable, the builder reads the federal [sheet grids](https://docs.geo.admin.ch/access-data/identify-features.html) for the same bounds. It checks each published file’s SHA-256 before cutting out road photos or extracting heights. [Newer LiDAR flights](https://www.swisstopo.admin.ch/en/height-model-swisssurface3d) may only offer COPC, so for those squares it looks for the original survey’s LAS archive. The lock records the edition actually used.

Configured road surveys and aerial photos are required. A failed fetch stops publication and leaves the last snapshot online. For Swiss roads, swissBOUNDARIES3D identifies the municipalities around each unit. The importer reads the land cover layer from their [official survey archives](https://data.geo.admin.ch/ch.swisstopo-vd.amtliche-vermessung/meta.txt) with HTTP range requests and checks both files against the ZIP directory. Each region keeps only the nearby land cover polygons in its offline cache.

OpenStreetMap supplies the road graph and lane tags. Surveyed polygons locate the kerbs, including the full curve at a junction. A wide street alone cannot add a lane. For a Swiss bus lane continuing into the middle of a street, the compiler checks the adjoining way, consistent kerb widths and both dividers in the aerial photo. On Swiss roads with bus or cycle lanes and on mapped cycle paths, it checks high-resolution imagery for yellow BUS and bicycle stencils. On a cycle lane without a bus tag, BUS requires a bicycle immediately behind it. A mapped asphalt cycle track retains its own surveyed kerbs and can carry a measured centre stripe. The compiler checks the area around bicycle and BUS symbols for lane boundaries and arrows where the road widens. At crossings it traces painted islands and rows of give-way triangles before looking for arrows and stop lines.

The survey sets the height and stone edge of traffic islands. Their interiors get paving unless a mapped planting bed overlaps them or [aerial samples](../crates/map-environment/src/land.rs) show a long, straight strip of green between two grey carriageways. The samples extend beyond both kerbs to reject overhanging tree canopies.

Where a region names a laser survey under `scan`, [scan.rs](../crates/map-ingest/src/scan.rs) keeps a half-metre raster of each square kilometre and finds the crowns in it. Along the Lugano waterfront four in five of the hand-checked pilot's trees have one within 2.5 m, with a median height error of 0.4 m. What a scan covers gets no guessed trees. A tree that is green in winter with a wide, shallow crown on a bare trunk becomes an umbrella pine (`umbrella` in [plants.rs](../crates/map-environment/src/plants.rs)), some 250 of 42,000 around Lugano. That goes by shape alone: no mapped species confirms it there. Such a copy is a conifer with `Instances.crown`, so older viewers still show a tree.

The same pass over [swissSURFACE3D](https://www.swisstopo.admin.ch/en/height-model-swisssurface3d) records the highest building return (class 6) above the local ground in each cell. [roofs.rs](../crates/map-ingest/src/scan/roofs.rs) fits flat, gabled and hipped roofs to existing outlines using the same oriented rectangle as the mesh builder. It requires returns over at least three quarters of the interior and rejects incomplete sheets, clipped heights and poor fits. `regions/<id>/roofs.tsv` locks the fit by footprint ID. Mapped heights and roof tags take precedence. The compiler discards a fit after splitting a building into parts or if the height disagrees with the known number of storeys. No point clouds ship to clients.

[map-environment](../crates/map-environment/src/lib.rs) furnishes streets by rule, the same in every town:

| What | Where |
| --- | --- |
| Quay with a railing | paving within 8 m of water at least 0.8 m below. Open at piers, slipways and steps, and where a fence is mapped |
| Railing or crash barrier | on retaining walls below a walkway, and where the terrain drops 1.3 m within 3 m of a street |
| Tables | cafes and the like tagged `outdoor_seating`, at the wall towards paving, with 1.5 m to walk past. Mapped seating areas |
| Contact wires | above trams, and ways with `trolley_wire`. Spans about every 27 m, to walls or else masts |
| Lamps | mapped ones. Elsewhere on wires between houses, on walls, on masts at the kerb or as lanterns. A street with mapped lamps gets no others within 50 m of them. Lamps of a park or square only count up to 18 m. On a bridge at the railing of its deck, never within reach of a lane, below the ceiling of tunnels from about 70 m that have ground above them |
| Grates, drains, covers | trunks in paving, kerbs and lanes. Always made up |
| Bollards | mapped, at the mouth of pedestrian streets, and along squares without parking or trams |

What a rule derives from mapped things is `INFERRED`, what is merely plausible `PROCEDURAL`: the car leaves that out. To see it from above run `cargo run --release -p map-environment --example environment`.

To add a region write its TOML file and check each provider's coverage and licence. City names and coordinates don't belong in code.

## Motorway coverage

The transit regions follow motorway mainlines, common stretches such as
`A1;A4`, and connected motorway and trunk ramps. Each region lists inclusive
z14 columns `[x, first_y, last_y]` so it can cross the country without
importing the entire rectangle. Both the route audit and the importer trace
segments between nodes, including tiles crossed by a long tunnel or bridge.
The importer splits the corridor into local groups **before** extracting OSM.
For a local build pick a part, for example `map fetch ch-transit@1/48`
followed by `map build ch-transit@1/48` and `map validate`.

| Region | Extract | Route numbers for the audit |
| --- | --- | --- |
| `ch-transit` | Switzerland | A1 A2 A4 A14 |
| `at-transit` | Austria | A1 A2 A9 A10 A11 A13 A14 |
| `si-transit` | Slovenia | A1 A2 A3 A4 A5 |
| `it-transit-nw` | Nord-Ovest | A1 A4 A9 A21 A21racc A58 |
| `it-transit-ne` | Nord-Est | A1 A1var A4 A21 A21dir A22 A23 |
| `it-transit-centre` | Centro | A1 A1dir A1var |
| `it-transit-south` | Sud | A1 A2 A2dir A2dirNA A2dirRC |

The four Italian corridors use [regional extracts](https://download.geofabrik.de/europe/italy.html),
which overlap at their borders. They fetch regional orthophotos within
96 m of toll stops and candidate canopies in Lombardy, South Tyrol, Lazio
and Campania. The rest of the route uses OSM and terrain. Keep the same
photo providers on both sides of an extract boundary. The optional
`plaza_photo_bbox` limits photo requests to plaza centres in
`[west, south, east, north]` in degrees. Supply a single box for all
providers or one per named provider as in [northeast Italy](../regions/it/transit-ne.toml).
Where boxes overlap, `photo` order determines priority. Omit
`plaza_photo_bbox` to include ordinary roads as well.

Check the columns against the pinned country extract after updating its
URL and checksum. Add `--emit` to print replacement columns for review.

```sh
mise exec -- uv run scripts/maps-highways.py regions/ch/transit.toml \
  ~/.cache/fsdviz-maps/osm/switzerland-261226.osm.pbf A1 A2 A4 A14
```

The audit follows matching OSM way numbers, road route relations and
connecting ramps. It treats `A 1` and `A1` alike and keeps named variants
such as `A1var` separate. A shared way counts once in the combined total.
National route prefixes distinguish numbers reused across a border.
An unnumbered motorway gap inherits a number only if there is a unique
directed continuation with that number at both ends. Check forks, missing
route tags and extract boundaries separately.

Run `map highways` on fetched regions to check the road geometry offline.
It accepts the same region names and parts as `map build`. Pass adjacent
parts together to check the joins between them.

```sh
map highways ch-transit@8/48 ch-transit@9/48 --jobs 2
map highways it-a9-grandate it-a1-milano-sud it-a58-paullo at-bosruck si-hrusica
map highways it-a22-brennero it-a1-roma-sud it-a1-napoli-nord
map highways it-a21-cremona it-a21-manerbio
```

This compiles the roads without writing tiles. It checks every motorway,
trunk and link in each unit against the source node IDs, including pieces
between junctions. A missing piece, differing numbers of edge crossings or
a height step over 5 cm at a shared node or tile edge fails the check.
At each edge the two units must agree on lane counts in each direction,
structure, position and pavement width, including toll tapers. Each
reconstructed payment channel gets its own edge check even when the
through road has only one mapped lane. Position, height and width
have a 5 cm tolerance. At grade-separated crossings it samples
the two road surfaces across the lanes. It checks for space for bridge
slabs, tunnel linings and the bore's minimum height, including signed low
tunnels. This geometric check complements the lane-by-lane asphalt and
headroom checks on the finished render tiles.

The Maps workflow checks every transit part and toll plaza before
building. A separate job reads their edge reports on dry runs and before
publication. It rejects missing or duplicate parts and checks the joins
within each corridor. It then uses the same region priority as the map
store to check the visible joins between regions in the run. These files
stay out of the map store. To run the checks with all parts fetched,

```sh
reports=$(mktemp -d)
for i in $(seq 1 19); do
  map highways "si-transit@$i/19" --to "$reports/$i.pb" || break
done
map highway-seams "$reports"/*.pb
```

For overlapping regions, write a report per region or part and pass all
reports to one `map highway-seams` call. Include both sides of a border
in the same build to check it. An unchanged neighbour from an older
snapshot has no report in the run.

Local grades over 15% are listed with coordinates and way IDs for review. A steep reading can come
from just one terrain triangle. Long bridges and tunnels use terrain at
both banks or portals, even across extracts. Fetch again after changing
the source version.

Use `map validate` on the compiled store to see
clipped pieces and carriageway kilometres per road class and structure.
Both directions count. New builds sample the asphalt under each moving
lane at intervals of at most two metres. A run of six metres without a
surface within half a metre of the expected height in one detail tile
blocks publication. Debug notes give the location, way, structure and lane.

[Overhead lines](../crates/map-environment/src/wires.rs) require explicit contact-line electrification on railways. Separate rail bridges use the ballast level. The masts and arms are inferred. Local power lines sag between mapped poles. Pole heights without measurements, cable counts and the sag are visual estimates.

### Toll plazas

One OSM `barrier=toll_booth` node can stand for a whole row of booths.
The compiler keeps through lanes separate from the extra channels that
fan out under a canopy. The build log counts nodes with room for a cabin.
The Maps workflow tests each of these sites with booth labels hidden,
then checks the original layout, lane counts, markings and clearances
on the fetched data. Set `FSDVIZ_TEST_PLAZA` to one region ID to run
`check_plazas` on that site alone. Use both approaches to check the merge.

| Region | What to check in the pinned data |
| --- | --- |
| `it-a1-milano-sud` | 22 and 9 lanes, two groups of transverse bars, coloured guides and the median |
| `it-a1-roma-sud` | The two angled roofs on the A1dir, 15 and 7 payment lanes ([Regione Lazio, AGEA 2020](https://geoportale.regione.lazio.it/catalogue/csw_to_extra_format/r_lazio%3A92b0f7e3-3b75-4feb-ac5e-2382/ortofoto-agea-v-2020.html)) |
| `it-a1-napoli-nord` | 20 channels across four roads under one roof, a central divider on both approaches and a lane reduction on departure ([Regione Campania, AGEA 2020](https://geomaps.regione.campania.it/server/rest/services/AGEA/sinfonia_ambiente_sde_agea_2020/ImageServer)) |
| `it-a9-grandate` | 11 lanes opposite two through lanes that fan into nine payment channels |
| `it-a21-cremona` | Five westbound and three eastbound payment channels, seven internal islands and two marked outer edges |
| `it-a21-manerbio` | Two northeast and four southwest payment channels, with one through lane in each direction |
| `it-a22-brennero` | 13 and 6 motorway lanes, a five-lane link and a change in speed limit at the gate ([Provincia Autonoma di Bolzano, 2023](https://data.civis.bz.it/it/dataset/ortofoto-2023)) |
| `it-a58-paullo` | Two single-lane links, three and five payment channels, nine islands including one shared in the middle |
| `at-bosruck` | Five and six through lanes feeding six northbound and seven southbound passages between the A9 bridges and tunnel portals |
| `si-hrusica` | Three broad warning bars, four through lanes widening to seven channels and a separate service lane (GURS DOF 2023) |

The [canopy classifier](../crates/map-ingest/src/plazas.rs) looks for missing
booth nodes using roof depth, road alignment, lane counts and structural
tags. A toll fee alone is insufficient.
The [paint classifier](../crates/map-core/src/toll_photo.rs) checks lines in
open aerial imagery. Inferring extra channels requires repeated island
positions and independent paint evidence. When the lane count is known
but the stripes have faded, the road builder also checks the spacing of
the island tips and the contrast of the equipment on **both** sides of
the roof. This can align a bank and measure its width. It cannot add
lanes or replace an explicit width. The asphalt, terrain, divider lines
and clearance checks follow the same taper on each approach.

On a pair of slow one-way links a single through lane can feed several
payment channels. Both links must agree on the through count or omit it.
An explicit width, lane assignment or marking prohibition prevents this
fit. Where there are no outside islands, the [divided plaza
detector](../crates/map-core/src/toll_photo/curbs.rs) requires continuous
edge paint, the complete row of inside islands and a raised median
visible beyond both ends of the row. The median sets the directional
split. The two banks share one island there and end at paint on the
outside. The through lanes return to their mapped paths before the forks.
For each side of the canopy the compiler looks for white taper markings
on at least three dividers across both banks. Matching tapers set the
ends of the concrete islands and their painted tips. A row of coloured
chevrons can continue onto the narrowing approach beyond the island tips.
Where the two rims of a bending median stay visible, the barrier follows
them. Only pavement can extend the approach to the barrier. A short yellow
mark needs bare pavement beyond it before the taper can continue.

A long canopy can span two main carriageways and both links. The
[shared row detector](../crates/map-core/src/toll_photo/shared.rs) requires
island tips on both sides of the canopy and a painted divider trace at
each group. A lane reduction at a gate can move to the first suitable
road node beyond the islands. The tapers share pavement where the photo
shows continuous asphalt. At least three white Vs on each of three
neighbouring dividers can locate the ends of longer islands. The full
footprint must still clear traffic and side roads. Signs, fees and live
lane availability cannot be inferred from this layout.

Three narrowing transverse bars
can establish the paved width of an approach without adding lanes. Inferred
white guides stop at ambiguous forks. Repeated coloured chevrons can colour the overhead
panels. The tiles carry no live lane availability or payment information.

At Bosruck the aerial survey caught temporary lanes. The
[2026 completion report](https://www.asfinag.at/ueber-uns/presse/pressemeldungen/fertigstellung-mautstelle-bosruck/)
gives the new counts and approximately 3.5 m of clear width per lane.
A [survey point](../regions/at/bosruck-2026.geojson) records both directions
relative to a compass bearing in degrees. It only applies after finding
both toll stops under the same roof. The counts must fit the roof, the
road directions, the mapped widths and the unobstructed approaches as a
pair. Where the aerial image shows both ends of the concrete slab, paired
white guides follow the passages across it. On the asphalt, the road builder
traces the actual approach ways and narrows the markings back to the through
lanes. It stops at ambiguous forks and obstacles. Green paint on the incoming
left lane requires an explicit record. The roof uses the registered height
and materials where the building tags allow them. Island widths, the central
gap, stripe positions and the solar panel layout remain estimates.

Run the following from the repository root. The first test masks the
mapped booths, checks the inferred positions, then restores the source
and checks lane widths, islands, paint and clearance. The second evaluates
the paint model on held-out synthetic images. The canopy tests refit the
model with geographic cross-validation, check the committed weights and
evaluate them on three separate Italian extracts. The separate evaluation excludes roofs seen in training, all z14 training
tiles and their eight neighbours. A labelled booth up to 5 m from the roof counts
toward that roof. Up to 12 m away, it must also be a node of a road
passing under the roof.

```sh
export FSDVIZ_MAP_CACHE=${FSDVIZ_MAP_CACHE:-$HOME/.cache/fsdviz-maps}
for site in it-a1-milano-sud it-a1-roma-sud it-a1-napoli-nord it-a9-grandate it-a21-cremona it-a21-manerbio it-a22-brennero it-a58-paullo at-bosruck si-hrusica
do
  map fetch "$site"
done
mise exec -- cargo test --locked -p map-builder check_plazas -- --ignored --nocapture
mise exec -- cargo test --locked -p map-core toll_photo::training::held_out -- --ignored --nocapture
map fetch ch-transit@1/48
map fetch it-transit-south@1/11
mise exec -- cargo test --locked -p map-ingest train_plazas -- --ignored --nocapture
mise exec -- cargo test --locked -p map-ingest evaluate_plazas -- --ignored --nocapture
```

Of the 331 held-out Italian roofs, 317 had a nearby mapped booth. The
classifier identified 283 of those and flagged one of the other 14.
The mean squared error of its probabilities (Brier score) was 0.0348.
Requiring suitable roads and roof geometry kept 158 positives and
excluded all 14 negatives. These figures measure canopy recognition
before photo analysis. The map builder tests individual channels separately.

The [paint training script](../scripts/maps-train-toll.rs) describes how
to refit that model. Normal builds use the checked-in weights. Run
`map build` and `map validate` to check the finished triangles too.

## Landmarks

The [protobuf text catalogue](../assets/landmarks/catalog.textproto) holds the location, OSM parts and model of each landmark. Ordinary buildings still use the façade generator. Each model goes into one z16 tile and the matching part of the z14 overview. The replay, car and explorer read the same compressed triangles. No client needs the source assets.

The [schema](../proto/fsdviz/map/v1/landmarks.proto) belongs to the compiler. Run the builder from the repo root with `assets/landmarks/` present. It reads the index once per process and opens layouts, OBJs and shape files only for units within reach. Restart the builder after editing assets. No Rust rebuild is needed. Keep names, IDs, matching limits, placement and site geometry in the assets. Rust handles shared primitives and fitting rules.

To replace one piece of street furniture use a `point` POI with the mapped node number, its expected model and an OBJ. The [stone drinking fountain](../assets/landmarks/ch-zh/letzi-fountain.obj) at the entrance is one example. The builder keeps the mapped position and heading. Other fountains on the same grounds keep their own models. A missing or moved node, or a change of object class, leaves the ordinary map intact.

Use an `inline` block on the POI for a few placements. For a larger group set `layout` to a [Layout textproto](../assets/landmarks/ch-zh/letzi-cafe.textproto) beside the model. Both forms take the same fields. Buildings support `walk`, `planting`, `lamp` and `props`. Pools use the same fields except walks, with offsets along and across the basin. Buildings and grounds use metres east and north from the POI. Only nearby units read these files and include them in their cache keys.

- The Cattaneo lift pavilion and Lugano Centro bus station use [OBJ models](../assets/landmarks/ch-ti/) fitted to the mapped roof. Their heights and clearances use swissSURFACE3D. The [architect’s description](https://botta.ch/it/CITT%C3%80%20E%20TERRITORIO?idx=3) informs the structure of the terminal.
- LAC, Zürich HB and the Landesmuseum use edited [swissBUILDINGS3D 3.0](https://www.swisstopo.admin.ch/en/landscape-model-swissbuildings3d-3-0-beta) surfaces from [CityGML](https://data.geo.admin.ch/api/stac/v1/collections/ch.swisstopo.swissbuildings3d_3_0), [© swisstopo](https://www.swisstopo.admin.ch/en/terms-of-use-free-geodata-and-geoservices). The OBJ headers identify each sheet, year and building. The roofs and walls follow the survey. Colours, glazing and smaller architectural details are interpretations. The render mesh replaces the generated exterior. The semantic map keeps the individual OSM footprints and passages.

- [Jelmoli](../assets/landmarks/ch-zh/jelmoli.obj) uses the roof survey from sheet 1091-41 (2025). It depicts the building before the current renovation. The curved wing and lettering follow the [Uraniastrasse façade](https://www.swissinfo.ch/ger/sps-erh%C3%A4lt-baubewilligungen-f%C3%BCr-jelmoli-haus-und-%22yond-campus%22/88364970). The corner canopy, clock and lights draw on the [architect’s photographs](https://www.tillatheus.ch/projekte/jelmoli-zuerich/). The shop displays are illustrative.

- [Centro Esposizioni Lugano](../assets/landmarks/ch-ti/conza.obj) joins five footprints to match the [seven exhibition halls](https://luganoconventions.com/it/strutture/centro-esposizioni#planimetry). The roof heights and vaults come from sheet 1353-21 (2024). The [Conza pavilion](https://luganoconventions.com/it/strutture/centro-esposizioni#photogallery) faces [Viale Castagnola](https://ingegnerispp.ch/portfolio/riqualifica-viale-castagnola-e-viale-dei-faggi/) and the main [MAC 1 entrance](https://luganoconventions.com/it/strutture/centro-esposizioni/mac-1) faces the forecourt on the other side.

### Promenades

Use a `promenade` POI for a distinctive stretch of pavement. Choose one OSM street way and put the anchor within 8 m of its centre line. The compiler skips a missing way, bridge or tunnel. Each `walk` in the layout selects a strip of **existing sidewalk** in metres east and north from the anchor. The first segment orients the joints. The builder clips the strip to the surveyed pavement and follows its slope. Kerbs, roads, grass and driveway cuts retain their own surfaces.

| Site and layout | Reference | Detail |
| --- | --- | --- |
| [Viale Castagnola](../assets/landmarks/ch-ti/castagnola.textproto) | [City of Lugano](https://www.lugano.ch/la-mia-citta/la-citta-si-racconta/progetti/viale-castagnola.html) and [project photographs](https://ingegnerispp.ch/portfolio/riqualifica-viale-castagnola-e-viale-dei-faggi/) | Red permeable concrete on the south side, pale joints, tree guards, lamps and summer planting |
| [Via Geretta](../assets/landmarks/ch-ti/geretta.textproto) | [Paradiso street works](https://ingegnerispp.ch/portfolio/sistemazione-e-riqualifica-varie-strade-a-paradiso/) and [porphyry paving](https://www.laregione.ch/cantone/luganese/1522896/selciato-veicoli-sosta-vietata-paradiso) | Porphyry setts on both sides, shrubs in weathering steel planters and [shop windows](https://www.floracity.ch/situazione/) on the north side |

A verified `shopfront` joins a private forecourt to the public walk. Specify the building way, its upper façade style and colour, and a polygon for the paved `apron`. The builder requires a wall facing the apron and at least 1 m² of overlap with the selected sidewalk. A missing or moved building loses the extension. The survey still determines the roof, footprint and height. The windows use shared, illustrative displays.

To spot similar walks, sample [SWISSIMAGE](https://www.swisstopo.admin.ch/en/orthoimage-swissimage) at 2 m intervals along a kerb. Compare a strip 0.8–4 m into the walk with the adjacent asphalt. Look for a sustained colour difference over about 50 m, away from roof edges. Check the material and extent in project photos before choosing a finish. Colour alone cannot distinguish concrete from stone.

Use `furniture` to replace existing objects in the strip. For additional pieces use `props` with an OBJ or a shared model, e.g. `fixture { model: LANTERN height: 3.64 width: 0.48 }`. Dimensions are in metres. Fixtures keep their usual detail levels and lighting. Specify `surface: PAVING` or `surface: GRASS` for each group. An absent surface skips that placement. The two layouts use the aerial survey for alignment. The [FloraCity elevations](https://www.floracity.ch/situazione/) and the [premises at number 18](https://www.homegate.ch/louer/4003360551) establish which buildings have commercial space. Lamp spacing, joint spacing and planting are estimates.

### Outdoor baths

Use one catalogue entry per basin. The compiler takes the outline and water height from the map. [Shared fittings](../crates/map-builder/src/solid/landmarks/pools.rs) use metres relative to that surface. The close tile adds ropes, blocks and railings. The overview retains the coloured water, lane lines and silhouette. Each basin has one owner for its fittings, even if several tiles cut its water. No POI list or model library ships to clients.

Use `apron` for a polygonal deck (two opposite corners for a rectangle) or `deck` for a uniform surround. Set the deck material, colour and finish separately from `rim_width` and `rim_height`. The deck, lamps, plantings, props and shape share the basin’s axes. Set `replace_apron_vegetation` only when the layout supplies its own planting. Individually mapped trees remain.

Use `props` to repeat an OBJ at a given position, rotation and uniform scale. Each `paint` remaps a colour while retaining the material. Use local +Y for the front and Z = 0 for the foot.

Set `surface` to place objects on the finished mesh. For instance, `surface: WATER` seats a boat at the local waterline and skips it if the position is dry. Each surface placement belongs to the tile containing its origin, even when the parent building is across a tile boundary. The builder still checks that building’s footprint before placing anything.

Use `grounds` for a mapped area such as a [beach](../assets/landmarks/ch-ti/beach.textproto) or marina. Each group needs a surface and only placements inside the outline are drawn. The `furniture` entries can also replace mapped street furniture while keeping each position and heading.

For a straight pool specify the lane count and optional width. The compiler centres the group. Set `rope_rgb` and `end_rgb` for the floats. Use `band` for the length of each alternating colour in metres. Set `outer_rgb` for solid middles on the two outside dividers. For an irregular one set `edge_inset` and `width` to mark lanes along its longest edge. Only set `seasonal_cover` after confirming the cover comes off in summer. For custom geometry reference a shape file such as [the diving platforms](../assets/landmarks/ch-ti/diving.textproto). Each beam runs between two points, with an optional linear array and a close-only detail flag. Positions are in metres from the water surface, with x along the long axis toward north, y to the left. `origin: END` starts at the opposite end from positive x.

| Region | Site and reference | Treatment |
| --- | --- | --- |
| ch-lugano, ch-ticino-south | [Lido di Lugano](https://www.lugano.ch/vivere-lugano/cultura-e-tempo-libero/lidi-e-piscine/lido-lugano/) | Summer layout with [eight Olympic lanes](https://www.swiss-aquatics.ch/wp-content/uploads/2023/12/3.1.7_d_Homologierte-Wettkampfbecken_V2023.pdf#page=6), [starting blocks](https://www.badi-info.ch/fotos/Ticino/Lugano_Lido_45p.htm), floodlights, stand, teaching and children’s pools, 1, 3, 5 and 10 m boards, beach furniture and floating dock. Seasonal equipment and colours are estimates. |
| ch-lugano, ch-ticino-south | [Via Lido pavilion](https://www.badi-info.ch/fotos/Ticino/Lido-Lido-Pavillon_84p.htm) and [Via Foce entrance](https://www.badi-info.ch/fotos/Ticino/Lugano-Lido-Entrata.htm) | Timber gable, folded flags and entrance ramp based on the [city archive](https://patrimonio.luganocultura.ch/oggetti/107023-lido-di-lugano) and [laRegione](https://www.laregione.ch/cantone/luganese/1833765/lido-stagione-primo-maggio-lugano). The red arcade, terrace, parasols and kiosk face the beach. The pool house has a separate passage, folded flags, a hand-lettered sign and an original swimmer mural. |
| ch-lugano, ch-ticino-south | [Club Canottieri Lugano](https://www.clubcanottierilugano.com/il-club-nuova) and [boat storage](https://www.lugano.ch/downloadCc?name=Messaggio_11886.pdf&type=messaggi&unid=197B8AFB0207D8F1C1258B34004087DA#page=2) | The two roof levels and the low folded roof follow swissBUILDINGS3D sheet 1353-21. Use absolute elevations here because the footprints reach the water. The terrace, loggia, doors and [small craft in the basin](../assets/landmarks/ch-ti/boathouse.textproto) are estimates. |
| ch-lugano, ch-ticino-south | [Piscina coperta](https://www.vitruvio.ch/00_vitruvio_20/autoweb/opera.php?id=734) | Pre-renovation reading of Rino Tami’s indoor pool. Sloped clerestory, full-height garden glazing, [snack bar](https://www.badi-info.ch/fotos/Ticino/Lugano-Piscina-Coperta_2.htm), recessed entrance and [earlier street sign](https://www.badi-info.ch/fotos/Ticino/Lugano-Piscina-Coperta.htm). The [city’s renovation proposal](https://www.lugano.ch/downloadCc?name=Messaggio_12695.pdf&type=messaggi&unid=88D9F344A334DD04C1258DCD00273C6B#page=3) describes the original layout. |
| ch-lugano, ch-ticino-south | [TC Lido](https://www.tclido.ch/) | The `pitch` entries fit the shared [doubles court](../assets/landmarks/shared/doubles.textproto) to mapped tennis polygons. Dimensions follow the [ITF rules](https://www.itftennis.com/media/7221/2024-rules-of-tennis-english.pdf#page=5). |
| ch-lugano, ch-ticino-south | [Circolo Velico Lago di Lugano](https://www.ticino.ch/it/commons/details/Circolo-Velico-Lago-di-Lugano/50634.html) | [155 moorings](../assets/landmarks/ch-ti/foce.textproto) around the piers. The club and [Porto Bello terrace](https://cvll.ch/consumazione-e-pagamento-a-porto-bello/) use the roofs on sheet 1353-21. The [boatyard](../assets/landmarks/ch-ti/boatyard.textproto) shows dinghies on launching trolleys. |
| ch-ticino-south | [Cassarate marina](https://map.geo.admin.ch/#/map?lang=en&center=2718362,1095999&z=12&bgLayer=ch.swisstopo.swissimage&topic=ech) | [69 moorings](../assets/landmarks/ch-ti/cassarate.textproto) with motorboats, covered boats and sailing boats. |
| ch-ticino-south | [Cassarate shipyard](https://www.rsi.ch/cultura/societa/L%E2%80%99officina-del-Ceresio--4011674.html) | The double gable and open shelter follow swissBUILDINGS3D sheet 1353-21. Two passenger boats lie outside. The larger uses the [Lugano’s dimensions](https://www.lakelugano.ch/media/110026/lugano1961_it.pdf#page=1) of 47.25 × 9.10 m. |
| ch-ticino-south | [Lido Comunale Bissone](https://bissone.ch/lido-comunale/) | [Seven lanes](https://www.cdt.ch/news/ticino/torna-il-sereno-sopra-il-lido-bissone-vince-la-causa-civile-295168), teaching basin, paddling fountain, benches, breakwater, swimming enclosure and [café](https://www.tio.ch/ticino/attualita/1924234/inaugurata-la-stagione-del-bar-lido-di-bissone) on sheet 1353-41 (2024). |
| ch-zurich, ch-zurich-area | [Freibad Letzigraben](https://www.stadt-zuerich.ch/de/stadtleben/sport-und-erholung/sport-und-badeanlagen/sommerbaeder/letzigraben.html) | [Five marked lanes](https://map.geo.admin.ch/#/map?lang=en&center=2680144,1248168&z=13&bgLayer=ch.swisstopo.swissimage&topic=ech), [1 and 3 m diving boards](https://commons.wikimedia.org/wiki/File:Letzigraben_Schwimmerbecken_2014_HAL_009948.jpg), [wave pool tower](https://commons.wikimedia.org/wiki/File:Letzigraben_Sprungturm_2014_HAL_009947.jpg), learner channel and children’s pool |
| ch-zurich-area | [Dolder](https://www.openstreetmap.org/way/37380208) | Candidate. Check the tapered swimming basin and separate paddling pools |
| ch-bern | [Marzili](https://www.openstreetmap.org/way/520255741) | Candidate on the southern edge. Verify the renovations and region coverage first |

Use `ch-lugano` for a quick local build and publish Lido changes with `Maps: publish ch-ticino-south`. The smaller region covers a single unit (14/8599/5828) within Southern Ticino. Keep it out of the published snapshot. When two regions supply streets for the same tile, the first in alphabetical order wins, so an old `ch-lugano` build can hide later updates.

For marinas, look for `leisure=marina` near `man_made=pier`. Check bright elongated patches in [SWISSIMAGE 2024](https://map.geo.admin.ch/#/map?lang=en&center=2717800,1095920&z=10&bgLayer=ch.swisstopo.swissimage&topic=ech) against the dock edges. Allow for the beam of each boat and reject positions that overlap a pier or another hull. These seasonal layouts estimate positions, sizes and finishes. They do not represent current traffic.

To find candidates, zoom to a region in [Overpass Turbo](https://overpass-turbo.eu/) and run the following query. Look for clusters of basins around a named facility, especially a 50 m rectangle beside a plunge pool. Check access, seasonal covers and nearby buildings. Confirm the layout with open imagery before adding a way. Pool centres are bounding box midpoints in degrees. The compiler checks the ID, tags, centre within 5 m and area within 12%. A mismatch leaves the ordinary map in place.

```overpass
[out:json][timeout:60];
way["leisure"="swimming_pool"]["access"!="private"]["indoor"!="yes"]["location"!~"^(roof|indoor|underground)$"]({{bbox}})->.pools;
nwr(around.pools:100)["name"]["leisure"~"^(sports_centre|water_park|beach_resort|swimming_area)$"]->.sites;
(.sites; way.pools(around.sites:100););
out geom;
```

Outlines and IDs © OpenStreetMap contributors. Layout references [SWISSIMAGE © swisstopo](https://www.swisstopo.admin.ch/en/orthoimage-swissimage). The [poolside gallery](https://www.badi-info.ch/ti/lugano-lido-piscina.html) and the city photographs informed the stepped stands, timber pool house, red cabins, guard chairs and diving tower. No photos ship with these models. Fittings, deck widths, paint, building heights and colours are interpretations.

Letzigraben’s [entrance](https://www.badi-info.ch/fotos/schwimmbad/Zuerich-Letzibad.htm), [changing rooms](https://commons.wikimedia.org/wiki/File:Freibad_Letzigraben_Umkleiden_1947_Max_Frisch.JPG), wave pool shelters and [garden pavilion](https://commons.wikimedia.org/wiki/File:Freibad_Letzigraben_Pavillon_1947_Max_Frisch.JPG) use the [city plan](https://www.stadt-zuerich.ch/content/dam/web/de/stadtleben/sport-und-erholung/dokumente/badeanlagen/situationsplan-letzigraben.pdf) and [swissBUILDINGS3D sheet 1091-14](https://data.geo.admin.ch/ch.swisstopo.swissbuildings3d_3_0/swissbuildings3d_3_0_2025_1091-14/swissbuildings3d_3_0_2025_1091-14_2056_5728.citygml.zip) (2025, © swisstopo). The beams, stairs, glazing and summer furnishings are interpretations from the photographs.

### Add a model

1. Put a redistributable, triangulated OBJ in the appropriate regional folder under `assets/landmarks/`. Use local metres east, north, up. Record the source and edition in the header. For a Swiss survey, transform LV95 to WGS84 and account for grid north before subtracting the origin in the map frame.
2. Export `v x y z` and counterclockwise `f a b c` triangles with positive one-based indices. Put the silhouette first. `g detail` starts the close-up faces. Use `s 1` for a smooth group and `s off` for hard edges. Omit normals and material libraries. The [reader](../crates/map-builder/src/solid/landmarks/obj.rs) rejects unsupported records.
   Select a finish using `usemtl ashlar_ceba9b` with six sRGB hex digits. Structural materials include `wall`, `stone`, `metal`, `roof` and `tiles`. Use `tread` for non-slip plates and `ribbed` for ribs along the local Y axis. Use `ashlar` for cut blocks, `marble` for veins, `formwork` for board-formed concrete, `timber` and `boards` for horizontal and vertical cladding, and `wood` for continuous grain. `fabric` transmits sunlight. `lamp` emits light at night. Add a `lamp` to the layout to cast light on the surrounding surfaces. Its offsets and height use metres and its heading uses clockwise degrees.
   Use `glass` for reflected surroundings and inset rooms, `frosted` for diffusers and `backlit` for a lit panel behind glass. Only `showcase` uses texture coordinates. Supply `vt u v` in [0, 1] with the origin at bottom left and use `f a/u b/v c/w`. Pick one cell of [the 4 × 4 sheet](../assets/landscape/shops.webp) and leave a margin for parallax. Other finishes use metres.
3. Add a catalogue entry with the origin in degrees latitude, longitude and metres above sea level, all OSM way or relation IDs to replace, and a credit for the snapshot. For an estimated building on the ground set `ground_height` instead of `altitude`. It takes a single footprint. Map one that spans a street as `building=roof`: solid walls would be cut open along the road. Ground-relative canopy models use the lowest terrain point on the perimeter and declare their height and clearance. Set `paved` only for a paved space under the footprint. A layout `walk` with width in metres continues the adjacent sidewalk at kerb height. Give it an `rgb` colour for a separate path at ground level. Place detachable pieces like planters and parasols in `props`. Each `at` rotates a local model counterclockwise in degrees and translates it in the building’s coordinate system. Check the semantic volumes in the inspector. A station may have several parts and a separate platform roof. Missing parts or a mismatched extent leave the generated buildings in place. The build log and `validate` then name the entry and say why. The extent counts all of the main OBJ, so put an outside stair or terrace that reaches past the footprint in `props`.
4. Run `cargo test -p map-builder landmarks`, rebuild the region and look for `not placed` in the build log. Inspect both resolutions and the street approaches. The cache key for each unit includes the nearby POIs and the contents of their referenced files. Publish the affected regions as in [Releases](#releases).

## Look at it

- **Explore Map**: `?explore` on the site, `pnpm run dev` locally with the store linked or served at `?maps=URL`.
- **Map Inspector**: `?inspect`, a developer tool with tile borders, provenance and notes. No car build contains it.
- **Without a window**: `cargo run --release -p map-explorer --bin map-shot`. `--zoom 5,20,60,400,3000` takes a picture at each height of one zoom.
- **As CI does**: `node scripts/check-explore.mjs STORE` opens the built site with the store of `map fixture`, and without any.
- **In the car's view**: `pnpm run capture FILE --offline --maps DIR`, or `FSDVIZ_MAPS=DIR` for the native pane ([car.md](car.md)).

Before publishing a new region compare it with Street View from both approaches of its main crossings and junctions. Write down the panorama's date and what differs. Street View is for looking only: nothing from it may enter a source, a rule or a test.

### Checking tunnel and bridge levels

By default `map-shot --at` keeps the requested altitude above sea level while the detailed tiles load. Use `--above-ground` for the top surface or `--above-lowest` for the lower surface inside a tunnel or below a bridge. At a single level the two give the same view. For a road with several stacked decks, specify the absolute altitude to inspect an intermediate level.

Capture both directions at eye height. Check the side openings, markings, transition to daylight and the parapets where the upper road continues over the entrance.

```sh
mise exec -- cargo run --release -p map-explorer --bin map-shot -- --maps "$STORE" \
  --above-lowest --at 46.7239118,8.6207001,1.7,208,0 \
  --at 46.7238488,8.6208426,1.7,28,0 --out /tmp/gallery.png
```

### Road marking checks

Run the compiler on the actual sources before reviewing the render. The `look` example puts the aerial photo beside the same photo with the compiled polygons outlined. Green shows detections, orange shows other paint and blue follows the asphalt. Each triple is latitude, longitude and side length in metres. Keep the output outside the checkout.

```sh
cache=${FSDVIZ_MAP_CACHE:-$HOME/.cache/fsdviz-maps}
look() { mise exec -- cargo run --release -p map-markings --example look -- "$@"; }
# After fetching ch-ticino-south. The two roundabouts, long median,
# side junction, separate crossings, bus approach and ordinary street.
look regions/ch/ticino-south.toml "$cache" /tmp/paint at \
  46.03154 8.92222 72  46.03240 8.92191 56  46.03186 8.92252 60 \
  46.03222 8.92271 58  46.03125 8.92280 46  46.03114 8.92176 50 \
  46.03278 8.92324 64  46.03196 8.92201 55
# A shaded turn pocket. The straight arrows in the through lane must
# leave no extra divider between the pocket and the eastern kerb.
look regions/ch/ticino-south.toml "$cache" /tmp/pocket at 46.0044 8.95561 64
# LAC roundabout, causeway ramps and bridge across the Cassarate.
look regions/ch/ticino-south.toml "$cache" /tmp/bridges at \
  45.998775 8.948725 50  45.99856 8.94837 55  45.99887 8.94835 46 \
  45.95354 8.95838 175  45.95353 8.95865 82  45.95363 8.95728 110 \
  46.00585 8.96089 95  46.00567 8.96043 50  46.00607 8.96137 60
```

Check that diagonal bars meet both borders, gaps stay open through way splits, refuges stay clear of zebra stripes and each entry gets just one row of teeth. Inspect the same locations in Explore from both directions. For a wider sample replace `at` and the triples with `roads 0 24` for straightened streets around the region start, `sites` for crossings or `decoys` for possible false positives.

For Melide, check the actual tile meshes as well. The motorway shoulder should continue over both abutments, the median should stay closed and the railway and footbridge should have their own spans. Look for paint crossing the kerb, duplicate edge stripes and arrows at way splits. Run against a rebuilt store containing southern Ticino.

```sh
mise exec -- cargo run --release -p map-explorer --bin map-shot -- --maps "$STORE" \
  --at 45.9534620,8.9593534,361.0,276.5,-38.0 \
  --at 45.953499,8.959336,280.8,276,-12 \
  --at 45.953695,8.957443,280.8,99,-12 --out /tmp/causeway.png
```

At the Cassarate bridge, inspect the white straight arrow and lane divider where the approach meets the deck. Both should run straight through the joint from either direction. A height step here can hide part of the shaft even when the paint looks continuous from above.

```sh
mise exec -- cargo run --release -p map-explorer --bin map-shot -- --maps "$STORE" \
  --at 46.005744,8.960661,292.5,57,-40 \
  --at 46.0056508,8.9603757,312.3,56.7,-31.6 \
  --at 46.005871,8.961031,290,262,-24 --out /tmp/cassarate.png
```

### Compare the finished tiles with aerial imagery

After fetching and building a region, run the offline paint audit against the same cache and store. Each site gives the centre latitude, longitude and width of a north-up square in metres (8–200). Use the junction coordinates, which can be some distance from the Explore camera.

```sh
target/release/map-builder compare ch-ticino-south --store "$STORE" --to /tmp/paint-review \
  46.00594,8.96106,76 46.00584,8.96084,18 46.006195,8.961078,9 \
  46.0059234,8.961315,10 46.005955,8.96104,10 46.005888,8.960930,10 \
  46.005924,8.961202,30 46.006105,8.961145,20 \
  45.998775,8.948725,50 46.03154,8.92222,72 45.95354,8.95838,100
```

Open `index.html` to switch between the orthophoto, road mesh and overlay or blend them. Pink marks possible missing paint, orange marks rendered paint without photo support and turquoise shows other rendered paint. `differences.csv` gives the location, colour, estimated pixel area and bounds of each cluster. Site numbers start at zero.

The audit projects the highest surface of the detailed render triangles onto a 10 cm grid. It compares white and yellow road paint against bright stripes with darker flanks on both sides. It allows 30 cm of registration error and reports groups of at least 30 pixels spanning at least 1.2 m on one axis. For compact yellow symbols under 1.2 m it also reports groups of at least 16 pixels spanning 60 cm on both axes. A wrong colour can register in both directions. Vehicles, shadows, bright kerbs, worn paint and changes between surveys can confound the comparison. It cannot verify missing roads outside the rendered pavement or paint hidden from the aircraft.

Exit status 0 means no findings, 2 requests visual review, and 1 indicates a failed check such as missing tiles or insufficient imagery. A partitioned build checks only the sites in its part. The Southern Ticino Maps workflow posts a warning on 2 and uploads the report as a `paint-region-*` artifact. The warning allows publication while the imagery still needs human interpretation. Input failures stop the job.

### Controls

| | Keys and mouse | Touch |
| --- | --- | --- |
| Zoom between the street and a bird's eye view | wheel, trackpad pinch, Q E | pinch or tap + / − |
| Look around on the street or during a ride | drag | one finger |
| Pan above the roofs | right-drag | one finger |
| Turn and tilt from above | drag | twist or slide two fingers vertically |
| Move | W A S D or arrows, Shift for faster | hold ▲ to go ahead |
| A step closer. On the street, go there | double-click | double-tap |
| Ride along the street, stop | 1 or Space, A D choose the turn | Ride |
| Down to the street, roofs, bird's eye | 2 3 4 | Street, Bird's eye |
| Usual view | R | |

[camera.rs](../crates/map-explorer/src/camera.rs) is one camera, and buttons and keys only move it as fingers would:

- **Height decides the pitch**: level on the street, steeper above. What a drag chose besides wears off while zooming.
- **Above 90 m** the ground sticks to the fingers. **Below** it trades that for the nearest street to the point ([town.rs](../crates/map-explorer/src/town.rs)) and is above it at 22 m, clear of roofs. From there it goes straight down, turning along the street. It waits at 22 m until the streets are loaded.
- **`setFree(true)`** is for pages that don't want streets chosen for them, such as [many.town](https://many.town): the zoom goes to the very point, pans, twists and tilts work alike at any height, and a chosen tilt stays. Only the shortcuts still land on a street.
- Zooming out remembers the spot on the street. Zooming back in without moving the map returns there.
- On a ride, the camera follows the car from any height.

The lighting selector keeps the camera in place. Links include `&light=sunset` or `&light=night` when selected. Default daylight leaves existing links alone. The same three setups work in `map-shot`, with no flag, `--sunset` or `--night`. Replay follows its own clock.

The camera lives in the address as `#latitude,longitude,height above sea level,heading,pitch`. Without a height, or with `-` for it, it is a place on the ground.

### The first seconds

A link to a street without a height, and the page without a link, begin 350 m above it. A plain curtain with the count of tiles hides the page until the z14 tiles there have come. Then the camera glides down as soon as the street's own z16 tiles are there too, unless someone touches it. Those tiles are asked for before any others (`View.first`).

### Older pages

The welcome screen and bare `?map` links open `?explore`. Zooming out keeps you in the 3D explorer.

Saved aerial views (`?map#zoom/lat/lon/bearing/pitch`) and the street picker open directly. Zooming in below 1.2 km on the aerial map opens Explore where the published map has streets. **Street** and the list of cities still open Explore where it has coverage ([coverage.ts](../src/explore/coverage.ts)).

### Performance

The browser unpacks tiles in a Web Worker ([decoder.ts](../src/explore/decoder.ts)): checking, decoding, packing for the GPU and the ground's heights. The page copies the result and uploads it in parts of 256 KB, for up to 2 and 1.5 ms per frame, or 8 % of slow frames. If the worker breaks, the page does it all itself, slower. Building the inspector's wireframe is not split.

`map-shot --bench` measures processor time only. With `--zoom M` it goes up to M metres and back. Otherwise it flies 15 s at 12 m with Shift held, at first with nothing loaded, on a stand-in for the GPU that draws nothing. So these say nothing about frame rates, and a real driver's share is missing. AMD Ryzen 7 5825U limited to 4 threads, 960×540, December 2026, p50 / p95 / p99:

| | ch-zurich | ch-lugano |
| --- | --- | --- |
| Update, ms | 0.18 / 0.24 / 0.30 | 0.13 / 0.18 / 0.22 |
| Upload, ms | 0 / 0 / 9.6 | 0 / 0 / 1.5 |
| Encode, ms | 1.1 / 3.0 / 3.7 | 0.37 / 0.74 / 2.9 |
| All, ms | 1.3 / 3.6 / 10.7 | 0.52 / 1.6 / 3.2 |
| Draw calls | 110 / 216 / 251 | 91 / 92 / 215 |
| Triangles, millions | 2.6 / 5.5 / 7.0 | 1.3 / 1.3 / 3.3 |
| Tiles on the GPU, MB | 81 | 47 |

Fixed buffers and targets take another 70 MB. The upload peaks (up to 15 ms) come from the stand-in, which clears each new buffer. Writing a part takes about 0.1 ms.

## How it is drawn

The goal is a photo, not a model. The reference is the [waterfront pilot](surfaces.md#riva-vincenzo-vela-street-pilot).

- [Eight textures](../crates/map-render/src/texture.rs) total about 2.1 MB. The host decodes them for `MapRenderer::new`. [ground.webp](../assets/landscape/ground.webp) packs the small grains of [Asphalt 02](https://polyhaven.com/a/asphalt_02) in red, weathering from [Aerial Asphalt 01](https://polyhaven.com/a/aerial_asphalt_01) in green and displacement from [Ground 059](https://ambientcg.com/view?id=Ground059) in blue. [lawn.webp](../assets/landscape/lawn.webp) uses [Grass 006](https://ambientcg.com/view?id=Grass006). These scans are CC0. [shops.webp](../assets/landscape/shops.webp) contains original illustrative interiors made with OpenAI image generation.
- [relief.webp](../assets/landscape/relief.webp) packs three [CC0 scans](https://polyhaven.com/license) into one texture. Red holds [board-formed concrete](https://polyhaven.com/a/wood_textured_concrete) turned 90°, green [brushed concrete](https://polyhaven.com/a/brushed_concrete_2) and blue [painted plaster](https://polyhaven.com/a/painted_plaster_wall). Each channel is a 512² greyscale diffuse image stretched around 0.217 linear grey, with 32 steps before lossless WebP compression. Gradients in the shader give the material relief at its scale in metres.
- **Walls**: the compiler says how a building looks (`Run.front`), how many storeys it has, and which walls have shops or neighbours. For a shop on a slope, the builder measures windows from the lowest ground at the ends and middle of that wall. This keeps the sill level even when the back of the building stands a storey downhill. The roof and footprint stay in place. [facade.rs](../crates/map-render/src/facade.rs) fits bays and storeys to each wall. The shader paints them, and [trim.rs](../crates/map-render/src/trim.rs) puts sills, shutters and balconies in front of those within 75 m. Both read the same `Design`. [shops.webp](../assets/landscape/shops.webp) is a 4 × 4 grid of original, generated interior studies. The facade seed and bay number choose from a group of interiors matching `Run.ground`. These room layouts and the pattern of lights behind individual windows are illustrative.
- The host sets the sun or moon, sky, haze, exposure and lamps in [`Light`](../crates/map-render/src/light.rs). Two shadow maps follow the sun. An overhead view records depth and colour to estimate how much sky a surface sees and what nearby surfaces reflect. [filter.wgsl](../crates/map-render/src/shaders/filter.wgsl) averages this light over patches of 8 × 8 texels. The viewer's own colour target and depth stay untouched.
- [Daylight](../crates/map-render/src/shaders/common.wgsl) uses the same sky exposure at the horizon, in windows and on the water. For [water](../crates/map-render/src/shaders/tile.wgsl) the angle to each ripple sets the Fresnel reflection and the refracted path to the pool floor. Its 1.8 m depth is an optical approximation for all pools.
- Nearby [broadleaf trees](../crates/map-render/src/models.rs) have tapered twigs supporting their outer clusters of leaves. The same models feed all views. Keep the holes in the crown consistent in the colour, shadow and reflection passes.
- High quality adds ambient occlusion within a metre of nearby surfaces. A cached depth view sees under balconies and ledges. Seven steps towards the sun pick up short shadows under rails and window frames. These fade out from 9 to 19 m. Comparing depths before blending keeps shadows on their own surfaces. For water, the worker records the area and height of patches in each tile. Where one covers enough of the view, [water.rs](../crates/map-render/src/water.rs) mirrors the eye about its surface and renders the surroundings at 512 × 256. Other levels reflect the sky. The overhead and reflected views share the sun's shadows. Looking into the low sun, eight samples along the line of sight give the amount of lit haze between the eye and the first surface.
- Balanced quality keeps 1024² shadows per cascade and the overhead view. Low quality skips the extra passes. Explore reduces resolution first, then steps through these settings after sustained slow frames. Use `?explore&quality=high` or `?explore&quality=low` to compare at a fixed camera.
- [Replay](../viewer/src/render/layers/world.rs) tries Balanced after 2.5 seconds of sustained frame pressure. If frames still take over 65 ms, it tries Low after 1.5 seconds and falls back to basic scenery at five seconds. Recovery restarts this timer. The live car has a separate frame budget.
- [`Run.finish`](../proto/fsdviz/map/v1/map.proto) travels in the high byte of the packed colour on solid meshes. [tile.wgsl](../crates/map-render/src/shaders/tile.wgsl) combines photographs, procedural stone veining and filtered joints. Roughness controls the width of the sun's reflection. Exposed metal also reflects the sky and nearby surfaces, with colour and depth from the overhead view. Glazing shows a room behind the pane and mirrors the skyline. The shader scales dark colours by luminance and compresses bright highlights sooner in daylight. `Light::dark` blends in the night response.
- [lamps.rs](../crates/map-render/src/lamps.rs) keeps separate layers for the open street and the level below. Each 256 × 256 layer spans 384 m. When shadows are enabled, the upper half of mip 1 holds another view of the open street, 128 × 128 texels over 768 m. From 115 to 160 m the shader blends into that wider view, which fades out by 350 m. All three layers share a budget of 900 lamps. Lamp density also controls the glow above town. With shadows enabled, up to 3,200 light sources including the nearby ones stay visible as points out to 900 m. A lamp can reflect in water even when it falls outside the direct view.
- **Paving**: slabs lie in rows along the kerb, round every bend, for the 3.3 m next to it. `Lanes` in [pack.rs](../crates/map-render/src/pack.rs) counts the metres along each kerb and splits triangles where it bends. The count is a whole number of slabs where a kerb crosses the border of a tile, the one place that both sides know, so the rows fit (`slabs_go_on_across_a_border`). Farther away one direction holds for all paving that hangs together.
- [sectors.rs](../crates/map-render/src/sectors.rs) groups opaque triangles by location. Cull separately for the eye, each shadow view and the mirror. At high quality [grass.rs](../crates/map-render/src/grass.rs) grows blades near the camera. The explorer, replay and car share the [finishing pass](../crates/map-render/src/shaders/post.wgsl). A host rendering in its own pass applies it once to the combined image.
- **Shaders** must also compile in Chrome, which is stricter than naga. Compile and draw every pipeline in `warm`.

## In the replay and the car

[world.rs](../viewer/src/render/world.rs) draws the map in the viewer's own pass, as soon as it has the streets around the car. Then it is the world: painters of the same things (`Painter::scenery`) rest. Outside the map, and in Satellite and Signals only, everything stays as without one: the older layers never read a store.

- **Camera and depth**: the viewer hands over its own matrix and depth ([host.rs](../crates/map-render/src/host.rs)). [`GeoFrame`](../viewer/src/analysis/geo.rs) says where the scene lies on the ellipsoid.
- **Which road, which storey**: [track.rs](../viewer/src/render/world/track.rs) lays the last 330 m driven onto the mapped roads. That tells how far GPS is off with no lane line in sight, and, from the last place with a single surface on, whether the car is on the bridge or below it. A car can't jump. [hills.rs](../viewer/src/ui/scene/rehearsal/hills.rs) has made-up drives of that kind: add one after a mistake.
- **Ground**: a field of the map's heights around the car, 336 m wide, takes the place of the guessed slope (`Grade` in [lift.rs](../viewer/src/render/lift.rs)). So all that the car reports stands on the map without knowing of it. The map's ground lies 12 cm deeper in the depth buffer, for ribbons and decals to stay in sight.
- **Light**: the viewer's sun, sky, haze and headlamps, counted against `Light::DAY`, which is warm already. Each side has its own shadow map and looks into the other's. At night the map is as bright as the viewer's own painters (`light` in world.rs). The street lamps are the map's: cars stand in the same picture of their light, and the viewer's own rest. `own_lamps` and `street_lamps` in [common.wgsl](../crates/map-render/src/shaders/common.wgsl) and [scene.wgsl](../viewer/src/render/shaders/scene.wgsl) belong together: change both.
- **The car knows better**: [live.rs](../viewer/src/render/world/live.rs) lays the map's lane lines onto those the car sees. A line it keeps seeing where the map has none is painted, but never in a junction. A mapped one in the middle of its lane goes, and so does whatever stands where the car drove.
- **In the way**: what hides the car from the camera leaves pixel by pixel, and below something all that is above opens.
- **Slow devices**: a recording first gets fewer details, then the older layers, and keeps them. The pane has the older layers from the first step of its budget on. Software graphics never show the map.
- **Memory**: CI allows the page 500 MB. A heavy tile takes several times its size while a worker unpacks it, so the page skips coarse ones that are too large and shows their children.

To measure how well the map lies on the demo's lanes run `lanes_on_the_map` in [rehearsal.rs](../viewer/src/ui/scene/rehearsal.rs).

## Levels

| Level | Edge at 46° N | Shows from | Holds |
| --- | --- | --- | --- |
| z12 | 6.8 km | 2.5 km, 5 km from high above | Terrain with colours from the air, also around the units |
| z14 | 1.7 km | 300 m | Streets, land, buildings and trees, as far as they show from there (`overview` in [tiles.rs](../crates/map-builder/src/tiles.rs)): outlines within 0.9 m, no kerbs, rails, paint or furniture. Plain terrain outside the units |
| z16 | 425 m | 0 | Everything |

Each child replaces its sixteenth of a tile, for itself and as soon as it has loaded. The map holds a tile, its parents and nothing else of their families. It loads those at the camera first, level by level, then full detail outward, then the rest.

- The renderer leaves out what finer tiles in its list fill, without more draws. Every vertex carries the sixteenth it goes with ([pack.rs](../crates/map-render/src/pack.rs)), and the vertex shader drops those that are gone, also from the shadows.
- What lies on the ground is cut along the sixteenths. A building goes whole, with the one its middle is in (`Run.part`), and a tree with its foot. In both levels the same tile owns it, so it neither vanishes nor stands twice.
- Along the sixteenths the ground of a coarse tile goes down 13 m, made while packing, for the finer one beside it can lie lower.
- `validate` still asks for all children of a tile: one that is lost for good is filled by them.

## Scale

Measured in December 2026 with full detail (photo, laser scan, survey), 4 cores:

| z14 unit, 2.8 km² | Road, km | z16 tiles, MB | Mean z16 tile, KB | Build, s |
| --- | --- | --- | --- | --- |
| Alpine valley | 13 | 1.9 | 118 | 16 |
| Motorway in the country | 19 | 2.6 | 160 | 30 |
| Village | 32 | 3.8 | 240 | 49 |
| Lugano | 42 | 6.6 | 410 | 60 |

Of central Zurich all render tiles take 3.5 MB per km², z14 alone 0.35, and of Lugano 3.0 and 0.26. A unit takes about 0.9 MB + 0.125 MB per km of road, all levels. Applied to every unit with a public road in OpenStreetMap: Switzerland 9,800 units and 22 GB, north-west Italy 15,300 and 35 GB, Slovenia 6,700 and 13 GB, the Stuttgart district 4,300 and 9 GB. By the size of its extract Europe comes to 1.5 to 2 TB. These are estimates, good to about a third. A [seekable release](hosting.md#seekable-releases) can serve a country to the car. GitHub Pages holds 1 GB for the whole site, so broader browser coverage needs a separate host.

A drive needs only a strip. With one z16 tile on either side of the road that is 1 to 2 MB per km, 3.5 in a dense city: under 0.5 Mbit/s at any legal speed, and nothing the second time. [Measured drives](hosting.md#measured) add the coarse tiles around it.

## Releases

[maps.yml](../.github/workflows/maps.yml) checks the crates when they change. To publish, put a line of its own into the message of any commit on `main`, an empty one too:

```
Maps: publish ch-ticino-south ch-zurich
Maps: drop ch-lugano
Maps: rollback 2a80fc209963c844e354
Maps: pack
```

It builds the regions, joins them with the published ones, checks the result, moves the rolling channel and redeploys the site. A mistake in the line fails the run, and nothing changes. So does a broken tile. Local flaws (△ in the run's summary), such as a small step between two tiles, are only listed, up to one in a hundred tiles. So are roads with something in the way (`headroom`), up to one in four. [maps-plan.mjs](../scripts/maps-plan.mjs) reads it. A run by hand does the same. The weekly run only builds and checks.

- `parts = 12` in a region's file cuts it into as many jobs. `map build ch-ticino-south@3/12` builds one of them.
- `Maps: pack` publishes the existing store without rebuilding regions. The first run imports the legacy `maps.tar`. Later runs restore the packs for the latest two snapshots.
- [maps-release.sh](../scripts/maps-release.sh) reuses unchanged shards, checks asset digests and probes a range in the largest pack through the public redirect before moving `rolling.fsdmap`. It retires files from the previous inventory only when neither retained snapshot needs them. Allow disk space on the publishing runner for the store and its packs.
- In a store of your own `map point ID` rolls back.
- GitHub serves release files without CORS, so Pages still serves individual objects from `site.tar`. If the new snapshot exceeds its 700 MB budget, Pages keeps the last fitting copy. The car can still receive the new map. See [hosting.md](hosting.md).

## Migration

The Python compiler in `scripts/surfaces` stays the reference, and its output in `public/streets` stays in use, until a region passes the same visual checks here. Then remove its files city by city. Port knowledge as tests, not line by line.
