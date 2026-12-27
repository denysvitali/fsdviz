# Map platform

A compiler in Rust turns open geodata into tiles that every viewer can load. It replaces `scripts/surfaces` step by step: see [Migration](#migration).

```mermaid
flowchart LR
  P[providers] --> I[map-ingest] --> R[map-roads]
  R --> M[map-markings] --> B[map-builder]
  R --> E[map-environment] --> B
  B --> S[(objects + snapshot)]
  S --> T[map-runtime] --> D[map-render] --> X[Explore, Inspector, native]
  S --> V[viewer scenery] --> C[car pane, replay]
```

## Design

- **Two views of one world.** A tile's *render* object is triangles, ready to upload. Its *semantic* object says what they are. The explorer draws the first. The car reads the second, since it must let what it sees right now overrule the map, and it can't tell a mesh to make room. A third, *debug*, has provenance and is only fetched by the inspector.
- **Format**: [map.proto](../proto/fsdviz/map/v1/map.proto), Protocol Buffers in Zstandard frames, named by their SHA-256. A new snapshot shares every object that didn't change.
- **Unit of work**: one z14 tile with 250 m around it. Nothing farther away may influence it, so a tile is the same whichever region it was built with. `cargo run --release -p map-roads --example seam REGION.toml CACHE` compares neighbours along their edge.
- **Placement**: tiles hang on their four corners on the WGS84 ellipsoid ([geo.rs](../crates/map-format/src/geo.rs)). Neighbours share corners, so there is no seam and no drift over any distance.
- **Ground**: heights on a global z22 grid. All that lies on the ground is cut along its triangles ([ground.rs](../crates/map-core/src/ground.rs)), so surfaces meet without cracks.
- **Dependencies**: `viewer/` keeps its own lockfile and may use `map-format` only. The compiler's libraries can't reach the car.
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

To add a region write its TOML file and check each provider's coverage and licence. City names and coordinates don't belong in code.

## Look at it

- **Explore Map**: `?explore` on the site, `pnpm run dev` locally with the store linked or served at `?maps=URL`.
- **Map Inspector**: `?inspect`, a developer tool with tile borders, provenance and notes. No car build contains it.
- **Without a window**: `cargo run --release -p map-explorer --bin map-shot`.
- **In the car's view**: `pnpm run capture FILE --offline --maps DIR`, or `FSDVIZ_MAPS=DIR` for the native pane ([car.md](car.md)).

Before publishing a new region compare it with Street View from both approaches of its main crossings and junctions. Write down the panorama's date and what differs. Street View is for looking only: nothing from it may enter a source, a rule or a test.

## Levels

| Level | Edge at 46° N | Holds |
| --- | --- | --- |
| z12 | 6.8 km | Terrain with colours from the air, also around the units |
| z14 | 1.7 km | Roads, land, buildings, some trees. Plain terrain outside the units |
| z16 | 425 m | Everything |

A tile gives way to its children once all of them are loaded, so a tile either has all its children or none.

## Releases

[maps.yml](../.github/workflows/maps.yml) checks the crates on every push. A run by hand builds the regions it is given. With **publish** it merges them into the store of the GitHub release `maps`, checks the result, moves the rolling channel and redeploys the site. The weekly run only builds and checks.

- Regions that weren't rebuilt keep their objects. The last four snapshots stay.
- Roll back by running the workflow with the earlier snapshot's id, or `map point ID` in a store.
- GitHub serves release files without CORS, so the site carries a copy of the store in `maps/`. Any static host works. Serve `objects/` and `snapshots/` as immutable, `channels/` revalidated, all without Content-Encoding.

## Migration

The Python compiler in `scripts/surfaces` stays the reference, and its output in `public/streets` stays in use, until a region passes the same visual checks here. Then remove its files city by city. Port knowledge as tests, not line by line.
