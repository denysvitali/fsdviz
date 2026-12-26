# fsdviz

Public website, and the viewer the car uses. Everything committed or built here is published.

## Never add

- Recordings of real drives, their names, dates or places. Demos and tests are synthetic, in central Zurich.
- Links to private drive folders.
- API keys. A host passes its own at runtime (`__FSDVIZ_GOOGLE_KEY__`).
- Tesla assets. Models come from `scripts/models.mjs`. The car's host supplies its own.

`npm run check:private` enforces this in CI. Extend it rather than working around it.

## Layout

- `viewer/` — Rust crate: `log` (decoding), `analysis`, `scenery` (map tiles), `render` (wgpu), `ui` (Leptos). `--features native` builds the car's `fsd-apviz`.
- `src/` — the web page around it. `scripts/` — wasm build, generators, screenshots.
- `scripts/car.mjs` — the build the car runs. Pushes to `main` produce a `car` artifact. A `v*` tag releases it to cars (docs/car.md).
- `assets/models`, `public/examples` — generated: `npm run models`, `npm run demo`.
- `docs/` — start at `docs/viewer.md`.

## Setup and checks

- On a fresh checkout run `mise install` and `mise exec -- npm ci --ignore-scripts`.
- From the repo root run `mise exec -- npm run wasm` before `mise exec -- npm run dev`. Rebuild wasm after Rust changes.
- `(cd viewer && mise exec -- cargo test --locked --features native)`, plus the clippy commands in `.github/workflows/site.yml`.
- `mise exec -- npm run wasm && mise exec -- npm test && mise exec -- npm run build`. Check the built site with `mise exec -- npm run check:private -- dist`.

## Viewer changes

- The car knows no future. Judge the road with `npm run capture` or a default replay, never only with **Smooth with later data** on (docs/viewer.md § Replay timing).
- The view people use most is the web replay on a phone: 3D map, Car camera. Check visual changes there first, zoomed out too: `scripts/replay-frames.mjs … --phone --scale=1 --full --auto [--zoom=4]` (docs/viewer.md).
- Check real drives with `npm run capture -- <file> --streetview` for validation, and replay with `scripts/replay-frames.mjs` (docs/viewer.md). Keep exports private.
- Vertex shaders place things with `project`, never `frame.view_proj`: it adds the slope of the road (docs/scenery.md § Hillsides).
- The AP pane prepares everything while stock still shows: never compile or first draw a shader once it is visible (docs/performance.md § Keep frames short).
- The wasm-bindgen versions in `mise.toml` and `viewer/Cargo.toml` must match.
- `__FSDVIZ_*` hooks, `mount` options and the native stdin protocol are the car contract. After a breaking change raise `CONTRACT` in `scripts/car.mjs` (docs/car.md).
