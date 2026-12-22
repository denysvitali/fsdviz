# fsdviz

Replays `.fsdv2` drive recordings in 3D, in the browser: Rust and WebGPU, with a WebGL2 fallback.

**[Open it](https://denysvitali.github.io/fsdviz/)**

- **Private** — recordings and your own car model stay in your browser. Map services see which area a drive covers.
- **Try it** — the Zurich demo is a simulated drive. Nobody recorded it.
- **Your car** — a generic model by default. **Layers → Car** takes your own `.glb`.
- **Google imagery** — optional, with your own key.

## Run it

```sh
mise install
mise exec -- npm ci --ignore-scripts
mise exec -- npm run wasm
mise exec -- npm run dev
```

Pushes to `main` publish the site to GitHub Pages.

## Read more

- [Replay a drive](docs/replay.md)
- [Viewer development and asset credits](docs/viewer.md)
- [Scenery and map data](docs/scenery.md)
- [Car build](docs/car.md)
- [Recording format](docs/format.md) · [APE messages](docs/signals.md)

The message field names in `assets/uisv*.json` are inferred from recordings. Not affiliated with Tesla.
