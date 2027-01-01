# fsdviz

Replays `.fsdv2` drive recordings in 3D, in the browser: Rust and WebGPU, with a WebGL2 fallback.

**[Open it](https://denysvitali.github.io/fsdviz/)**

[![Nine views of the FSDViz map, including the Lido di Lugano, Cassarate marina, Bissone and Zürich’s Jelmoli and Letzigraben](docs/map-preview.jpg)](https://denysvitali.github.io/fsdviz/?explore#46.00394,8.96041,438.2,68,-38)

<sub>Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), swisstopo, Cantone Ticino, GIS-ZH, Kanton Zürich, Federal Statistical Office and Mapterhorn.</sub>

- **[See the Highland in Park](https://denysvitali.github.io/fsdviz/?park)** — rotate around the car with Zurich streets in the background. Try daylight, sunset, night or a garage. Select **Assist** to see the clearance while reversing, or **Charge** for a Supercharger. The [many-town vehicle studio](https://denysvitali.github.io/many-town-superchargers/cars/) supplies the white Highland for this demo.
- **[Ride along Riva Vincenzo Vela](https://denysvitali.github.io/fsdviz/?map&street)** — a street-level model of the Lugano waterfront, built from surveys before publishing.
- **[Explore the 3D map](https://denysvitali.github.io/fsdviz/?explore)** — ride through streets built from open geodata or zoom out for a bird’s-eye view. [How it is made](https://github.com/denysvitali/many-town/blob/main/docs/maps.md).
- **Private** — recordings and your own car model stay in your browser. Map services see which area a drive covers.
- **Real demos** — [Stop-and-go](https://denysvitali.github.io/fsdviz/?url=examples/real-1.fsdv2) (2:41) and [Continuous drive](https://denysvitali.github.io/fsdviz/?url=examples/real-2.fsdv2) (2:44) are trimmed FSD recordings with fictional timestamps and destinations removed.
- **Simulated demo** — [Zurich](https://denysvitali.github.io/fsdviz/?url=examples/zurich.fsdv2) shows invented traffic on real streets.
- **Your car** — a generic model by default. **Layers → Car** takes your own `.glb`.
- **Google imagery** — optional, with your own key.

## Run it

```sh
mise install
mise exec -- pnpm install --frozen-lockfile --ignore-scripts
mise exec -- pnpm run wasm
mise exec -- pnpm run dev
```

Pushes to `main` publish the site to GitHub Pages.

## Capture the car view

After `mise install` and `pnpm install --frozen-lockfile`, give the [capture CLI](docs/viewer.md#capture-the-car-view) a local FSDLOG v2 file. No development server is needed.

```sh
mise exec -- pnpm run capture /path/to/drive.fsdv2
mise exec -- pnpm run capture public/examples/zurich.fsdv2 --at 20,23.5 --video 20:25 --offline
mise exec -- pnpm run capture public/examples/zurich.fsdv2 --at 20,23.5 --background osm --path driven --streetview --links
```

Open the printed `index.html` for the screenshots, contact sheet and any video. The default follows the dashboard. For a turn from above, `--path driven` draws the path the car actually took in a labeled replay. `--background osm` renders the log over OpenFreeMap vector tiles without using aerial imagery. Exports stay outside the checkout. Map services see the area unless you pass `--offline`.

`--streetview` sends the sampled positions to Google and puts nearby camera views beside the stills. `--links` includes GPS positions in the review. Click **Compare satellite** to load Esri imagery beside any paused frame or open the links in Google Maps. Keep exports private.

## Read more

- [Replay a drive](docs/replay.md)
- [Viewer development and asset credits](docs/viewer.md)
- [Scenery and map data](docs/scenery.md)
- [Car build](docs/car.md)
- [Recording format](docs/format.md) · [APE messages](docs/signals.md)

The message field names in `assets/uisv*.json` are inferred from recordings. Not affiliated with Tesla.
