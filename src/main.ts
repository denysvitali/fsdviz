// The website: serves its own car model and mounts the viewer. Recordings
// and a visitor's own car model never leave the browser.
import wasm from "../viewer/pkg/fsd_viewer_bg.wasm?url";
import car from "../assets/models/car.glb?url";
import pedestrian from "../assets/models/pedestrian.glb?url";
import hills from "../assets/landscape/hills.webp?url";
import sunset from "../assets/landscape/sunset.webp?url";
import Decoder from "./block.worker?worker";
import { fileLoader, startViewer } from "./viewer";

// The car's host reads these two from the car instead.
Object.assign(globalThis, { __FSDVIZ_MODEL__: fileLoader({ Generic: car, walking_ped: pedestrian }) });

const root = document.getElementById("root")!;
startViewer(wasm, Decoder, fileLoader({ hills, sunset }))
  // ?url=<recording> opens one from a server that allows it (CORS).
  .then((mount) => mount(root, { url: new URLSearchParams(location.search).get("url"), example: `${import.meta.env.BASE_URL}examples/zurich.fsdv2` }))
  .catch((e) => { root.textContent = `Could not start replay · ${e}`; });
