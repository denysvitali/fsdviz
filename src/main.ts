// The website: serves the generic models and mounts the viewer. Recordings
// and a visitor's own car model never leave the browser.
import wasm from "../viewer/pkg/fsd_viewer_bg.wasm?url";
import car from "../assets/models/car.glb?url";
import pedestrian from "../assets/models/pedestrian.glb?url";
import pickup from "../assets/models/pickup.glb?url";
import sedan from "../assets/models/sedan.glb?url";
import suv from "../assets/models/suv.glb?url";
import truck from "../assets/models/truck.glb?url";
import van from "../assets/models/van.glb?url";
import Decoder from "./block.worker?worker";
import { startViewer } from "./viewer";

// Keyed by the viewer's asset names (viewer/src/render/assets.rs).
const models: Record<string, string> = {
  Generic: car, carmidsize: sedan, suv, pickuptruck: pickup, smalltruck: van, largetruck: truck, walking_ped: pedestrian,
};
Object.assign(globalThis, {
  __FSDVIZ_MODEL__: async (name: string) => {
    if (!models[name]) return undefined;
    const response = await fetch(models[name]);
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    return response.arrayBuffer();
  },
});

const root = document.getElementById("root")!;
startViewer(wasm, Decoder)
  // ?url=<recording> opens one from a server that allows it (CORS).
  .then((mount) => mount(root, { url: new URLSearchParams(location.search).get("url"), example: `${import.meta.env.BASE_URL}examples/zurich.fsdv2` }))
  .catch((e) => { root.textContent = `Could not start replay · ${e}`; });
