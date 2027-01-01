// The website: serves its own car model and mounts the viewer. Recordings
// and a visitor's own car model never leave the browser.
import wasm from "../viewer/pkg/fsd_viewer_bg.wasm?url";
import car from "../assets/models/car.glb?url";
import pedestrian from "../assets/models/pedestrian.glb?url";
import asphalt from "../assets/landscape/asphalt.webp?url";
import bays from "../assets/landscape/bays.webp?url";
import crowns from "../assets/landscape/crowns.webp?url";
import facades from "../explorer/pictures/facades.webp?url";
import grass from "../assets/landscape/grass.webp?url";
import hills from "../explorer/pictures/hills.webp?url";
import palazzo from "../assets/landscape/palazzo.webp?url";
import sunset from "../assets/landscape/sunset.webp?url";
import turf from "../assets/landscape/turf.webp?url";
import Decoder from "./block.worker?worker";
import type { Photo } from "../viewer/pkg/fsd_viewer.js";
import { storeUrl } from "./explore/store";
import { map } from "./mapHost";
import { fileLoader, startViewer } from "./viewer";

// The car's host reads these two from the car instead.
const model = fileLoader({ Generic: car, walking_ped: pedestrian });
Object.assign(globalThis, { __FSDVIZ_MODEL__: model });

// The viewer itself comes first. Every replay needs these two right after it.
const photo = fileLoader<Photo>({ asphalt, bays, crowns, facades, grass, hills, palazzo, sunset, turf }, { priority: "low" });
const early = new Map((["asphalt", "turf"] as const).map((name) => [name as Photo, photo(name).catch(() => undefined)]));
const take = async (name: Photo) => {
  const bytes = await early.get(name);
  early.delete(name);
  return bytes ?? photo(name);
};

const params = new URLSearchParams(location.search);
// The map (docs/map.md). Without a store beside the page there is none.
Object.assign(globalThis, { __FSDVIZ_MAPS__: storeUrl(params.get("maps"), location.href) });

const root = document.getElementById("root")!;
const ready = startViewer(wasm, Decoder, take, map);
if (params.has("park")) {
  void import("./park").then(({ park }) => park(root, ready, model));
} else {
  // ?url=<recording> opens one from a server that allows it (CORS).
  ready.then((mount) => mount(root, { explorer: true, url: params.get("url"), example: `${import.meta.env.BASE_URL}examples/zurich.fsdv2` }))
    .catch((e) => { root.textContent = `Could not start replay · ${e}`; });
}
