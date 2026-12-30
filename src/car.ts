// What the car's dashboard embeds (scripts/car.mjs, docs/car.md): the same
// viewer as the website. The dashboard supplies the models and the feed.
import wasm from "../viewer/pkg/fsd_viewer_bg.wasm?url";
import asphalt from "../assets/landscape/asphalt.webp?inline";
import bays from "../assets/landscape/bays.webp?inline";
import crowns from "../assets/landscape/crowns.webp?inline";
import facades from "../explorer/pictures/facades.webp?inline";
import grass from "../assets/landscape/grass.webp?inline";
import hills from "../explorer/pictures/hills.webp?inline";
import palazzo from "../assets/landscape/palazzo.webp?inline";
import sunset from "../assets/landscape/sunset.webp?inline";
import turf from "../assets/landscape/turf.webp?inline";
import worker from "./block.worker?worker&url";
import type { Photo } from "../viewer/pkg/fsd_viewer.js";
import { startViewer } from "./viewer";

export { LiveScene } from "../viewer/pkg/fsd_viewer.js";
// `new Worker(new URL(…))` would make the dashboard's bundler process the
// worker, which is already built.
class Decoder extends Worker {
  constructor() {
    super(worker, { type: "module" });
  }
}
// The contract (docs/car.md) doesn't oblige a dashboard to serve new files,
// and its CSP may not let `fetch` read a data URL.
const photos: Record<Photo, string> = { asphalt, bays, crowns, facades, grass, hills, palazzo, sunset, turf };
const photo = async (name: Photo) =>
  Uint8Array.from(atob(photos[name].split(",")[1]), (c) => c.charCodeAt(0)).buffer;
export const start = () => startViewer(wasm, Decoder, photo);
