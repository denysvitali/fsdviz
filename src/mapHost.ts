// What the new map needs of a page (viewer/src/render/world/page.rs): its
// pictures, and a worker that unpacks them and the tiles.
import asphalt from "../public/riva/asphalt.webp?url";
import bark from "../assets/landscape/bark.webp?url";
import facades from "../assets/landscape/facades.webp?url";
import hills from "../assets/landscape/hills.webp?url";
import leaves from "../assets/landscape/leaves.webp?url";
import turf from "../assets/landscape/turf.webp?url";
import Unpacker from "./map.worker?worker";
import { fileLoader, type MapHost } from "./viewer";

/** PICTURES in crates/map-render. */
const files = fileLoader<string>({
  "assets/landscape/leaves.webp": leaves, "assets/landscape/bark.webp": bark, "public/riva/asphalt.webp": asphalt,
  "assets/landscape/facades.webp": facades, "assets/landscape/turf.webp": turf, "assets/landscape/hills.webp": hills,
}, { priority: "low" });

const worker = (module: WebAssembly.Module) => {
  const made = new Unpacker();
  made.postMessage(module);
  return made;
};

let queue: Promise<unknown> = Promise.resolve();
let unpacking: Worker | undefined;
/** One after the other, all in one worker that goes once it is idle. */
const picture: MapHost["picture"] = async (module, name) => {
  const file = await files(name);
  if (!file) return;
  const reply = queue.then(() => new Promise<Uint8Array>((resolve, reject) => {
    const to = (unpacking ??= worker(module));
    to.onmessage = ({ data }) => resolve(data);
    to.onerror = reject;
    to.postMessage({ picture: new Uint8Array(file) }, [file]);
  }));
  const last = (queue = reply.catch(() => {}).then(() => {
    if (queue !== last) return;
    unpacking?.terminate();
    unpacking = undefined;
  }));
  return reply;
};

export const map: MapHost = { worker, picture };
