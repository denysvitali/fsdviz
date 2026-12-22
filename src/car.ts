// What the car's dashboard embeds (scripts/car.mjs, docs/car.md): the same
// viewer as the website. The dashboard supplies the models and the feed.
import wasm from "../viewer/pkg/fsd_viewer_bg.wasm?url";
import worker from "./block.worker?worker&url";
import { startViewer } from "./viewer";

export { LiveScene } from "../viewer/pkg/fsd_viewer.js";
// `new Worker(new URL(…))` would make the dashboard's bundler process the
// worker, which is already built.
class Decoder extends Worker {
  constructor() {
    super(worker, { type: "module" });
  }
}
export const start = () => startViewer(wasm, Decoder);
