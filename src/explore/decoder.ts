// Unpacks map tiles away from the thread that draws. Always the plain build:
// the inspector's tiles are the same.
import start, { decode } from "../../crates/map-explorer/pkg/map_explorer";
import module_or_path from "../../crates/map-explorer/pkg/map_explorer_bg.wasm?url";

const ready = start({ module_or_path });
// An error event tells the page to do without. A rejection would not reach it.
ready.catch(reportError);
onmessage = async ({ data }: MessageEvent<Uint8Array>) => {
  await ready;
  let tile: Uint8Array<ArrayBufferLike> = new Uint8Array();
  try {
    tile = decode(data);
  } catch (error) {
    console.warn("A map tile could not be read", error);
  }
  postMessage(tile, { transfer: [tile.buffer] });
};
