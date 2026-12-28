// Unpacks the map's tiles and pictures away from the page. The module comes
// first. Tiles are answered in order, pictures too.
import { decodeMap, decodePicture, initSync } from "../viewer/pkg/fsd_viewer.js";

self.onmessage = ({ data }: MessageEvent<WebAssembly.Module | Uint8Array | { picture: Uint8Array }>) => {
  if (data instanceof WebAssembly.Module) {
    initSync({ module: data });
    return;
  }
  // Empty: the runtime takes that for a broken tile.
  let out: Uint8Array<ArrayBufferLike> = new Uint8Array();
  try {
    out = data instanceof Uint8Array ? decodeMap(data) : decodePicture(data.picture);
  } catch (error) {
    console.warn("A part of the map could not be read", error);
  }
  self.postMessage(out, { transfer: [out.buffer] });
};
