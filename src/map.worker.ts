// Unpacks the map's tiles and pictures away from the page. The module comes
// first. Tiles are answered in order, pictures too.
import { decodeMap, decodePicture, initSync } from "../viewer/pkg/fsd_viewer.js";

export const unpack = ({ data }: MessageEvent<WebAssembly.Module | Uint8Array | { name: string; picture: Uint8Array }>) => {
  if (data instanceof WebAssembly.Module) {
    initSync({ module: data });
    return;
  }
  // Empty: the runtime takes that for a broken tile.
  let out: Uint8Array<ArrayBufferLike> = new Uint8Array();
  try {
    out = data instanceof Uint8Array ? decodeMap(data) : decodePicture(data.name, data.picture);
    // The page's copy is gone already. Don't wait for the garbage collector.
    ((data instanceof Uint8Array ? data : data.picture).buffer as ArrayBuffer & { transfer?: (length: number) => void }).transfer?.(0);
  } catch (error) {
    console.warn("A part of the map could not be read", error);
  }
  self.postMessage(out, { transfer: [out.buffer] });
};
