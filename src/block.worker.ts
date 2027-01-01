import { unpack } from "./map.worker";
import { inflatePage, type CompressedPage } from "./inflate";
import type { ParkingScan, Roadside, Terrain } from "./pool";
// The page transfers one job at a time per worker. No recording-sized
// buffers, and no second compilation of the WebAssembly decoder.
import { initSync, expandBlock, foldParking, paintVerge, decodeTerrain } from "../viewer/pkg/fsd_viewer.js";

interface Tile {
  bytes: Uint8Array<ArrayBuffer>;
  width: number;
  height: number;
}

let context: OffscreenCanvasRenderingContext2D | null = null;
async function pixels({ bytes, width, height }: Tile) {
  const bitmap = await createImageBitmap(new Blob([bytes], { type: "image/jpeg" }));
  try {
    if (bitmap.width !== width || bitmap.height !== height) throw Error("Unexpected tile size");
    context ??= new OffscreenCanvas(width, height).getContext("2d", { willReadFrequently: true });
    if (!context) throw Error("Missing offscreen context");
    if (context.canvas.width !== width) context.canvas.width = width;
    if (context.canvas.height !== height) context.canvas.height = height;
    context.drawImage(bitmap, 0, 0);
    return new Uint8Array(context.getImageData(0, 0, width, height).data.buffer);
  } finally {
    bitmap.close();
  }
}

let wasmReady = false;

self.onmessage = async ({ data }: MessageEvent<"map" | WebAssembly.Module | Uint8Array | Tile | CompressedPage | ParkingScan | Roadside | Terrain>) => {
  try {
    // The dashboard serves a single worker file. A map worker
    // receives this once, before its module and first tile.
    if (data === "map") {
      self.onmessage = unpack;
      return;
    }
    if (data instanceof WebAssembly.Module) {
      initSync({ module: data });
      wasmReady = true;
      return;
    }
    if ((data instanceof Uint8Array || "parking" in data || "verge" in data || "terrain" in data) && !wasmReady) {
      self.postMessage(null);
      return;
    }
    const bytes = data instanceof Uint8Array ? expandBlock(data) :
      "verge" in data ? paintVerge(data.verge) :
      "terrain" in data ? decodeTerrain(data.terrain) :
      "deflate" in data ? await inflatePage(data) :
      "parking" in data ? foldParking(data.parking, await pixels(data)) : await pixels(data);
    self.postMessage(bytes, { transfer: [bytes.buffer] });
  } catch {
    self.postMessage(null);
  }
};
