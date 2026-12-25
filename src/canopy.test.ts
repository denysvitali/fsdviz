import { afterEach, expect, it, vi } from "vitest";
// @ts-expect-error plain JavaScript, bundled into the viewer's wasm glue
import { canopyTile } from "../viewer/src/scenery/canopy.js";

const [OFFSETS, LENGTHS, DATA] = [1000, 18000, 40960];

/** A file whose block 65 (one east, one south of the corner) is all `metres`. */
async function file(metres: number, { predictor = 1 } = {}) {
  const pixels = new Blob([new Uint8Array(512 * 512).fill(metres)]).stream().pipeThrough(new CompressionStream("deflate"));
  const block = new Uint8Array(await new Response(pixels).arrayBuffer());
  const bytes = new Uint8Array(DATA + block.length);
  const v = new DataView(bytes.buffer);
  const tags = [[256, 3, 32768], [257, 3, 32768], [258, 3, 8], [259, 3, 8], [317, 3, predictor], [322, 3, 512], [323, 3, 512], [324, 4, OFFSETS], [325, 4, LENGTHS]];
  v.setUint32(0, 0x002a4949, true);
  v.setUint32(4, 8, true);
  v.setUint16(8, tags.length, true);
  tags.forEach(([tag, type, value], i) => {
    v.setUint16(10 + 12 * i, tag, true);
    v.setUint16(12 + 12 * i, type, true);
    v.setUint32(18 + 12 * i, value, true);
  });
  v.setUint32(OFFSETS + 4 * 65, DATA, true);
  v.setUint32(LENGTHS + 4 * 65, block.length, true);
  bytes.set(block, DATA);
  return bytes;
}

function serve(bytes: Uint8Array | undefined) {
  const asked: string[] = [];
  vi.stubGlobal("fetch", async (url: string, { headers }: { headers: { Range: string } }) => {
    asked.push(url.split("/").at(-1)!);
    if (!bytes) return new Response(null, { status: 404 });
    const [from, to] = headers.Range.slice(6).split("-").map(Number);
    const part = bytes.slice(from, to + 1);
    return new Response(part, { status: 206, headers: { "content-length": String(part.length) } });
  });
  return asked;
}

afterEach(() => vi.unstubAllGlobals());

it("reads one block of the file that covers the tile", async () => {
  const asked = serve(await file(17));
  const tile: Uint8Array = await canopyTile(536 * 64 + 1, 358 * 64 + 1);
  expect([tile.length, tile[0], tile.at(-1)]).toEqual([512 * 512, 17, 17]);
  // A block the file leaves out is bare ground, and the index is known.
  expect((await canopyTile(536 * 64, 358 * 64))[0]).toBe(0);
  expect(asked).toEqual(["1202211220.tif", "1202211220.tif"]);
});

it("has nothing where there is no file or another layout", async () => {
  serve(undefined);
  expect(await canopyTile(10 * 64, 10 * 64)).toBeUndefined();
  serve(await file(17, { predictor: 2 }));
  expect(await canopyTile(20 * 64 + 1, 20 * 64 + 1)).toBeUndefined();
});
