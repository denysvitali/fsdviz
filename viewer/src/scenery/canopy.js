// Canopy heights at about a metre, from cloud-optimised GeoTIFFs: one per z10
// tile, cut into 64 × 64 blocks of 512² pixels, so each block is a z16 tile.
// Read a file's index once and then only the blocks around the car.
const files = "https://data.source.coop/tge-labs/meta-chm-v2/chm/";
/** The index of every file in this layout, with room to spare. */
const HEAD = 40 << 10;
const SIDE = 512;
const ACROSS = 64;
/** Of one packed block. Dense forest takes some 60 KB. */
const LARGEST = 160 << 10;
/** What one visit may load: a few hundred kilometres. After that the map's own woods do. */
const BUDGET = 48 << 20;
let loaded = 0;

async function range(url, offset, length) {
  const response = await fetch(url, {
    credentials: "omit",
    referrerPolicy: "no-referrer",
    headers: { Range: `bytes=${offset}-${offset + length - 1}` },
    signal: AbortSignal.timeout(20000),
  });
  if (response.status === 404) return undefined;
  if (response.status !== 206 || Number(response.headers.get("content-length")) > length) {
    await response.body?.cancel();
    throw new Error("Canopy range unavailable");
  }
  const bytes = await response.arrayBuffer();
  loaded += bytes.byteLength;
  return bytes;
}

/** Where each block lies in the file: `at(i)` gives its offset and length. */
export function blocks(head) {
  const v = new DataView(head);
  if (v.getUint16(0, true) !== 0x4949 || v.getUint16(2, true) !== 42) throw new RangeError("Not the canopy's TIFF");
  const tags = new Map();
  const start = v.getUint32(4, true);
  for (let i = 0, n = v.getUint16(start, true); i < n; i++) {
    const at = start + 2 + 12 * i;
    const short = v.getUint16(at + 2, true) === 3;
    tags.set(v.getUint16(at, true), short ? v.getUint16(at + 8, true) : v.getUint32(at + 8, true));
  }
  // Size, bits, deflate, no predictor, block size.
  const expected = [[256, SIDE * ACROSS], [257, SIDE * ACROSS], [258, 8], [259, 8], [317, 1], [322, SIDE], [323, SIDE]];
  if (expected.some(([tag, value]) => (tags.get(tag) ?? 1) !== value)) throw new RangeError("Unexpected canopy layout");
  const [offsets, lengths] = [tags.get(324), tags.get(325)];
  return (i) => [v.getUint32(offsets + 4 * i, true), v.getUint32(lengths + 4 * i, true)];
}

const quadkey = (x, y, z) => Array.from({ length: z }, (_, i) => ((x >> (z - 1 - i)) & 1) | (((y >> (z - 1 - i)) & 1) << 1)).join("");

const indexes = new Map();
function index(url) {
  let found = indexes.get(url);
  if (!found) {
    found = range(url, 0, HEAD).then((head) => head && blocks(head));
    found.catch(() => indexes.delete(url));
    indexes.set(url, found);
    if (indexes.size > 8) indexes.delete(indexes.keys().next().value);
  }
  return found;
}

/** Metres above the ground, 512 × 512 bytes. Undefined where there are none. */
export async function canopyTile(x, y) {
  if (loaded > BUDGET) return undefined;
  const url = `${files}${quadkey(x >> 6, y >> 6, 10)}.tif`;
  try {
    const at = await index(url);
    if (!at) return undefined;
    const [offset, length] = at((y % ACROSS) * ACROSS + (x % ACROSS));
    if (length === 0) return new Uint8Array(SIDE * SIDE);
    if (length > LARGEST) return undefined;
    const packed = await range(url, offset, length);
    if (!packed) return undefined;
    const metres = await new Response(new Blob([packed]).stream().pipeThrough(new DecompressionStream("deflate"))).arrayBuffer();
    return metres.byteLength === SIDE * SIDE ? new Uint8Array(metres) : undefined;
  } catch (error) {
    if (error instanceof RangeError) return undefined;
    throw error;
  }
}
