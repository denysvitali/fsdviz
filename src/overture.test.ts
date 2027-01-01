import { Compression, PMTiles } from "pmtiles";
import { expect, it, vi } from "vitest";
// @ts-expect-error plain JavaScript, bundled into the viewer's wasm glue
import { overtureTile, slim, unpack } from "../viewer/src/scenery/overture.js";

const text = (s: string) => [...new TextEncoder().encode(s)];
const varint = (n: number): number[] => n < 128 ? [n] : [128 | (n & 127), ...varint(n >>> 7)];
const field = (n: number, bytes: number[]) => [(n << 3) | 2, ...varint(bytes.length), ...bytes];
const value = (s: string) => field(4, field(1, text(s)));

it("unpacks a gzip range at the limit and releases the compressed buffer", async () => {
  const bytes = Uint8Array.from({ length: (128 << 10) + 7 }, (_, i) => i * 31);
  const stream = new Blob([bytes]).stream().pipeThrough(new CompressionStream("gzip"));
  const gzip = await new Response(stream).arrayBuffer();
  const tooLarge = gzip.slice(0);
  const forged = gzip.slice(0);
  const decode = unpack(bytes.length);
  const out = new Uint8Array(await decode(gzip, Compression.Gzip));
  expect(gzip.byteLength).toBe(0);
  expect(out.length).toBe(bytes.length);
  expect(out.every((b, i) => b === bytes[i])).toBe(true);
  await expect(unpack(bytes.length - 1)(tooLarge, Compression.Gzip)).rejects.toThrow(RangeError);
  // A smaller size in the footer must not let extra decoded bytes through.
  new DataView(forged).setUint32(forged.byteLength - 4, bytes.length - 1, true);
  await expect(unpack(bytes.length - 1)(forged, Compression.Gzip)).rejects.toThrow();
});

it("releases the source tile and keeps exact road bytes across reused feature buffers", async () => {
  const road = (id: number[], tags: number[], geometry: number[]) =>
    field(2, [...id, ...field(2, tags), 24, 2, ...field(4, geometry)]);
  const line = [9, 0, 0, 10, 2, 2];
  const long = road([8, 7], [0, 0, 1, 1], Array(64).fill(line).flat());
  const skipped = road([8, 8], [1, 2], line);
  const short = road([], [1, 1], line);
  const name = field(1, text("segment"));
  const keys = ["class", "subtype", "level", "subclass", "road_flags", "road_surface", "width_rules", "level_rules", "access_restrictions"]
    .flatMap((k) => field(3, text(k)));
  const values = ["primary", "road"].flatMap(value);
  const tile = field(3, [...name, ...long, ...skipped, ...short, ...keys, ...values, ...value("rail")]);
  const expected = field(3, [120, 2, ...name, ...long, ...short, ...keys, ...values, 40, 128, 32]);
  const data = new Uint8Array(tile).buffer;
  const get = vi.spyOn(PMTiles.prototype, "getZxy").mockResolvedValue({ data });
  try {
    const out = await overtureTile("transportation", 14, 8580, 5738);
    expect(data.byteLength).toBe(0);
    expect(out).toEqual(new Uint8Array(expected));
  } finally {
    get.mockRestore();
  }
});

it("keeps a road's id to the last bit, and drops provenance", async () => {
  // Nine bytes: more than a JavaScript number holds.
  const id = [0xb9, 0x94, 0xa3, 0xf1, 0xd2, 0x84, 0x9c, 0x81, 0x42];
  const feature = [8, ...id, ...field(2, [0, 0, 1, 1, 2, 2]), 24, 2, ...field(4, [9, 0, 0, 10, 2, 2])];
  const keys = ["class", "subtype", "sources"].flatMap((k) => field(3, text(k)));
  const values = ["primary", "road", "someone"].flatMap(value);
  const tile = field(3, [...field(1, text("segment")), ...field(2, feature), ...keys, ...values]);
  const out: Uint8Array = await slim(new Uint8Array(tile));
  const has = (part: number[]) => out.some((_, i) => part.every((b, k) => out[i + k] === b));
  expect(has([8, ...id])).toBe(true);
  expect(has(text("primary"))).toBe(true);
  expect(has(text("someone"))).toBe(false);
});

it("keeps linear and polygon water features while dropping point water", async () => {
  const mk = (type: number) => [
    ...field(2, [0, 0, 1, 1]),
    24,
    type,
    ...field(4, [9, 0, 0, 10, 2, 2]),
  ];
  const keys = ["class", "subtype", "sources"].flatMap((k) => field(3, text(k)));
  const values = ["river", "river", "prov"].flatMap(value);
  const tile = field(3, [
    ...field(1, text("water")),
    ...field(2, mk(1)),
    ...field(2, mk(2)),
    ...field(2, mk(3)),
    ...keys,
    ...values,
  ]);
  const out: Uint8Array = await slim(new Uint8Array(tile));
  const has = (part: number[]) => out.some((_, i) => part.every((b, k) => out[i + k] === b));
  expect(has([24, 1])).toBe(false);
  expect(has([24, 2])).toBe(true);
  expect(has([24, 3])).toBe(true);
  expect(has(text("prov"))).toBe(false);
});
