import { afterEach, expect, it, vi } from "vitest";
import type { City } from "./catalog";
import { decode, Stream } from "./stream";

afterEach(() => vi.unstubAllGlobals());

function tile(base = 19, lastIndex = 2) {
  const json = JSON.stringify({
    y: base,
    meshes: [["asphalt", 3, 3, 3]],
    props: [["tree", 500, 260, 400, 0, 700]],
  });
  const header = new TextEncoder().encode(json.padEnd((json.length + 3) & ~3));
  const data = new ArrayBuffer(4 + header.length + 33 * 33 * 2 + 24);
  new DataView(data).setUint32(0, header.length, true);
  new Uint8Array(data, 4).set(header);
  // X 0,1,0. Height 0,0,0. Z 0,0,1. Low bytes before high bytes.
  const bytes = new Uint8Array(data, data.byteLength - 24);
  bytes.set([0, 100, 99, 0, 0, 0, 0, 0, 100]);
  bytes.set([0, 2, 2 * (lastIndex - 1)], 18);
  return data;
}

it("expands a quantized triangle about its cell centre and preserves global props", () => {
  const { base, meshes, props } = decode(tile(), -128, 384);
  expect(base).toEqual(19);
  expect(Array.from(meshes[0].values.filter((_, i) => i % 5 < 3))).toEqual([
    -128, 19, 384, -127, 19, 384, -128, 19, 385,
  ]);
  expect(props[0]).toEqual(["tree", 5, 2.6, 4, 0, 7]);
  expect(decode(tile(), 128, 128).props[0]).toEqual(["tree", 5, 18.95, 4, 0, 7]);
  expect(() => decode(tile(0, 3), 0, 0)).toThrow("Invalid vertex index");
  expect(() => decode(tile().slice(0, -1), 0, 0)).toThrow();
});

async function fixtures(cache?: unknown) {
  vi.stubGlobal("document", { baseURI: "https://example.org/maps/" });
  vi.stubGlobal("window", { caches: cache ? { open: async () => cache } : undefined });
  const pack = async (y: number) =>
    new Uint8Array(
      await new Response(
        new Blob([tile(y)]).stream().pipeThrough(new CompressionStream("gzip")),
      ).arrayBuffer(),
    );
  const [a, b] = await Promise.all([pack(5), pack(7)]);
  const stream = new Stream({ id: "zurich", tile: 256 } as City, {
    names: [],
    edges: [],
    tiles: {
      "0,0": ["abc", 0, a.length],
      "1,0": ["abc", a.length, b.length],
    },
  });
  const get = (i: number, signal = new AbortController().signal) => stream.tile(i, 0, signal);
  return { a, b, get };
}

it("requests the exact compressed member and rejects shifted or truncated responses", async () => {
  const { a, b, get } = await fixtures();
  const fetcher = vi
    .fn()
    .mockResolvedValueOnce(new Response(b, { status: 206, headers: { "Content-Range": "bytes 1-2/10" } }))
    .mockResolvedValueOnce(new Response(b.slice(1), { status: 206 }))
    .mockResolvedValueOnce(new Response(b, { status: 206 }));
  vi.stubGlobal("fetch", fetcher);
  await expect(get(1)).rejects.toThrow("Mismatched");
  await expect(get(1)).rejects.toThrow("Incomplete");
  expect((await get(1)).base).toBe(7);
  expect(fetcher.mock.calls[0][1].headers.Range).toBe(`bytes=${a.length}-${a.length + b.length - 1}`);
});

it("shares a whole-pack response between concurrent requests on hosts without range support", async () => {
  const { a, b, get } = await fixtures();
  const fetcher = vi.fn(async () => new Response(new Blob([a, b])));
  vi.stubGlobal("fetch", fetcher);
  expect((await Promise.all([get(0), get(1), get(0)])).map((t) => t.base)).toEqual([5, 7, 5]);
  expect(fetcher).toHaveBeenCalledOnce();
});

it("replaces corrupted cache bytes only after a successful decode and honours cancellation", async () => {
  const cache = {
    match: vi.fn().mockResolvedValue(undefined),
    delete: vi.fn(async () => true),
    put: vi.fn(async () => {}),
    keys: async () => [],
  };
  const { a, get } = await fixtures(cache);
  cache.match.mockResolvedValueOnce(new Response(new Uint8Array(a.length)));
  const fetcher = vi.fn(async () => new Response(a, { status: 206 }));
  vi.stubGlobal("fetch", fetcher);
  expect((await get(0)).base).toBe(5);
  expect(cache.delete).toHaveBeenCalledOnce();
  expect(cache.put).toHaveBeenCalledOnce();
  await expect(get(0, AbortSignal.abort())).rejects.toMatchObject({ name: "AbortError" });
  expect(fetcher).toHaveBeenCalledOnce();
});
