import type { City } from "./catalog";
import type { Graph } from "./network";
import type { Prop } from "./furniture";
import { groundPlants } from "./roots";

export const asset = (city: City, key: string, ext = "bin") => `./streets/${city.id}/${key}.${ext}`;

function inflate(bytes: ArrayBuffer) {
  return new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
}

export async function read(city: City, key: string, signal?: AbortSignal) {
  const response = await fetch(asset(city, key), {
    cache: "force-cache",
    referrerPolicy: "no-referrer",
    signal,
  });
  if (!response.ok) throw Error("Could not load street data");
  return await inflate(await response.arrayBuffer());
}

export async function loadGraph(city: City, signal?: AbortSignal): Promise<Graph> {
  const data = await read(city, city.graph, signal);
  return JSON.parse(new TextDecoder().decode(data));
}

type Header = {
  y: number;
  meshes: [string, number, number, number][];
  props: [string, number, number, number, number, number][];
};

export function decode(data: ArrayBuffer, x: number, z: number, width = 256) {
  const size = new DataView(data).getUint32(0, true);
  const meta: Header = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, size)));
  if (!Number.isFinite(meta.y) || !Array.isArray(meta.meshes) || !Array.isArray(meta.props)) {
    throw Error("Invalid street tile header");
  }
  let offset = 4 + size;
  const heights = new Int16Array(data, offset, 33 * 33);
  offset += heights.byteLength;
  function unpack(width: number, columns: number) {
    const n = width * columns;
    const bytes = new Uint8Array(data, offset, 2 * n);
    offset += bytes.byteLength;
    const words = new Int16Array(n);
    for (let j = 0; j < n; j += width) {
      let value = 0;
      for (let i = j; i < j + width; i++) {
        const delta = bytes[i] | (bytes[n + i] << 8);
        value += (delta >>> 1) ^ -(delta & 1);
        words[i] = value;
      }
    }
    return words;
  }
  const meshes = meta.meshes.map(([name, count, unique, stride]) => {
    if (
      !Number.isInteger(count) ||
      count <= 0 ||
      count % 3 ||
      count > 1e6 ||
      !Number.isInteger(unique) ||
      unique < 1 ||
      unique > 65535 ||
      (stride !== 3 && stride !== 5)
    ) {
      throw Error("Invalid street mesh");
    }
    const vertex = unpack(unique, stride);
    const index = unpack(count, 1);
    // Expand shared vertices here. Facades, kerbs and adjoining roof slopes
    // need separate face normals at the same position.
    const values = new Float32Array(count * 5);
    for (let j = 0; j < count; j++) {
      const k = index[j] & 0xffff;
      if (k >= unique) throw Error("Invalid vertex index");
      values[j * 5] = x + vertex[k] / 50;
      values[j * 5 + 1] = meta.y + vertex[unique + k] / 100;
      values[j * 5 + 2] = z + vertex[unique * 2 + k] / 50;
      values[j * 5 + 3] = stride === 5 ? vertex[unique * 3 + k] / 64 : values[j * 5] / 7;
      values[j * 5 + 4] = stride === 5 ? vertex[unique * 4 + k] / 64 : values[j * 5 + 2] / 7;
    }
    return { name, values };
  });
  if (offset !== data.byteLength) throw Error("Unexpected street tile length");
  const props: Prop[] = meta.props.map(([key, px, py, pz, angle, size]) => [
    key,
    px / 100,
    py / 100,
    pz / 100,
    angle / 1000,
    size / 100,
  ]);
  const grounded = groundPlants(props, meshes, heights, meta.y, x - width / 2, z - width / 2, width);
  return { base: meta.y, meshes, heights, props: grounded };
}

export type Tile = ReturnType<typeof decode>;

async function persistent() {
  try {
    return await window.caches?.open("fsdviz-streets-v1");
  } catch {
    return undefined;
  }
}

// Cache Storage rejects 206 responses. Store a complete compressed member
// under its immutable pack + range key. Allow eviction or denied storage.
async function save(cache: Cache, key: URL, bytes: ArrayBuffer) {
  await cache.put(key, new Response(bytes));
  const keys = await cache.keys();
  if (keys.length > 256) await Promise.all(keys.slice(0, keys.length - 224).map((key) => cache.delete(key)));
}

export class Stream {
  private readonly packs = new Map<string, ArrayBuffer>();
  private readonly probes = new Map<string, Promise<ArrayBuffer>>();
  private readonly ranged = new Set<string>();
  private readonly cache = persistent();
  constructor(
    readonly city: City,
    readonly graph: Graph,
  ) {}

  private async member(url: URL, hash: string, offset: number, size: number, signal: AbortSignal) {
    // The first request for each pack establishes range support. A static
    // host may send a full pack. Share that response across adjacent cells.
    const pending = this.probes.get(hash);
    if (pending) await pending.catch(() => {});
    signal.throwIfAborted();
    const full = this.packs.get(hash);
    if (full) return full.slice(offset, offset + size);

    const request = async () => {
      const range = offset + "-" + (offset + size - 1);
      const response = await fetch(url, {
        headers: { Range: "bytes=" + range },
        signal,
        referrerPolicy: "no-referrer",
        // Decoded members enter Cache Storage only after validation.
        cache: "no-store",
      });
      if (response.status === 206) {
        const contentRange = response.headers.get("Content-Range");
        if (contentRange && !contentRange.startsWith("bytes " + range + "/")) {
          throw Error("Mismatched street byte range");
        }
        this.ranged.add(hash);
        return response.arrayBuffer();
      }
      if (response.status !== 200) throw Error("Street tile unavailable");
      const bytes = await response.arrayBuffer();
      if (bytes.byteLength < offset + size) throw Error("Incomplete street pack");
      this.packs.set(hash, bytes);
      if (this.packs.size > 5) this.packs.delete(this.packs.keys().next().value!);
      return bytes.slice(offset, offset + size);
    };
    const result = request();
    if (!this.ranged.has(hash)) this.probes.set(hash, result);
    try {
      return await result;
    } finally {
      if (this.probes.get(hash) === result) this.probes.delete(hash);
    }
  }

  async tile(i: number, j: number, signal: AbortSignal) {
    signal.throwIfAborted();
    const [hash, offset, size] = this.graph.tiles[i + "," + j];
    const url = new URL(asset(this.city, hash), document.baseURI);
    const key = new URL(url);
    key.search = `?bytes=${offset}-${offset + size - 1}`;
    const cache = await this.cache;
    const cached = await cache
      ?.match(key)
      .then((hit) => hit?.arrayBuffer())
      .catch(() => undefined);
    const unpack = async (bytes: ArrayBuffer) => {
      if (bytes.byteLength !== size) throw Error("Incomplete street tile");
      const data = await inflate(bytes);
      signal.throwIfAborted();
      return decode(data, (i + 0.5) * this.city.tile, (j + 0.5) * this.city.tile, this.city.tile);
    };
    if (cached) {
      try {
        return await unpack(cached);
      } catch {
        signal.throwIfAborted();
        await cache?.delete(key).catch(() => {});
      }
    }
    const bytes = await this.member(url, hash, offset, size, signal);
    try {
      const result = await unpack(bytes);
      if (cache) void save(cache, key, bytes).catch(() => {});
      return result;
    } catch (error) {
      if (!signal.aborted) this.packs.delete(hash);
      throw error;
    }
  }
}
