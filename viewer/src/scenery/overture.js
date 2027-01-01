// Read single tiles from a pinned global release. A server ignoring
// Range would send the whole planet, so check status and size before reading.
import { Compression, PMTiles, SharedPromiseCache } from "pmtiles";

const release = "https://overturemaps-extras-us-west-2.s3.us-west-2.amazonaws.com/tiles/2026-12-16.0/";
const limit = 4 << 20; // MAX_TILE_BYTES, both on the wire and after decompression
// Central Paris: 3.9 MB on the wire, 17 MB unpacked, mostly provenance. `slim` drops it.
const bulk = { wire: 6 << 20, tile: 24 << 20 };

function source(archive, wire) {
  return {
    getKey: () => archive,
    async getBytes(offset, length, signal) {
      if (length > wire) throw new RangeError("Overture range too large");
      const timeout = AbortSignal.timeout(length > 1 << 20 ? 25000 : 12000);
      const response = await fetch(archive, {
        credentials: "omit",
        referrerPolicy: "no-referrer",
        headers: { Range: `bytes=${offset}-${offset + length - 1}` },
        signal: signal ? AbortSignal.any([timeout, signal]) : timeout,
      });
      if (response.status !== 206 || Number(response.headers.get("content-length")) !== length) {
        await response.body?.cancel();
        throw new Error("Overture range unavailable");
      }
      return { data: await response.arrayBuffer() };
    },
  };
}

export const unpack = (max) => async (data, compression) => {
  if (compression === Compression.None) {
    if (data.byteLength > max) throw new RangeError("Overture tile too large");
    return data;
  }
  if (compression !== Compression.Gzip) throw new Error("Unsupported Overture compression");
  // A range holds one gzip member. Its final four bytes give the decoded
  // length (mod 2^32, well past our cap). Check the stream too.
  const size = new DataView(data).getUint32(data.byteLength - 4, true);
  if (size > max) throw new RangeError("Overture tile too large");
  const bytes = new Uint8Array(size);
  // Stream the smaller compressed Blob so the inflater can work in chunks.
  // The Blob copied our range. Release each decoded chunk after copying too.
  const reader = new Blob([data]).stream().pipeThrough(new DecompressionStream("gzip")).getReader();
  data.transfer?.(0);
  let at = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    if (value.byteLength > size - at) {
      await reader.cancel();
      throw new RangeError("Overture tile too large");
    }
    bytes.set(value, at);
    at += value.byteLength;
    if (value.byteLength === value.buffer.byteLength) value.buffer.transfer?.(0);
  }
  if (at !== size) throw new Error("Truncated Overture tile");
  return bytes.buffer;
};

const archives = {};
/** The tile's bytes, undefined when it has none or is too large. */
export async function overtureTile(theme, z, x, y) {
  const heavy = theme !== "buildings";
  archives[theme] ??= new PMTiles(
    source(`${release}${theme}.pmtiles`, heavy ? bulk.wire : limit),
    new SharedPromiseCache(8, true, unpack(limit)),
    unpack(heavy ? bulk.tile : limit),
  );
  try {
    const tile = await archives[theme].getZxy(z, x, y);
    if (!tile) return undefined;
    const bytes = new Uint8Array(tile.data);
    if (!heavy) return bytes;
    // PMTiles caches directories only. The compact tile owns its bytes.
    try {
      return await slim(bytes);
    } finally {
      tile.data.transfer?.(0);
    }
  } catch (error) {
    if (error instanceof RangeError) return undefined;
    // A rejected directory lookup may be shared by several tiles.
    delete archives[theme];
    throw error;
  }
}

// What mvt/base.rs and mvt/segments.rs read.
const common = ["class", "subtype", "level"];
const wanted = {
  land: { keys: [...common, "source_tags", "height"] },
  land_use: { keys: common },
  water: { keys: [...common, "is_underground", "is_intermittent"] },
  infrastructure: {
    keys: [...common, "source_tags"],
    classes: new Set(["street_lamp", "crossing", "hedge", "fence", "wall", "retaining_wall", "city_wall", "guard_rail"]),
  },
  segment: {
    keys: [...common, "subclass", "road_flags", "road_surface", "width_rules", "level_rules", "access_restrictions"],
  },
};

class Reader {
  constructor(b, at = 0, end = b.length) {
    [this.b, this.at, this.end] = [b, at, end];
  }
  varint() {
    let v = 0;
    for (let scale = 1; this.at < this.end; scale *= 128) {
      const c = this.b[this.at++];
      v += (c & 127) * scale;
      if (c < 128) return v;
    }
    throw new RangeError("Truncated tile");
  }
  /** The next length-delimited field as its own reader. */
  sub() {
    const n = this.varint();
    if (n > this.end - this.at) throw new RangeError("Truncated tile");
    this.at += n;
    return new Reader(this.b, this.at - n, this.at);
  }
  skip(wire) {
    if (wire === 0) this.varint();
    else if (wire === 2) this.sub();
    else if (wire === 1 || wire === 5) this.at += wire === 1 ? 8 : 4;
    else throw new RangeError("Malformed tile");
  }
  text() {
    return new TextDecoder().decode(this.b.subarray(this.at, this.end));
  }
}

class Writer {
  b = new Uint8Array(256);
  n = 0;
  room(extra) {
    if (this.n + extra <= this.b.length) return;
    const b = new Uint8Array(Math.max(this.b.length * 2, this.n + extra));
    b.set(this.bytes());
    this.b = b;
  }
  varint(v) {
    this.room(10);
    for (; v > 127; v = Math.floor(v / 128)) this.b[this.n++] = (v % 128) | 128;
    this.b[this.n++] = v;
  }
  number(field, v) {
    this.varint(field << 3);
    this.varint(v);
  }
  field(field, bytes) {
    this.varint((field << 3) | 2);
    this.varint(bytes.length);
    this.room(bytes.length);
    this.b.set(bytes, this.n);
    this.n += bytes.length;
  }
  /** Copies what `r` reads in `step`. */
  copy(r, step) {
    const from = r.at;
    step();
    this.room(r.at - from);
    this.b.set(r.b.subarray(from, r.at), this.n);
    this.n += r.at - from;
  }
  bytes() {
    return this.b.subarray(0, this.n);
  }
}

/** Yields to the frame loop once a slice has run for a few milliseconds. */
function pacer() {
  let since = performance.now();
  return async () => {
    if (performance.now() - since < 4) return;
    await new Promise((resolve) => setTimeout(resolve));
    since = performance.now();
  };
}

/** The same vector tile with only the layers, features and values we read. */
export async function slim(bytes) {
  const [tile, out, pause] = [new Reader(bytes), new Writer(), pacer()];
  while (tile.at < tile.end) {
    const key = tile.varint();
    if (key !== 26) {
      tile.skip(key & 7);
      continue;
    }
    const layer = await slimLayer(tile.sub(), pause);
    if (layer) out.field(3, layer);
  }
  if (out.n > limit) throw new RangeError("Overture tile too large");
  return out.bytes().slice();
}

async function slimLayer(r, pause) {
  const [keys, values, features] = [[], [], []];
  let name, rule;
  let extent = 4096;
  for (let i = 0; r.at < r.end; i++) {
    const key = r.varint();
    if (key === 10) {
      name = r.sub().text();
      rule = Object.hasOwn(wanted, name) ? wanted[name] : undefined;
      if (!rule) return undefined;
    } else if (key === 18) features.push(r.sub());
    else if (key === 26) keys.push(r.sub().text());
    else if (key === 34) values.push(r.sub());
    else if (key === 40) extent = r.varint();
    else r.skip(key & 7);
    if (i % 512 === 0) await pause();
  }
  if (!rule) return undefined;

  const out = new Writer();
  out.number(15, 2);
  out.field(1, new TextEncoder().encode(name));
  const kept = keys.map((k) => rule.keys.indexOf(k));
  const [renamed, order, texts] = [new Map(), [], new Map()];
  const text = (i) => {
    if (!texts.has(i)) {
      const v = new Reader(values[i].b, values[i].at, values[i].end);
      texts.set(i, v.varint() === 10 ? v.sub().text() : "");
    }
    return texts.get(i);
  };
  // A single layer can have tens of thousands of features. Each field
  // copies its contents, so the next feature can reuse both buffers.
  const [feature, packed, pairs] = [new Writer(), new Writer(), []];
  for (let i = 0; i < features.length; i++) {
    if (i % 128 === 0) await pause();
    const f = features[i];
    feature.n = packed.n = pairs.length = 0;
    let [type, tags, geometry] = [0, undefined, undefined];
    while (f.at < f.end) {
      const key = f.varint();
      // Names the segment in every tile it crosses, in more bits than a number has.
      if (key === 8 && name === "segment") {
        feature.varint(key);
        feature.copy(f, () => f.varint());
      } else if (key === 18) tags = f.sub();
      else if (key === 24) type = f.varint();
      else if (key === 34) geometry = f.sub();
      else f.skip(key & 7);
    }
    if (!tags || !geometry) continue;
    let [cls, sub] = ["", ""];
    while (tags.at < tags.end) {
      const [k, v] = [tags.varint(), tags.varint()];
      if (!(kept[k] >= 0) || !values[v]) continue;
      if (keys[k] === "class") cls = text(v);
      if (keys[k] === "subtype") sub = text(v);
      pairs.push(kept[k], v);
    }
    if (rule.classes && !rule.classes.has(cls)) continue;
    if (name === "segment" && sub !== "road") continue;
    if (name === "water" && type !== 2 && type !== 3) continue;
    for (let p = 0; p < pairs.length; p += 2) {
      const v = pairs[p + 1];
      if (!renamed.has(v)) {
        renamed.set(v, order.length);
        order.push(v);
      }
      packed.varint(pairs[p]);
      packed.varint(renamed.get(v));
    }
    feature.field(2, packed.bytes());
    feature.number(3, type);
    feature.field(4, geometry.b.subarray(geometry.at, geometry.end));
    out.field(2, feature.bytes());
  }
  for (const k of rule.keys) out.field(3, new TextEncoder().encode(k));
  for (const v of order) out.field(4, values[v].b.subarray(values[v].at, values[v].end));
  out.number(5, extent);
  return out.bytes();
}
