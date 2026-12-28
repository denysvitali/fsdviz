// Where the published map can take over from the older pages, and the way
// there and back with the same view.
import { storeUrl } from "./store";

const radians = Math.PI / 180;
const METRES = 111_320;
/** Degrees north and east for metres along a heading. */
const ahead = (lat: number, heading: number, metres: number) => [
  (Math.cos(heading * radians) * metres) / METRES,
  (Math.sin(heading * radians) * metres) / METRES / Math.cos(lat * radians),
];
/** MapLibre's camera is 1.5 heights of the picture from its middle, and its
 * world 512 px wide at zoom 0. */
const metresPerPixel = (lat: number, zoom: number) => (40_075_017 * Math.cos(lat * radians)) / 512 / 2 ** zoom;

export type Eye = { lat: number; lon: number; above: number; heading: number; pitch: number };
export type Flat = { lat: number; lon: number; zoom: number; bearing: number; pitch: number };

/** The explorer's eye as a view of the flat map (`?map`). */
export function toFlat({ lat, lon, above, heading, pitch }: Eye, tall: number): Flat {
  const down = Math.max(15, Math.min(90, -pitch));
  const distance = Math.max(above, 60) / Math.sin(down * radians);
  const [north, east] = ahead(lat, heading, above < 60 ? 0 : distance * Math.cos(down * radians));
  const zoom = Math.log2(metresPerPixel(lat, 0) / (distance / (1.5 * tall)));
  return { lat: lat + north, lon: lon + east, zoom: Math.min(20, Math.max(3, zoom)), bearing: heading, pitch: 90 - down };
}

export function toEye({ lat, lon, zoom, bearing, pitch }: Flat, tall: number): Eye {
  const distance = 1.5 * tall * metresPerPixel(lat, zoom);
  const [north, east] = ahead(lat, bearing, -distance * Math.sin(pitch * radians));
  return { lat: lat + north, lon: lon + east, above: distance * Math.cos(pitch * radians), heading: bearing, pitch: pitch - 90 };
}

function mapStoreQuery() {
  const maps = new URLSearchParams(location.search).get("maps");
  return maps ? `&maps=${encodeURIComponent(maps)}` : "";
}

export function flatLink(f: Flat) {
  return `./?map${mapStoreQuery()}#${f.zoom.toFixed(2)}/${f.lat.toFixed(6)}/${f.lon.toFixed(6)}/${f.bearing.toFixed(1)}/${f.pitch.toFixed(0)}`;
}

/** `ground` is the height above sea level there. Without one it opens on the
 * street, and with `street` it comes down to it. */
export function explorerLink(eye: { lat: number; lon: number; heading: number } & Partial<Eye>, ground?: number, street = false) {
  const query = `./?explore${street ? "&street" : ""}${mapStoreQuery()}`;
  const heading = (((eye.heading % 360) + 360) % 360).toFixed(1);
  const [height, pitch] = ground === undefined ? ["-", "-2"] : [(ground + (eye.above ?? 0)).toFixed(1), (eye.pitch ?? -2).toFixed(1)];
  return `${query}#${eye.lat.toFixed(7)},${eye.lon.toFixed(7)},${height},${heading},${pitch}`;
}

/** The z14 tiles where the published map has streets, as "x/y". Empty while
 * there is no map, or one this page can't read. */
export async function coverage(): Promise<Set<string>> {
  try {
    const store = storeUrl(new URLSearchParams(location.search).get("maps"), location.href);
    const read = async (path: string, cache: RequestCache) => {
      const r = await fetch(new URL(path, store), { cache });
      if (!r.ok) throw Error(`${path}: ${r.status}`);
      return new Uint8Array(await r.arrayBuffer());
    };
    const id = new TextDecoder().decode(fields(await read("channels/rolling.pb", "no-cache")).find(([n]) => n === 1)?.[1] as Uint8Array);
    if (!/^[0-9a-f]{20}$/.test(id)) return new Set();
    return units(await read(`snapshots/${id}.pb`, "default"));
  } catch {
    return new Set();
  }
}

/** `Snapshot.regions[].units` of proto/fsdviz/map/v1/map.proto. */
export function units(snapshot: Uint8Array) {
  const out = new Set<string>();
  for (const [n, region] of fields(snapshot)) {
    if (n !== 2 || !(region instanceof Uint8Array)) continue;
    for (const [k, packed] of fields(region)) {
      if (k !== 6 || !(packed instanceof Uint8Array)) continue;
      const numbers: number[] = [];
      for (let at = 0; at < packed.length; ) {
        const [v, next] = varint(packed, at);
        numbers.push(v);
        at = next;
      }
      for (let i = 0; i + 1 < numbers.length; i += 2) out.add(`${numbers[i]}/${numbers[i + 1]}`);
    }
  }
  return out;
}

export function covers(units: Set<string>, lat: number, lon: number) {
  const x = Math.floor(((lon + 180) / 360) * 16384);
  const y = Math.floor((1 - Math.asinh(Math.tan(lat * radians)) / Math.PI) * 8192);
  return units.has(`${x}/${y}`);
}

function varint(bytes: Uint8Array, at: number): [number, number] {
  let value = 0;
  for (let scale = 1; at < bytes.length; scale *= 128) {
    const byte = bytes[at++];
    value += (byte & 127) * scale;
    if (byte < 128) return [value, at];
  }
  throw Error("cut off");
}

/** The fields of a Protocol Buffers message: numbers and bytes. */
function fields(bytes: Uint8Array) {
  const out: [number, number | Uint8Array][] = [];
  for (let at = 0; at < bytes.length; ) {
    const [key, start] = varint(bytes, at);
    const kind = key & 7;
    if (kind === 0) {
      const [value, next] = varint(bytes, start);
      out.push([key >>> 3, value]);
      at = next;
    } else if (kind === 2) {
      const [long, from] = varint(bytes, start);
      if (from + long > bytes.length) throw Error("cut off");
      out.push([key >>> 3, bytes.subarray(from, from + long)]);
      at = from + long;
    } else if (kind === 1 || kind === 5) at = start + (kind === 1 ? 8 : 4);
    else throw Error("not a message");
  }
  return out;
}
