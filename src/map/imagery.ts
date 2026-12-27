import { parentKey } from "./surfaces";
import border from "../../assets/landscape/swiss-border.bin?url";

import { PMTiles } from "pmtiles";

// Only the catalog is fetched up front. Fetch directories and image bytes
// with Range as the camera enters a published cell. Bound the directory
// cache across regions and fall through if the host cannot serve ranges.
const catalog = fetch("./ortho/index.json", { cache: "no-cache" })
  .then((r) => r.json() as Promise<Record<string, string>>)
  .catch(() => undefined);
const archives = new Map<string, PMTiles>();
async function compiled(z: number, x: number, y: number, signal: AbortSignal) {
  const key = parentKey(z, x, y);
  if (!key) return;
  const name = (await catalog)?.[key];
  if (!name || !/^[a-f0-9]{16}$/.test(name)) return;
  let archive = archives.get(name);
  if (!archive) {
    archive = new PMTiles(new URL("./ortho/" + name + ".pmtiles", document.baseURI).href);
    archives.set(name, archive);
    if (archives.size > 4) archives.delete(archives.keys().next().value!);
  }
  return (await archive.getZxy(z, x, y, signal))?.data;
}

const boundary = fetch(border)
  .then(async (response) => new DataView(await response.arrayBuffer()))
  .catch(() => undefined);

// swissBOUNDARIES3D, the same closed rings as analysis/road_paint.rs.
export function inside(data: DataView, lon: number, lat: number) {
  const x = (lon - 5) * 10000,
    y = (lat - 45) * 10000;
  let a = 0,
    b = 0,
    yes = false;
  for (let i = 0; i + 4 <= data.byteLength; i += 4) {
    const c = data.getUint16(i, true),
      d = data.getUint16(i + 2, true);
    if (a && c && b > y !== d > y && x < a + ((c - a) * (y - b)) / (d - b)) yes = !yes;
    a = c;
    b = d;
  }
  return yes;
}

export function swissImage(z: number, x: number, y: number) {
  return `https://wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage/default/current/3857/${z}/${x}/${y}.jpeg`;
}

export async function aerial(z: number, x: number, y: number, signal: AbortSignal) {
  const packet = await compiled(z, x, y, signal).catch(() => undefined);
  if (packet) return packet;
  signal.throwIfAborted();
  const get = (url: string) => fetch(url, { signal, credentials: "omit", referrerPolicy: "no-referrer" });
  const n = 2 ** z;
  const lng = (u: number) => (u / n) * 360 - 180;
  const lat = (v: number) => (Math.atan(Math.sinh(Math.PI * (1 - (2 * v) / n))) * 180) / Math.PI;
  if (z >= 10 && lng(x) > 5.8 && lng(x + 1) < 10.6 && lat(y) < 48 && lat(y + 1) > 45.7) {
    const data = await boundary;
    if (data && [x, x + 1].every((u) => [y, y + 1].every((v) => inside(data, lng(u), lat(v))))) {
      const photo = await get(swissImage(z, x, y)).catch(() => undefined);
      if (photo?.ok) return photo.arrayBuffer();
    }
  }
  const url = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile";
  const photo = await get(`${url}/${z}/${y}/${x}`);
  if (!photo.ok) throw Error("Missing aerial tile");
  return photo.arrayBuffer();
}
