// The same sparse zoom-14 packs as scenery/mvt/surfaces.rs. A missing tile
// is an empty protobuf, so the general map works anywhere without 404s.
export type Catalog = Record<string, [number, number, number][]>;

export function tileLookup(catalog: Catalog) {
  const rows = new Map<number, { west: number; east: number; pack: string }[]>();
  for (const [pack, spans] of Object.entries(catalog)) {
    if (!/^[a-f0-9]{16}$/.test(pack)) throw Error("Invalid surface pack");
    for (const [y, west, east] of spans) {
      const row = rows.get(y) ?? [];
      row.push({ west, east, pack });
      rows.set(y, row);
    }
  }
  return (x: number, y: number) => {
    const entry = rows.get(y)?.find(({ west, east }) => x >= west && x <= east);
    return entry && `surfaces/${entry.pack}/${x}-${y}.pbf`;
  };
}

export async function loadCatalog() {
  const result = await fetch("./surfaces/index.json", { cache: "no-cache" });
  if (!result.ok) throw Error("Missing surface catalog");
  return tileLookup(await result.json());
}

export async function readSurface(path: string, signal: AbortSignal) {
  const url = new URL(path, document.baseURI);
  // Reuse a replay's persistent copy. Leave eviction to its owner and use
  // the ordinary HTTP cache for new immutable URLs.
  let hit: Response | undefined;
  try {
    hit = await window.caches?.match(url, { cacheName: "fsd-scenery-v1" });
  } catch {
    // Private browsing can deny access to Cache Storage.
  }
  const result = hit ?? (await fetch(url, { signal, credentials: "omit", referrerPolicy: "no-referrer" }));
  if (!result.ok) throw Error("Surface tile unavailable");
  const data = await result.arrayBuffer();
  if (data.byteLength > 4 << 20) throw Error("Surface tile too large");
  return data;
}

export function parentKey(z: number, x: number, y: number) {
  if (z < 16 || z > 19) return;
  const step = 2 ** (z - 16);
  return Math.floor(x / step) + "-" + Math.floor(y / step);
}
