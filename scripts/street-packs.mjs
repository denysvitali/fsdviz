// Both route tests use the browser's actual graph decoder, offline.
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { gunzipSync } from "node:zlib";
import { Network } from "../src/map/street/network";

const root = process.env.STREET_TEST_DIR ?? "public/streets";
export const cities = Object.values(JSON.parse(readFileSync(join(root, "index.json"), "utf8")).cities);

export function readPack(city, hash) {
  return JSON.parse(gunzipSync(readFileSync(join(root, city.id, hash + ".bin"))));
}

// Nearby crossings tend to share a handful of graphs. Keep memory bounded
// regardless of the number of cities in a country-wide catalog.
const cache = new Map();
export function networkFor(city) {
  const graph = cache.get(city.id) ?? new Network(readPack(city, city.graph));
  cache.delete(city.id);
  cache.set(city.id, graph);
  if (cache.size > 6) cache.delete(cache.keys().next().value);
  return graph;
}
