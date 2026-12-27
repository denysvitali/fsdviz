// Both route tests use the browser's actual graph decoder, offline.
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { gunzipSync } from "node:zlib";
import { expect } from "vitest";
import { coordinates, project } from "../src/map/street/catalog";
import { at, Network, turnAngle } from "../src/map/street/network";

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

export function transfer(trip, city, target) {
  const convert = (p) => project(target, coordinates(city, p));
  const { edge, flip } = trip.position;
  const context = city.id + " → " + target.id + " on " + trip.road + " (way " + edge.way + ")";
  const next = trip.transfer(networkFor(target), convert);
  expect(next, context).toBeDefined();
  expect(next.position.edge.way, context).toBe(edge.way);
  expect(next.position.flip, context).toBe(flip);

  // Lane offsets and junction smoothing move the camera off the graph.
  // Compare both the underlying deck and the view the rider actually sees.
  const before = trip.camera();
  const after = next.camera();
  const p = convert(before);
  expect(Math.hypot(p.x - after.x, p.z - after.z), context).toBeLessThan(1.25);
  const angle = turnAngle(((before.bearing - after.bearing) * Math.PI) / 180);
  expect(Math.abs(angle), context).toBeLessThan(0.25);
  if (city.datum != null && target.datum != null) {
    const rise = (a, b) => Math.abs(a.y + city.datum - b.y - target.datum);
    const deck = (journey) => at(journey.position, journey.position.distance);
    expect(rise(deck(trip), deck(next)), context).toBeLessThan(1);
    expect(rise(before, after), context).toBeLessThan(1);
  }
  return next;
}
