import { expect, it } from "vitest";
import { coordinates, link, pose, project, region, type City } from "./catalog";
import { at, Journey, Network } from "./network";

// Main runs north, split at node 1. A bridge crosses above it without
// connecting. The first junction is node 2. Coordinates are centimetres.
const roads = new Network({
  names: ["Main", "West", "East", "Inbound", "Bridge"],
  edges: [
    [0, 1, 1, 0, 600, [0, 0, 2000, 0, 0, 1000]],
    [1, 2, 1, 0, 600, [0, 0, 1000, 0, 0, 0]],
    [2, 3, 0, 1, 500, [0, 0, 0, -1000, 0, 0]],
    [2, 4, 1, 0, 600, [0, 0, 0, 0, 0, -1000]],
    [2, 5, 0, 2, 500, [0, 0, 0, 1000, 0, 0]],
    [6, 2, 1, 3, 400, [1000, 0, -1000, 0, 0, 0]],
    [7, 8, 0, 4, 600, [-1000, 500, 1500, 1000, 700, 1500]],
  ],
  tiles: {},
});

function journey(x: number, z: number, bearing = 0) {
  return new Journey(roads, roads.nearest({ x, z }, bearing));
}

it("uses the heading to pick the road at a bridge and keeps the elevations separate", () => {
  const above = journey(0, 15, 270);
  expect(above.road).toBe("Bridge");
  expect(above.camera()).toMatchObject({ x: 0, y: 6, z: 15 });
  expect(above.advance(5)).toBe(true);
  expect(at(above.position, above.position.distance)).toEqual({ x: -5, y: 5.5, z: 15 });
  expect(journey(0, 15).camera().y).toBe(0);
});

it("skips segment boundaries and offers only outgoing turns from left to right", () => {
  const trip = journey(0, 18);
  expect(trip.junction(17)).toBeUndefined();
  const fork = trip.junction()!;
  expect(fork.distance).toBe(18);
  expect(fork.options.map(({ edge }) => edge.name)).toEqual(["West", "Main", "East"]);
  expect(fork.selected).toBe(1);
  expect(trip.advance(23)).toBe(true);
  expect(trip.camera()).toMatchObject({ x: 0, z: -5 });
});

it("honours a turn chosen in advance and backs out along the actual approach", () => {
  const trip = journey(0, 18);
  trip.choose(2);
  expect(trip.advance(12)).toBe(true);
  expect(trip.junction()?.selected).toBe(2);
  expect(trip.advance(10)).toBe(true);
  expect(trip.road).toBe("East");
  expect(trip.advance(-17)).toBe(true);
  expect(trip.camera()).toMatchObject({ x: 0, z: 13 });
  expect(trip.junction()?.selected).toBe(2);
  expect(trip.advance(17)).toBe(true);
  expect(trip.road).toBe("East");
});

it("backs through incoming one-way segments from a fresh start without travel history", () => {
  const trip = journey(0, 4);
  expect(trip.advance(-9)).toBe(true);
  expect(trip.camera()).toMatchObject({ x: 0, z: 13 });
  expect(trip.advance(-10)).toBe(false);
  expect(trip.position.distance).toBe(0);
});

it("stops at a dead end and can turn around in place", () => {
  const trip = journey(5, 0, 90);
  expect(trip.advance(6)).toBe(false);
  expect(trip.junction()?.options).toEqual([]);
  const endpoint = at(trip.position, trip.position.distance);
  trip.turnAround();
  expect(at(trip.position, trip.position.distance)).toEqual(endpoint);
  expect(trip.advance(5)).toBe(true);
  expect(trip.camera()).toMatchObject({ x: 5, z: 0 });
});

it("restores a shared viewpoint over the same bridge in its original travel direction", () => {
  const city: City = {
    id: "zurich",
    name: "Zurich",
    country: "CH",
    lat: 47.3716,
    lon: 8.5412,
    tile: 256,
    radius: 2048,
    km: 0.08,
    graph: "",
    horizon: 6800,
    photo: "",
    shade: "",
    elevation: "",
  };
  const camera = journey(0, 15, 270).camera();
  const url = new URL(link(city.id, coordinates(city, camera), camera.bearing), "https://example.org/");
  expect(url.searchParams.get("street")).toBe(city.id);
  const saved = pose(url.hash)!;
  expect(saved.bearing).toBe(270);
  expect(region([city], saved)).toBe(city);
  expect(region([city], coordinates(city, { x: city.radius + 1, z: 0 }))).toBeUndefined();
  const restored = roads.nearest(project(city, saved), saved.bearing);
  expect(restored.edge.name).toBe("Bridge");
  expect(restored.flip).toBe(true);
  expect(restored.distance).toBeCloseTo(10, 2);
});

it("does not flip travel along a one-way when looking backward", () => {
  const trip = journey(0, 5, 180);
  expect(trip.position.flip).toBe(false);
  expect(trip.advance(1)).toBe(true);
  expect(at(trip.position, trip.position.distance).z).toBe(4);
});

const bend = new Network({
  names: ["North", "East"],
  edges: [
    [0, 1, 0, 0, 600, [0, 0, 2000, 0, 0, 0], 150, 150],
    [1, 2, 0, 1, 600, [0, 0, 0, 2000, 0, 0], 150, 150],
  ],
  tiles: {},
});

it("keeps the camera on its side of an eastbound road all the way to a dead end", () => {
  const trip = new Journey(bend, bend.nearest({ x: 12, z: 0 }, 90));
  expect(trip.camera().z).toBeCloseTo(1.5);
  expect(trip.advance(9)).toBe(false);
  expect(trip.camera().z).toBeCloseTo(1.5);
  expect(trip.camera().bearing).toBeCloseTo(90);
});

it("eases the lane offset through a corner with no discontinuity at the graph node", () => {
  const trip = new Journey(bend, bend.nearest({ x: 0, z: 10 }));
  expect(trip.camera().x).toBeCloseTo(1.5);
  for (let i = 0; i < 200; i++) {
    const from = trip.camera();
    expect(trip.advance(0.1)).toBe(true);
    const to = trip.camera();
    expect(Math.hypot(to.x - from.x, to.z - from.z)).toBeLessThan(0.25);
  }
  expect(trip.camera().z).toBeCloseTo(1.5);
});

it("rejects invalid shared coordinates and leaves a missing bearing at north", () => {
  for (const hash of ["", "#181", "#NaN,0", "#86,1", "#47,181,90", "#47,8,Infinity", "#47,,90"]) {
    expect(pose(hash)).toBeUndefined();
  }
  expect(pose("#47.37,8.54")).toEqual({ lat: 47.37, lon: 8.54, bearing: 0 });
});
