import { expect, it } from "vitest";
import { coordinates, destinations, link, neighbors, point, pose, project, region, type City } from "./catalog";
import { at, Journey, Network, turnAngle, type Graph } from "./network";
import { extent, roadLayer } from "./pick";

it("shows selectable road segments only inside their owner and snaps onto a legal direction", () => {
  const city = {
    id: "zurich",
    core: [8580, 5736, 8582, 5738],
    lat: 47.383473872,
    lon: 8.54736328125,
    radius: 2048,
  } as City;
  const [[west, north], , [east, south], , close] = extent(city);
  expect(close).toEqual([west, north]);
  expect(south).toBeLessThan(city.lat);
  expect(north).toBeGreaterThan(city.lat);
  const layer = roadLayer(city, {
    names: ["Test"],
    edges: [
      [1, 2, 1, 0, 610, [-200000, 0, 0, 0, 0, 0, 200000, 0, 0]],
      [3, 4, 0, 0, 610, [190000, 0, -10000, 190000, 0, 10000]],
    ],
    tiles: {},
  });
  expect(layer.lines).toEqual([[[west, city.lat], [city.lon, city.lat], [east, city.lat]]]);
  expect(layer.pick(coordinates(city, {x: 1900, z: 20}), 0, 5)).toBeUndefined();
  expect(layer.pick(coordinates(city, {x: 12, z: 40}), 0, 10)).toBeUndefined();
  const picked = layer.pick(coordinates(city, {x: 12, z: 3}), 270, 8)!;
  expect(picked.distance).toBeCloseTo(3);
  const landing = pose(new URL(picked.href, "https://example.org/").hash)!;
  expect(landing.bearing).toBe(90);
  expect(project(city, landing).z).toBeCloseTo(0, 1);
});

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

it("replays every selected turn after rewinding across several junctions in one step", () => {
  const net = new Network({
    names: ["North", "East", "South"],
    edges: [
      [0, 1, 1, 0, 600, [0, 0, 2000, 0, 0, 0]],
      [1, 2, 1, 0, 600, [0, 0, 0, 0, 0, -2000]],
      [1, 3, 1, 1, 600, [0, 0, 0, 2000, 0, 0]],
      [3, 4, 1, 1, 600, [2000, 0, 0, 4000, 0, 0]],
      [3, 5, 1, 2, 600, [2000, 0, 0, 2000, 0, 2000]],
    ],
    tiles: {},
  });
  const trip = new Journey(net, net.nearest({ x: 0, z: 10 }));
  trip.choose(1);
  expect(trip.advance(14)).toBe(true);
  trip.choose(1);
  expect(trip.advance(24)).toBe(true);
  expect(trip.road).toBe("South");
  const end = trip.camera();
  expect(trip.advance(-38)).toBe(true);
  expect(trip.junction()?.selected).toBe(1);
  expect(trip.advance(38)).toBe(true);
  expect(trip.camera()).toEqual(end);
  expect(trip.advance(-38)).toBe(true);
  trip.choose(0);
  expect(trip.advance(15)).toBe(true);
  expect(trip.camera()).toMatchObject({ x: 0, z: -5 });
});

it("keeps the original approach after crossing hundreds of one-way fragments", () => {
  const edges: Graph["edges"] = [
    [0, 2, 1, 0, 600, [0, 0, 2000, 0, 0, 0]],
    [1, 2, 1, 1, 600, [-2000, 0, 0, 0, 0, 0]],
  ];
  for (let i = 0; i < 320; i++) edges.push([i + 2, i + 3, 1, 1, 600, [i * 200, 0, 0, (i + 1) * 200, 0, 0]]);
  const net = new Network({ names: ["Approach", "Through"], edges, tiles: {} });
  const trip = new Journey(net, net.nearest({ x: 0, z: 10 }));
  expect(trip.advance(649)).toBe(true);
  expect(trip.advance(-649)).toBe(true);
  expect(trip.camera()).toMatchObject({ x: 0, z: 10 });
  expect(trip.advance(Infinity)).toBe(false);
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

it("rotates smoothly through a hairpin split into short approaches", () => {
  const net = new Network({
    names: ["Hill"],
    edges: [
      [0, 1, 1, 0, 500, [0, 0, 2000, 0, 0, 40], 120],
      [1, 2, 1, 0, 500, [0, 0, 40, 0, 0, 0], 0],
      [2, 3, 1, 0, 500, [0, 0, 0, 60, 0, 2000], 120],
    ],
    tiles: {},
  });
  const trip = new Journey(net, { edge: net.edges[0], distance: 15, flip: false });
  let rotation = 0;
  for (let i = 0; i < 100; i++) {
    const a = trip.camera();
    expect(trip.advance(0.1)).toBe(true);
    const b = trip.camera();
    const turn = turnAngle(((b.bearing - a.bearing) * Math.PI) / 180);
    expect(Math.abs(turn)).toBeLessThan(0.06);
    expect(Math.hypot(b.x - a.x, b.z - a.z)).toBeLessThan(0.2);
    rotation += turn;
  }
  expect(rotation).toBeGreaterThan(3.1);
});

it("rejects invalid shared coordinates and leaves a missing bearing at north", () => {
  for (const hash of ["", "#181", "#NaN,0", "#86,1", "#47,181,90", "#47,8,Infinity", "#47,,90"]) {
    expect(pose(hash)).toBeUndefined();
  }
  expect(pose("#47.37,8.54")).toEqual({ lat: 47.37, lon: 8.54, bearing: 0 });
});

it("keeps the travel lane when a shared camera is turned around", () => {
  const network = new Network({
    names: ["Main"],
    edges: [[0, 1, 0, 0, 640, [0, 0, 10000, 0, 0, 0], 160, 160]],
    tiles: {},
  });
  const where = { lat: 47.37, lon: 8.54 };
  expect(point(where, 15, 375)).toBe("47.3700000,8.5400000,15.0");
  const saved = pose("#" + point(where, -180, 0))!;
  const trip = new Journey(network, network.nearest({ x: 0, z: 50 }, saved.travel));
  expect(saved.bearing).toBe(180);
  expect(trip.camera().x).toBeCloseTo(1.6);
  expect(pose("#47,8,180,0,0")).toBeUndefined();
});

it("uses the owning rectangle for links and a buffer when riding along a border", () => {
  const west = {
    id: "area-w",
    group: "area",
    core: [8580, 5736, 8582, 5738],
    lat: 47.383473872,
    lon: 8.54736328125,
    radius: 2048,
  } as City;
  const east = { ...west, id: "area-e", lon: 8.59130859375, core: [8582, 5736, 8584, 5738] } as City;
  const elsewhere = { ...east, id: "other", group: "separate", core: [8584, 5736, 8586, 5738] } as City;
  const cities = [west, elsewhere, east];
  expect(destinations(cities)).toEqual([west, elsewhere]);
  const edge = { lat: west.lat, lon: 8.5693359375 };
  expect(region([west, east], edge)).toBe(east);
  expect(region([east, west], { ...edge, lon: edge.lon - 0.00001 })).toBe(west);
  const border = project(west, edge);
  const next = neighbors(cities, west);
  expect(next({ x: border.x - 160, z: 0 })).toBeUndefined();
  expect(next({ x: border.x - 110, z: 0 })).toEqual({ city: east, enter: false });
  expect(next({ x: border.x + 4, z: 0 })).toEqual({ city: east, enter: false });
  expect(next({ x: border.x + 10, z: 0 })).toEqual({ city: east, enter: true });
  const abroad = { ...east, group: "abroad", country: "IT" };
  expect(neighbors([west, abroad], west)({ x: border.x + 10, z: 0 })).toEqual({ city: abroad, enter: true });
  expect(neighbors(cities, east)({ x: 0, z: 0 })).toBeUndefined();
});

function adjoining(shift: number, id: number, way = 771) {
  const x = shift * 100;
  return new Network({
    names: ["Road", "Side", "Flyover"],
    tiles: {},
    edges: [
      [id, id + 1, 0, 0, 600, [x, 0, 2000, x, 0, 0], 120, 120, way],
      [id + 1, id + 2, 0, 0, 600, [x, 0, 0, x, 0, -2000], 120, 120, 772],
      [id + 1, id + 3, 0, 1, 500, [x, 0, 0, x + 2000, 0, 0], 100, 100, 773],
      [id + 4, id + 5, 0, 2, 600, [x - 10, 500, 2000, x - 10, 500, -2000], 0, 0, 774],
    ],
  });
}
it("keeps a selected fork, past turns and a backed-up path when changing grids", () => {
  const a = adjoining(0, 0),
    b = adjoining(-100, 50);
  const p =
    (x: number) =>
    ({ x: u, z }: { x: number; z: number }) => ({ x: x + u, z });
  const trip = new Journey(a, a.nearest({ x: 0, z: 10 }, 0));
  trip.choose(1);
  const across = trip.transfer(b, p(-100))!;
  expect(across.camera()).toMatchObject({ z: 10, x: -98.8 });
  expect(across.advance(17)).toBe(true);
  expect(across.road).toBe("Side");
  const back = across.transfer(a, p(100))!;
  expect(back.advance(-12)).toBe(true);
  expect(back.camera().z).toBeCloseTo(5);
  const again = back.transfer(b, p(-100))!;
  expect(again.advance(9)).toBe(true);
  expect(again.road).toBe("Side");
  again.turnAround();
  expect(again.transfer(a, p(100))?.position.flip).toBe(true);
});
it("never transfers to a nearby street with another source way or an unrelated section", () => {
  const net = adjoining(0, 0);
  const trip = new Journey(net, net.nearest({ x: 0, z: 7 }, 0));
  expect(trip.transfer(adjoining(0, 9, 870), (p) => p)).toBeUndefined();
  expect(trip.transfer(adjoining(4, 10), (p) => p)).toBeUndefined();
  expect(journey(0, 15).transfer(net, (p) => p)).toBeUndefined();
});
