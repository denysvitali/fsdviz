import { expect, test, vi } from "vitest";
import { compareMap } from "./audit-map.mjs";

const point = (x, y = 0) => ({ lat: 47.376 + y / 111320, lon: 8.54 + x / 75380 });
const frame = (x, t, ...crossings) => ({ ...point(x), t, crossings });
const way = (id, tags, geometry) => ({ type: "way", id, tags, geometry });
const node = (id, x, tags) => ({ type: "node", id, tags: { highway: "crossing", ...tags }, ...point(x) });
const square = r => [point(-r, -r), point(r, -r), point(r, r), point(-r, r), point(-r, -r)];
const run = (path, ...elements) => compareMap(path, { osm: { elements } });

test("missing GPS, empty extracts, partial Overpass responses and offline mode don't pass as clear", async () => {
  const frames = [frame(0, 1)];
  expect((await compareMap([{ lat: null, lon: null }], { online: true })).status).toBe("no-gps");
  expect((await compareMap(frames)).status).toBe("offline");
  expect((await run(frames)).status).toBe("empty");
  expect((await run(frames, node(2, 900, {}))).status).toBe("empty");
  expect((await compareMap(frames, { osm: { elements: [], remark: "timeout" } })).status).toBe("error");
  expect((await compareMap([frame(0, 0), frame(700, 1)], { online: true })).status).toBe("error");
});

test("count distinct deep footprint overlaps, excluding mapped passages and roofs", async () => {
  const path = [frame(0, 0), frame(1, 1), frame(9.6, 2)];
  const house = way(1, { building: "yes" }, square(10));
  const result = await run(path, house, way(2, { building: "roof" }, square(12)), way(3, { building: "yes" }, square(6).slice(1)));
  expect(result).toMatchObject({ buildingHits: 1, incomplete: 1, evidence: [{ id: "way/1", samples: 2, t: 0 }] });
  const passage = way(4, { highway: "service", tunnel: "building_passage" }, [point(-15), point(15)]);
  expect((await run(path, house, passage)).buildingHits).toBe(0);
});

test("split multipolygon ways preserve holes even when the outer outline is tagged too", async () => {
  const outer = square(10);
  const building = { type: "relation", id: 8, tags: { building: "yes", type: "multipolygon" },
    members: [outer.slice(0, 3), outer.slice(2), square(3)].map((geometry, ref) =>
      ({ type: "way", ref, role: ref === 2 ? "inner" : "outer", geometry })) };
  const result = await run([frame(0, 0), frame(6, 1)], building, way(1, { building: "yes" }, outer));
  expect(result).toMatchObject({ buildingHits: 1, evidence: [{ id: "relation/8", samples: 1, t: 1 }] });
});

test("crossing comparisons group repeated observations and separate absent, unclear and conflicting tags", async () => {
  const path = [frame(0, 0, point(0), point(15), point(30)), frame(2, 1, point(1), point(45))];
  const zebra = way(1, { footway: "crossing", "crossing:markings": "zebra:double" }, [point(0,-10), point(0,10)]);
  const result = await run(path, zebra, node(2, 15, { crossing: "traffic_signals" }), node(3, 30, { "crossing:markings": "no" }));
  expect(result).toMatchObject({ crossingMatches: 1, crossingUnknown: 1, crossingUnmarked: 1, crossingUnmatched: 1 });
  expect(result.evidence[0]).toMatchObject({ kind: "zebra", distanceM: 0 });
  expect((await run([path[0]], zebra, node(5, 0, { crossing: "unmarked" }))).crossingUnknown).toBe(1);
});

test("request review of mapped paint on the path only with scan coverage", async () => {
  const zebra = node(1, 0, { crossing_ref: "zebra" });
  const path = [frame(0, 0), frame(2, 1)];
  expect((await run(path, zebra, node(2, 1, { crossing: "marked" }))).nearbyMarked).toBe(1);
  expect((await run(path.map(f => ({ ...f, crossingCoverage: false })), zebra)).nearbyMarked).toBe(0);
});

test("one rounded box query per area, with local extracts taking precedence", async () => {
  const fetch = vi.spyOn(globalThis, "fetch").mockResolvedValue(Response.json({ elements: [] }));
  try {
    const frames = [frame(1, 0), frame(3, 1)];
    await compareMap(frames, { online: true, osm: { elements: [] } });
    expect(fetch).not.toHaveBeenCalled();
    await Promise.all([compareMap(frames, { online: true }), compareMap(frames, { online: true })]);
    expect(fetch).toHaveBeenCalledTimes(1);
    expect(fetch.mock.calls[0][1].body.get("data")).toContain("(47.375,8.539,47.377,8.541)");
  } finally {
    fetch.mockRestore();
  }
});

test("long tunnels crossing a box explain overlaps but parallel tunnels only annotate them", async () => {
  const path = [frame(-10, 0), frame(0, 1), frame(10, 2)];
  const house = way(1, { building: "yes" }, square(6));
  const tunnel = y => way(2, { highway: "trunk", tunnel: "yes" }, [point(-300, y), point(300, y)]);
  expect(await run(path, house, tunnel(2))).toMatchObject({
    buildingHits: 0, evidence: [{ kind: "passage", passage: "way/2" }],
  });
  expect(await run(path, house, tunnel(8))).toMatchObject({
    buildingHits: 1, evidence: [{ kind: "footprint", parallelTunnel: "way/2" }],
  });
  const footway = way(3, { highway: "footway", tunnel: "yes" }, [point(-20), point(20)]);
  expect((await run(path, house, footway)).buildingHits).toBe(1);
});
