// Local diagnostics. A mapped footprint is evidence of a possible overlap,
// never proof that the viewer drew an obstruction or that GPS was accurate.
import { setTimeout as delay } from "node:timers/promises";

const cache = new Map();
let requests = 0, next = 0, stopped = false, queue = Promise.resolve();
function overpass(box) {
  const job = queue.then(() => request(box));
  queue = job.then(() => {}, () => {});
  return job;
}

async function request(box) {
  if (cache.has(box)) return cache.get(box);
  if (stopped || requests >= 250) throw Error("Overpass limit reached");
  requests++;
  await delay(Math.max(0, next - Date.now()));
  next = Date.now() + 2000;
  // Bbox queries can miss a long tunnel with no vertex inside.
  // The around filter tests the segment too. Use the same rounded area.
  const [s, w, n, e] = box.split(",").map(Number);
  const edge = `around:10,${s},${w},${s},${e},${n},${e},${n},${w},${s},${w}`;
  const data = `[out:json][timeout:15];
    (node[highway=crossing](${box});way[footway=crossing](${box});way[path=crossing](${box});
     way[building](${box});rel[building][type=multipolygon](${box});
     way[highway][tunnel](${box});way[highway][tunnel](${edge});way[highway][covered](${box}););
    out geom;`;
  const response = await fetch("https://overpass-api.de/api/interpreter", {
    method: "POST", body: new URLSearchParams({ data }), headers: { "User-Agent": "fsdviz-audit/1.0" },
    signal: AbortSignal.timeout(30000),
  });
  if (response.status === 429) stopped = true;
  if (!response.ok) throw Error(`Overpass HTTP ${response.status}`);
  const osm = await response.json();
  if (cache.size >= 16) cache.delete(cache.keys().next().value);
  cache.set(box, osm);
  return osm;
}

function valid(p) {
  return Number.isFinite(p?.lat) && Number.isFinite(p.lon) && Math.abs(p.lat) <= 85 && Math.abs(p.lon) <= 180;
}

function distance(p, q) {
  return Math.hypot(p.x - q.x, p.y - q.y);
}

function toLine(p, line) {
  let d = distance(p, line[0]);
  for (let i = 1; i < line.length; i++) {
    const a = line[i - 1], b = line[i], dx = b.x - a.x, dy = b.y - a.y;
    const t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy || 1);
    const k = Math.min(1, Math.max(0, t));
    d = Math.min(d, Math.hypot(p.x - a.x - k * dx, p.y - a.y - k * dy));
  }
  return d;
}

// Even-odd fill across all member edges also handles split ways and courtyards.
function inside(p, lines) {
  let odd = false;
  for (const line of lines) for (let i = 1; i < line.length; i++) {
    const a = line[i - 1], b = line[i];
    if ((a.y > p.y) !== (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y)) odd = !odd;
  }
  return odd;
}

function closed(lines) {
  const ends = new Set();
  for (const line of lines) for (const p of [line[0], line.at(-1)]) {
    const key = `${p.x},${p.y}`;
    if (!ends.delete(key)) ends.add(key);
  }
  return !ends.size;
}

function markings(tags) {
  const paint = tags["crossing:markings"];
  if (paint === "no") return "unmarked";
  if (paint) return /(^|;)zebra(:|;|$)/.test(paint) ? "zebra" : "marked";
  if (tags.crossing === "unmarked") return "unmarked";
  if (tags.crossing_ref === "zebra" || tags.crossing === "zebra") return "zebra";
  return ["marked", "uncontrolled"].includes(tags.crossing) ? "marked" : "unknown";
}

function features(elements, xy, within) {
  const buildings = [], passages = [], crossings = [];
  const members = new Set(elements.filter(e => e.tags?.building && e.type === "relation")
    .flatMap(e => e.members?.filter(m => m.type === "way").map(m => m.ref) ?? []));
  let incomplete = 0;
  for (const e of elements) {
    const tags = e.tags ?? {}, id = `${e.type}/${e.id}`;
    const building = tags.building && !["no", "roof"].includes(tags.building)
      && !(e.type === "way" && members.has(e.id)) && !(parseFloat(tags.min_height) > 0 || +tags["building:min_level"] > 0);
    const crossing = [tags.highway, tags.footway, tags.path].includes("crossing");
    const passage = tags.highway && (tags.tunnel && tags.tunnel !== "no" || tags.covered === "yes");
    if (!building && !crossing && !passage) continue;
    if (e.bounds && !within(e.bounds)) continue;
    const parts = e.type === "relation" ? e.members?.filter(m => m.type === "way").map(m => m.geometry)
      : [e.type === "node" ? [e] : e.geometry];
    if (!parts?.length || parts.some(line => !line?.length || !line.every(valid))) {
      incomplete++;
      continue;
    }
    // A tunnel can cross the entire box between two vertices.
    if (!e.bounds && !passage && !parts.some(line => line.some(within))) continue;
    const lines = parts.map(line => line.map(xy));
    if (building && e.type !== "node") {
      if (closed(lines)) buildings.push({ id, lines });
      else incomplete++;
    }
    if (crossing) crossings.push({ id, line: lines[0], paint: markings(tags) });
    if (passage && !["footway", "cycleway", "path", "steps"].includes(tags.highway))
      passages.push({ id, line: lines[0], tunnel: tags.tunnel === "yes" });
  }
  return { buildings, passages, crossings, incomplete };
}

function overlaps(path, buildings, passages, result) {
  // In a long tunnel the fix can drift onto the buildings above.
  // Keep evidence of these overlaps, including ambiguous parallel roads.
  const travel = distance(path[0], path.at(-1));
  const parallel = passages.filter(c => c.tunnel && travel >= 15 && path.every(p => toLine(p, c.line) <= 10));
  for (const { id, lines } of buildings) {
    const hits = [];
    for (const p of path) {
      if (!inside(p, lines)) continue;
      const depth = Math.min(...lines.map(line => toLine(p, line)));
      if (depth < 1) continue;
      const passage = passages.find(c => toLine(p, c.line) <= 4);
      hits.push({ t: p.t, depth, passage: passage?.id });
    }
    if (!hits.length) continue;
    const open = hits.filter(h => !h.passage);
    const samples = open.length ? open : hits;
    const worst = samples.reduce((a, b) => a.depth > b.depth ? a : b);
    if (open.length) result.buildingHits++;
    result.evidence.push({ kind: open.length ? "footprint" : "passage", id, t: worst.t,
      depthM: +worst.depth.toFixed(2), samples: samples.length, passage: worst.passage,
      parallelTunnel: open.length ? parallel[0]?.id : undefined });
  }
}

function compareCrossings(path, observed, crossings, result) {
  // Count locations, not stripes or frames. Allow GPS and pose registration
  // error. Don't treat a signal or an untagged crossing as proof of paint.
  const locations = [];
  for (const p of observed) {
    if (locations.some(q => distance(p, q) <= 4)) continue;
    locations.push(p);
    const near = crossings.map(c => ({ ...c, d: toLine(p, c.line) })).filter(c => c.d <= 8).sort((a, b) => a.d - b.d);
    const explicit = near.filter(c => c.d <= near[0].d + 2 && c.paint !== "unknown");
    const choice = explicit[0] ?? near[0];
    let paint = choice?.paint;
    if (explicit.some(c => (c.paint === "unmarked") !== (paint === "unmarked"))) paint = "unknown";
    if (!choice) result.crossingUnmatched++;
    else if (paint === "unmarked") result.crossingUnmarked++;
    else if (paint === "unknown") result.crossingUnknown++;
    else result.crossingMatches++;
    result.evidence.push({ kind: paint ?? "unmatched", t: p.t, id: choice?.id, distanceM: choice && +choice.d.toFixed(2) });
  }
  const missing = [];
  for (const { id, line, paint } of crossings) {
    if (!["marked", "zebra"].includes(paint) || observed.some(p => toLine(p, line) <= 8)) continue;
    const near = path.find(p => p.coverage && toLine(p, line) <= 3);
    if (!near || missing.some(p => toLine(p, line) <= 4)) continue;
    missing.push(near);
    result.nearbyMarked++;
    result.evidence.push({ kind: "nearby-marked", id, t: near.t, paint });
  }
}

export async function compareMap(frames, { osm, online = false } = {}) {
  const fixes = frames.filter(valid);
  const result = { gpsFrames: fixes.length };
  if (!fixes.length) return { ...result, status: "no-gps" };
  if (!osm && !online) return { ...result, status: "offline" };
  const origin = fixes[0], dy = 111320, dx = dy * Math.cos(origin.lat * Math.PI / 180);
  const xy = p => ({ x: (p.lon - origin.lon) * dx, y: (p.lat - origin.lat) * dy });
  const path = fixes.map(f => ({ ...xy(f), t: f.t, coverage: f.crossingCoverage !== false }));
  const observed = fixes.flatMap(f => (f.crossings ?? []).filter(valid).map(p => ({ ...xy(p), t: f.t })));
  // Send only the rounded, padded bounding box. Refuse GPS discontinuities.
  const points = [...path, ...observed];
  if (points.some(p => Math.hypot(p.x, p.y) > 500))
    return { ...result, status: "error", error: "GPS extent over 500 m" };
  function bounds(deg, metres, scale) {
    const low = deg + (Math.min(...metres) - 60) / scale;
    const high = deg + (Math.max(...metres) + 60) / scale;
    return [Math.floor(low * 1000) / 1000, Math.ceil(high * 1000) / 1000];
  }
  const [s, n] = bounds(origin.lat, points.map(p => p.y), dy);
  const [w, e] = bounds(origin.lon, points.map(p => p.x), dx);
  if (w < -180 || e > 180) return { ...result, status: "error", error: "Bounds cross antimeridian" };
  result.attribution = "© OpenStreetMap contributors, https://www.openstreetmap.org/copyright";
  result.source = osm ? "local" : "overpass";
  try {
    osm ??= await overpass([s, w, n, e].join(","));
    if (!Array.isArray(osm.elements) || osm.remark) throw Error("Invalid or incomplete Overpass response");
    result.mapDate = osm.osm3s?.timestamp_osm_base;
    const within = p => p && (p.maxlat ?? p.lat) >= s && (p.minlat ?? p.lat) <= n
      && (p.maxlon ?? p.lon) >= w && (p.minlon ?? p.lon) <= e;
    const { buildings, passages, crossings, incomplete } = features(osm.elements, xy, within);
    result.incomplete = incomplete;
    if (!buildings.length && !crossings.length) return { ...result, status: "empty" };
    Object.assign(result, { status: "ok", buildings: buildings.length, mappedCrossings: crossings.length,
      buildingHits: 0, crossingMatches: 0, crossingUnknown: 0, crossingUnmatched: 0, crossingUnmarked: 0,
      nearbyMarked: 0, evidence: [] });
    overlaps(path, buildings, passages, result);
    compareCrossings(path, observed, crossings, result);
    return result;
  } catch (error) {
    return { ...result, status: "error", error: error.message };
  }
}
