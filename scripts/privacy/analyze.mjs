import { createHash } from "node:crypto";
import { records, requireValid } from "./read.mjs";
import { distance, position, second } from "./route.mjs";
import { epoch } from "./export.mjs";

// Independent of the writer's projection. Reject additional fields even
// when a future writer deliberately adds them. Exact regeneration also
// catches unused bytes, padding, hidden frames and changes to numeric data.
function fields(t, allowed) {
  requireValid(t.size === 6 + 2 * allowed.at(-1), "Unexpected table size");
  for (let j = 0; j <= allowed.at(-1); j++) {
    requireValid(Boolean(t.field(j, 1)) === allowed.includes(j), "Unexpected field layout");
  }
}

const layouts = {
  1: [0, 1, 2, 4, 5, 7, 8, 11, 14], 2: [0, 1, 4, 5], 3: [0], 4: [0], 9: [26, 27], 23: [4, 14],
};
const children = {
  2: [[0, 1, 2, 3, 4, 5, 12], [0, 2, 4]],
  3: [[0, 1, 11]], 4: [[3, 4, 5, 6, 9, 10]],
};

export function analyze(file, expected, points, radius) {
  const counts = {}, route = [], stops = [];
  let previous = epoch, n = 0, nearest = Infinity, maxSpeed = 0, speed = 0, engaged = false, stopped;
  for (const { ns, source, root, id, table } of records(file)) {
    requireValid(source.equals(Buffer.from("demo")) && ns >= previous && ns % 1_000_000n === 0n, "Unexpected sender or clock");
    previous = ns;
    fields(root, [0, 1, 2]);
    requireValid(root.b.readBigUInt64LE(root.field(0, 8)) === BigInt(n++), "Unexpected sequence");
    requireValid(layouts[id], "Forbidden channel");
    fields(table, layouts[id]);
    for (const [j, layout] of (children[id] ?? []).entries()) {
      for (const c of table.children(j)) fields(c, layout);
    }
    counts[id] = (counts[id] ?? 0) + 1;
    const t = Number(ns - epoch) / 1e9;
    if (id === 1) {
      speed = table.b.readFloatLE(table.field(1));
      engaged = table.b[table.field(5, 1)] === 1;
      maxSpeed = Math.max(maxSpeed, speed);
      if (speed < 1) stopped ??= t;
      else if (stopped !== undefined) {
        if (t - stopped >= 3) stops.push([stopped, t]);
        stopped = undefined;
      }
    }
    if (id === 9) {
      const fix = position(table, 26), last = route.at(-1);
      requireValid(fix && (last ? t - last.t <= 1 : t === 0), "Missing route coverage");
      for (const p of points) nearest = Math.min(nearest, distance(p, fix));
      const metres = last ? last.metres + distance(last, fix) : 0;
      route.push({ ...fix, t, metres, speed, engaged });
    }
  }
  requireValid(route.length && counts[1] && previous - epoch >= 30n * second, "Insufficient replay data");
  requireValid(Number.isFinite(nearest) && nearest >= radius, "Protected location in excerpt");
  requireValid(file.equals(expected), "Candidate differs from fresh export");
  const duration = route.at(-1).t;
  if (stopped !== undefined && duration - stopped >= 3) stops.push([stopped, duration]);
  return { counts, route, stops, duration, maxSpeed, nearest, hash: createHash("sha256").update(file).digest("hex") };
}

const coord = p => [p.lat, p.lon].map(v => (v * 180 / Math.PI).toFixed(6)).join(", ");
function chart(route) {
  const xy = route.map(p => [(p.lon - route[0].lon) * Math.cos(route[0].lat), route[0].lat - p.lat]);
  const xs = xy.map(p => p[0]), ys = xy.map(p => p[1]);
  const left = Math.min(...xs), top = Math.min(...ys);
  const width = Math.max(...xs) - left, height = Math.max(...ys) - top;
  const scale = Math.min(740 / width, 360 / height);
  requireValid(Number.isFinite(scale), "Stationary excerpt");
  const path = xy.map(([x, y]) => [30 + (x - left) * scale, 30 + (y - top) * scale].map(v => v.toFixed(1)));
  return `<svg viewBox="0 0 ${60 + width * scale} ${60 + height * scale}" width="100%" style="max-height:410px">
    <polyline points="${path.join(" ")}" fill="none" stroke="#18635c" stroke-width="4"/>
    ${[0, path.length - 1].map((i, k) => `<g transform="translate(${path[i]})"><circle r="13" fill="#173147"/>
      <text y="5" text-anchor="middle" fill="white">${k ? "E" : "S"}</text></g>`).join("")}</svg>`;
}

export const marker = "fsdviz-private-audit";

export function review(reports) {
  return `<!doctype html><meta charset="utf-8"><meta name="${marker}">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'">
<meta name="viewport" content="width=device-width"><title>Private drive review</title>
<style>body{font:16px/1.5 system-ui;color:#173147;max-width:840px;margin:2em auto;padding:0 1em}
section{border-top:2px solid #18635c;margin-top:2em}svg{background:#eef6f4}code{overflow-wrap:anywhere}
summary{cursor:pointer;color:#18635c}td,th{padding:.3em;text-align:left}tr:nth-child(even){background:#eef6f4}</style>
<h1>Private review · unpublished</h1>
<p>These extracts reveal precise roads, direction, stops, driving style, engagement and nearby traffic.
Check both together for recognizable routines or sensitive locations. The clock is fictional.
No outside maps or network requests. Keep this report private.</p>
<p>All records passed layout, sender, clock, sequence, GPS clearance and checksum checks.
Each file matched a fresh reconstruction. Only motion (1), objects (2), signals (3), lanes (4),
position and heading (9) and forecasts (23) are permitted. No notices, parking targets, images or map replies.</p>
${reports.map(({ route, counts, stops, hash, duration, maxSpeed, nearest, removed, original }, i) => {
    const last = route.at(-1);
    const samples = route.filter((p, j) => !j || p === last || Math.floor(p.t) !== Math.floor(route[j-1].t));
    return `<section><h2>Drive ${i+1} · ${duration.toFixed(1)} s · ${(last.metres / 1000).toFixed(2)} km</h2>
    <p>Removed ${removed[0]} s at the start and ${removed[1]} s at the end. Nearest original endpoint or parking target across all drives was ${Math.floor(nearest)} m away (GPS samples). Peak speed ${maxSpeed.toFixed(1)} km/h.</p>
    ${chart(route)}
    <p>North up · S ${coord(route[0])} · E ${coord(last)}</p>
    <p>Stops below 1 km/h for at least 3 seconds — ${stops.map(([a,b]) => a.toFixed(1)+"–"+b.toFixed(1)+" s").join(", ") || "none"}</p>
    <p>SHA-256 <code>${hash}</code></p>
    <details><summary>Message counts by type · original → excerpt</summary><pre>${Object.entries(original).map(([k,v])=>k+"   "+v+" → "+(counts[k]??0)).join("\n")}</pre></details>
    <details><summary>Location and telemetry each second</summary><table><tr><th>s<th>Latitude, longitude<th>km/h<th>Engaged</tr>
    ${samples.map(p=>`<tr><td>${p.t.toFixed(1)}<td>${coord(p)}<td>${p === route[0] ? "–" : p.speed.toFixed(1)}<td>${p === route[0] ? "–" : p.engaged ? "yes" : "no"}</tr>`).join("")}</table></details></section>`;
  }).join("")}`;
}
