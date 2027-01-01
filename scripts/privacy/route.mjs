import { records, requireValid } from "./read.mjs";

const rad = Math.PI / 180;
export const second = 1_000_000_000n;

export function distance(a, b) {
  const h = Math.sin((a.lat - b.lat) / 2) ** 2 +
    Math.cos(a.lat) * Math.cos(b.lat) * Math.sin((a.lon - b.lon) / 2) ** 2;
  return 12_742_000 * Math.asin(Math.min(1, Math.sqrt(h)));
}

export function position(t, j, scale = 1) {
  const p = t.field(j, 16);
  if (!p) return;
  const lat = t.b.readDoubleLE(p) * scale, lon = t.b.readDoubleLE(p + 8) * scale;
  if (!lat && !lon) return;
  requireValid(Math.abs(lat) <= Math.PI / 2 && Math.abs(lon) <= Math.PI, "Invalid position");
  return { lat, lon };
}

export function survey(file) {
  const counts = {}, pins = new Map(), fixes = [];
  let start, end;
  for (const { ns, id, table } of records(file)) {
    start ??= ns;
    requireValid(end === undefined || ns >= end, "Out-of-order clock");
    end = ns;
    counts[id] = (counts[id] ?? 0) + 1;
    if (id === 9) {
      const fix = position(table, 26);
      if (fix) fixes.push({ ns, ...fix });
    }
    if (id === 42) for (const j of [9, 13]) {
      const pin = position(table, j, rad);
      if (pin) pins.set(JSON.stringify(pin), pin);
    }
  }
  requireValid(fixes.length >= 2 && fixes[0].ns - start <= 2n * second && end - fixes.at(-1).ns <= 2n * second,
    "Missing GPS at recording boundary");
  return { start, end, counts, fixes, protectedPoints: [fixes[0], fixes.at(-1), ...pins.values()] };
}

// Never splice across a protected area or a break in GPS coverage.
export function windowFor({ start, end, fixes }, points, radius, trim) {
  let first, previous, best;
  const margin = BigInt(trim) * second;
  for (const fix of fixes) {
    const gap = previous && fix.ns - previous.ns > second;
    previous = fix;
    if (gap) first = undefined;
    if (fix.ns < start + margin || fix.ns > end - margin || points.some(p => distance(p, fix) < radius + 10)) {
      first = undefined;
      continue;
    }
    first ??= fix;
    const duration = fix.ns - first.ns;
    if (duration >= 30n * second && (!best || duration > best.duration)) best = { from: first.ns, to: fix.ns, duration };
  }
  requireValid(best, "No continuous 30 s excerpt outside exclusion zones");
  return best;
}
