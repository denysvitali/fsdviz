// zurich: writes public/examples/zurich.fsdv2, the website's demo. Nobody
// drove it: a simulated car follows public streets in Zurich's city centre
// (Dreikönigstrasse, Talstrasse, Quaibrücke, Bellevue, Utoquai) among
// invented traffic. No recorded data is involved. Format: docs/format.md.
import { mkdirSync, writeFileSync } from "node:fs";
import { constants, crc32, zstdCompressSync } from "node:zlib";
import { tmServer } from "./tm-server.mjs";

const { PI, abs, atan, atan2, cos, exp, floor, hypot, max, min, round, sin, sqrt } = Math;
/** Street line, lat/lon degrees. © OpenStreetMap contributors (ODbL). */
const STREETS = [
  [47.36607, 8.533636], [47.366211, 8.534031], [47.366422, 8.53462], [47.366701, 8.535413], [47.366984, 8.536279],
  [47.367302, 8.537234], [47.367549, 8.537977], [47.367643, 8.538512], [47.367754, 8.53918], [47.367663, 8.539252],
  [47.36718, 8.539692], [47.366779, 8.54007], [47.366622, 8.5402], [47.36649, 8.540356], [47.366373, 8.540479],
  [47.366318, 8.540629], [47.366291, 8.540798], [47.366353, 8.541044], [47.366447, 8.54159], [47.366502, 8.541838],
  [47.366615, 8.542109], [47.366697, 8.542401], [47.366965, 8.543956], [47.366947, 8.544201], [47.366909, 8.544388],
  [47.366754, 8.544578], [47.366539, 8.544774], [47.366327, 8.544933], [47.366085, 8.545137], [47.365156, 8.545682],
  [47.364424, 8.546094], [47.363818, 8.546451], [47.362475, 8.547253],
];
/** The mocked map: where each street starts in STREETS, RoadClass, lanes and limit. */
const ROADS = [
  { from: 0, class: 6, lanes: 2, limit: 50 }, // Dreikönigstrasse
  { from: 2, class: 6, lanes: 2, limit: 30 }, // … and its 30 zone
  { from: 6, class: 6, lanes: 3, limit: 50 },
  { from: 8, class: 3, lanes: 1, limit: 50 }, // Talstrasse
  { from: 11, class: 3, lanes: 2, limit: 50 }, // Quay approach
  { from: 12, class: 3, lanes: 3, limit: 50 },
  { from: 15, class: 2, lanes: 2, limit: 50 }, // Bürkliplatz
  { from: 18, class: 2, lanes: 2, limit: 50, bridge: true }, // Quaibrücke
  { from: 22, class: 2, lanes: 2, limit: 50 }, // Bellevue
  { from: 25, class: 2, lanes: 4, limit: 50 }, // Utoquai, two left turns beside the through lanes
  { from: 26, class: 2, lanes: 2, limit: 50 },
  { from: 29, class: 2, lanes: 3, limit: 50 },
];
const START = Date.UTC(2026, 5, 15, 8, 30); // 10:30 in Zurich
const RADIUS = 6_371_000, RAD = PI / 180;
const HZ = 20;

/** A number for `x` in a table of [x, number], linear in between. */
const between = (table, x) => {
  const i = table.findIndex(([from]) => from > x);
  if (i < 1) return table.at(i)[1];
  const [[a, p], [b, q]] = [table[i - 1], table[i]];
  return p + ((q - p) * (x - a)) / (b - a);
};
/** Always the same throw of dice for `i`, −1 to 1. */
const dice = (i) => { const v = sin(i * 127.1 + 11.7) * 43758.5453; return 2 * (v - floor(v)) - 1; };

// ── Route: one point per metre in east/north metres, corners rounded. ──
/** Lane centre to the left of STREETS, in metres, between the lane lines of
 * the map (regions/ch/zurich.toml). The OSM way through Quaibrücke runs along
 * the divider of the two eastbound lanes. The opposite carriageway is on the
 * far side of the tram reservation. */
const BESIDE = [
  [0, 1.4], [365, 1.4], [396, -1.5], [445, -1.5], // right lane, beside the parked cars
  [480, -1.6], [545, -1.6], [568, -1], [584, -1.3], [608, 1.5], [622, 1.5], // the middle lane at the lights
  [639, 0.1], [661, -1.45], [680, -0.9], [700, -1.45], [755, -1.45],
  [783, -0.05], [808, -1.15], [848, -1.05], [903, -1.15], [925, -0.4], [940, -0.8], [951, -0.46], // Quaibrücke
  [976, -1.85], [998, -1.85], [1014, -1.1], [1025, -1.1], [1065, -2.5], [1165, -2.5], [1184, -2.17],
  [1208, -2], [1224, -1.8], [1240, -1.53], [1264, -1.4], [1296, -1.6], [1344, -1.75], [1392, -2], [1464, -2.4], [1488, -2.52],
];
const [LAT, LON] = STREETS[0].map((v) => v * RAD);
const line = STREETS.map(([lat, lon]) => [(lon * RAD - LON) * RADIUS * cos(LAT), (lat * RAD - LAT) * RADIUS]);
const raw = [];
for (let i = 1, carry = 0; i < line.length; i++) {
  const [a, b] = [line[i - 1], line[i]], d = hypot(b[0] - a[0], b[1] - a[1]), left = [(a[1] - b[1]) / d, (b[0] - a[0]) / d];
  for (; carry < d; carry++) raw.push([0, 1].map((k) => a[k] + ((b[k] - a[k]) * carry) / d + left[k] * between(BESIDE, raw.length)));
  carry -= d;
}
const rounded = raw.map((_, i) => {
  // The window shrinks towards the ends so they stay in place.
  const n = min(18, i, raw.length - 1 - i);
  let x = 0, y = 0, w = 0;
  for (let k = -n; k <= n; k++) {
    const g = exp(-0.5 * (k / 6) ** 2);
    x += g * raw[i + k][0]; y += g * raw[i + k][1]; w += g;
  }
  return [x / w, y / w];
});
const LENGTH = rounded.length - 1;
/** The route `s` metres in, `left` metres off it: x, y, heading. */
function at(s, left = 0) {
  const i = max(0, min(LENGTH - 1, floor(s))), f = s - i;
  const [a, b] = [rounded[i], rounded[i + 1]];
  const [p, q] = [rounded[max(0, i - 1)], rounded[min(LENGTH, i + 2)]];
  const h = atan2((b[1] - p[1]) * (1 - f) + (q[1] - a[1]) * f, (b[0] - p[0]) * (1 - f) + (q[0] - a[0]) * f);
  return [a[0] + (b[0] - a[0]) * f - left * sin(h), a[1] + (b[1] - a[1]) * f + left * cos(h), h];
}
const wrap = (a) => atan2(sin(a), cos(a));
/** Where the car goes: in the middle of its lane, but wide of the accident. */
const CRASH = [156, 206];
const own = (s) => {
  const ease = (x) => { const v = max(0, min(1, x)); return v * v * (3 - 2 * v); };
  const aside = (x) => 0.45 * (ease((x - CRASH[0] + 18) / 22) - ease((x - CRASH[1] + 2) / 22));
  const [x, y, h] = at(s, aside(s));
  return [x, y, h + atan(aside(s + 0.5) - aside(s - 0.5))];
};
const bend = (s) => wrap(own(s + 3)[2] - own(s - 3)[2]) / 6;

// ── Driving: slow for bends, the 30 zone, its speed bump and the accident; two red lights. ──
const BUMP = 103, ZONE = [84, 366];
/** Metres along the route where it waits, seconds into the drive when the light turns green. */
const FIRST = { at: 124, opens: 16.5 }, STOP = 623, GO = 108;
/** A corner is one bend, however many the street makes of it. */
const tightest = (s) => max(...[-9, -6, -3, 0, 3, 6, 9].map((d) => abs(bend(max(3, min(LENGTH - 3, s + d))))));
const allowed = Array.from({ length: LENGTH + 1 }, (_, s) => min(
  sqrt(1.7 / max(tightest(s), 1e-4)),
  (s > ZONE[0] && s < ZONE[1] ? 30 : 45) / 3.6,
  // From the front axle on it to the rear one off it.
  s > BUMP - 4 && s < BUMP + 1 ? 17 / 3.6 : Infinity,
  s > CRASH[0] && s < CRASH[1] ? 24 / 3.6 : Infinity,
));
const brakeFor = (ceiling, decel) => {
  const v = ceiling.slice();
  for (let i = v.length - 2; i >= 0; i--) v[i] = min(v[i], sqrt(v[i + 1] ** 2 + 2 * decel));
  return v;
};
/** Drives off from metre `s` after `rest` seconds, up to every light still closed and behind the car `ahead`. */
function run(s, rest, lights, ahead) {
  const plan = (end) => brakeFor(allowed.map((v, i) => (i >= end ? 0 : v)), 1.3);
  const free = plan(LENGTH - 45), held = lights.map((l) => plan(l.at)), out = [];
  for (let t = 0, v = 0, a = 0, brake = true; ; t += 1 / HZ) {
    const light = lights.findIndex((l) => t < l.opens && s <= l.at), gap = ahead?.[out.length];
    const speeds = light < 0 ? free : held[light], i = min(LENGTH - 1, floor(s)), limit = speeds[i] + (speeds[i + 1] - speeds[i]) * (s - i);
    const want = t < rest ? 0 : min(limit, gap ? max(0, gap.s - s - 9) / 1.5 : Infinity);
    const reach = min(v + 1.4 / HZ, max(want, v - 2.6 / HZ)), next = reach < 0.05 && want < 0.05 ? 0 : reach;
    a += ((next - v) * HZ - a) * 0.2;
    v = next;
    // Easing off doesn't light the lamps, and they stay on while it rolls to a stop.
    brake = v === 0 || a < (brake ? -0.08 : -0.5) || (brake && v < 1.5 && a < 0.2);
    out.push({ t, s, v, a, brake });
    s += v / HZ;
    if (s > LENGTH - 47.5 && v < 0.3) {
      for (let k = 1; k <= 3 * HZ; k++) out.push({ t: t + k / HZ, s, v: 0, a: 0, brake: true });
      return out;
    }
    if (t > 400) throw Error(`The car never arrives: ${s.toFixed(0)} of ${LENGTH} m`);
  }
}
/** The car before us gets through the second light. */
const lead = run(24, 0.3, [{ ...FIRST, at: 125 }]);
const drive = run(2, 1.5, [FIRST, { at: STOP, opens: GO }], lead);
const END = drive.at(-1).t;
const state = (t) => drive[max(0, min(drive.length - 1, round(t * HZ)))];
/** When it gets to metre `s`. */
const when = (s) => drive.find((d) => d.s >= s).t;

// ── Everyone else. ──
// Every class there is (ape::OBJECTS), and further down every StaticObjectType.
const SIZES = {
  1: [1.85, 1.45, 4.6], 17: [1.95, 1.68, 4.75], 8: [1.95, 1.75, 4.8], 3: [2, 1.84, 5.4], 2: [2.05, 2.4, 5.9], 4: [2.5, 3.4, 9.5], 9: [2.55, 3.1, 12],
  15: [1.95, 1.43, 4.95], 16: [1.85, 1.44, 4.7], 18: [1.92, 1.62, 4.75], 10: [2.05, 2.75, 5.9], 11: [1.92, 1.75, 4.6], 12: [2.5, 3.1, 9], 13: [2.5, 3.5, 7], 14: [2.45, 3.2, 6.6],
  24: [2.5, 3.5, 7], 25: [1.6, 2.2, 4.6], 23: [2.8, 4.1, 20], 27: [1.3, 1.8, 2.5], 0: [1.2, 1.1, 1.2],
  26: [2.4, 3.5, 18], 22: [2.4, 3.2, 7.5], 21: [1.3, 1.85, 2.4], 5: [0.85, 1.6, 2.1], 6: [0.6, 1.7, 1.8], 28: [0.6, 1.75, 1.1], 29: [0.9, 1.8, 0.8],
  7: [0.55, 1.74, 0.5], 30: [0.68, 1.35, 1.1], 31: [0.55, 1.05, 0.95], 19: [0.35, 0.85, 1.1], 20: [2, 1.4, 3.4],
};
const HAZARD = 6;
const others = [];
/** `pose`: x, y, heading and 1, or −1 towards us, at a second of the drive; null while away. */
const add = (kind, pose, lamps = 0) => others.push({ id: others.length + 1, kind, pose, lamps });
/** Stands `turn`ed to the left. */
const park = (kind, s, left, { turn = 0, lamps } = {}) => { const [x, y, h] = at(s, left); add(kind, () => [x, y, h + turn, 1], lamps); };
/** Along the street at `pace` m/s, negative towards us, and level with us at metre `s`. */
const along = (kind, s, left, pace) => { const met = when(s); add(kind, (t) => { const p = s + pace * (t - met); return p > 1 && p < LENGTH - 2 ? [...at(p, left), pace < 0 ? -1 : 1] : null; }); };
/** From one pavement to the other at metre `s`, to the left (`to` 1) or right (−1), in the middle at second `t0`. */
const over = (kind, s, to, pace, t0) => add(kind, (t) => { const [x, y, h] = at(s, to * max(-5.2, min(5.2, pace * (t - t0)))); return [x, y, h + (to * PI) / 2, 1]; });
/** Through a side street, on its right half. */
const through = (kind, s, to, pace, t0) => add(kind, (t) => {
  const left = pace * (t - t0), [x, y, h] = at(s + 1.6 * to, to * left);
  return abs(left) > 70 ? null : [x, y, h + (to * PI) / 2, 1];
});
/** Comes up a side street and waits at its light, `gap` metres from our line. */
const waits = (kind, s, to, gap, t0) => add(kind, (t) => {
  const [v, b] = [9, 1.8], left = max(0, t0 - t), before = left < v / b ? (b * left * left) / 2 : v * left - (v * v) / (2 * b);
  const [x, y, h] = at(s + 1.6 * to, -to * (gap + before));
  return before > 60 ? null : [x, y, h + (to * PI) / 2, 1];
});

add(17, (t) => { const s = lead[round(t * HZ)]?.s; return s && s < STOP + 220 ? [...at(s), 1] : null; });
// Dreikönigstrasse. Tödistrasse at 78 m, Stockerstrasse at 141 m while we wait, two more streets.
through(8, 78, -1, 7, 3.6); through(6, 78, 1, 4.6, 6.2);
through(1, 141, -1, 9, 4); through(9, 141, 1, 8, 7.4); through(17, 141, -1, 9, 8.8); through(6, 141, -1, 4.8, 11.4); through(16, 141, 1, 9, 12.2); through(5, 141, -1, 9, 13.4);
waits(15, 141, 1, 12, 17); waits(1, 141, -1, 13, 19);
waits(8, 215.3, 1, 11.5, 22); waits(6, 217, -1, 12.5, 24); waits(18, 314.2, 1, 13, 36); waits(1, 316, -1, 12, 38);
for (const [to, pace, t0] of [[1, 1.4, 8], [1, 1.25, 9.2], [-1, 1.35, 10]]) over(7, 132, to, pace, t0);
for (const [to, pace, t0] of [[-1, 1.3, 9], [1, 1.4, 11]]) over(7, 151, to, pace, t0);
// People on both pavements, some in pairs, one with a dog.
for (const [s, left, pace] of [
  [10, 3.7, 1.3], [31, 4.2, -1.4], [57, 3.4, 1.2], [58, 4.1, 1.2], [97, 3.8, -1.35], [121, 4.2, 1.1], [172, 3.9, 1.3], [199, 3.5, -1.2], [240, 4, 1.4], [286, 3.7, -1.3], [341, 4.1, 1.25],
  [23, -6, 1.25], [46, -5.8, -1.3], [95, -6.6, 1.2], [118, -6.9, -1.4], [237, -5.9, 1.2], [262, -5.6, -1.25], [263, -6.3, -1.25], [292, -6, 1.3], [345, -5.6, 1.1], [430, -5.8, 1.2],
]) along(7, s, left, pace);
along(19, 32.4, 3.7, -1.4);
// Parked, none of them quite straight.
for (const [i, [kind, s]] of [
  [1, 13], [17, 19.2], [8, 25.6], [18, 41.4], [2, 47.7], [15, 54], [1, 59.6], [16, 65.2], [17, 90.3], [3, 109.8], [1, 116], [8, 121.8],
  [15, 231], [1, 237], [8, 258], [27, 262.8], [2, 268], [3, 274.8], [18, 330], [1, 336], [12, 344.4], [17, 352.6], [16, 373],
  [17, 415], [1, 421.2], [8, 427.6], [15, 434],
].entries()) park(kind, s + 0.3 * dice(i), -3.02 + 0.1 * dice(i + 40), { turn: (i % 5 ? 1.2 : 3.4) * RAD * dice(i + 80) });
// An accident: the police have closed the side of the road, and everyone there has their hazard lights on.
park(11, 171.5, -3.1, { turn: 0.13, lamps: HAZARD });
park(8, 184.5, -3.05, { turn: -0.2, lamps: HAZARD });
park(10, 192.8, -3.25, { lamps: HAZARD });
park(13, 201.6, -3.3, { lamps: HAZARD });
for (const [s, left, turn] of [[165.4, -4.6, 2.6], [180, -4.9, 0.7], [181, -5.1, -2.2], [188.6, -4.9, 1.4]]) park(7, s, left, { turn });
// The bins are being emptied, the gutter swept.
park(24, 247.5, -3.2);
add(25, (t) => [...at(max(281, min(302, 288 + 0.6 * (t - when(288)))), -3.1), 1]);
// Each stream of oncoming traffic continues straight past our turn.
// Offsets measured across the open street polygons, in metres to our left.
const TAL = [[486, 3.2], [581, 3.2]];
const QUAY = [[673, 14], [700, 12.5], [737, 14], [768, 12], [798, 11.9], [905, 12.4]];
const LAKE = [[955, 14.5], [964, 14.6], [980, 16], [998, 18], [1010, 18], [1020, 16], [1030, 12], [1040, 8.5], [1060, 6.6], [LENGTH, 6.1]];
const oncoming = (s, carriageway) => {
  const along = max(carriageway[0][0], min(s, carriageway.at(-1)[0]));
  const point = (m) => at(m, between(carriageway, m));
  const [x, y] = point(along), a = point(along - 1), b = point(along + 1);
  const h = atan2(b[1] - a[1], b[0] - a[0]), on = s - along;
  return [x + on * cos(h), y + on * sin(h), h, -1];
};
for (let i = 0; i < 17; i++) {
  const kind = [1, 17, 8, 2, 3, 9, 5, 4, 11, 10, 13, 12, 24, 15, 18, 27, 1][i], speed = 8.5 + (i % 3);
  const way = i < 3 ? TAL : i < 9 ? QUAY : LAKE;
  add(kind, (t) => {
    const s = way === TAL ? 542 - speed * (t - 65 - i * 2) : LENGTH - 4 - speed * (t - GO - i * 11 + 120);
    return s > way[0][0] - 80 && s < way.at(-1)[0] + 80 ? oncoming(s, way) : null;
  });
}
// Another car leads after the second light.
const MERGE = [[0, 2.9], [995, 2.9], [1030, 0]];
add(1, (t) => { const s = 70 + state(t).s + 11 * sin((t - GO) / 19 - 1.4); return t > GO + 4 && s < LENGTH - 30 ? [...at(s, between(MERGE, s)), 1] : null; });
// A tram meets us on Quaibrücke, in a gap between them.
const TRAM = [[718, 11.5], [742, 12.6], [780, 10.4], [800, 9], [905, 8.9]];
add(26, (t) => { const s = 933 - 9.5 * (t - GO); return s > 700 && s < 1000 ? oncoming(s, TRAM) : null; });
// A train beside the lake road.
add(23, (t) => { const s = 1747 - 9 * (t - GO); return s > 1000 && s < LENGTH - 15 ? [...at(s, 13), -1] : null; });
// People cross while the light is red, others walk along the lake.
for (let i = 0; i < 5; i++) add(7, (t) => {
  const left = -7 + 1.3 * (t - GO + 19 - i * 1.6);
  if (left < -7 || left > 10) return null;
  const [x, y, h] = at(STOP + 7.5 + 0.7 * (i % 3), left);
  return [x, y, h + PI / 2, 1];
});
/** `x` metres ahead of where we wait and `y` to the left. */
const across = (x, y, turn = 0) => { const [e, n, h] = at(STOP); return [e + x * cos(h) - y * sin(h), n + x * sin(h) + y * cos(h), h + turn]; };
/** Over the same crossing `before` seconds before the light changes, `speed` m/s, `ahead` metres past the stop. */
const cross = (kind, before, speed, ahead) => add(kind, (t) => {
  const left = 10 - speed * (t - GO + before);
  if (left < -7 || left > 10) return null;
  const [x, y, h] = at(STOP + ahead, left);
  return [x, y, h - PI / 2, 1];
});
cross(30, 28, 1.1, 7.6);
cross(7, 25, 1.3, 9);
cross(31, 25.7, 1.3, 9);
cross(28, 18, 2.6, 7.4);
cross(29, 14, 2.2, 8.6);
cross(7, 14, 1.35, 7.4);
cross(19, 14.5, 1.35, 8.3);
// Along the lake too.
add(21, (t) => [...at(1422 - 2.5 * (t - GO), -5.2), -1]);
add(28, (t) => { const s = 948 + 4 * (t - GO); return s > 960 && s < LENGTH - 5 ? [...at(s, -5), 1] : null; });
// At the roadworks: a trailer, a skip, something the car can't name and a loader.
for (const [kind, s, left] of [[20, 661, -5], [0, 655, -4.6], [22, 671, -5]]) park(kind, s, left);
add(14, () => [...across(37, -6.4, 2.2), 1]);
for (let i = 0; i < 9; i++) { const way = i % 2 ? -1 : 1; add(7, (t) => { const s = min(LENGTH - 2, 640 + i * 62 + way * (115 + 1.25 * (t - GO))); return s > 600 ? [...at(s, -5.4 - (i % 3) * 0.6), way] : null; }); }
add(6, (t) => { const s = 983 + 4.6 * (t - GO); return s > 600 && s < LENGTH - 5 ? [...at(s, -2.9), 1] : null; });

// ── Everything that stands or is painted there. ──
const things = [];
/** `kind` is a StaticObjectType (assets/uisv-enums.json, Static.0), `turn` its heading against the road's, to the left. */
const put = (kind, s, left, { turn = 0, value = 0, height = 0 } = {}) => {
  const [x, y, h] = at(s, left);
  things.push({ id: things.length + 1, kind, value, height, pose: [x, y, h + turn] });
};
/** On a post at the edge of the pavement. Speed signs count only at a plausible height. */
const sign = (kind, s, value, height = 2.2) => put(kind, s, s < 1059 ? -4.9 : -5.9, { value, height });
const row = (kind, from, to, step, left, o) => { for (let s = from; s <= to; s += step) put(kind, s, left, o); };
const SIDEWAYS = { turn: PI / 2 };
// The car's own crosswalk reports, fitted to the open survey's yellow
// stripes. After a traffic island only report the half in our path.
for (const [s, left, turn = 0] of [
  [71.8, -1.5, -0.06], [83.9, -1.5, 0.03], [131.5, -1.3], [150.8, -1.3],
  [207.8, -1], [223.7, -0.9], [308, -1.3, -0.1], [323.4, -0.6, -0.03], [366.3, -0.8],
  [449.5, 1.3, 0.09], [470.8, 1.5], [533.7, 1.1, -0.04], [631, -0.7, -0.03], [658.7, 0.4, 0.05],
  [774.2, 0.9, -0.14], [935.4, 1.2, -0.14], [964.7, 1.5, 0.04],
  [1029.6, 1.25], [1177, -2.1, -0.03], [1284.8, -2.3],
]) put(29, s, left, { turn });
// Dreikönigstrasse: a yard's boom, crossings with their stop lines, the 30 zone and its speed bump, a gateway.
sign(68, 9, 50); put(38, 34, -7, SIDEWAYS);
for (const [s, left] of [[66.6, -1.5], [126.3, -1.2], [203.4, -1], [304.6, -1.3]]) put(43, s, left);
sign(68, 87, 30); sign(74, 98, 20); put(80, BUMP, 0); put(40, 112, 4.1, SIDEWAYS);
// Cones lead past the accident, by hand. What fell off lies behind them.
for (const [i, left] of [-3.9, -3.4, -2.9, -2.4, -2.05, -1.95, -1.95].entries()) put(34, 157 + 2.3 * i + 0.3 * dice(i), left + 0.08 * dice(i + 9));
put(34, 178, -1.95); put(34, 188.8, -1.98); put(34, 197.4, -2.02);
put(37, 176.2, -3.4, { turn: 0.5 }); put(37, 179.6, -2.7, { turn: 2.2 });
// Bins beside the garbage truck, posts along the pavement opposite.
put(41, 242.2, -4.7, { turn: 0.2 }); put(41, 243.1, -4.6, { turn: -0.3 }); put(41, 252.4, -4.8);
row(45, 328, 354, 3.25, 2.75);
sign(33, 364.4); sign(71, 369, 30); put(28, 446, -5.8, { height: 2.2 }); put(30, 444, 0);
// Talstrasse: arrows, the stop line and the crossing.
put(31, 476, 0); put(32, 505, 3.2); put(49, 590, 0); put(50, 612, 2.7);
sign(69, 480); sign(73, 510, 30); sign(1, 540); sign(44, 570);
for (const left of [-4.05, -1.9, 0.3]) put(43, STOP + 2.7, left);
put(33, STOP + 6, -6.6, { height: 2.2 });
// Roadworks at Bürkliplatz, in full view from the red light.
put(82, 641, -6.6, { value: 30, height: 2.2 }); put(39, 644, -3); put(42, 642.6, -3.4); put(42, 642.6, -4.3);
for (let i = 0; i < 3; i++) put(34, 646 + 2.5 * i, -3.2 + 0.4 * i);
row(34, 654, 690, 4, -2.2); row(36, 656, 684, 1.15, -3.1, SIDEWAYS);
put(37, 647, -4.6, { turn: 1 }); put(37, 650, -5.6, { turn: 3 }); put(40, 692, -4.4);
sign(71, 708, 30);
// Quaibrücke, then bins, bollards and bicycles along the lake.
row(45, 802, 910, 6, -2.6);
sign(83, 745, 30); put(84, 777, -3.4, { value: 50, height: 2.2 }); sign(70, 809, 40); sign(75, 841, 40); sign(76, 873, 50, 4.6); sign(78, 905, 50);
row(63, 1076.5, 1430, 68, -3.45); row(45, 1070, 1420, 10, -5.9); row(41, 1072, 1420, 90, -6.2);
// All the zones and limits, some of them foreign.
put(68, 1045, -4, { value: 50, height: 2.2 });
for (const [i, [kind, value]] of [
  [88], [85, 25], [86, 25], [87, 35], [35], [94], [95], [79, 30], [81, 50], [77, 50], [90], [91], [92], [93], [72, 30], [98], [99], [100], [101], [96], [97], [89],
].entries()) sign(kind, 1065 + 20 * i, value);
// Two left turns at Bellevue and one farther along Utoquai.
for (const left of [6.5, 3.3]) put(46, 992.8, left);
for (const left of [-0.1, -3.3]) put(49, 993.3, left);
for (const s of [1299, 1482.5]) {
  put(46, s, 3.2);
  put(49, s, 0);
  put(49, s, -3.1);
}
// Every other marking, in the lane beside ours. The last one is just paint.
[47, 48, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 64, 65, 66].forEach((kind, i) => put(kind, 1068 + 17 * i, kind === 62 ? 0 : -3));
put(67, 1331.5, -3.1); put(0, 1350, 0);

// ── FlatBuffers, as in viewer/src/log/table.rs `build`. ──
const num = (size, write) => (...v) => { const b = Buffer.alloc(size * v.length); v.forEach((x, i) => b[write](x, i * size)); return b; };
const u8 = num(1, "writeUInt8"), u16 = num(2, "writeUInt16LE"), u32 = num(4, "writeUInt32LE"), i16 = num(2, "writeInt16LE"), f64 = num(8, "writeDoubleLE");
// Millimetres are plenty, and compress far better than noise.
const floats = num(4, "writeFloatLE"), f32 = (...v) => floats(...v.map((x) => round(x * 1000) / 1000));
const vector = (count, bytes) => ({ count, bytes });
/** `fields`: index → Buffer (inline), table object, table array or vector. */
function message(root) {
  const parts = [Buffer.alloc(4), Buffer.from("UISV")];
  let size = 8;
  const emit = (b) => { parts.push(b); size += b.length; return size - b.length; };
  const link = (slot, b, offset, target) => b.writeUInt32LE(target - slot, offset);
  const table = (fields) => {
    const entries = Object.entries(fields), slots = max(-1, ...Object.keys(fields).map(Number)) + 1;
    const vt = Buffer.alloc(4 + 2 * slots), body = [Buffer.alloc(4)], refs = [];
    let length = 4;
    for (const [j, f] of entries) {
      vt.writeUInt16LE(length, 4 + 2 * j);
      const inline = Buffer.isBuffer(f) ? f : Buffer.alloc(4);
      if (inline !== f) refs.push([length, f]);
      body.push(inline); length += inline.length;
    }
    vt.writeUInt16LE(vt.length, 0); vt.writeUInt16LE(length, 2);
    emit(vt);
    const own = Buffer.concat(body), p = emit(own);
    own.writeInt32LE(vt.length, 0);
    for (const [offset, f] of refs) {
      let target;
      if (Array.isArray(f)) {
        const list = Buffer.alloc(4 + 4 * f.length);
        list.writeUInt32LE(f.length, 0); target = emit(list);
        f.forEach((c, i) => link(target + 4 + 4 * i, list, 4 + 4 * i, table(c)));
      } else if (f.bytes) target = emit(Buffer.concat([u32(f.count), f.bytes]));
      else target = table(f);
      link(p + offset, own, offset, target);
    }
    return p;
  };
  parts[0].writeUInt32LE(table(root), 0);
  return Buffer.concat(parts);
}

// ── Messages. ──
const records = [];
let sequence = 0;
const send = (t, id, payload) => records.push([t, id, payload]);
const local = ([x, y, h], [px, py]) => {
  const [c, s] = [cos(h), sin(h)], [e, n] = [px - x, py - y];
  return [e * c + n * s, n * c - e * s];
};
const mapService = tmServer(ROADS.map((r, i) => ({ ...r, line: STREETS.slice(r.from, (ROADS[i + 1]?.from ?? STREETS.length) + 1) })));
/** A reply as the recorder wraps it: docs/format.md § Map replies. */
const ask = (t, path, position) => {
  const body = mapService(path, position), name = Buffer.from(path);
  send(t, 200, { 0: vector(name.length, name), 1: vector(body.length, body) });
};
// The lights: [where we wait, metres ahead of that, to the left, height, what they show from when on]. From afar the
// car sees first a light, then where it points, then its colour. White is for the tram, whose lamp takes turns.
const turning = (way, changes) => changes.map(([t, colour]) => [t, `${colour} ${way}`]);
const [first, second] = [[[0, "red"], [FIRST.opens - 1.2, "amber"], [FIRST.opens, "green"]], [[0, "green"], [GO - 31, "amber"], [GO - 28.5, "red"], [GO - 1.5, "amber"], [GO, "green"]]];
const SIGNALS = [
  // Green when we get there.
  ...[63.5, 200.5, 299.5].flatMap((s) => [[-4.9, 5], [3.3, 24]].map(([left, ahead]) => [s, ahead, left, 3.2, turning("any", [[0, "green"]])])),
  [FIRST.at, 5, -4.9, 3.2, turning("any", first)], [FIRST.at, 28, 2.6, 3.2, turning("any", first)],
  // At the quay, keep the signal poles on the sidewalks or refuges.
  [STOP, 5, -6.6, 3.2, turning("any", second)], [STOP, 5, 4.9, 3.2, turning("any", second)], [STOP, 35, -0.45, 3.6, turning("straight", second)],
  [STOP, 19, -7, 3.6, turning("right", [[0, "green"], [GO - 24, "amber"], [GO - 22, "red"], [GO - 8, "amber"], [GO - 6.5, "green"]])],
  [STOP, 35, 1.15, 3.6, turning("left", [[0, "red"], [GO - 22, "amber"], [GO - 20.5, "green"], [GO - 13, "amber"], [GO - 11, "red"]])],
  [STOP, 34, -2.25, 3.6, turning("u", [[0, "red"], [GO - 16, "amber"], [GO - 14.5, "green"], [GO - 6, "amber"], [GO - 4, "red"]])],
  [STOP, 5, 5.7, 3.6, [[0, "white straight"], [GO - 23, "white left"], [GO - 18, "white right"], [GO - 13, "white u"], [GO - 8, "white any"]]],
];
const [WAYS, COLOURS] = [["left", "straight", "right", "u", "any"], ["other", "red", "green", "amber", "white"]];
/** Each light as Furniture and Objects tell it. */
const signals = (t, me) => SIGNALS.flatMap(([from, ahead, left, height, shows]) => {
  const [colour, way] = shows.findLast(([since]) => t >= since)[1].split(" "), [x, y] = local(me, from === STOP ? across(ahead, left) : at(from + ahead, left));
  if (x < -10 || x > 95) return [];
  const known = x < 50 ? COLOURS.indexOf(colour) : 0;
  return [{ x, y, height, state: x > 75 ? 0 : known || 5, kind: x > 75 ? 2 : 3 + 5 * WAYS.indexOf(way) + known }];
});
/** A lane's centre and edges within the visible part of a route section. */
const lane = (me, s, left, styles, { ego, half, from, to }) => {
  const stops = [];
  for (let d = -20; d <= 100; d += 8) { const p = max(from, min(to, s + d)); if (p !== stops.at(-1)) stops.push(p); }
  if (stops.length < 2) return [];
  const edge = (offset) => vector(stops.length, Buffer.concat(stops.map((stop) => {
    const p = at(stop, left + offset), [x, y] = local(me, p), h = p[2] - me[2];
    return f32(x, cos(h), y, sin(h), 0, 0, 0);
  })));
  return [{ 3: edge(0), 4: edge(half), 5: edge(-half), 6: u8(ego), 9: u8(styles[0]), 10: u8(styles[1]) }];
};
// Synthetic lane reports fitted to the lane lines of the map. Each
// row is [from, to, lane width, our lane from the left, edges left to right].
// Boundaries stop short of crossings and junctions. Zero is an unpainted
// edge, 4 a solid line, 5 a solid divider and 6 a dashed line.
const LANES = [
  [4, 68, 2.9, 0, [0, 6, 0]], [88, 128, 2.8, 0, [0, 6, 0]],
  [155, 204, 2.65, 0, [0, 6, 0]], [228, 292, 2.84, 0, [0, 6, 0]], [328, 362, 2.6, 0, [0, 6, 0]],
  [388, 437, 3, 1, [0, 6, 6]], // two one-way lanes before the turn
  [476, 530, 3.2, 1, [0, 6, 0]], [538, 585, 3.4, 1, [0, 6, 0]], // two-way Talstrasse
  [610, 616, 2.7, 1, [0, 4, 4, 0]], [616, 625, 2.7, 0, [4, 0, 0]], // the refuge cuts off the left lane
  [675, 732, 2.95, 1, [0, 6, 0]], [736, 756, 3.2, 1, [0, 0, 6]], [779, 932, 2.85, 1, [0, 6, 4]],
  [974, 1002, 3.1, 2, [0, 6, 6, 6, 0]], [1011, 1025, 3, 1, [0, 6, 0]],
  [1067, 1170, 3.28, 1, [6, 4, 6, 0]], // two through lanes beside opposing traffic
  [1184, 1267, 3.27, 1, [5, 6, 6, 0]], [1291, LENGTH, 2.97, 1, [5, 6, 6, 0]],
];
function lanes(me, s) {
  const out = [];
  const report = (from, to, width, ours, edges) => {
    if (from >= s + 100 || to <= s - 20) return;
    for (let i = 0; i + 1 < edges.length; i++) {
      const ego = Number(i === ours && from <= s && s < to);
      out.push(...lane(me, s, (ours - i) * width, edges.slice(i, i + 2), { ego, half: width / 2, from, to }));
    }
  };
  let end = 0;
  for (const section of LANES) {
    if (end < section[0]) report(end, section[0], 2.9, 0, [0, 0]);
    report(...section);
    end = section[1];
  }
  return out;
}
drive.forEach(({ t, s, v, a }, i) => {
  const me = own(s), k = bend(s + 1);
  const turn = [6, 12, 20, 28].map((d) => wrap(own(s + d)[2] - me[2])).reduce((x, y) => (abs(y) > abs(x) ? y : x));
  const vehicle = {
    0: u8(t < 1 || t > END - 1.5 ? 1 : 3), 1: f32(v * 3.6), 2: f32((-atan(k * 2.875) * 12) / RAD), 5: u8(t > 1.2 && t < END - 1.5 ? 1 : 0),
    7: f32(a), 8: f32(-k * v * v), 11: Buffer.concat([u32(1), f32(me[0], me[1], wrap(me[2]))]), 14: f32(k * v),
  };
  if (abs(turn) > 0.75) vehicle[4] = u8(turn > 0 ? 1 : 2);
  send(t, 1, vehicle);
  const position = [LAT + me[1] / RADIUS, LON + me[0] / (RADIUS * cos(LAT))];
  // As often as the car's own computer asks: once for the region, then
  // every second for the road it is on.
  if (i === 0) for (const query of ["", "?type=main"]) ask(t + 0.001, `/tm_server/trace_attributes${query}`, position.map((v) => v / RAD));
  if (i % HZ === 0) ask(t + 0.002, "/tm_server/getMapMatchResultProto", position.map((v) => v / RAD));
  if (i % 2) return;
  const ours = others.filter((o) => o.pose(t)).map((o) => ({ ...o, p: o.pose(t) })).filter(({ p }) => { const [x, y] = local(me, p); return x > -45 && x < 140 && abs(y) < 45; });
  // The closest one ahead in our lane is the lead, which the car follows.
  const target = ours.map(({ p, kind }, index) => ({ index, x: local(me, p)[0], y: local(at(s), p)[1], kind })).filter(({ x, y, kind }) => x > 4 && x < 70 && abs(y) < 1.4 && SIZES[kind][2] > 1.5).sort((a, b) => a.x - b.x)[0];
  const seen = ours.map(({ id, kind, pose, lamps, p }, index) => {
    const [x, y] = local(me, p), q = pose(t + 0.1), later = q ? local(own(state(t + 0.1).s), q) : [x, y];
    // UISV yaw increases clockwise.
    const yaw = -wrap(p[2] + (p[3] < 0 ? PI : 0) - me[2]);
    return { 0: u8(kind), 2: f32(x, y, 0, 0, 0, yaw), 3: f32(...SIZES[kind]), 4: f32((later[0] - x) * 10, (later[1] - y) * 10, 0, 0, 0, 0), 5: u16(id), ...(index === target?.index && { 1: u8(1) }), ...(lamps && { 12: u8(lamps) }) };
  });
  const fixed = things.flatMap(({ id, kind, value, height, pose }) => {
    const [x, y] = local(me, pose);
    // Unlike the tracks', this yaw increases to the left.
    return x < -30 || x > 120 || abs(y) > 25 ? [] : [{ 0: u16(kind), 2: f32(x, y, height, 0, 0, wrap(pose[2] - me[2])), 4: u32(id), 6: u32(value) }];
  });
  for (const { x, y, height, kind } of signals(t, me)) fixed.push({ 0: u16(kind), 2: f32(x, y, height, 0, 0, 0) });
  send(t + 0.004, 2, { 0: seen, 1: fixed, 4: f32(target ? 0 : -1), 5: u32(target?.index ?? 65535) });
  // The plan: 40 points over the next three seconds. Plans expire after 150 ms.
  const ahead = [], timing = [];
  for (let n = 0; n < 40; n++) {
    const then = state(t + (n * 3) / 39), p = own(then.s), [x, y] = local(me, p), h = (wrap(p[2] - me[2]) + 2 * PI) % (2 * PI);
    ahead.push(i16(...[x, y, then.s - s, then.v, 0].map((c) => round(c * 100))));
    timing.push(i16(round((n * 3000) / 39), round(h * 1000), round(then.a * 100)));
  }
  send(t + 0.016, 23, { 3: u16(i / 2 + 1), 4: vector(40, Buffer.concat(ahead)), 14: vector(40, Buffer.concat(timing)) });
  if (i % 4) return;
  send(t + 0.008, 4, { 0: lanes(me, s) });
  const lights = signals(t, me).map(({ x, y, height, state }) => ({ 0: u8(3), 1: u8(state), 11: f32(x, y, height) }));
  send(t + 0.012, 3, { 0: lights });
  send(t + 0.02, 9, {
    1: u8(0), 5: f32(LENGTH - 45 - s), 26: f64(...position), 27: f32(wrap(me[2])),
  });
});

// ── FSDLOG v2: checksummed records in Zstandard blocks. ──
records.sort((a, b) => a[0] - b[0]);
const blocks = new Map();
for (const [t, id, payload] of records) {
  // Only the APE's own messages are numbered.
  const count = () => Buffer.concat([u32(sequence), u32(0)]);
  const body = message(id === 200 ? { 1: u8(id), 2: payload } : { 0: count(), 1: u8(id), 2: payload, 3: count() });
  if (id !== 200) sequence++;
  const head = Buffer.alloc(14), source = Buffer.from(`zurich.mjs;brake=${state(t).brake ? 1 : 0}`);
  head.writeBigInt64LE(BigInt(START) * 1_000_000n + BigInt(round(t * 1000)) * 1_000_000n);
  head.writeUInt16LE(source.length, 8); head.writeUInt32LE(body.length, 10);
  const key = floor(t / 10);
  blocks.set(key, [...(blocks.get(key) ?? []), head, u32(crc32(Buffer.concat([head, source, body]))), source, body]);
}
const out = [Buffer.from("FSDLOG\0\x02", "latin1")];
for (const chunk of blocks.values()) {
  const plain = Buffer.concat(chunk);
  const packed = zstdCompressSync(plain, { pledgedSrcSize: plain.length, params: { [constants.ZSTD_c_compressionLevel]: 19, [constants.ZSTD_c_windowLog]: 22 } });
  out.push(u32(packed.length, plain.length, crc32(plain)), packed);
}
const file = Buffer.concat(out);
mkdirSync("public/examples", { recursive: true });
writeFileSync("public/examples/zurich.fsdv2", file);
console.log(`${LENGTH} m, ${END.toFixed(0)} s, ${records.length} messages, ${(file.length / 1024).toFixed(0)} KiB`);
