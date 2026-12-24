// zurich: writes public/examples/zurich.fsdv2, the website's demo. Nobody
// drove it: a simulated car follows public streets in Zurich's city centre
// (Dreikönigstrasse, Talstrasse, Quaibrücke, Bellevue, Utoquai) among
// invented traffic. No recorded data is involved. Format: docs/format.md.
import { mkdirSync, writeFileSync } from "node:fs";
import { constants, crc32, zstdCompressSync } from "node:zlib";
import { tmServer } from "./tm-server.mjs";

const { PI, abs, atan2, cos, exp, floor, hypot, max, min, round, sin, sqrt } = Math;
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
/** The mocked map: where each street starts in STREETS, RoadClass and lanes. */
const ROADS = [
  { from: 0, class: 6, lanes: 1 }, // Dreikönigstrasse
  { from: 8, class: 3, lanes: 2 }, // Talstrasse
  { from: 18, class: 2, lanes: 2, bridge: true }, // Quaibrücke
  { from: 22, class: 2, lanes: 2 }, // Bellevue
  { from: 25, class: 2, lanes: 2 }, // Utoquai
];
const START = Date.UTC(2026, 5, 15, 8, 30); // 10:30 in Zurich
const RADIUS = 6_371_000, RAD = PI / 180, LANE = 3.3;
const HZ = 20;

// ── Route: one point per metre in east/north metres, corners rounded. ──
const [LAT, LON] = STREETS[0].map((v) => v * RAD);
const line = STREETS.map(([lat, lon]) => [(lon * RAD - LON) * RADIUS * cos(LAT), (lat * RAD - LAT) * RADIUS]);
const raw = [];
for (let i = 1, carry = 0; i < line.length; i++) {
  const [a, b] = [line[i - 1], line[i]], d = hypot(b[0] - a[0], b[1] - a[1]);
  for (; carry < d; carry++) raw.push([0, 1].map((k) => a[k] + ((b[k] - a[k]) * carry) / d));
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
const bend = (s) => wrap(at(s + 3)[2] - at(s - 3)[2]) / 6;

// ── Driving: slow for bends, one red light before Bürkliplatz. ──
const STOP = 628, GO = 92; // metres along the route; seconds into the drive
const LIMIT = 45 / 3.6;
const allowed = Array.from({ length: LENGTH + 1 }, (_, s) => min(LIMIT, sqrt(1.7 / max(abs(bend(s)), 1e-4))));
const brakeFor = (ceiling, decel) => {
  const v = ceiling.slice();
  for (let i = v.length - 2; i >= 0; i--) v[i] = min(v[i], sqrt(v[i + 1] ** 2 + 2 * decel));
  return v;
};
const free = brakeFor(allowed.map((v, s) => (s >= LENGTH - 45 ? 0 : v)), 1.3);
const held = brakeFor(allowed.map((v, s) => (s >= STOP ? 0 : v)), 1.3);
const drive = [];
for (let t = 0, s = 2, v = 0, a = 0; ; t += 1 / HZ) {
  const plan = t < GO && s <= STOP ? held : free;
  const want = t < 1.5 ? 0 : plan[min(LENGTH, floor(s) + 1)];
  const next = max(0, min(v + 1.4 / HZ, max(want, v - 2.6 / HZ)));
  a += ((next - v) * HZ - a) * 0.2;
  v = next < 0.05 && want < 0.05 ? 0 : next;
  drive.push({ t, s, v, a });
  s += v / HZ;
  if (s > LENGTH - 47.5 && v < 0.3 && drive.at(-1).t > GO) {
    for (let k = 1; k <= 3 * HZ; k++) drive.push({ t: t + k / HZ, s, v: 0, a: 0 });
    break;
  }
  if (t > 400) throw Error(`The car never arrives: ${s.toFixed(0)} of ${LENGTH} m`);
}
const END = drive.at(-1).t;
const state = (t) => drive[max(0, min(drive.length - 1, round(t * HZ)))];

// ── Everyone else. ──
// Every class there is (ape::OBJECTS), and further down every StaticObjectType.
const SIZES = {
  1: [1.85, 1.45, 4.6], 17: [1.95, 1.68, 4.75], 8: [1.95, 1.75, 4.8], 3: [2, 1.84, 5.4], 2: [2.05, 2.4, 5.9], 4: [2.5, 3.4, 9.5], 9: [2.55, 3.1, 12],
  15: [1.95, 1.43, 4.95], 16: [1.85, 1.44, 4.7], 18: [1.92, 1.62, 4.75], 10: [2.05, 2.75, 5.9], 11: [1.92, 1.75, 4.6], 12: [2.5, 3.1, 9], 13: [2.5, 3.5, 7], 14: [2.45, 3.2, 6.6],
  24: [2.5, 3.5, 7], 25: [1.6, 2.2, 4.6], 23: [2.8, 4.1, 20], 27: [1.3, 1.8, 2.5], 0: [1.2, 1.1, 1.2],
  26: [2.4, 3.5, 18], 22: [2.4, 3.2, 7.5], 21: [1.3, 1.85, 2.4], 5: [0.85, 1.6, 2.1], 6: [0.6, 1.7, 1.8], 28: [0.6, 1.75, 1.1], 29: [0.9, 1.8, 0.8],
  7: [0.55, 1.74, 0.5], 30: [0.68, 1.35, 1.1], 31: [0.55, 1.05, 0.95], 19: [0.35, 0.85, 1.1], 20: [2, 1.4, 3.4],
};
const others = [];
const add = (kind, pose, lamps = 0) => others.push({ id: others.length + 1, kind, pose, lamps });
// A car ahead crosses before the light changes; another leads after it.
add(17, (t) => { const s = state(min(t + 4, END)).s; return t < 66 ? [...at(s + 16), 1] : null; });
add(1, (t) => { const s = 70 + state(t).s + 11 * sin(t / 19); return t > GO + 4 && s < LENGTH - 30 ? [...at(s, LANE), 1] : null; });
// Oncoming, in the lane left of our two.
for (let i = 0; i < 16; i++) {
  const kind = [1, 17, 8, 2, 3, 9, 5, 4, 11, 10, 13, 12, 24, 15, 18, 27][i], speed = 8.5 + (i % 3);
  add(kind, (t) => { const s = LENGTH - 4 - speed * (t - i * 11 + 28); return s > 4 && s < LENGTH - 4 ? [...at(s, 2 * LANE), -1] : null; });
}
// A tram meets us on Quaibrücke, in a gap between them.
add(26, (t) => { const s = 800 - 9.5 * (t - 106); return s > 700 && s < 1000 ? [...at(s, 2 * LANE), -1] : null; });
// A train beside the lake road.
add(23, (t) => { const s = 1270 - 9 * (t - 145); return s > 1000 && s < LENGTH - 15 ? [...at(s, 13), -1] : null; });
// Parked along Dreikönigstrasse and Talstrasse, the ambulance with its hazard lights on.
const PARKED = [1, 15, 8, 11, null, 17, 2, 10, 16, 24, 1, 3, 25, 18, 13, 17, 12, 1, 27, 2, 11, 1, 8, 10, 17, 1];
for (const [i, kind] of PARKED.entries()) {
  const s = 24 + i * 17.5;
  if (kind !== null && abs(bend(s)) < 0.004 && s < STOP - 40) add(kind, () => [...at(s, -3.15), 1], kind === 10 ? 6 : 0);
}
// People cross while the light is red, others walk along the lake.
for (let i = 0; i < 5; i++) add(7, (t) => {
  const left = -7 + 1.3 * (t - GO + 19 - i * 1.6);
  if (left < -7 || left > 10) return null;
  const [x, y, h] = at(STOP + 7.5 + 0.7 * (i % 3), left);
  return [x, y, h + PI / 2, 1];
});
/** `x` metres ahead of where we wait and `y` to the left. */
const across = (x, y, turn = 0) => { const [e, n, h] = at(STOP); return [e + x * cos(h) - y * sin(h), n + x * sin(h) + y * cos(h), h + turn]; };
/** Over the same crossing from second `from`, `speed` m/s, `ahead` metres past the stop. */
const cross = (kind, from, speed, ahead) => add(kind, (t) => {
  const left = 10 - speed * (t - from);
  if (left < -7 || left > 10) return null;
  const [x, y, h] = at(STOP + ahead, left);
  return [x, y, h - PI / 2, 1];
});
cross(30, 64, 1.1, 7.6);
cross(7, 67, 1.3, 9);
cross(31, 66.3, 1.3, 9);
cross(28, 74, 2.6, 7.4);
cross(29, 78, 2.2, 8.6);
cross(7, 78, 1.35, 7.4);
cross(19, 77.5, 1.35, 8.3);
// Along the lake too.
add(21, (t) => [...at(1290 - 2.5 * (t - 145), -5.2), -1]);
add(28, (t) => { const s = 1100 + 4 * (t - 130); return s > 1000 && s < LENGTH - 5 ? [...at(s, -5), 1] : null; });
// At the roadworks: a trailer, a skip, something the car can't name and a loader.
for (const [kind, s, left] of [[20, 661, -5], [0, 655, -4.6], [22, 671, -5]]) add(kind, () => [...at(s, left), 1]);
add(14, () => [...across(32, -5.5, 2.2), 1]);
for (let i = 0; i < 9; i++) add(7, (t) => [...at(min(LENGTH - 2, 640 + i * 62 + 1.25 * t * (i % 2 ? -1 : 1)), -5.4 - (i % 3) * 0.6), i % 2 ? -1 : 1]);
add(6, (t) => { const s = 560 + 4.6 * t; return s < LENGTH - 5 ? [...at(s, -2.9), 1] : null; });

// ── Everything that stands or is painted there. ──
const things = [];
/** `kind` is a StaticObjectType (assets/uisv-enums.json, Static.0), `turn` its heading against the road's, to the left. */
const put = (kind, s, left, { turn = 0, value = 0, height = 0 } = {}) => {
  const [x, y, h] = at(s, left);
  things.push({ id: things.length + 1, kind, value, height, pose: [x, y, h + turn] });
};
/** On a post beside the kerb. Speed signs count only at a plausible height. */
const sign = (kind, s, value, height = 2.2) => put(kind, s, -4.9, { value, height });
const row = (kind, from, to, step, left, o) => { for (let s = from; s <= to; s += step) put(kind, s, left, o); };
const SIDEWAYS = { turn: PI / 2 };
// Dreikönigstrasse: a delivery behind cones, bins, bollards, a garage, a gate and speed bumps.
sign(68, 50, 50);
put(41, 66, -4.8); put(41, 67.1, -4.8); put(42, 68.4, -4.8);
row(34, 86, 102, 4, -2.2); put(37, 92, -3.3); put(37, 96, -3.5);
row(45, 110, 140, 3, -4.4);
put(38, 158, -5, SIDEWAYS); put(40, 172, -5.2, SIDEWAYS);
sign(74, 180, 30); put(80, 196, 0); put(80, 196, 3.7);
sign(94, 240); sign(95, 420); sign(28, 446); put(30, 444, 0);
// All the zones and limits, some of them foreign.
sign(88, 80); sign(81, 108, 50); sign(72, 142, 30); sign(100, 210); sign(101, 270); sign(98, 300); sign(99, 330); sign(96, 360); sign(97, 390);
// Talstrasse: arrows, the stop line and the crossing.
put(31, 476, 0); put(32, 505, LANE); for (const s of [540, 590]) { put(49, s, 0); put(50, s, LANE); }
sign(69, 480); sign(73, 510, 30); sign(1, 540); sign(44, 570);
put(43, STOP + 5.4, 0); put(43, STOP + 5.4, LANE); sign(33, STOP + 6); put(29, STOP + 8.2, LANE / 2);
// Roadworks at Bürkliplatz, in full view from the red light.
sign(82, STOP + 13, 30); put(39, STOP + 16, -3);
for (let i = 0; i < 3; i++) put(34, STOP + 18 + 2.5 * i, -3.2 + 0.4 * i);
row(34, STOP + 26, STOP + 62, 4, -2.2); row(36, STOP + 28, STOP + 56, 1.15, -3.1, SIDEWAYS);
put(37, STOP + 19, -4.6); put(37, STOP + 22, -5.6); put(40, STOP + 64, -4.4);
sign(71, STOP + 80, 30);
// Quaibrücke, then bins, bollards and bicycles along the lake.
row(45, 736, 910, 6, -2.6);
sign(83, 745, 30); sign(84, 777, 50); sign(70, 809, 40); sign(75, 841, 40); sign(76, 873, 50, 4.6); sign(78, 905, 50);
sign(68, 985, 50);
row(63, 1010, 1430, 60, -2.8); row(45, 1040, 1420, 10, -4.3); row(41, 1065, 1420, 90, -4.8); sign(35, 1120); sign(77, 1200, 50);
sign(85, 1020, 25); sign(86, 1055, 25); sign(87, 1090, 35); sign(79, 1155, 30); sign(90, 1235); sign(91, 1270); sign(92, 1305); sign(93, 1340); sign(89, 1375);
// Every other marking, in the lane beside ours. The last one is just paint.
[46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 64, 65, 66].forEach((kind, i) => put(kind, 1000 + 16 * i, LANE));
put(67, 1325, -3.1); put(0, 1350, 0);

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
const mapService = tmServer(ROADS.map((r, i) => ({ ...r, limit: 50, line: STREETS.slice(r.from, (ROADS[i + 1]?.from ?? STREETS.length) + 1) })));
/** A reply as the recorder wraps it: docs/format.md § Map replies. */
const ask = (t, path, position) => {
  const body = mapService(path, position), name = Buffer.from(path);
  send(t, 200, { 0: vector(name.length, name), 1: vector(body.length, body) });
};
// The lights at the red light: [metres ahead of us, to the left, height, what they show from when on]. From afar the
// car sees first a light, then where it points, then its colour. White is for the tram, whose lamp takes turns.
const ours = (way) => [[0, `red ${way}`], [GO - 1.5, `amber ${way}`], [GO, `green ${way}`]];
const HEADS = [
  [5, -3.4, 3.2, ours("any")], [5, LANE * 2.5 + 1, 3.2, ours("any")], [23, -1.9, 3.6, ours("straight")],
  [23, -3.1, 3.6, [[0, "green right"], [68, "amber right"], [70, "red right"], [84, "amber right"], [85.5, "green right"]]],
  [23, 0.5, 3.6, [[0, "red left"], [70, "amber left"], [71.5, "green left"], [79, "amber left"], [81, "red left"]]],
  [23, -0.7, 3.6, [[0, "red u"], [76, "amber u"], [77.5, "green u"], [86, "amber u"], [88, "red u"]]],
  [23, -4.6, 3.6, [[0, "white straight"], [69, "white left"], [74, "white right"], [79, "white u"], [84, "white any"]]],
];
const [WAYS, COLOURS] = [["left", "straight", "right", "u", "any"], ["other", "red", "green", "amber", "white"]];
/** Each head as Furniture and Objects tell it. */
const heads = (t, s) => HEADS.flatMap(([ahead, left, height, shows]) => {
  const [colour, way] = shows.findLast(([from]) => t >= from)[1].split(" "), [x, y] = local(at(s), across(ahead, left));
  if (x < -10 || x > 95) return [];
  const known = x < 50 ? COLOURS.indexOf(colour) : 0;
  return [{ x, y, height, state: x > 75 ? 0 : known || 5, kind: x > 75 ? 2 : 3 + 5 * WAYS.indexOf(way) + known }];
});
/** A lane's centre and edges, as seen from the car. */
const lane = (me, s, left, ego, styles) => {
  const edge = (offset) => {
    const points = [];
    for (let d = -20; d <= 80; d += 8) {
      if (s + d < 0 || s + d > LENGTH) continue;
      const p = at(s + d, left + offset), [x, y] = local(me, p), h = p[2] - me[2];
      points.push(f32(x, cos(h), y, sin(h), 0, 0, 0));
    }
    return vector(points.length, Buffer.concat(points));
  };
  return { 3: edge(0), 4: edge(LANE / 2), 5: edge(-LANE / 2), 6: u8(ego), 9: u8(styles[0]), 10: u8(styles[1]) };
};
drive.forEach(({ t, s, v, a }, i) => {
  const me = at(s), k = bend(s + 1);
  const turning = [6, 12, 20, 28].map((d) => wrap(at(s + d)[2] - me[2])).reduce((x, y) => (abs(y) > abs(x) ? y : x));
  const vehicle = {
    0: u8(t < 1 || t > END - 1.5 ? 1 : 3), 1: f32(v * 3.6), 2: f32((-Math.atan(k * 2.875) * 12) / RAD), 5: u8(t > 1.2 && t < END - 1.5 ? 1 : 0),
    7: f32(a), 8: f32(-k * v * v), 11: Buffer.concat([u32(1), f32(me[0], me[1], wrap(me[2]))]), 14: f32(k * v),
  };
  if (abs(turning) > 0.75) vehicle[4] = u8(turning > 0 ? 1 : 2);
  send(t, 1, vehicle);
  const position = [LAT + me[1] / RADIUS, LON + me[0] / (RADIUS * cos(LAT))];
  // As often as the car's own computer asks.
  if (i % (2 * HZ) === 0) ask(t + 0.001, "/tm_server/probable_path", position.map((v) => v / RAD));
  if (i % HZ === 0) ask(t + 0.002, "/tm_server/getMapMatchResultProto", position.map((v) => v / RAD));
  if (i % 2) return;
  // Cars see about 100 m; the closest one ahead in lane is the lead.
  const seen = others.flatMap(({ id, kind, pose, lamps }) => {
    const p = pose(t);
    if (!p) return [];
    const [x, y] = local(me, p);
    if (x < -45 || x > 95 || abs(y) > 45) return [];
    const q = pose(t + 0.1), later = q ? local(at(state(t + 0.1).s), q) : [x, y];
    // UISV yaw increases clockwise.
    const yaw = -wrap(p[2] + (p[3] < 0 ? PI : 0) - me[2]);
    return [{ 0: u8(kind), 2: f32(x, y, 0, 0, 0, yaw), 3: f32(...SIZES[kind]), 4: f32((later[0] - x) * 10, (later[1] - y) * 10, 0, 0, 0, 0), 5: u16(id), ...(lamps && { 12: u8(lamps) }) }];
  });
  const fixed = things.flatMap(({ id, kind, value, height, pose }) => {
    const [x, y] = local(me, pose);
    // Unlike the tracks', this yaw increases to the left.
    return x < -30 || x > 90 || abs(y) > 25 ? [] : [{ 0: u16(kind), 2: f32(x, y, height, 0, 0, wrap(pose[2] - me[2])), 4: u32(id), 6: u32(value) }];
  });
  for (const { x, y, height, kind } of heads(t, s)) fixed.push({ 0: u16(kind), 2: f32(x, y, height, 0, 0, 0) });
  send(t + 0.004, 2, { 0: seen, 1: fixed, 4: f32(-1), 5: u32(65535) });
  // The plan: 40 points over the next three seconds. Plans expire after 150 ms.
  const ahead = [], timing = [];
  for (let n = 0; n < 40; n++) {
    const then = state(t + (n * 3) / 39), p = at(then.s), [x, y] = local(me, p), h = (wrap(p[2] - me[2]) + 2 * PI) % (2 * PI);
    ahead.push(i16(...[x, y, then.s - s, then.v, 0].map((c) => round(c * 100))));
    timing.push(i16(round((n * 3000) / 39), round(h * 1000), round(then.a * 100)));
  }
  send(t + 0.016, 23, { 3: u16(i / 2 + 1), 4: vector(40, Buffer.concat(ahead)), 14: vector(40, Buffer.concat(timing)) });
  if (i % 4) return;
  send(t + 0.008, 4, { 0: [lane(me, s, 0, 1, [6, 4]), lane(me, s, LANE, 0, [4, 6]), lane(me, s, 2 * LANE, 0, [4, 4])] });
  const lights = heads(t, s).map(({ x, y, height, state }) => ({ 0: u8(3), 1: u8(state), 11: f32(x, y, height) }));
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
  const head = Buffer.alloc(14), source = Buffer.from("zurich.mjs");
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
