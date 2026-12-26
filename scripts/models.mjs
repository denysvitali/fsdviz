// models: builds assets/models (`npm run models [-- name …]`; the output is
// committed).
// Vehicles start from Mint's CC0 models (https://mint.gg/free-3d-models),
// pinned by hash: scaled to size, wheels and doors cut free, blurred ends
// repainted and the mesh reduced. Police, ambulance, school bus, fire engine
// and garbage truck wear a livery over them. The cabin, the trailer, their
// bodywork, the loader, the sweeper and the pedestrian are made here. Car coordinates: metres, +X right, +Y up, -Z forward, wheels
// on Y 0. The renderer relies on
//   - node names for moving parts (viewer/src/render/wheels.rs),
//   - `extras.role` (viewer/src/render/material.rs): "shell" materials carry a
//     mask as their second texture, R paint, G glass, B lamp. Paint is white in
//     the base texture; the lens colour there says what a lamp is for
//     (`shell_light` in viewer/src/render/shaders/model.wgsl).
import { mkdirSync } from "node:fs";
import { MeshoptSimplifier } from "meshoptimizer";
import sharp from "sharp";
import { all, arches, beacon, both, centred, chevrons, equip, FIRE, GLOW, INK, LEMON, lightbar, machine, mirrors, number, ORANGE, prism, roofline, slab, tails, tinted, YELLOW } from "./models/bodywork.mjs";
import { glb, source } from "./models/glb.mjs";
import { blob, box, lathe, limb, loft, Mesh, mix, place, reduce, rotation, slice, sort } from "./models/mesh.mjs";
import { ALLOY, AMBER, box2, CLEAR, encode, GLASS, LAMP, lens, lettering, NONE, PAINT, paths, plate, poly, RED, RIM, skin, tag } from "./models/paint.mjs";

const { PI, cos, sin, hypot, abs } = Math;

/** Whether a point is in a tyre: `axles` are [z, radius], from |x| = `inner`. */
const tyres = (axles, inner, reach = 1.012) => ([x, y, z]) => axles.findIndex(([a, r]) => abs(x) > inner && hypot(z - a, y - r) < r * reach);

/** A road user: a body and its axles, ready to roll. */
async function vehicle(name, slug, sha256, spec) {
  const from = await source(slug, sha256);
  place(from, spec.length, spec.stretch);
  const { axles, inner, triangles = 8000 } = spec, at = tyres(axles, inner), round = tyres(axles, inner - 0.1, 1.05);
  const skins = { shell: await skin(from.mesh, from, { size: 1024, wrap: 0.25, ...spec, wheel: (p) => at(p) >= 0 }) };
  const parts = sort(from.mesh, (p, n, corners) => (corners.every((c) => round(c) >= 0) ? at(p) : -1)), share = triangles / (from.mesh.indices.length / 3);
  const cut = (mesh) => reduce(mesh, Math.round((mesh.indices.length / 3) * share));
  const nodes = [{ name: "Body", parts: [["shell", cut(parts[-1])]] }];
  axles.forEach(([z, r], i) => nodes.push({ name: `Axle_${i}`, translation: [0, r, z], parts: [["shell", cut(parts[i]).move([0, -r, -z])]] }));
  if (spec.finish) await spec.finish(nodes, skins);
  glb(name, centred(nodes), skins, true);
}

/** Seam lines on the flank: vertical at each z, from `y0` to `y1`. */
const seams = (y0, y1, ...zs) => zs.map((z) => [box2(z - 0.004, y0, z + 0.004, y1), "#15171a", NONE]);
const handles = (y, ...zs) => zs.map((z) => [box2(z, y - 0.012, z + 0.2, y + 0.012, 0.012), "#9aa0a8", PAINT]);
const line = (x0, y0, x1, y1) => [box2(x0, y0, x1, y1), "#1b1d21", NONE];
const white = (d) => [d, "#fff", PAINT];
/** Clean metal from `y0` to `y1` under a new rear end. */
const blank = (y0, y1) => white(box2(-0.1, y0, 1.4, y1));
/** A rear lamp: brake light above, indicator outside, reverse light inside. */
const tail = (x0, x1, y0, y1) => {
  const e = 0.012, mid = mix(y0, y1, 0.46), at = (t) => mix(x0, x1, t);
  return lens(box2(x0, y0, x1, y1, 0.02), [box2(x0 + e, mid + e / 2, x1, y1 - e, 0.008), RED],
    [box2(at(0.52), y0 + e, x1, mid - e / 2, 0.006), AMBER], [box2(x0 + e, y0 + e, at(0.46), mid - e / 2, 0.006), CLEAR]);
};
/** The same standing up, for pickups, vans and buses. */
const tower = (x0, x1, y0, y1) => {
  const e = 0.012, at = (t) => mix(y0, y1, t);
  return lens(box2(x0, y0, x1, y1, 0.02), [box2(x0 + e, at(0.5), x1, y1 - e, 0.01), RED],
    [box2(x0 + e, at(0.24), x1, at(0.46), 0.01), AMBER], [box2(x0 + e, y0 + e, x1, at(0.2), 0.01), CLEAR]);
};

/** A box trailer on three axles behind the tractor. */
async function trailer(nodes, skins) {
  const [w, y0, y1, z0, z1] = [1.275, 1.14, 3.86, -4.28, 7.1], ahead = -4.1;
  for (const n of nodes) {
    if (n.translation) n.translation[2] += ahead;
    else for (const [, m] of n.parts) m.move([0, 0, ahead]);
  }
  // Atlas, in 1024ths: the flank on top, then the doors, plain dark and white.
  const flank = ([, y, z]) => [(4 + (1016 * (z - z0)) / (z1 - z0)) / 1024, (252 - (248 * (y - y0)) / (y1 - y0)) / 1024];
  const doors = ([x, y]) => [(4 + (376 * (x + w)) / (2 * w)) / 1024, (668 - (400 * (y - y0)) / (y1 - y0)) / 1024];
  const [dark, plain] = [() => [0.9, 0.9], () => [0.6, 0.6]];
  const load = box([-w, y0, z0], [w, y1, z1]);
  load.uvs = load.positions.map((p, i) => (abs(load.normals[i][0]) > 0.5 ? flank(p) : load.normals[i][2] > 0.5 ? doors(p) : plain()));
  for (const beam of [box([-0.5, 0.86, -3.6], [0.5, y0, 6.9], dark), box([-1.2, 0.5, 6.95], [1.2, 0.64, 7.05], dark),
    box([-1.1, 0.42, 2.5], [1.1, y0, 2.6], dark), box([-0.62, 0.5, 6.9], [-0.54, y0, 7], dark), box([0.54, 0.5, 6.9], [0.62, y0, 7], dark),
    box([-1.2, 0.86, 6.98], [1.2, y0, 7.08], (p) => [(404 + (200 * (p[0] + 1.2)) / 2.4) / 1024, (318 - (40 * (p[1] - 0.86)) / 0.28) / 1024])]) load.append(beam);
  for (const side of [-1, 1]) load.append(box([side * 1.2 - 0.03, 0.55, -0.6], [side * 1.2 + 0.03, 1, 2.6], dark));
  const [, , { parts: [[, tyre]], translation: [, r] }] = nodes;
  for (const z of [3.5, 4.8, 6.1]) nodes.push({ name: `Axle_${nodes.length - 1}`, translation: [0, r, z], parts: [["shell", Object.assign(new Mesh(), tyre)]] });
  nodes[0].parts.push(["trailer", load]);
  const bars = Array.from({ length: 22 }, (_, i) => `<rect x="${6 + i * 46.3}" y="4" width="1.6" height="238" fill="#b6babe"/>`).join("");
  const tape = Array.from({ length: 34 }, (_, i) => `<rect x="${4 + i * 30}" y="243" width="22" height="4" fill="${i % 2 ? "#d9d9d2" : "#b3261f"}"/>`).join("");
  const rods = [70, 150, 234, 314].map((x) => `<rect x="${x - 2}" y="280" width="4" height="376" fill="#878d94"/>${[330, 470, 600].map((y) => `<rect x="${x - 6}" y="${y}" width="12" height="7" fill="#5c6269"/>`).join("")}`).join("");
  const cluster = (k) => [[404, "#c4141c", 26], [432, "#c9761a", 14], [448, "#c9ced6", 10]].map(([x, c, n]) => `<rect x="${k ? 1008 - x - n : x + 2}" y="288" width="${n - 2}" height="20" fill="${c}"/>`).join("");
  const art = (body) => sharp(Buffer.from(`<svg xmlns="http://www.w3.org/2000/svg" width="1024" height="1024">${body}</svg>`)).removeAlpha().raw().toBuffer();
  skins.trailer = await encode(
    await art(`<rect width="1024" height="1024" fill="#d3d6d9"/>${bars}<rect y="0" width="1024" height="6" fill="#8b9096"/><rect y="248" width="1024" height="8" fill="#6c7177"/>${tape}
      <rect y="262" width="384" height="412" fill="#7f858c"/><rect x="14" y="276" width="176" height="384" fill="#d8dbde"/><rect x="194" y="276" width="176" height="384" fill="#d8dbde"/>${rods}
      <rect x="388" y="262" width="240" height="66" fill="#1b1d20"/>${cluster(0)}${cluster(1)}<g transform="translate(504 295) scale(1 -1) scale(90)">${paths(tag(0, 0), 1)}</g><rect x="760" y="760" width="264" height="264" fill="#1d1f22"/>`),
    await art(`<rect width="1024" height="1024" fill="#000"/><g>${(cluster(0) + cluster(1)).replace(/fill="[^"]*"/g, 'fill="#00f"')}</g>`), 1024);
}
/** Lockers behind roller shutters and a ladder, on a lorry's chassis. */
const pumper = equip((uv, nodes) => {
  const [w, y0, y1, z0, z1] = [1.25, 0.96, 3.05, -0.32, 3.75];
  const body = slab([-w, y0, z0], [w, y1, z1], ([x, y, z], n) => (abs(n[0]) > 0.5 ? uv.lockers(n[0] > 0 ? z1 - z : z - z0, y - y0) : n[2] > 0.5 ? uv.tailgate(x + w, y - y0) : n[1] > 0.5 ? uv.steel() : uv.fire()));
  const rung = (z) => slab([-0.68, y1 + 0.2, z], [-0.12, y1 + 0.24, z + 0.05], uv.white), top = roofline(nodes, -1.9);
  return [body, slab([-1.1, 0.5, 2.7], [1.1, y0, z1 - 0.05], uv.dark), ...tails(uv, 1.05, 1.02, z1),
    ...[-0.7, -0.14].map((x) => slab([x, y1 + 0.12, z0 + 0.1], [x + 0.06, y1 + 0.26, z1 + 0.15], uv.white)), ...Array.from({ length: 12 }, (_, i) => rung(z0 + 0.3 + i * 0.33)),
    slab([0.15, y1, 0.4], [1.05, y1 + 0.3, 2.9], uv.fire), ...mirrors(uv, 1.25, 2.5, -2.74), ...lightbar(uv, 0.95, top - 0.03, -1.95), ...both((side) => beacon(uv, side * 1.05, y1, z1 - 0.2, "blue"))];
}, {
  lockers: [4.07, 2.09, [[box2(0, 0, 4.07, 2.09), FIRE, PAINT], [box2(0, 0.02, 4.07, 0.18), GLOW, PAINT], [box2(0, 0.2, 4.07, 0.23), "#e9ebec", PAINT], ...lettering("FEUERWEHR", 0.2, "#f4f5f5", 2.04, 1.94).shapes,
    ...[0.12, 1.46, 2.8].flatMap((z) => [[box2(z, 0.28, z + 1.18, 1.78), "#a9b0b6", NONE], ...Array.from({ length: 14 }, (_, i) => [box2(z, 0.36 + i * 0.1, z + 1.18, 0.372 + i * 0.1), "#7d848b", NONE]), [box2(z + 0.4, 0.31, z + 0.78, 0.35), "#22252a", NONE]])]],
  tailgate: [2.5, 2.09, [[box2(0, 0, 2.5, 2.09), FIRE, PAINT], ...chevrons(0, 2.09, LEMON, 0.4, 2.5), [box2(0.55, 0.42, 1.95, 2.0), FIRE, PAINT], [box2(0.65, 0.5, 1.85, 1.92), "#a9b0b6", NONE],
    ...Array.from({ length: 13 }, (_, i) => [box2(0.65, 0.6 + i * 0.1, 1.85, 0.612 + i * 0.1), "#7d848b", NONE]), ...tag(1.25, 0.175)]],
});

/** A press body with its loading hopper behind. */
const compactor = equip((uv, nodes) => {
  const [y0, z0, z1] = [0.98, -0.32, 2.45], side = ([, y, z], n) => (abs(n[0]) > 0.5 ? uv.press(z - z0, y - y0) : uv.orange());
  return [prism([[z0, y0], [z1, y0], [z1, 3.4], [z1 - 0.2, 3.5], [z0 + 0.25, 3.5], [z0, 3.3]], 1.25, side),
    prism([[z1, 0.8], [3.55, 0.8], [3.95, 1.3], [3.75, 2.05], [3.05, 3.4], [z1, 3.4]], 1.2, ([x, y], n) => (n[2] > 0.3 ? uv.hatch(x + 1.2, y - 0.8) : uv.rust())),
    prism([[3.9, 1.32], [3.99, 1.34], [3.79, 2.07], [3.7, 2.05]], 1.02, uv.dark), slab([-1.2, 1.18, 3.8], [1.2, 1.3, 4.02], uv.steel),
    ...both((s) => [prism([[3.1, 3.42], [3.2, 3.45], [3.95, 2.0], [3.84, 1.95]], 0.05, uv.steel, s * 1.12), slab([s * 1.14 - 0.05, 1.3, 3.85], [s * 1.14 + 0.05, 2.1, 3.95], uv.fire), beacon(uv, s * 1.0, 3.4, 2.75)]),
    slab([-1.1, 0.5, 2.7], [1.1, 0.8, 3.45], uv.dark), ...tails(uv, 0.95, 0.84, 3.62), number(uv, 0.92, 3.64), ...mirrors(uv, 1.25, 2.5, -2.74), beacon(uv, 0, roofline(nodes, -1.9) - 0.02, -1.95)];
}, {
  hatch: [2.4, 2.6, [[box2(0, 0, 2.4, 2.6), "#e9ebec", PAINT], ...chevrons(0, 2.6, RED, 0.4, 2.4), [box2(0.26, 0, 2.14, 2.6), "#cf5a0d", PAINT],
    ...[1.36, 1.66, 1.96, 2.26].map((y) => [box2(0.36, y, 2.04, y + 0.07), "#a5470a", PAINT]), [box2(0.26, 2.48, 2.14, 2.5), "#1d1f22", NONE], [box2(1.12, 1.4, 1.28, 2.4), "#a5470a", PAINT]]],
  press: [2.77, 2.52, [[box2(0, 0, 2.77, 2.52), ORANGE, PAINT], ...[0.3, 0.85, 1.4, 1.95, 2.5].map((z) => [box2(z, 0, z + 0.1, 2.52), "#cf5a0d", PAINT]), [box2(0, 0.95, 2.77, 1.25), "#e9ebec", PAINT], [box2(0, 0, 2.77, 0.12), "#1d1f22", NONE]]] });

/** A cab: painted below, glass all round between thin pillars, a roof. */
const cab = (uv, colour, half, floor, [a, b], [c, d], glass, roof) => [
  prism([[a, floor], [b, floor], [b, glass], [a, glass]], half, uv[colour]), prism([[a, glass], [b, glass], [d, roof], [c, roof]], half - 0.02, uv.glass),
  prism([[c - 0.06, roof], [d + 0.05, roof], [d + 0.03, roof + 0.1], [c - 0.02, roof + 0.1]], half + 0.03, uv[colour]),
  ...both((s) => [[a, c], [b, d]].map(([low, high]) => prism([[low - 0.03, glass], [low + 0.04, glass], [high + 0.04, roof], [high - 0.03, roof]], 0.035, uv[colour], s * (half - 0.03))))];

/** An articulated wheel loader, its bucket low. */
const loader = () => machine("construction", [[-1.35, 0.72, 0.93, 0.52, "yellow"], [1.4, 0.72, 0.93, 0.52, "yellow"]], (uv) => [
  prism([[0.4, 0.8], [2.65, 0.8], [2.75, 1.3], [2.5, 2.0], [0.4, 2.15]], 0.74, uv.yellow), slab([-0.72, 0.62, 2.6], [0.72, 1.25, 2.85], uv.dark), slab([-0.55, 1.35, 2.55], [0.55, 1.8, 2.7], uv.dark),
  prism([[-1.9, 0.62], [0.45, 0.62], [0.45, 1.25], [-1.55, 1.25]], 0.46, uv.yellow), ...cab(uv, "yellow", 0.7, 1.2, [-0.75, 0.6], [-0.55, 0.5], 1.72, 3.0),
  ...both((s) => [
    slab([s * 0.95 - 0.27, 1.5, 0.62], [s * 0.95 + 0.27, 1.58, 2.15], uv.yellow), slab([s * 0.95 - 0.27, 1.48, -2.05], [s * 0.95 + 0.27, 1.56, -0.65], uv.yellow),
    prism([[-0.55, 1.75], [-0.35, 1.5], [-2.55, 0.5], [-2.75, 0.78]], 0.07, uv.yellow, s * 0.52), prism([[-0.8, 1.25], [-0.75, 1.15], [-2.1, 0.82], [-2.1, 0.94]], 0.05, uv.steel, s * 0.36),
    prism([[-3.65, 0.16], [-2.62, 0.16], [-2.42, 1.0], [-2.62, 1.08]], 0.03, uv.steel, s * 1.2), beacon(uv, s * 0.5, 3.1, 0.3),
    slab([s * 0.45 - 0.08, 2.72, -0.72], [s * 0.45 + 0.08, 2.86, -0.62], uv.beam)]),
  prism([[-3.7, 0.12], [-2.6, 0.12], [-2.6, 0.22], [-3.65, 0.17]], 1.22, uv.steel), prism([[-2.66, 0.14], [-2.55, 0.14], [-2.35, 1.05], [-2.45, 1.1]], 1.22, uv.steel),
  slab([0.4, 2.05, 1.5], [0.5, 2.75, 1.6], uv.dark), ...tails(uv, 0.62, 1.3, 2.72, 0.7), number(uv, 1.05, 2.87), ...mirrors(uv, 0.7, 2.8, -0.62, 0.36),
]);

/** A compact sweeper: glass cab, brushes ahead of it, the hopper behind. */
const sweeper = () => machine("sweeper", [[-0.95, 0.34, 0.6, 0.24, "white"], [1.3, 0.34, 0.6, 0.24, "white"]], (uv) => [
  slab([-0.5, 0.26, -1.75], [0.5, 0.5, 1.95], uv.dark), ...cab(uv, "orange", 0.74, 0.44, [-1.98, -0.5], [-1.6, -0.55], 1.02, 1.98),
  prism([[-0.46, 0.5], [2.0, 0.5], [2.2, 0.95], [1.85, 2.02], [-0.46, 2.02]], 0.75, ([x, y, z], n) => (abs(n[0]) > 0.5 ? uv.hopper(z + 0.46, y - 0.5) : n[2] > 0.2 ? uv.hatch(x + 0.75, y - 0.5) : uv.orange())),
  ...arches(uv, 0.7, -0.95, 0.34), ...arches(uv, 0.7, 1.3, 0.34), ...mirrors(uv, 0.74, 1.78, -1.8, 0.34), slab([-0.44, 0.56, -2.0], [0.44, 0.7, -1.96], uv.dark), tinted(limb([-0.34, 1.05, -2.0], [0.2, 1.5, -1.84], 0.012, 0.012, 6), uv.dark),
  slab([-0.5, 0.95, 2.0], [0.5, 1.45, 2.14], uv.dark), slab([-0.7, 0.36, 1.95], [0.7, 0.52, 2.12], uv.dark),
  ...both((s) => {
    const up = ([a, b, c]) => [-b, a, c], brush = [[0, 0, 0.4, 0.1, 0.34, "tyre"], [0.1, 0, 0.2, 0.17, 0.12, "orange"]].map(([a, , r, b, q, colour]) => tinted(lathe([[a, 0], [a, r], [b, q], [b, 0]], 22), uv[colour]));
    return [...brush.map((m) => { m.positions = m.positions.map(up); m.normals = m.normals.map(up); return m.move([s * 0.58, 0.02, -2.0]); }),
      tinted(limb([s * 0.35, 0.5, -1.7], [s * 0.58, 0.2, -2.0], 0.04, 0.04), uv.steel), slab([s * 0.52 - 0.1, 0.76, -2.02], [s * 0.52 + 0.1, 0.88, -1.97], uv.beam), beacon(uv, s * 0.5, 2.06, -0.75),
      ...[-1.84, -0.64].map((z) => slab([s * 0.74 - 0.004, 0.5, z], [s * 0.74 + 0.004, 1.02, z + 0.014], uv.dark)), slab([s * 0.745 - 0.012, 0.9, -0.88], [s * 0.745 + 0.012, 0.93, -0.7], uv.steel)];
  }),
  tinted(limb([0.45, 1.9, -0.4], [0.45, 2.1, 0.9], 0.09, 0.09), uv.dark), ...tails(uv, 0.62, 0.56, 2.06, 0.75), number(uv, 0.66, 2.14),
], {
  hatch: [1.5, 1.54, [[box2(0, 0, 1.5, 1.54), "#e9ebec", PAINT], ...chevrons(0, 1.54, RED, 0.3, 1.5), [box2(0.17, 0, 1.33, 1.54), ORANGE, PAINT], ...[0.17, 1.32].map((x) => [box2(x, 0, x + 0.01, 1.54), "#1d1f22", NONE]),
    [box2(0.3, 1.1, 1.2, 1.42, 0.03), "#c9550b", PAINT], [box2(0.62, 1.0, 0.88, 1.04, 0.01), "#22252a", NONE]]],
  hopper: [2.7, 1.54, [[box2(0, 0, 2.7, 1.54), ORANGE, PAINT], [box2(0, 0.62, 2.7, 0.88), "#e9ebec", PAINT], [box2(0, 0, 2.7, 0.1), "#1d1f22", NONE], [box2(0.35, 1.05, 1.1, 1.4), "#2a2d31", NONE],
  ...Array.from({ length: 6 }, (_, i) => [box2(0.38, 1.09 + i * 0.05, 1.07, 1.11 + i * 0.05), "#4a4f55", NONE])]] });

/** The recording car: wheels steer and roll, closed panels hinge. */
async function car() {
  const from = await source("white-electric-car", "634660c99a462cb12bf3bb76792ded4ee863b88ee2081dc066be5271ac5cee83");
  place(from, 4.75, [0.95, 1]);
  const [cowl, pillar, latch, sill] = [-0.86, 0.2, 1.02, 0.24], [hoodX, hoodZ0, hoodZ1] = [0.78, -2.08, -1.17], [lidX, lidZ, lidY] = [0.72, 0.95, 0.8];
  const port = { z0: 1.84, z1: 2, y0: 0.72, y1: 0.86 }, axles = [[-1.501, 0.375], [1.432, 0.375]];
  const tyre = tyres(axles, 0.62), shoulder = [([, y, z]) => y - 1 - (z + 0.86) * 0.68, ([, y]) => y - 1.355, ([, y, z]) => y - 1.355 + (z - 0.5) * 0.155];
  const skins = { shell: await skin(from.mesh, from, {
    size: 2048, paint: [215, 219, 224], belt: () => 0.99, wrap: 0.42, wheel: (p) => tyre(p) >= 0,
    back: [
      blank(0.3, 1.03), [box2(-0.1, 0.28, 0.66, 0.4, 0.05), "#17191c", NONE], line(-0.1, 0.62, 1.4, 0.628), line(-0.1, lidY - 0.004, lidX, lidY + 0.004), line(lidX - 0.004, lidY, lidX + 0.004, 1.03),
      ...plate(0.71), ...lens(box2(-0.1, 0.862, 1.2, 0.96, 0), [box2(-0.1, 0.925, 1.2, 0.948), RED], [box2(0.58, 0.874, 1.2, 0.915), RED], [box2(0.6, 0.884, 0.78, 0.905, 0.008), AMBER]),
      ...lens(box2(0.42, 0.45, 0.64, 0.5, 0.02), [box2(0.43, 0.46, 0.63, 0.49, 0.015), CLEAR]), ...lens(box2(-0.1, 1.062, 0.2, 1.088), [box2(-0.1, 1.066, 0.19, 1.084), RED]),
    ],
    front: [
      white(box2(0.22, 0.34, 0.78, 0.58)), ...lens(poly([0.46, 0.632], [0.9, 0.655], [0.92, 0.725], [0.46, 0.688]),
        [poly([0.47, 0.67], [0.91, 0.702], [0.915, 0.718], [0.47, 0.684]), CLEAR], [box2(0.56, 0.644, 0.65, 0.668, 0.006), CLEAR], [box2(0.7, 0.652, 0.79, 0.678, 0.006), CLEAR]),
      [box2(-0.1, 0.664, 0.47, 0.68), CLEAR, LAMP],
    ],
    side: [white(box2(1.85, 0.865, 2.4, 0.99)), ...seams(sill, 1, cowl, pillar), ...seams(sill, 1.27, latch), [box2(cowl, sill - 0.004, latch, sill + 0.004), "#15171a", NONE], ...handles(0.87, -0.04, 0.78),
      [`${box2(port.z0, port.y0, port.z1, port.y1, 0.02)}${box2(port.z0 + 0.006, port.y0 + 0.006, port.z1 - 0.006, port.y1 - 0.006, 0.016).replace("M", " M")}`, "#8d9299", PAINT]],
    top: [line(hoodX - 0.004, hoodZ0, hoodX + 0.004, hoodZ1), line(-0.1, hoodZ1 - 0.004, hoodX, hoodZ1 + 0.004), line(-0.1, hoodZ0 - 0.004, hoodX, hoodZ0 + 0.004), line(lidX - 0.004, 1.5, lidX + 0.004, 2.35), line(-0.1, lidZ - 0.003, 0.5, lidZ + 0.003)],
  }) };
  let mesh = from.mesh;
  const flank = ([x, y, z]) => abs(x) > 0.5 && y > 0.2 && z > -1.1 && z < 1.12, wing = ([, y, z]) => y > 0.6 && z < -1, tailgate = ([, y, z]) => z > 0.9 && y > 0.7;
  for (const z of [cowl, pillar, latch]) mesh = slice(mesh, (p) => p[2] - z, flank);
  mesh = slice(mesh, (p) => p[1] - sill, flank);
  for (const f of shoulder) mesh = slice(mesh, f, flank);
  for (const z of [hoodZ0, hoodZ1]) mesh = slice(mesh, (p) => p[2] - z, wing);
  for (const x of [-1, 1]) mesh = slice(slice(mesh, (p) => p[0] - x * hoodX, wing), (p) => p[0] - x * lidX, tailgate);
  mesh = slice(slice(mesh, (p) => p[2] - lidZ, tailgate), (p) => p[1] - lidY, tailgate);
  const filler = ([x, y, z]) => x < -0.7 && z > 1.7 && z < 2.1 && y > 0.65 && y < 0.95;
  for (const z of [port.z0, port.z1]) mesh = slice(mesh, (p) => p[2] - z, filler);
  for (const y of [port.y0, port.y1]) mesh = slice(mesh, (p) => p[1] - y, filler);
  const corner = (x, i) => `${x < 0 ? "L" : "R"}${i ? "R" : "F"}`;
  const round = tyres(axles, 0.5, 1.05);
  const parts = sort(mesh, ([x, y, z], n, corners) => {
    const wheel = tyre([x, y, z]);
    if (wheel >= 0 && corners.every((p) => round(p) >= 0)) return `Wheel_${{ LF: "LF", RF: "RF", LR: "LR", RR: "RR" }[corner(x, wheel)]}`;
    if (filler([x, y, z]) && z > port.z0 && z < port.z1 && y > port.y0 && y < port.y1) return "Charge";
    if (abs(x) > 0.5 && z > cowl && z < latch && y > sill && shoulder.every((f) => f([x, y, z]) < 0)) return `Door_${corner(x, z > pillar)}`;
    if (abs(x) < hoodX && z > hoodZ0 && z < hoodZ1 && y > 0.6 && n[1] > 0.2) return "Hood";
    if (abs(x) < lidX && z > lidZ && y > lidY && (n[1] > 0.2 || z > 2) && abs(n[0]) < 0.75) return "Trunk";
    return "Body";
  });
  const hinge = (name, pivot, turnBy, list) => ({
    name, translation: pivot, extras: { open: { matrix: [...turnBy, ...pivot, 1] } },
    parts: list.map(([k, m]) => [k, m.compact().move(pivot.map((v) => -v))]),
  });
  // Mirrors take plain texels: paint from the bonnet, black from the floor.
  const texel = (score) => mesh.uvs[mesh.positions.reduce((best, p, i) => (score(p) < score(mesh.positions[best]) ? i : best), 0)];
  const [painted, black] = [texel(([x, y, z]) => hypot(x - 0.3, y - 0.9, z + 1.6)), texel(([x, y, z]) => hypot(x, y - 0.15, z))];
  const dye = (m, uv) => { m.uvs = m.uvs.map(() => uv); return m; };
  const doors = [["LF", -1, 0], ["RF", 1, 0], ["LR", -1, 1], ["RR", 1, 1]].map(([id, side, i]) => {
    const panel = parts[`Door_${id}`], card = sort(panel, ([, y]) => (y < 0.98 ? "low" : "glass")).low;
    card.positions = card.positions.map(([x, y, z]) => [x - side * 0.05, y, z]);
    if (!i) panel.append(dye(blob([side * 0.95, 1.03, -0.68], [0.1, 0.06, 0.07], 0.7), painted)).append(dye(limb([side * 0.76, 0.99, -0.68], [side * 0.92, 1.01, -0.67], 0.03, 0.025), black));
    return hinge(`Door_${id}_Spatial`, [side * 0.92, 0.6, i ? pillar : cowl], rotation("y", side * 1.12), [["shell", panel], ["cabin", card]]);
  });
  const wheels = ["LF", "RF", "LR", "RR"].map((id) => {
    const [z, r] = axles[+(id[1] === "R")], at = [id[0] === "L" ? -0.82 : 0.82, r, z];
    return { name: `Wheel_${id}`, translation: at, parts: [["shell", parts[`Wheel_${id}`].compact().move(at.map((v) => -v))]] };
  });
  const ring = lathe(Array.from({ length: 11 }, (_, i) => [0.014 * sin((2 * PI * i) / 10), 0.175 + 0.014 * cos((2 * PI * i) / 10)]), 28)
    .append(blob([0, 0, 0], [0.025, 0.055, 0.07], 0.7, 10, 6)).append(box([-0.008, -0.018, -0.17], [0.008, 0.018, 0.17]));
  // The column's local +X points forward and slightly down.
  const [c, k] = [cos(0.42), sin(0.42)];
  const steering = { name: "Steering_Wheel_Spatial", matrix: [0, -k, -c, 0, 0, c, -k, 0, 1, 0, 0, 0, -0.37, 0.9, -0.36, 1], parts: [["cabin", ring]] };
  const seat = (x, z) => blob([x, 0.5, z], [0.25, 0.09, 0.26], 0.55).append(limb([x - 0.1, 0.55, z + 0.24], [x - 0.09, 1.04, z + 0.42], 0.1, 0.075))
    .append(limb([x + 0.1, 0.55, z + 0.24], [x + 0.09, 1.04, z + 0.42], 0.1, 0.075)).append(blob([x, 1.15, z + 0.45], [0.12, 0.08, 0.05], 0.7));
  const interior = box([-0.74, 0.28, -0.95], [0.74, 0.32, 1.9]).append(blob([0, 0.84, -0.78], [0.76, 0.1, 0.26], 0.5))
    .append(box([-0.13, 0.32, -0.7], [0.13, 0.6, 0.45])).append(box([-0.2, 0.93, -0.55], [0.2, 1.12, -0.53]))
    .append(box([-0.72, 0.42, -2.02], [0.72, 0.46, -1.1])).append(box([-0.68, 0.32, 1.3], [0.68, 0.62, 2.15]));
  const seats = seat(-0.37, -0.02).append(seat(0.37, -0.02)).append(blob([0, 0.5, 0.9], [0.66, 0.1, 0.27], 0.45)).append(blob([0, 0.8, 1.2], [0.66, 0.27, 0.09], 0.45));
  glb("car", [
    { name: "Body", parts: [["shell", parts.Body]] },
    { name: "Interior", parts: [["cabin", interior], ["seat", seats]] },
    steering, ...wheels, ...doors,
    hinge("Hood_Spatial", [0, 0.95, hoodZ1], rotation("x", 0.95), [["shell", parts.Hood]]),
    hinge("Trunk_Spatial", [0, 1.36, lidZ], rotation("x", -0.95), [["shell", parts.Trunk]]),
    hinge("Charge_Cap_Spatial", [-0.9, 0.79, port.z0], rotation("y", -1.5), [["shell", parts.Charge]]),
  ], skins);
}

/** Mid-stride, no deeper than the boxes the car reports. The renderer dresses it (`pedestrian`). */
function pedestrian() {
  const parts = Object.fromEntries(["shoes", "trousers", "jacket", "skin", "hair"].map((name) => [name, []]));
  const [front, back] = [-1, 1];
  // Knee and ankle: the left leg lands on its heel, the right one pushes off.
  for (const [side, knee, ankle, pitch] of [[front, [-0.092, 0.5, -0.1], [-0.09, 0.115, -0.125], 0.16], [back, [0.092, 0.51, -0.015], [0.09, 0.165, 0.2], -0.42]]) {
    const x = side * 0.082, between = (a, b, t) => a.map((v, i) => mix(v, b[i], t)), hip = [x, 0.86, 0];
    parts.trousers.push(loft([[[ankle[0], ankle[1] - 0.045, ankle[2] + 0.005], 0.05, 0.062], [between(ankle, knee, 0.12), 0.051, 0.062], [between(ankle, knee, 0.6), 0.06, 0.07],
      [[knee[0], knee[1] - 0.02, knee[2] - 0.004], 0.06, 0.068], [[knee[0], knee[1] + 0.05, knee[2]], 0.063, 0.071], [between(knee, hip, 0.6), 0.079, 0.088], [hip, 0.082, 0.1], [[x, 0.93, 0], 0.075, 0.095]]));
    // From heel to toe about the ankle, then tilted.
    const [c, s] = [cos(pitch), sin(pitch)];
    for (const [low, high, wide] of [[-0.112, -0.086, 0.004], [-0.09, 0, 0]]) {
      const sole = high < -0.05, tops = [-0.055, -0.03, 0.0, -0.005, -0.045, -0.058, -0.072];
      const shoe = loft([[0.075, 0.026], [0.062, 0.036], [0.02, 0.038], [-0.05, 0.04], [-0.11, 0.046], [-0.16, 0.042], [-0.19, 0.022]].map(([z, half], i) => {
        const top = sole ? high : tops[i];
        return [[0, (low + top) / 2, z], half + wide, (top - low) / 2];
      }).reverse(), 12, false);
      shoe.positions = shoe.positions.map(([a, y, z]) => [ankle[0] + a, ankle[1] + y * c - z * s, ankle[2] + y * s + z * c]);
      parts.shoes.push(shoe);
    }
    // The arm swings against the leg.
    const swing = -side, elbow = [side * 0.232, 1.14, 0.02 + swing * 0.035], wrist = [side * 0.236, 0.895, swing * 0.13 - 0.03];
    parts.jacket.push(loft([[wrist, 0.036, 0.04], [between(wrist, elbow, 0.1), 0.038, 0.042], [between(wrist, elbow, 0.75), 0.045, 0.051], [elbow, 0.046, 0.053], [between(elbow, [side * 0.19, 1.39, 0], 0.5), 0.05, 0.059],
      [[side * 0.184, 1.35, 0], 0.058, 0.07], [[side * 0.168, 1.4, 0.002], 0.054, 0.066], [[side * 0.148, 1.432, 0.005], 0.042, 0.052], [[side * 0.13, 1.445, 0.006], 0.02, 0.026]], 12));
    const hand = (y, z) => [side * 0.238, wrist[1] - y, wrist[2] - swing * -0.04 * (y / 0.18) - z];
    parts.skin.push(loft([[hand(0.18, 0.012), 0.009, 0.016], [hand(0.16, 0.012), 0.014, 0.03], [hand(0.1, 0.008), 0.018, 0.04], [hand(0.05, 0.004), 0.02, 0.036], [hand(-0.01, 0), 0.023, 0.028]], 10),
      limb(hand(0.045, 0.028), hand(0.095, 0.05), 0.012, 0.009, 6));
  }
  parts.trousers.push(loft([[[0, 0.8, 0], 0.05, 0.075], [[0, 0.84, 0], 0.13, 0.104], [[0, 0.93, 0], 0.158, 0.108]], 18));
  parts.jacket.push(loft([[[0, 0.855, 0.002], 0.168, 0.118], [[0, 0.87, 0.002], 0.176, 0.126], [[0, 0.97, 0.002], 0.172, 0.123], [[0, 1.1, 0], 0.158, 0.112], [[0, 1.24, -0.004], 0.176, 0.125], [[0, 1.35, 0], 0.188, 0.121],
    [[0, 1.4, 0.004], 0.178, 0.106], [[0, 1.44, 0.008], 0.132, 0.084], [[0, 1.475, 0.008], 0.072, 0.07], [[0, 1.515, 0.004], 0.063, 0.065], [[0, 1.52, 0.004], 0.054, 0.056]], 20));
  parts.skin.push(loft([[[0, 1.46, 0.006], 0.05, 0.052], [[0, 1.58, -0.002], 0.05, 0.054]], 12),
    loft([[[0, 1.52, -0.05], 0.03, 0.03], [[0, 1.545, -0.028], 0.052, 0.066], [[0, 1.585, -0.015], 0.066, 0.086], [[0, 1.635, -0.008], 0.074, 0.095], [[0, 1.685, -0.003], 0.074, 0.095], [[0, 1.725, 0], 0.06, 0.08], [[0, 1.745, 0], 0.025, 0.035]], 16),
    limb([0, 1.635, -0.094], [0, 1.6, -0.107], 0.009, 0.014, 6), ...both((side) => blob([side * 0.076, 1.63, 0.004], [0.008, 0.03, 0.018], 1, 6, 4)));
  // Behind the hairline below, all round above.
  parts.hair.push(loft([[[0, 1.56, 0.045], 0.045, 0.045], [[0, 1.61, 0.026], 0.077, 0.08], [[0, 1.68, 0.013], 0.08, 0.091], [[0, 1.712, 0.001], 0.075, 0.097], [[0, 1.738, 0.002], 0.054, 0.072], [[0, 1.752, 0.004], 0.02, 0.03]], 16));
  glb("pedestrian", [{ name: "pedestrian", parts: Object.entries(parts).map(([name, meshes]) => [name, all(meshes)]) }]);
}

mkdirSync(new URL("../assets/models/", import.meta.url), { recursive: true });
await MeshoptSimplifier.ready;
const WHITE = [218, 222, 226];
// Bodies that also wear a livery.
const SUV = ["white-crossover-suv", "3deed1ea002d56bf6891f7f147438c78492152793860b87deeb8c50a317fc4e6", {
  length: 4.6, axles: [[-1.362, 0.39], [1.434, 0.39]], inner: 0.66, paint: WHITE, belt: () => 1.1,
  back: [blank(0.55, 1.26), [box2(-0.1, 0.28, 1.4, 0.6), "#1c1f23", NONE], line(-0.1, 0.72, 0.68, 0.73), line(0.68, 0.72, 0.69, 1.06), ...plate(0.86), [box2(-0.1, 1.11, 0.5, 1.17), "#15171a", NONE], ...tail(0.46, 1.1, 1.05, 1.2), [box2(0.55, 0.5, 0.8, 0.53, 0.01), "#7c1216", NONE]],
  front: lens(poly([0.5, 0.86], [0.6, 0.8], [0.84, 0.8], [0.9, 0.97]), [poly([0.58, 0.822], [0.84, 0.812], [0.845, 0.83], [0.58, 0.84]), CLEAR], [box2(0.63, 0.848, 0.71, 0.878, 0.01), CLEAR], [box2(0.75, 0.848, 0.83, 0.888, 0.01), CLEAR]),
  side: [white(box2(1.8, 1, 2.3, 1.24)), ...seams(0.48, 1.12, -0.75, 0.32), ...seams(0.86, 1.18, 1.08), ...handles(1, 0.08, 0.84)],
}];
const VAN = ["white-delivery-van", "c3ee05226957ba82ae948b67933f40a586e00145b873397116b0ccf344b3828e", {
  length: 5.9, axles: [[-2.002, 0.39], [1.833, 0.39]], inner: 0.72, paint: [232, 233, 232], belt: () => 1.35,
  back: [blank(0.78, 2.5), [box2(-0.1, 0.4, 1.4, 0.8), "#24272b", NONE], line(-0.1, 0.8, 0.006, 2.45), line(0.78, 0.86, 0.79, 2.4), [box2(0.07, 1.55, 0.7, 2.2, 0.06), "#0b0d10", GLASS], [box2(0.04, 1.25, 0.2, 1.29, 0.01), "#17191c", NONE], ...plate(1.02), ...tower(0.82, 1.2, 0.88, 1.4)],
  front: [[box2(0.66, 0.85, 0.9, 0.87, 0.008), CLEAR, LAMP], [box2(0.76, 0.93, 0.88, 1.03, 0.045), CLEAR, LAMP]],
}];
const BUS = ["blue-city-bus", "e1d3edad453ec3a34b1675040b4784bd462e9b3d68e8bfb9dcaa64add71627d1", {
  length: 9, stretch: [0.97, 0.96], axles: [[-2.267, 0.545], [2.18, 0.545]], inner: 0.5, paint: WHITE, belt: () => 1.25,
  back: [blank(0.8, 2.75), [box2(-0.1, 0.42, 1.4, 0.84), "#2a5fc4", NONE], [box2(-0.1, 0.3, 1.4, 0.44), "#1c1f23", NONE], [box2(-0.1, 1.55, 1.06, 2.5, 0.06), "#0b0d10", GLASS], [box2(-0.1, 0.95, 0.78, 1.42, 0.03), "#30343a", NONE],
    ...[1.02, 1.1, 1.18, 1.26, 1.34].map((y) => line(-0.1, y, 0.74, y + 0.02)), ...plate(0.66), ...tower(0.98, 1.4, 0.92, 1.42)],
  front: [[box2(0.77, 0.54, 0.87, 0.63, 0.045), CLEAR, LAMP], [box2(0.94, 0.54, 1.05, 0.64, 0.05), CLEAR, LAMP]],
}];
const TRUCK = ["electric-semi-truck", "083490ca1bbddc33b64c5c3f452b1b60b13cfe254548e676ed193646f9bc05d2", {
  length: 6, stretch: [1, 1.06], axles: [[-1.95, 0.505], [2.071, 0.53]], inner: 0.6, rims: RIM, paint: [200, 204, 208], belt: () => 1.6,
  side: [...seams(0.98, 2.62, -1.34), ...seams(0.98, 1.7, -2.7), [box2(-2.7, 0.976, -1.34, 0.984), "#15171a", NONE], ...handles(1.73, -1.62), ...seams(0.36, 0.92, -0.9, 0.25, 1.3)],
  front: [[box2(-0.1, 0.905, 0.62, 0.925), CLEAR, LAMP], [box2(0.955, 0.5, 0.99, 0.86, 0.015), CLEAR, LAMP]],
}];
/** A plain windscreen. The baked reflections would take the coat's colour. */
const SCREEN = [...TRUCK[2].front, [poly([-0.1, 1.78], [0.98, 1.84], [0.9, 2.62], [-0.1, 2.68]), "#0b0d10", GLASS]];
/** The same body with parts of its spec replaced. */
const over = ([slug, sha256, spec], more) => [slug, sha256, { ...spec, ...more }];
const MODELS = {
  car,
  sedan: () => vehicle("sedan", "beige-sedan-car", "9ea65e483c781d3609cc5b531cdfc7d6261852baf3325dbb0793e13bfdcb20a0", {
    length: 4.75, stretch: [0.98, 1], axles: [[-1.457, 0.36], [1.35, 0.36]], inner: 0.6, paint: [205, 201, 194], belt: () => 0.98,
    back: [blank(0.31, 1.1), [box2(-0.1, 0.28, 0.6, 0.4, 0.04), "#17191c", NONE], line(-0.1, 0.64, 1.4, 0.65), line(-0.1, 0.8, 0.6, 0.81), line(0.6, 0.8, 0.61, 1.1), ...plate(0.725), ...tail(0.42, 1.1, 0.86, 1)],
    front: [[box2(-0.1, 0.65, 0.065, 0.77, 0.05), "#1b1d21", NONE], ...lens(poly([0.52, 0.71], [0.6, 0.645], [0.84, 0.67], [0.9, 0.805], [0.7, 0.785], [0.56, 0.755]), [poly([0.58, 0.672], [0.84, 0.688], [0.85, 0.706], [0.58, 0.69]), CLEAR], [box2(0.62, 0.71, 0.7, 0.755, 0.015), CLEAR], [box2(0.74, 0.72, 0.82, 0.768, 0.015), CLEAR])],
    side: [white(box2(1.9, 0.83, 2.4, 1.05)), ...seams(0.3, 0.98, -0.75, 0.24), ...seams(0.74, 0.98, 1.02), ...handles(0.86, 0, 0.78)],
  }),
  suv: () => vehicle("suv", ...SUV),
  pickup: () => vehicle("pickup", "electric-pickup-truck", "97c150274a7f670d17b349bf46e1589c7da77baea4e3b537cfc5edd621db10a1", {
    length: 5.6, stretch: [0.9, 0.96], axles: [[-1.887, 0.455], [1.639, 0.445]], inner: 0.7, paint: [205, 208, 213], belt: () => 1.33,
    back: [blank(0.76, 1.39), [box2(-0.1, 0.46, 1.4, 0.78), "#1c1f23", NONE], line(-0.1, 0.84, 0.76, 0.85), line(0.76, 0.84, 0.77, 1.4), [box2(-0.1, 1.22, 0.13, 1.27, 0.01), "#17191c", NONE], ...plate(0.65), ...tower(0.8, 1.1, 0.92, 1.33)],
    front: [[box2(-0.1, 1.125, 0.81, 1.15), CLEAR, LAMP], [box2(0.775, 0.79, 0.81, 1.13), CLEAR, LAMP]],
    side: [white(box2(2.35, 0.9, 2.8, 1.36)), ...seams(0.5, 1.29, -1.15, -0.24, 0.6), ...handles(1.18, -0.48, 0.36)],
  }),
  van: () => vehicle("van", ...VAN),
  minivan: () => vehicle("minivan", "electric-minivan", "9d46c375de7a49c5960ff9f890ab1a34e58776fe9ee07969edaba95802f1bd84", {
    length: 5, stretch: [0.9, 0.92], axles: [[-1.675, 0.39], [1.705, 0.39]], inner: 0.7, rims: ALLOY, paint: [218, 226, 226], tones: [[[160, 200, 188], 0.72], [[110, 135, 130], 0.72]], belt: () => 1.2,
    back: [blank(0.3, 1.92), [box2(-0.1, 0.24, 1.4, 0.42), "#1c1f23", NONE], line(-0.1, 0.62, 0.8, 0.63), line(0.8, 0.62, 0.81, 1.02), [poly([-0.1, 1.25], [0.78, 1.25], [0.7, 1.78], [0.66, 1.82], [-0.1, 1.84]), "#0b0d10", GLASS], ...plate(0.8), ...tail(0.5, 1.1, 1.03, 1.18)],
    front: [white(box2(-0.1, 0.2, 1.4, 0.74)), [box2(-0.1, 0.34, 0.62, 0.52, 0.05), "#17191c", NONE], [box2(-0.1, 0.978, 0.9, 0.994), CLEAR, LAMP], [box2(0.56, 0.93, 0.86, 0.95, 0.008), CLEAR, LAMP]],
    side: [
      white(box2(-2.6, 0.3, 2.6, 1.2)),
      [box2(-1.34, 0.14, 1.36, 0.32), "#242930", NONE],
      // Recesses of the sliding door, including its runner and pulls.
      ...[-0.95, 0.12, 1.2].map((z) => line(z - 0.009, 0.32, z + 0.009, 1.22)),
      line(-0.94, 0.34, 1.2, 0.36), line(1.2, 1.045, 2.25, 1.075),
      ...[-0.14, 0.22].map((z) => [box2(z - 0.019, 0.96, z + 0.22, 1.031, 0.03), "#444750", NONE]),
      ...handles(1, -0.14, 0.22),
      [poly([-1.85, 1.2], [-1.05, 1.76], [-0.79, 1.86], [1.98, 1.86], [2.24, 1.81], [2.24, 1.2]), "#131821", NONE],
      [poly([-1.74, 1.24], [-1.04, 1.73], [-0.79, 1.81], [0.04, 1.81], [0.04, 1.24]), "#233141", GLASS],
      [box2(0.2, 1.24, 1.14, 1.81, 0.04), "#1c2734", GLASS],
      [box2(1.25, 1.24, 2.13, 1.8, 0.07), "#1c2734", GLASS],
      [box2(-1.78, 1.185, 2.2, 1.2), "#747981", NONE],
    ],
  }),
  bus: () => vehicle("bus", ...BUS),
  truck: () => vehicle("truck", ...over(TRUCK, { finish: async (nodes, skins) => { await equip((uv) => mirrors(uv, 1.25, 2.5, -2.74))(nodes, skins); await trailer(nodes, skins); } })),
  police: () => vehicle("police", ...over(SUV, {
    coat: "#f4f6f7", words: [
      { on: "side", at: [-0.1, 0.72], h: 0.15, text: "POLIZEI", colour: INK }, { on: "side", at: [0.72, 0.72], h: 0.13, text: "117", colour: INK }, { on: "back", at: [0, 0.67], h: 0.1, text: "POLIZEI", colour: INK },
      { on: "bonnet", at: [0, -1.5], h: 0.15, text: "POLIZEI", colour: INK }, { on: "top", at: [0, 0.6], h: 0.2, text: "POLIZEI", colour: INK },
    ],
    livery: {
      side: [[box2(-2.4, 0.87, 2.4, 1.05), GLOW, PAINT], [box2(-2.4, 0.835, 2.4, 0.85), "#aab0b6", PAINT]], back: [[box2(0, 0.95, 1.4, 1.06), GLOW, PAINT]],
      front: [[box2(0, 0.62, 1.4, 0.76), GLOW, PAINT]], top: [[box2(0.5, -2.3, 0.72, -1.05), GLOW, PAINT]],
    },
    finish: equip((uv, nodes) => lightbar(uv, 0.56, roofline(nodes, -0.05) - 0.02, -0.05)),
  })),
  ambulance: () => vehicle("ambulance", ...over(VAN, {
    coat: LEMON, words: [
      { on: "side", at: [0.75, 1.74], h: 0.27, text: "AMBULANZ", colour: INK }, { on: "side", at: [2.42, 1.74], h: 0.27, text: "144", colour: INK }, { on: "back", at: [0, 2.35], h: 0.12, text: "AMBULANZ 144", colour: INK },
      { on: "bonnet", at: [0, -2.35], h: 0.13, text: "AMBULANZ", colour: INK }, { on: "top", at: [0, 1.2], h: 0.24, text: "AMBULANZ", colour: INK },
    ],
    livery: {
      side: [[box2(-3, 0.94, 3, 1.3), GLOW, PAINT], [box2(-3, 1.33, 3, 1.35), "#c3c9cd", PAINT], [box2(-1.1, 2.3, 3, 2.7), GLOW, PAINT]], back: [[box2(0, 0.94, 1.4, 1.3), GLOW, PAINT]],
      top: [[box2(0.62, -1.1, 1.4, 3), GLOW, PAINT]],
    },
    finish: equip((uv, nodes) => [...lightbar(uv, 0.72, roofline(nodes, -1.0) - 0.03, -1.0), ...both((side) => beacon(uv, side * 0.6, roofline(nodes, 2.55) - 0.02, 2.55, "blue"))]),
  })),
  schoolbus: () => vehicle("schoolbus", ...over(BUS, {
    coat: YELLOW, tones: [[[42, 95, 196], 1], [[60, 110, 200], 1]], back: BUS[2].back.map(([d, colour, mask]) => (colour === "#2a5fc4" ? white(d) : [d, colour, mask])),
    words: [{ on: "back", at: [0, 2.62], h: 0.15, text: "SCHULBUS", colour: INK }, { on: "front", at: [0, 2.72], h: 0.12, text: "SCHULBUS", colour: INK }, { on: "side", at: [0.98, 0.9], h: 0.19, text: "SCHULBUS", colour: INK }, { on: "top", at: [0, 1.75], h: 0.28, text: "SCHULBUS", colour: INK }],
    side: [white(box2(-4.6, 0.2, 4.6, 0.62))], front: [white(box2(-0.1, 0.2, 1.4, 0.52)), ...BUS[2].front],
    livery: { side: [[box2(-4.6, 0.55, 4.6, 0.65), "#e9ebec", PAINT]] },
    // The square with two children that marks a school run.
    finish: equip((uv) => [slab([0.45, 1.02, 4.42], [0.85, 1.42, 4.53], (p, n) => (n[2] > 0.5 ? uv.children(p[0] - 0.45, p[1] - 1.02) : uv.dark()))], {
      children: [0.4, 0.4, [[box2(0, 0, 0.4, 0.4), INK, PAINT], [box2(0.015, 0.015, 0.385, 0.385, 0.02), "#ff8a1c", PAINT], ...[[0.14, 0.24], [0.26, 0.2]].flatMap(([x, y]) => [
        [`M${x - 0.03} ${y + 0.06}a.03 .03 0 1 0 .06 0a.03 .03 0 1 0 -.06 0`, INK, PAINT], [poly([x - 0.03, y + 0.025], [x + 0.03, y + 0.025], [x + 0.045, y - 0.09], [x - 0.045, y - 0.09]), INK, PAINT],
        [poly([x - 0.04, 0.05], [x - 0.015, 0.05], [x, y - 0.08], [x - 0.025, y - 0.08]), INK, PAINT], [poly([x + 0.015, 0.05], [x + 0.04, 0.05], [x + 0.025, y - 0.08], [x, y - 0.08]), INK, PAINT]])]],
    }),
  })),
  fire: () => vehicle("fire", ...over(TRUCK, {
    front: SCREEN, coat: FIRE, words: [{ on: "front", at: [0, 1.38], h: 0.2, text: "FEUERWEHR", colour: "#f4f5f5" }, { on: "side", at: [-1.75, 1.48], h: 0.26, text: "118", colour: "#f4f5f5" }],
    livery: { side: [[box2(-3.1, 0.98, 3.1, 1.14), GLOW, PAINT], [box2(-3.1, 1.16, 3.1, 1.19), "#e9ebec", PAINT]], front: [[box2(0, 0.98, 1.4, 1.14), GLOW, PAINT], [box2(0, 1.16, 1.4, 1.19), "#e9ebec", PAINT]] }, finish: pumper,
  })),
  garbage: () => vehicle("garbage", ...over(TRUCK, {
    front: SCREEN, coat: ORANGE, livery: { side: [[box2(-3.1, 1.0, 3.1, 1.2), "#e9ebec", PAINT]], front: [[box2(0, 1.0, 1.4, 1.2), "#e9ebec", PAINT]] }, finish: compactor,
  })),
  construction: loader,
  sweeper,
  pedestrian,
};
const names = process.argv.slice(2);
await Promise.all((names.length ? names : Object.keys(MODELS)).map((name) => MODELS[name]()));
