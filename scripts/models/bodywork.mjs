// Parts made here and the one texture they share.
import sharp from "sharp";
import { glb } from "./glb.mjs";
import { blob, clamp, lathe, limb, Mesh } from "./mesh.mjs";
import { AMBER, box2, CLEAR, encode, GLASS, LAMP, NONE, PAINT, paths, poly, RED, tag } from "./paint.mjs";

const { PI, cos, sin, min, max, abs } = Math;

// Swiss liveries: fluorescent orange on white for the police, on lemon for ambulances.
export const [LEMON, GLOW, INK, FIRE, ORANGE, YELLOW] = ["#dfe81c", "#ff5518", "#121417", "#aa1a1c", "#e2650f", "#f0b20c"];
/** Plain colours for bodywork, with what they are made of. */
const PLAIN = {
  white: ["#e9ebec", PAINT], fire: [FIRE, PAINT], orange: [ORANGE, PAINT], rust: ["#cf5a0d", PAINT], yellow: [YELLOW, PAINT],
  blue: ["#1450e6", PAINT], amber: ["#ff9a14", PAINT], steel: ["#a4abb2", NONE], dark: ["#1d1f22", NONE], tyre: ["#15171a", NONE], glass: ["#0b0d10", GLASS],
  brake: [RED, LAMP], turn: [AMBER, LAMP], beam: [CLEAR, LAMP],
};
/**
 * One texture for bodywork: every plain colour, and `panels` drawn in metres
 * from their lower left corner, name → [width, height, shapes]. `uv.name` maps
 * a colour or a point on a panel.
 */
async function bodywork(more) {
  const size = 1024, cell = 32, names = Object.keys(PLAIN), uv = {}, panels = { ...more, plate: [0.54, 0.12, tag(0.27, 0.06)] };
  const art = [["", names.map((name, i) => [box2(i * cell, 0, (i + 1) * cell, cell), ...PLAIN[name]])]];
  names.forEach((name, i) => { uv[name] = () => [((i + 0.5) * cell) / size, 1 - cell / 2 / size]; });
  const sizes = Object.values(panels), scale = min(...sizes.map(([w]) => (size - 16) / w), (size - cell - 8 * (sizes.length + 2)) / sizes.reduce((sum, [, h]) => sum + h, 0), 230);
  let y = cell + 8;
  for (const [name, [w, h, shapes]] of Object.entries(panels)) {
    const base = y;
    art.push([`translate(8 ${base}) scale(${scale})`, shapes]);
    uv[name] = (u, v) => [(8 + clamp(u, 0.01, w - 0.01) * scale) / size, 1 - (base + clamp(v, 0.01, h - 0.01) * scale) / size];
    y += h * scale + 8;
  }
  const draw = (k) => sharp(Buffer.from(`<svg xmlns="http://www.w3.org/2000/svg" width="${size}" height="${size}"><rect width="${size}" height="${size}" fill="#000"/><g transform="translate(0 ${size}) scale(1 -1)">${
    art.map(([place, shapes]) => `<g transform="${place}">${paths(shapes, k)}</g>`).join("")}</g></svg>`)).removeAlpha().raw().toBuffer();
  return { uv, skin: await encode(await draw(1), await draw(2), size) };
}
/** Gives every face of a flat mesh its place on the texture. */
const paper = (mesh, pick) => { mesh.uvs = mesh.positions.map((p, i) => pick(p, mesh.normals[i])); return mesh; };
/** A convex outline in (z, y) drawn out to `half` on both sides of `x`. */
export function prism(outline, half, pick, x = 0) {
  const area = outline.reduce((sum, [z, y], i) => { const [w, v] = outline[(i + 1) % outline.length]; return sum + z * v - w * y; }, 0);
  const o = area > 0 ? outline : outline.toReversed(), mesh = new Mesh();
  const [left, right] = [x - half, x + half].map((at) => o.map(([z, y]) => mesh.vertex([at, y, z])));
  for (let i = 2; i < o.length; i++) { mesh.tri(left[0], left[i - 1], left[i]); mesh.tri(right[0], right[i], right[i - 1]); }
  o.forEach((_, i) => { const j = (i + 1) % o.length; mesh.quad(left[i], right[i], right[j], left[j]); });
  return paper(mesh.flat(), pick);
}
export const slab = ([x0, y0, z0], [x1, y1, z1], pick) => prism([[z0, y0], [z1, y0], [z1, y1], [z0, y1]], (x1 - x0) / 2, pick, (x0 + x1) / 2);
export const all = (...meshes) => meshes.flat().reduce((sum, m) => sum.append(m), Object.assign(new Mesh(), { normals: [] }));
export const both = (part) => [-1, 1].flatMap(part);
export const tinted = (mesh, pick) => { mesh.uvs = mesh.uvs.map(() => pick()); return mesh; };
/** The left and right wheel of an axle about its hub. */
const wheels = (uv, x, r, w, hub = "steel") => all(both((side) => {
  const face = [[0.38, 0], [0.38, 0.17], [0.2, 0.22], [0.2, 0.44], [0.46, 0.52], [0.46, 0.6]].map(([a, b]) => [a * w, b * r]);
  const nuts = Array.from({ length: 6 }, (_, i) => blob([side * 0.21 * w, 0.33 * r * cos((i * PI) / 3), 0.33 * r * sin((i * PI) / 3)], [0.03, 0.055 * r, 0.055 * r], 1, 6, 4));
  return [tinted(lathe([[-w / 2, r * 0.55], [-w / 2, r * 0.9], [-w * 0.36, r], [w * 0.36, r], [w / 2, r * 0.9], [w / 2, r * 0.55]], 28), uv.tyre),
    tinted(lathe([...face.map(([a, b]) => [-a, b]), ...face.toReversed()], 20), uv[hub]), ...nuts.map((m) => tinted(m, uv.dark))].map((m) => m.move([side * x, 0, 0]));
}));
/** A mudguard over each wheel of an axle. */
export const arches = (uv, x, z, r, half = 0.08) => both((side) => Array.from({ length: 8 }, (_, i) => {
  const at = (k, q) => [z + q * r * cos((k * PI) / 8), r + q * r * sin((k * PI) / 8)];
  return prism([at(i, 1.12), at(i, 1.26), at(i + 1, 1.26), at(i + 1, 1.12)], half, uv.dark, side * x);
}));
/** Mirrors on arms beside a cab, their tops at `y`. */
export const mirrors = (uv, x, y, z, h = 0.5) => both((side) => [
  slab([side * (x + 0.15) - 0.09, y - h, z - 0.05], [side * (x + 0.15) + 0.09, y, z + 0.05], uv.dark), tinted(limb([side * (x - 0.12), y + 0.03, z + 0.08], [side * (x + 0.15), y + 0.03, z], 0.022, 0.022, 6), uv.dark)]);
/** A number plate at `y` whose face is at `z`. */
export const number = (uv, y, z) => slab([-0.27, y - 0.06, z - 0.02], [0.27, y + 0.06, z], (p, n) => (n[2] > 0.5 ? uv.plate(p[0] + 0.27, p[1] - y + 0.06) : uv.dark()));
/** Beacons across the roof at `y`. They stay dark: no message tells whether they flash. */
export const lightbar = (uv, half, y, z, colour = "blue") => [
  slab([-half, y, z - 0.12], [half, y + 0.05, z + 0.12], uv.dark), ...both((side) => slab([side * half * 0.62 - half * 0.36, y + 0.04, z - 0.13], [side * half * 0.62 + half * 0.36, y + 0.15, z + 0.13], uv[colour])),
  slab([-half * 0.22, y + 0.04, z - 0.11], [half * 0.22, y + 0.12, z + 0.11], uv.white)];
export const beacon = (uv, x, y, z, colour = "amber") => { // a drum on a foot
  const m = tinted(lathe([[0, 0], [0, 0.085], [0.13, 0.075], [0.15, 0.04], [0.15, 0]], 14), uv[colour]), up = ([a, b, c]) => [-b, a, c];
  m.positions = m.positions.map(up).map(([a, b, c]) => [a + x, b + y, c + z]); m.normals = m.normals.map(up);
  return m;
};
/** Brake light, indicator and reverse light on both sides of a tail. */
export const tails = (uv, x, y, z, s = 1) => both((side) => [["brake", 0.2, 0.36], ["turn", 0.1, 0.19], ["beam", 0, 0.09]]
  .map(([lamp, a, b]) => slab([side * x - 0.09 * s, y + a * s, z - 0.02], [side * x + 0.09 * s, y + b * s, z + 0.03], uv[lamp])));
/** Slanting stripes from the middle outwards. */
export const chevrons = (y0, y1, colour, step = 0.36, reach = 1.6) => Array.from({ length: Math.ceil((reach + y1 - y0) / step) }, (_, i) => {
  const x = i * step;
  return [poly([x, y0], [x + step / 2, y0], [x + step / 2 - (y1 - y0), y1], [x - (y1 - y0), y1]), colour, PAINT];
});
/** The highest point of the body near `z`. */
export const roofline = (nodes, z) => nodes[0].parts[0][1].positions.reduce((top, p) => (abs(p[2] - z) < 0.2 && abs(p[0]) < 0.5 ? max(top, p[1]) : top), 0);
/** Adds bodywork to a finished shell. */
export const equip = (build, panels) => async (nodes, skins) => {
  const { uv, skin } = await bodywork(panels);
  skins.kit = skin;
  nodes[0].parts.push(["kit", all(build(uv, nodes))]);
};
/** A vehicle made only of bodywork: `axles` are [z, radius, track, width]. */
export async function machine(name, axles, build, panels) {
  const { uv, skin } = await bodywork(panels);
  glb(name, centred([{ name: "Body", parts: [["kit", all(build(uv))]] },
    ...axles.map(([z, r, x, w, hub], i) => ({ name: `Axle_${i}`, translation: [0, r, z], parts: [["kit", wheels(uv, x, r, w, hub)]] }))]), { kit: skin }, true);
}
/** Moves bodywork that made a vehicle longer back over the origin. */
export function centred(nodes) {
  const ends = nodes.flatMap(({ translation: [, , z] = [0, 0, 0], parts }) => parts.flatMap(([, m]) => m.positions.map((p) => p[2] + z)));
  const mid = (ends.reduce((a, b) => min(a, b)) + ends.reduce((a, b) => max(a, b))) / 2;
  if (abs(mid) > 0.02) for (const n of nodes) if (n.translation) n.translation[2] -= mid; else for (const m of new Set(n.parts.map(([, m]) => m))) m.move([0, 0, -mid]);
  return nodes;
}
