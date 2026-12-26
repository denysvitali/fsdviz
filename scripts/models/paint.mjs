// Paint in metres: outlines, letters and the textures of a shell.
import sharp from "sharp";
import { clamp, mix, smooth, unit } from "./mesh.mjs";

const { PI, cos, sin, hypot, min, max, abs, sign } = Math;

export const paths = (shapes, k) => shapes.map((s) => `<path d="${s[0]}" ${s[3] ? `fill="none" stroke="${s[k]}" ${s[3]}` : `fill="${s[k]}"`}/>`).join("");
/**
 * Paint for one face of the car, in metres: `[path, colour, mask]`, later
 * ones on top. The ends are drawn for x ≥ 0 and mirrored, the sides over z.
 * A fourth entry holds the attributes of a pen stroke along the path.
 */
async function sheet(shapes, [u0, v0, u1, v1], scale = 320) {
  const [w, h] = [Math.round((u1 - u0) * scale), Math.round((v1 - v0) * scale)];
  const draw = (k) => sharp(Buffer.from(`<svg xmlns="http://www.w3.org/2000/svg" width="${w}" height="${h}" viewBox="${u0} ${-v1} ${u1 - u0} ${v1 - v0}"><g transform="scale(1,-1)">${
    paths(shapes, k)}</g></svg>`)).ensureAlpha().raw().toBuffer();
  const [colour, mask] = [await draw(1), await draw(2)];
  /** Bilinear, so a line thinner than a texel still leaves a trace. */
  return (u, v) => {
    const x = (u - u0) * scale - 0.5, y = (v1 - v) * scale - 0.5, i = Math.floor(x), j = Math.floor(y);
    if (i < 0 || j < 0 || i + 1 >= w || j + 1 >= h) return null;
    const out = [0, 0, 0, 0, 0, 0, 0];
    for (const [a, b, k] of [[i, j, (1 - x + i) * (1 - y + j)], [i + 1, j, (x - i) * (1 - y + j)], [i, j + 1, (1 - x + i) * (y - j)], [i + 1, j + 1, (x - i) * (y - j)]]) {
      const o = (b * w + a) * 4, alpha = (colour[o + 3] / 255) * k;
      out[6] += alpha;
      for (let c = 0; c < 3; c++) { out[c] += alpha * colour[o + c]; out[3 + c] += alpha * mask[o + c]; }
    }
    return out[6] > 0.004 ? out.map((v, c) => (c < 6 ? v / out[6] : v)) : null;
  };
}
export const PAINT = "#f00", GLASS = "#0f0", LAMP = "#00f", NONE = "#000";
export const box2 = (x0, y0, x1, y1, r = 0) => `M${x0 + r} ${y0}H${x1 - r}Q${x1} ${y0} ${x1} ${y0 + r}V${y1 - r}Q${x1} ${y1} ${x1 - r} ${y1}H${x0 + r}Q${x0} ${y1} ${x0} ${y1 - r}V${y0 + r}Q${x0} ${y0} ${x0 + r} ${y0}Z`;
export const poly = (...points) => `M${points.map((p) => p.join(" ")).join("L")}Z`;
const disc = (x, y, r) => `M${x - r} ${y}a${r} ${r} 0 1 0 ${2 * r} 0a${r} ${r} 0 1 0 ${-2 * r} 0Z`;
export const RED = "#c4141c", CLEAR = "#c9ced6", AMBER = "#c9761a", DARK = "#101216";
/** A lorry's wheel in radii about its hub: the lip, the hand holes and the cap. */
export const RIM = [[0.7, "#1a1c1f"], [0.63, "#b9bfc5"], [0.53, "#868d94"]].map(([r, c]) => [disc(0, 0, r), c, NONE]).concat(
  Array.from({ length: 10 }, (_, i) => [disc(0.41 * cos((i * PI) / 5), 0.41 * sin((i * PI) / 5), 0.065), "#1a1c1f", NONE]),
  [[0.27, "#4c5259"], [0.16, "#c5cad0"]].map(([r, c]) => [disc(0, 0, r), c, NONE]));
/** The minivan's five split spokes, with the brake disc behind them. */
export const ALLOY = [
  ...[[0.89, "#202328"], [0.7, "#0e1012"], [0.63, "#858c95"], [0.58, "#252931"], [0.48, "#505358"]].map(([r, c]) => [disc(0, 0, r), c, NONE]),
  ...Array.from({ length: 5 }, (_, i) => {
    const a = i * 2 * PI / 5, turn = (x, y) => [x * cos(a) - y * sin(a), x * sin(a) + y * cos(a)];
    return [-1, 1].map((s) => [poly(turn(0.1, 0), turn(0.23, 0), turn(0.59, 0.12 * s), turn(0.56, 0.20 * s), turn(0.12, 0.10 * s)), "#9098a0", NONE]);
  }).flat(),
  [disc(0, 0, 0.16), "#6e747d", NONE], [disc(0, 0, 0.09), "#25292e", NONE],
];
/** A lens: dark housing, then its lit cells. */
export const lens = (outline, ...cells) => [[outline, DARK, NONE], ...cells.map(([d, c]) => [d, c, LAMP])];
/** The right half of a plate with nobody's number. It reads the same mirrored, as the left one is. */
export const plate = (y, z = 0.26) => [
  [box2(-0.01, y - 0.07, z + 0.02, y + 0.07, 0.01), "#23262b", NONE], [box2(-0.01, y - 0.055, z, y + 0.055, 0.008), "#d5d8db", NONE],
  ...lettering("HO8", 0.072, "#2b2f36", z * 0.52, y).shapes.map(([path, colour, , pen]) => [path, colour, NONE, pen]),
];
/** All of one around (x, y), for bodywork. */
export const tag = (x, y) => [[box2(x - 0.27, y - 0.06, x + 0.27, y + 0.06), "#23262b", NONE], [box2(x - 0.26, y - 0.05, x + 0.26, y + 0.05, 0.008), "#d5d8db", NONE], ...lettering("8OH HO8", 0.068, "#2b2f36", x, y).shapes];

// Bold capitals as pen strokes, 100 high: [width, path].
const LETTERS = {
  A: [60, "M7 2L30 91L53 2M15 30H45"], B: [60, "M9 51H30C56 51 56 91 30 91H9V9H32C58 9 58 51 32 51"], C: [60, "M51 70C46 99 9 99 9 50C9 1 46 1 51 30"], E: [56, "M52 91H9V9H52M9 51H46"],
  F: [54, "M50 91H9V1M9 49H44"], H: [60, "M9 1V99M51 1V99M9 50H51"], I: [18, "M9 1V99"], L: [54, "M9 99V9H50"], M: [74, "M9 1V88L37 30L65 88V1"], N: [62, "M9 1V88L53 12V99"],
  O: [62, "M31 91C2 91 2 9 31 9C60 9 60 91 31 91Z"], P: [58, "M9 1V91H30C58 91 58 43 30 43H9"], R: [60, "M9 1V91H30C58 91 58 46 30 46H9M32 46L53 1"], S: [58, "M49 73C44 97 10 96 10 72C10 44 50 58 50 29C50 3 12 3 9 28"],
  U: [60, "M9 99V38C9 -1 51 -1 51 38V99"], W: [84, "M7 99L24 10L42 86L60 10L77 99"], Z: [58, "M8 91H48L10 9H51"], 1: [36, "M4 70L25 90V1"], 4: [60, "M42 1V88L9 29H57"], 7: [54, "M6 91H46L20 1"],
  8: [60, "M30 52C8 52 8 91 30 91C52 91 52 52 30 52C3 52 3 9 30 9C57 9 57 52 30 52Z"], " ": [30, "M0 0"],
};
/** `words` around (x, y), `h` metres tall, and their width. */
export function lettering(words, h, colour, x = 0, y = 0) {
  const k = h / 100, gap = 12, width = [...words].reduce((sum, c) => sum + LETTERS[c][0] + gap, -gap) * k;
  let at = x - width / 2;
  return { width, shapes: [...words].map((c) => {
    const [w, path] = LETTERS[c], shape = [path, colour, PAINT, `stroke-width="18" transform="translate(${at} ${y - h / 2}) scale(${k})"`];
    at += (w + gap) * k;
    return shape;
  }) };
}

/**
 * The shell's [base, mask] textures. Colours near `paint` become white paint;
 * `tones` are more colours to repaint, each with the shade it keeps. `coat`
 * colours that paint for good. `livery` (`side`, `back`, `front`, `top`) and
 * `words` ({ on, at, h, text, colour }) go over it, never over glass or trim.
 * `rims` paints the wheel faces of `axles`, in units of tyre radius.
 */
export async function skin(mesh, { colour, rough }, spec) {
  const { size, paint, tones = [], belt, wheel, wrap = 0.25, coat, livery, words = [], axles, rims } = spec;
  const pixels = (bytes) => sharp(bytes).resize(size, size, { kernel: "lanczos3" }).removeAlpha().raw().toBuffer();
  const [rgb, orm] = [await pixels(colour), await pixels(rough)];
  const base = Buffer.from(rgb), mask = Buffer.alloc(size * size * 3), covered = new Uint8Array(size * size);
  const z1 = mesh.positions.reduce((v, p) => max(v, p[2]), 0), z0 = mesh.positions.reduce((v, p) => min(v, p[2]), 0);
  const [ends, sides] = [[-0.05, 0, 1.4, 4.2], [z0 - 0.1, 0, z1 + 0.1, 4.2]];
  /** The layers of `spec` that a point on the body gets. */
  const sheets = async ({ back = [], front = [], side = [], top = [] }) => {
    const [rear, nose, flank, roof] = [await sheet(back, ends), await sheet(front, ends), await sheet(side, sides), await sheet(top, [-0.05, z0, 1.4, z1])];
    return (p, n) => [
      n[1] > 0.5 && roof(abs(p[0]), p[2]),
      abs(n[0]) > 0.5 && flank(p[2], p[1]),
      p[2] > z1 - 1 && (n[2] > 0.25 || (p[2] > z1 - wrap && n[2] > -0.02)) && rear(abs(p[0]), p[1]),
      p[2] < z0 + 1 && (n[2] < -0.25 || (p[2] < z0 + wrap && n[2] < 0.02)) && nose(abs(p[0]), p[1]),
    ].filter(Boolean);
  };
  const details = await sheets(spec), stripes = await sheets(livery ?? {});
  const signs = await Promise.all(words.map(async ({ on, at: [a, b], h, text, colour }) => {
    const { shapes, width } = lettering(text, h, colour), read = await sheet(shapes, [-width / 2 - 0.02, -h / 2 - 0.02, width / 2 + 0.02, h / 2 + 0.02], 640);
    // Each side reads from left to right, the roof from behind, the bonnet from ahead.
    return ([x, y, z], n) => ({
      side: () => abs(n[0]) > 0.5 && read((a - z) * sign(x), y - b), top: () => n[1] > 0.5 && read(x - a, b - z), bonnet: () => n[1] > 0.4 && read(a - x, z - b),
      back: () => n[2] > 0.25 && read(x - a, y - b), front: () => n[2] < -0.25 && read(a - x, y - b),
    })[on]();
  }));
  const rim = rims && await sheet(rims, [-1, -1, 1, 1], 200);
  const tint = coat && [1, 3, 5].map((i) => parseInt(coat.slice(i, i + 2), 16) / 255);
  const shades = [[paint, 1], ...tones];
  const texel = (o, p, n) => {
    let c = [0, 1, 2].map((k) => rgb[o + k]);
    const light = (0.3 * c[0] + 0.59 * c[1] + 0.11 * c[2]);
    let m = [0, 0, 0];
    if (wheel(p)) {
      c = [light, light, light]; // no maker's colours on the hub
      const [z, r] = (rim && abs(n[0]) > 0.5 && axles.find(([z, r]) => hypot(p[2] - z, p[1] - r) < r)) || [], l = r && rim((p[2] - z) / r, (p[1] - r) / r);
      if (l) c = c.map((v, k) => mix(v, l[k], l[6]));
    } else {
      const spread = max(...c) - min(...c), dark = light / (0.3 * paint[0] + 0.59 * paint[1] + 0.11 * paint[2]);
      const glass = p[1] > belt(p[2]) && n[1] > -0.3 ? (1 - smooth(0.5, 0.68, dark)) * (1 - smooth(0.4, 0.55, orm[o + 1] / 255)) * (1 - smooth(40, 80, spread)) : 0;
      // The tone nearest in hue, whatever the baked shading.
      const [[tone, shade, k, off]] = shades.map(([t, s]) => {
        const k = light / (0.3 * t[0] + 0.59 * t[1] + 0.11 * t[2]);
        return [t, s, k, hypot(...c.map((v, i) => v - t[i] * k))];
      }).sort((a, b) => a[3] - b[3]);
      const amount = smooth(0.5, 0.74, k) * (1 - smooth(20, 44, off));
      c = c.map((v, k) => mix(v, min(255, (v / tone[k]) * 255 * shade), amount));
      m = [amount * (1 - glass) * 255, glass * 255, 0];
    }
    if (!wheel(p)) {
      for (const l of details(p, n)) {
        c = c.map((v, k) => mix(v, l[k], l[6]));
        m = m.map((v, k) => mix(v, l[3 + k], l[6]));
      }
      if (tint) {
        const bare = c, painted = m[0] / 255;
        c = c.map((v, k) => v * mix(1, tint[k], painted));
        for (const l of [...stripes(p, n), ...signs.map((s) => s(p, n)).filter(Boolean)])
          c = c.map((v, k) => mix(v, (bare[k] * l[k]) / 255, l[6] * painted));
      }
    }
    for (let k = 0; k < 3; k++) { base[o + k] = c[k]; mask[o + k] = m[k]; }
  };
  for (let i = 0; i < mesh.indices.length; i += 3) {
    const t = mesh.indices.slice(i, i + 3), [a, b, c] = t.map((j) => mesh.uvs[j].map((v) => v * size));
    const area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if (abs(area) < 1e-9) continue;
    const [lo, hi] = [min, max].map((f) => [0, 1].map((k) => clamp(Math.floor(f(a[k], b[k], c[k])), 0, size - 1)));
    for (let y = lo[1]; y <= hi[1]; y++)
      for (let x = lo[0]; x <= hi[0]; x++) {
        const [px, py] = [x + 0.5, y + 0.5];
        const w1 = ((px - a[0]) * (c[1] - a[1]) - (py - a[1]) * (c[0] - a[0])) / area, w2 = ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) / area, w0 = 1 - w1 - w2;
        const inside = w0 >= 0 && w1 >= 0 && w2 >= 0, k = y * size + x;
        // Texels only grazed by a triangle still show at its edge.
        if (covered[k] === 2 || (!inside && (covered[k] || min(w0, w1, w2) * abs(area) < -1.5 * max(hi[0] - lo[0], hi[1] - lo[1])))) continue;
        covered[k] = inside ? 2 : 1;
        const at = (list) => [0, 1, 2].map((q) => w0 * list[t[0]][q] + w1 * list[t[1]][q] + w2 * list[t[2]][q]);
        texel(k * 3, at(mesh.positions), unit(at(mesh.normals)));
      }
  }
  // Grow the islands, or smaller mip levels would bleed the gaps in.
  for (let step = 0; step < 12; step++) {
    const grown = [];
    for (let y = 0; y < size; y++)
      for (let x = 0; x < size; x++) {
        if (covered[y * size + x]) continue;
        for (const [i, j] of [[x - 1, y], [x + 1, y], [x, y - 1], [x, y + 1]])
          if (i >= 0 && j >= 0 && i < size && j < size && covered[j * size + i]) { grown.push([y * size + x, j * size + i]); break; }
      }
    for (const [to, from] of grown) {
      covered[to] = 1;
      for (const image of [base, mask]) image.copy(image, to * 3, from * 3, from * 3 + 3);
    }
  }
  return encode(base, mask, size);
}
export const encode = (base, mask, size) => Promise.all([
  sharp(base, { raw: { width: size, height: size, channels: 3 } }).webp({ quality: 84, effort: 6, smartSubsample: true }).toBuffer(),
  sharp(mask, { raw: { width: size, height: size, channels: 3 } }).resize(min(size, 1024)).webp({ nearLossless: true, quality: 40, effort: 6 }).toBuffer(),
]);
