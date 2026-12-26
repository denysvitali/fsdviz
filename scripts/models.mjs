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
import { createHash } from "node:crypto";
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { MeshoptSimplifier } from "meshoptimizer";
import sharp from "sharp";

const { PI, cos, sin, hypot, min, max, abs, sign, sqrt } = Math;
const clamp = (x, a = 0, b = 1) => min(max(x, a), b);
const mix = (a, b, t) => a + (b - a) * t;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a)); return t * t * (3 - 2 * t); };
const sub = (a, b) => a.map((v, i) => v - b[i]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = (v) => { const l = hypot(...v) || 1; return v.map((x) => x / l); };

/** Triangles with shared, smoothed vertices. */
class Mesh {
  positions = []; uvs = []; indices = []; normals = null;
  vertex(p, uv = [0, 0]) { this.positions.push(p); this.uvs.push(uv); return this.positions.length - 1; }
  tri(a, b, c) { this.indices.push(a, b, c); }
  quad(a, b, c, d) { this.tri(a, b, c); this.tri(a, c, d); }
  smooth() {
    const sum = new Map();
    const key = (p) => p.map((v) => Math.round(v * 1e4)).join();
    for (let i = 0; i < this.indices.length; i += 3) {
      const [a, b, c] = this.indices.slice(i, i + 3).map((j) => this.positions[j]);
      const n = cross(sub(b, a), sub(c, a));
      for (const p of [a, b, c]) {
        const k = key(p), s = sum.get(k) ?? [0, 0, 0];
        sum.set(k, s.map((v, j) => v + n[j]));
      }
    }
    this.normals = this.positions.map((p) => unit(sum.get(key(p)) ?? [0, 1, 0]));
    return this;
  }
  /** One normal per face. */
  flat() {
    const out = new Mesh();
    for (let i = 0; i < this.indices.length; i += 3)
      out.tri(...this.indices.slice(i, i + 3).map((j) => out.vertex(this.positions[j], this.uvs[j])));
    out.normals = [];
    for (let i = 0; i < out.positions.length; i += 3) {
      const [a, b, c] = out.positions.slice(i, i + 3);
      const n = unit(cross(sub(b, a), sub(c, a)));
      out.normals.push(n, n, n);
    }
    return out;
  }
  append(other) {
    const base = this.positions.length;
    if (!other.normals) other.smooth();
    if (!this.normals) this.smooth();
    this.positions.push(...other.positions);
    this.uvs.push(...other.uvs);
    this.normals.push(...other.normals);
    this.indices.push(...other.indices.map((i) => i + base));
    return this;
  }
  move([x, y, z]) { this.positions = this.positions.map((p) => [p[0] + x, p[1] + y, p[2] + z]); return this; }
  /** Shares equal corners; drops degenerate triangles and unused vertices. */
  compact() {
    if (!this.normals) this.smooth();
    const out = new Mesh(), map = new Map();
    out.normals = [];
    const put = (i) => {
      const k = [...this.positions[i], ...this.normals[i], ...this.uvs[i]].map((v) => Math.round(v * 1e4)).join();
      if (!map.has(k)) { map.set(k, out.vertex(this.positions[i], this.uvs[i])); out.normals.push(this.normals[i]); }
      return map.get(k);
    };
    for (let i = 0; i < this.indices.length; i += 3) {
      const t = this.indices.slice(i, i + 3);
      const [a, b, c] = t.map((j) => this.positions[j]);
      if (hypot(...cross(sub(b, a), sub(c, a))) > 1e-9) out.tri(...t.map(put));
    }
    return out;
  }
}

/** An ellipsoid-to-box solid: `power` 1 is round, small is boxy. */
function blob([x, y, z], [rx, ry, rz], power = 1, n = 16, m = 10) {
  const mesh = new Mesh();
  const p = (v) => sign(v) * abs(v) ** power;
  for (let j = 0; j <= m; j++) {
    const b = PI * (j / m - 0.5);
    for (let i = 0; i <= n; i++) {
      const a = (2 * PI * i) / n;
      mesh.vertex([x + rx * p(cos(b)) * p(cos(a)), y + ry * p(sin(b)), z + rz * p(cos(b)) * p(sin(a))], [i / n, j / m]);
    }
  }
  for (let j = 0; j < m; j++)
    for (let i = 0; i < n; i++) {
      const a = j * (n + 1) + i, c = a + n + 1;
      mesh.quad(a, c, c + 1, a + 1);
    }
  return mesh.compact();
}

/** A tapered limb between two points. */
function limb(a, b, ra, rb, n = 10) {
  const mesh = new Mesh(), axis = unit(sub(b, a));
  const u = unit(cross(axis, abs(axis[0]) > 0.8 ? [0, 1, 0] : [1, 0, 0])), v = cross(axis, u);
  const rings = [[-0.8, 0.2], [-0.45, 0.8], [0, 1]].map(([t, r]) => [a, t * ra, r * ra])
    .concat([[0, 1], [0.45, 0.8], [0.8, 0.2]].map(([t, r]) => [b, t * rb, r * rb]));
  for (const [c, along, r] of rings)
    for (let i = 0; i <= n; i++) {
      const [s, k] = [sin((2 * PI * i) / n) * r, cos((2 * PI * i) / n) * r];
      mesh.vertex(c.map((x, j) => x + axis[j] * along + u[j] * k + v[j] * s));
    }
  for (let j = 0; j + 1 < rings.length; j++)
    for (let i = 0; i < n; i++) {
      const p = j * (n + 1) + i, q = p + n + 1;
      mesh.quad(p, p + 1, q + 1, q);
    }
  return mesh.compact();
}

/**
 * A smooth solid through ovals [centre, half width, half depth], along Y or
 * (`upright` false) along Z. It ends in flat caps.
 */
function loft(rings, n = 14, upright = true) {
  const mesh = new Mesh(), at = ([c, a, b], i) => {
    const [x, d] = [a * cos((2 * PI * i) / n), b * sin((2 * PI * i) / n)];
    return upright ? [c[0] + x, c[1], c[2] - d] : [c[0] + x, c[1] + d, c[2]];
  };
  const rows = rings.map((r) => Array.from({ length: n }, (_, i) => mesh.vertex(at(r, i))));
  rows.slice(1).forEach((row, j) => row.forEach((_, i) => { const k = (i + 1) % n; mesh.quad(rows[j][i], rows[j][k], row[k], row[i]); }));
  const [low, high] = [rows[0], rows.at(-1)], [bottom, top] = [rings[0], rings.at(-1)].map(([c]) => mesh.vertex(c));
  low.forEach((_, i) => { const k = (i + 1) % n; mesh.tri(bottom, low[k], low[i]); mesh.tri(top, high[i], high[k]); });
  return mesh;
}

/** A solid of revolution about the X axis from an [x, radius] outline. */
function lathe(outline, n = 36) {
  const mesh = new Mesh();
  for (const [x, r] of outline)
    for (let i = 0; i <= n; i++) mesh.vertex([x, r * cos((2 * PI * i) / n), r * sin((2 * PI * i) / n)]);
  for (let j = 0; j + 1 < outline.length; j++)
    for (let i = 0; i < n; i++) {
      const p = j * (n + 1) + i, q = p + n + 1;
      mesh.quad(p, p + 1, q + 1, q);
    }
  return mesh.compact();
}

function box([x0, y0, z0], [x1, y1, z1], uv = () => [0, 0]) {
  const mesh = new Mesh();
  const face = (...points) => mesh.quad(...points.map((p) => mesh.vertex(p, uv(p))));
  face([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]);
  face([x1, y0, z0], [x0, y0, z0], [x0, y1, z0], [x1, y1, z0]);
  face([x1, y0, z1], [x1, y0, z0], [x1, y1, z0], [x1, y1, z1]);
  face([x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]);
  face([x0, y1, z1], [x1, y1, z1], [x1, y1, z0], [x0, y1, z0]);
  face([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]);
  return mesh.flat();
}

const role = (name, kind, color, metallic, roughness, more = {}) => ({
  name, extras: { role: kind },
  pbrMetallicRoughness: { baseColorFactor: color, metallicFactor: metallic, roughnessFactor: roughness }, ...more,
});
const MATERIALS = {
  bare: role("Underbody", "trim", [0.012, 0.012, 0.014, 1], 0, 0.6, { doubleSided: true }),
  cabin: role("Cabin", "interior", [0.16, 0.17, 0.19, 1], 0, 0.9, { doubleSided: true }),
  seat: role("Seats", "interior", [0.34, 0.35, 0.38, 1], 0, 0.9),
  // The renderer colours these by name.
  ...Object.fromEntries(["shoes", "trousers", "jacket", "skin", "hair"].map((name) => [name, role(name, "trim", [1, 1, 1, 1], 0, 0.9)])),
};

/**
 * GLB writer: tightly packed f32×3, snorm8×3 (+pad), f32×2 and u16.
 * `skins` maps a shell material to its encoded [base, mask] textures.
 */
function glb(name, nodes, skins = {}, traffic = false) {
  const chunks = [], bufferViews = [], accessors = [], meshes = [], materials = [], images = [], used = new Map(), out = [];
  let size = 0;
  const view = (typed, target, stride) => {
    const bytes = Buffer.from(typed.buffer, typed.byteOffset, typed.byteLength);
    const pad = (4 - (bytes.length % 4)) % 4;
    bufferViews.push({ buffer: 0, byteOffset: size, byteLength: bytes.length, target, ...(stride && { byteStride: stride }) });
    chunks.push(bytes, Buffer.alloc(pad));
    size += bytes.length + pad;
    return bufferViews.length - 1;
  };
  const accessor = (a) => accessors.push(a) - 1;
  const shell = (key, textures) => {
    const [base, mask] = textures.map((bytes) => ({ index: images.push({ bufferView: view(bytes), mimeType: "image/webp" }) - 1 }));
    return { name: key, extras: { role: "shell" }, doubleSided: name === "car", pbrMetallicRoughness: { baseColorTexture: base, metallicRoughnessTexture: mask } };
  };
  const primitive = ([key, raw]) => {
    const m = raw.compact(), n = m.positions.length;
    if (!used.has(key)) used.set(key, materials.push(skins[key] ? shell(key, skins[key]) : MATERIALS[key]) - 1);
    const axis = (f) => [0, 1, 2].map((i) => Math.fround(m.positions.reduce((v, p) => f(v, Math.fround(p[i])), f === min ? Infinity : -Infinity)));
    const wide = n > 65535;
    const result = {
      attributes: {
        POSITION: accessor({ bufferView: view(new Float32Array(m.positions.flat()), 34962), componentType: 5126, count: n, type: "VEC3", min: axis(min), max: axis(max) }),
        NORMAL: accessor({ bufferView: view(new Int8Array(m.normals.flatMap((v) => [...v.map((x) => Math.round(x * 127)), 0])), 34962, 4), componentType: 5120, normalized: true, count: n, type: "VEC3" }),
        TEXCOORD_0: accessor({ bufferView: view(new Float32Array(m.uvs.flat()), 34962), componentType: 5126, count: n, type: "VEC2" }),
      },
      indices: accessor({ bufferView: view(wide ? new Uint32Array(m.indices) : new Uint16Array(m.indices), 34963), componentType: wide ? 5125 : 5123, count: m.indices.length, type: "SCALAR" }),
      material: used.get(key),
    };
    // A second triangle list shares the original vertices, UVs and rig.
    // A 24 mm error projects to about a pixel on an 80 px wide car. Our own
    // car only casts its shadow with it, where nothing but the shape counts.
    // Pedestrians use the same switch distance. Allow less error to keep
    // the silhouette of the face and limbs, including in the shadow.
    const person = name === "pedestrian";
    if (!wide && (person || (key === "shell" && m.indices.length >= 600))) {
      const [all, positions] = [new Uint32Array(m.indices), new Float32Array(m.positions.flat())];
      const attributes = new Float32Array(m.normals.flatMap((v, i) => [...v, ...m.uvs[i]]));
      const few = 3 * Math.floor(m.indices.length / 12), flags = ["Permissive", "ErrorAbsolute"];
      const weights = person ? [0.04, 0.04, 0.04, 0, 0] : [0.08, 0.08, 0.08, 0.8, 0.8];
      const [far] = traffic || person
        ? MeshoptSimplifier.simplifyWithAttributes(all, positions, 3, attributes, 5, weights, null, few, person ? 0.007 : 0.024, flags)
        : MeshoptSimplifier.simplify(all, positions, 3, few, 0.012, flags);
      if (far.length && far.length < m.indices.length) {
        result.extras = { farIndices: accessor({ bufferView: view(new Uint16Array(far), 34963), componentType: 5123, count: far.length, type: "SCALAR" }) };
      }
    }
    return result;
  };
  const add = ({ parts = [], children = [], ...node }) => {
    const index = out.push(node) - 1;
    if (parts.length) node.mesh = meshes.push({ name: node.name, primitives: parts.map(primitive) }) - 1;
    if (children.length) node.children = children.map(add);
    return index;
  };
  const roots = nodes.map(add);
  const json = {
    asset: { version: "2.0", generator: "fsdviz scripts/models.mjs" },
    extensionsUsed: ["KHR_mesh_quantization"], extensionsRequired: ["KHR_mesh_quantization"],
    scene: 0, scenes: [{ name, nodes: roots }], nodes: out, meshes, materials, accessors, bufferViews,
    ...(images.length && { images, textures: images.map((_, source) => ({ source })) }), buffers: [{ byteLength: size }],
  };
  let text = JSON.stringify(json);
  text += " ".repeat((4 - (Buffer.byteLength(text) % 4)) % 4);
  const header = Buffer.alloc(20), bin = Buffer.alloc(8), body = Buffer.from(text);
  header.write("glTF", 0); header.writeUInt32LE(2, 4); header.writeUInt32LE(28 + body.length + size, 8);
  header.writeUInt32LE(body.length, 12); header.write("JSON", 16);
  bin.writeUInt32LE(size, 0); bin.write("BIN\0", 4);
  writeFileSync(new URL(`../assets/models/${name}.glb`, import.meta.url), Buffer.concat([header, body, bin, ...chunks]));
  const triangles = meshes.flatMap((m) => m.primitives).reduce((n, p) => n + accessors[p.indices].count / 3, 0);
  console.log(`${name}.glb  ${((28 + body.length + size) / 1024).toFixed(0)} KiB, ${triangles} triangles`);
}

const rotation = (axis, angle) => {
  const c = cos(angle), s = sin(angle);
  return axis === "y" ? [c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0] : [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0];
};

/** Cuts triangles where the linear `side(point)` is 0, if `where(centre)`. */
function slice(mesh, side, where = () => true) {
  const out = new Mesh();
  out.normals = [];
  const put = ([p, n, uv]) => { out.normals.push(n); return out.vertex(p, uv); };
  const lerp = (a, b, t) => a.map((v, i) => mix(v, b[i], t));
  for (let i = 0; i < mesh.indices.length; i += 3) {
    const t = mesh.indices.slice(i, i + 3).map((j) => [mesh.positions[j], mesh.normals[j], mesh.uvs[j]]);
    const d = t.map(([p]) => side(p));
    const centre = [0, 1, 2].map((k) => (t[0][0][k] + t[1][0][k] + t[2][0][k]) / 3);
    if (!where(centre) || d.every((v) => v >= -1e-5) || d.every((v) => v <= 1e-5)) { out.tri(...t.map(put)); continue; }
    for (const s of [1, -1]) {
      const kept = [];
      for (let k = 0; k < 3; k++) {
        const [a, b, da, db] = [t[k], t[(k + 1) % 3], d[k] * s, d[(k + 1) % 3] * s];
        if (da >= 0) kept.push(a);
        if (da * db < 0) kept.push(a.map((v, c) => lerp(v, b[c], da / (da - db))));
      }
      const ids = kept.map(put);
      for (let k = 2; k < ids.length; k++) out.tri(ids[0], ids[k - 1], ids[k]);
    }
  }
  out.normals = out.normals.map(unit);
  return out;
}

/** Splits triangles by `pick(centre, normal)` into named meshes. */
function sort(mesh, pick) {
  const out = {};
  for (let i = 0; i < mesh.indices.length; i += 3) {
    const t = mesh.indices.slice(i, i + 3), [a, b, c] = t.map((j) => mesh.positions[j]);
    const m = (out[pick([0, 1, 2].map((k) => (a[k] + b[k] + c[k]) / 3), unit(cross(sub(b, a), sub(c, a))), [a, b, c])] ??= Object.assign(new Mesh(), { normals: [] }));
    m.tri(...t.map((j) => { m.normals.push(mesh.normals[j]); return m.vertex(mesh.positions[j], mesh.uvs[j]); }));
  }
  return out;
}

/** Fewer triangles, keeping texture seams and the shape within ~1 cm. */
function reduce(mesh, triangles) {
  const m = mesh.compact(), n = m.positions.length;
  if (m.indices.length <= triangles * 3) return m;
  const attributes = new Float32Array(m.normals.flatMap((v, i) => [...v, ...m.uvs[i]]));
  const [indices] = MeshoptSimplifier.simplifyWithAttributes(
    new Uint32Array(m.indices), new Float32Array(m.positions.flat()), 3, attributes, 5, [0.5, 0.5, 0.5, 1, 1], null, triangles * 3, 0.01);
  if (!n) throw Error("empty mesh");
  m.indices = [...indices];
  return m.compact();
}

/** A pinned source model: its mesh and its colour and roughness textures. */
async function source(slug, sha256) {
  const cache = new URL("../node_modules/.cache/models/", import.meta.url), file = new URL(`${slug}.glb`, cache);
  if (!existsSync(file)) {
    const response = await fetch(`https://mint.gg/free-3d-models/download/${slug}.glb`);
    if (!response.ok) throw Error(`${slug}: HTTP ${response.status}`);
    mkdirSync(cache, { recursive: true });
    writeFileSync(file, Buffer.from(await response.arrayBuffer()));
  }
  const bytes = readFileSync(file);
  if (createHash("sha256").update(bytes).digest("hex") !== sha256) throw Error(`${slug}: not the pinned file (${file.pathname})`);
  const size = bytes.readUInt32LE(12), json = JSON.parse(bytes.subarray(20, 20 + size)), start = 28 + size;
  const slot = (view) => bytes.subarray(start + (view.byteOffset ?? 0), start + (view.byteOffset ?? 0) + view.byteLength);
  const [primitive] = json.meshes[0].primitives;
  const read = (index, width) => {
    const a = json.accessors[index], view = slot(json.bufferViews[a.bufferView]).subarray(a.byteOffset ?? 0);
    return Array.from({ length: a.count }, (_, i) => Array.from({ length: width }, (_, k) =>
      a.componentType === 5126 ? view.readFloatLE((i * width + k) * 4) : view.readUInt32LE((i * width + k) * 4)));
  };
  const mesh = new Mesh();
  mesh.positions = read(primitive.attributes.POSITION, 3);
  mesh.normals = read(primitive.attributes.NORMAL, 3);
  mesh.uvs = read(primitive.attributes.TEXCOORD_0, 2);
  mesh.indices = read(primitive.indices, 1).flat();
  const image = (name) => slot(json.bufferViews[json.images.find((i) => i.name === name).bufferView]);
  return { mesh, colour: image("diffuse"), rough: image("orm") };
}

/** Evens out the small dents in the panels. Creases stay. */
function relax(mesh, passes = 8) {
  const at = new Map(), spot = mesh.positions.map((p) => {
    const k = p.map((v) => Math.round(v * 1e4)).join();
    if (!at.has(k)) at.set(k, at.size);
    return at.get(k);
  });
  const here = Array.from(at, () => []), near = Array.from(at, () => new Set());
  spot.forEach((k, i) => here[k].push(i));
  for (let i = 0; i < mesh.indices.length; i += 3) {
    const t = mesh.indices.slice(i, i + 3).map((j) => spot[j]);
    for (const a of t) for (const b of t) near[a].add(b);
  }
  for (let pass = 0; pass < passes; pass++)
    mesh.normals = mesh.normals.map((n, i) => {
      const sum = [...n];
      for (const k of near[spot[i]]) for (const j of here[k]) {
        const m = mesh.normals[j], w = smooth(0.8, 0.95, n[0] * m[0] + n[1] * m[1] + n[2] * m[2]) / here[k].length;
        for (let c = 0; c < 3; c++) sum[c] += w * m[c];
      }
      return unit(sum);
    });
}

/** Turns the nose to -Z, scales to `length` and stands the car on Y 0. */
function place({ mesh }, length, [sx, sy] = [1, 1]) {
  const span = [0, 1, 2].map((k) => mesh.positions.reduce(([a, b], p) => [min(a, p[k]), max(b, p[k])], [Infinity, -Infinity]));
  const s = length / (span[2][1] - span[2][0]), mid = span.map(([a, b]) => (a + b) / 2);
  mesh.positions = mesh.positions.map(([x, y, z]) => [-(x - mid[0]) * s * sx, (y - span[1][0]) * s * sy, -(z - mid[2]) * s]);
  mesh.normals = mesh.normals.map(([x, y, z]) => unit([-x / sx, y / sy, -z]));
  relax(mesh);
}

const paths = (shapes, k) => shapes.map((s) => `<path d="${s[0]}" ${s[3] ? `fill="none" stroke="${s[k]}" ${s[3]}` : `fill="${s[k]}"`}/>`).join("");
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
const PAINT = "#f00", GLASS = "#0f0", LAMP = "#00f", NONE = "#000";
const box2 = (x0, y0, x1, y1, r = 0) => `M${x0 + r} ${y0}H${x1 - r}Q${x1} ${y0} ${x1} ${y0 + r}V${y1 - r}Q${x1} ${y1} ${x1 - r} ${y1}H${x0 + r}Q${x0} ${y1} ${x0} ${y1 - r}V${y0 + r}Q${x0} ${y0} ${x0 + r} ${y0}Z`;
const poly = (...points) => `M${points.map((p) => p.join(" ")).join("L")}Z`;
const disc = (x, y, r) => `M${x - r} ${y}a${r} ${r} 0 1 0 ${2 * r} 0a${r} ${r} 0 1 0 ${-2 * r} 0Z`;
const RED = "#c4141c", CLEAR = "#c9ced6", AMBER = "#c9761a", DARK = "#101216";
/** A lorry's wheel in radii about its hub: the lip, the hand holes and the cap. */
const RIM = [[0.7, "#1a1c1f"], [0.63, "#b9bfc5"], [0.53, "#868d94"]].map(([r, c]) => [disc(0, 0, r), c, NONE]).concat(
  Array.from({ length: 10 }, (_, i) => [disc(0.41 * cos((i * PI) / 5), 0.41 * sin((i * PI) / 5), 0.065), "#1a1c1f", NONE]),
  [[0.27, "#4c5259"], [0.16, "#c5cad0"]].map(([r, c]) => [disc(0, 0, r), c, NONE]));
/** The minivan's five split spokes, with the brake disc behind them. */
const ALLOY = [
  ...[[0.89, "#202328"], [0.7, "#0e1012"], [0.63, "#858c95"], [0.58, "#252931"], [0.48, "#505358"]].map(([r, c]) => [disc(0, 0, r), c, NONE]),
  ...Array.from({ length: 5 }, (_, i) => {
    const a = i * 2 * PI / 5, turn = (x, y) => [x * cos(a) - y * sin(a), x * sin(a) + y * cos(a)];
    return [-1, 1].map((s) => [poly(turn(0.1, 0), turn(0.23, 0), turn(0.59, 0.12 * s), turn(0.56, 0.20 * s), turn(0.12, 0.10 * s)), "#9098a0", NONE]);
  }).flat(),
  [disc(0, 0, 0.16), "#6e747d", NONE], [disc(0, 0, 0.09), "#25292e", NONE],
];
/** A lens: dark housing, then its lit cells. */
const lens = (outline, ...cells) => [[outline, DARK, NONE], ...cells.map(([d, c]) => [d, c, LAMP])];
/** The right half of a plate with nobody's number. It reads the same mirrored, as the left one is. */
const plate = (y, z = 0.26) => [
  [box2(-0.01, y - 0.07, z + 0.02, y + 0.07, 0.01), "#23262b", NONE], [box2(-0.01, y - 0.055, z, y + 0.055, 0.008), "#d5d8db", NONE],
  ...lettering("HO8", 0.072, "#2b2f36", z * 0.52, y).shapes.map(([path, colour, , pen]) => [path, colour, NONE, pen]),
];
/** All of one around (x, y), for bodywork. */
const tag = (x, y) => [[box2(x - 0.27, y - 0.06, x + 0.27, y + 0.06), "#23262b", NONE], [box2(x - 0.26, y - 0.05, x + 0.26, y + 0.05, 0.008), "#d5d8db", NONE], ...lettering("8OH HO8", 0.068, "#2b2f36", x, y).shapes];

// Bold capitals as pen strokes, 100 high: [width, path].
const LETTERS = {
  A: [60, "M7 2L30 91L53 2M15 30H45"], B: [60, "M9 51H30C56 51 56 91 30 91H9V9H32C58 9 58 51 32 51"], C: [60, "M51 70C46 99 9 99 9 50C9 1 46 1 51 30"], E: [56, "M52 91H9V9H52M9 51H46"],
  F: [54, "M50 91H9V1M9 49H44"], H: [60, "M9 1V99M51 1V99M9 50H51"], I: [18, "M9 1V99"], L: [54, "M9 99V9H50"], M: [74, "M9 1V88L37 30L65 88V1"], N: [62, "M9 1V88L53 12V99"],
  O: [62, "M31 91C2 91 2 9 31 9C60 9 60 91 31 91Z"], P: [58, "M9 1V91H30C58 91 58 43 30 43H9"], R: [60, "M9 1V91H30C58 91 58 46 30 46H9M32 46L53 1"], S: [58, "M49 73C44 97 10 96 10 72C10 44 50 58 50 29C50 3 12 3 9 28"],
  U: [60, "M9 99V38C9 -1 51 -1 51 38V99"], W: [84, "M7 99L24 10L42 86L60 10L77 99"], Z: [58, "M8 91H48L10 9H51"], 1: [36, "M4 70L25 90V1"], 4: [60, "M42 1V88L9 29H57"], 7: [54, "M6 91H46L20 1"],
  8: [60, "M30 52C8 52 8 91 30 91C52 91 52 52 30 52C3 52 3 9 30 9C57 9 57 52 30 52Z"], " ": [30, "M0 0"],
};
/** `words` around (x, y), `h` metres tall, and their width. */
function lettering(words, h, colour, x = 0, y = 0) {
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
async function skin(mesh, { colour, rough }, spec) {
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
const encode = (base, mask, size) => Promise.all([
  sharp(base, { raw: { width: size, height: size, channels: 3 } }).webp({ quality: 84, effort: 6, smartSubsample: true }).toBuffer(),
  sharp(mask, { raw: { width: size, height: size, channels: 3 } }).resize(min(size, 1024)).webp({ nearLossless: true, quality: 40, effort: 6 }).toBuffer(),
]);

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
/** Moves bodywork that made a vehicle longer back over the origin. */
function centred(nodes) {
  const ends = nodes.flatMap(({ translation: [, , z] = [0, 0, 0], parts }) => parts.flatMap(([, m]) => m.positions.map((p) => p[2] + z)));
  const mid = (ends.reduce((a, b) => min(a, b)) + ends.reduce((a, b) => max(a, b))) / 2;
  if (abs(mid) > 0.02) for (const n of nodes) if (n.translation) n.translation[2] -= mid; else for (const m of new Set(n.parts.map(([, m]) => m))) m.move([0, 0, -mid]);
  return nodes;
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

// Swiss liveries: fluorescent orange on white for the police, on lemon for ambulances.
const [LEMON, GLOW, INK, FIRE, ORANGE, YELLOW] = ["#dfe81c", "#ff5518", "#121417", "#aa1a1c", "#e2650f", "#f0b20c"];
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
function prism(outline, half, pick, x = 0) {
  const area = outline.reduce((sum, [z, y], i) => { const [w, v] = outline[(i + 1) % outline.length]; return sum + z * v - w * y; }, 0);
  const o = area > 0 ? outline : outline.toReversed(), mesh = new Mesh();
  const [left, right] = [x - half, x + half].map((at) => o.map(([z, y]) => mesh.vertex([at, y, z])));
  for (let i = 2; i < o.length; i++) { mesh.tri(left[0], left[i - 1], left[i]); mesh.tri(right[0], right[i], right[i - 1]); }
  o.forEach((_, i) => { const j = (i + 1) % o.length; mesh.quad(left[i], right[i], right[j], left[j]); });
  return paper(mesh.flat(), pick);
}
const slab = ([x0, y0, z0], [x1, y1, z1], pick) => prism([[z0, y0], [z1, y0], [z1, y1], [z0, y1]], (x1 - x0) / 2, pick, (x0 + x1) / 2);
const all = (...meshes) => meshes.flat().reduce((sum, m) => sum.append(m), Object.assign(new Mesh(), { normals: [] }));
const both = (part) => [-1, 1].flatMap(part);
const tinted = (mesh, pick) => { mesh.uvs = mesh.uvs.map(() => pick()); return mesh; };
/** The left and right wheel of an axle about its hub. */
const wheels = (uv, x, r, w, hub = "steel") => all(both((side) => {
  const face = [[0.38, 0], [0.38, 0.17], [0.2, 0.22], [0.2, 0.44], [0.46, 0.52], [0.46, 0.6]].map(([a, b]) => [a * w, b * r]);
  const nuts = Array.from({ length: 6 }, (_, i) => blob([side * 0.21 * w, 0.33 * r * cos((i * PI) / 3), 0.33 * r * sin((i * PI) / 3)], [0.03, 0.055 * r, 0.055 * r], 1, 6, 4));
  return [tinted(lathe([[-w / 2, r * 0.55], [-w / 2, r * 0.9], [-w * 0.36, r], [w * 0.36, r], [w / 2, r * 0.9], [w / 2, r * 0.55]], 28), uv.tyre),
    tinted(lathe([...face.map(([a, b]) => [-a, b]), ...face.toReversed()], 20), uv[hub]), ...nuts.map((m) => tinted(m, uv.dark))].map((m) => m.move([side * x, 0, 0]));
}));
/** A mudguard over each wheel of an axle. */
const arches = (uv, x, z, r, half = 0.08) => both((side) => Array.from({ length: 8 }, (_, i) => {
  const at = (k, q) => [z + q * r * cos((k * PI) / 8), r + q * r * sin((k * PI) / 8)];
  return prism([at(i, 1.12), at(i, 1.26), at(i + 1, 1.26), at(i + 1, 1.12)], half, uv.dark, side * x);
}));
/** Mirrors on arms beside a cab, their tops at `y`. */
const mirrors = (uv, x, y, z, h = 0.5) => both((side) => [
  slab([side * (x + 0.15) - 0.09, y - h, z - 0.05], [side * (x + 0.15) + 0.09, y, z + 0.05], uv.dark), tinted(limb([side * (x - 0.12), y + 0.03, z + 0.08], [side * (x + 0.15), y + 0.03, z], 0.022, 0.022, 6), uv.dark)]);
/** A number plate at `y` whose face is at `z`. */
const number = (uv, y, z) => slab([-0.27, y - 0.06, z - 0.02], [0.27, y + 0.06, z], (p, n) => (n[2] > 0.5 ? uv.plate(p[0] + 0.27, p[1] - y + 0.06) : uv.dark()));
/** Beacons across the roof at `y`. They stay dark: no message tells whether they flash. */
const lightbar = (uv, half, y, z, colour = "blue") => [
  slab([-half, y, z - 0.12], [half, y + 0.05, z + 0.12], uv.dark), ...both((side) => slab([side * half * 0.62 - half * 0.36, y + 0.04, z - 0.13], [side * half * 0.62 + half * 0.36, y + 0.15, z + 0.13], uv[colour])),
  slab([-half * 0.22, y + 0.04, z - 0.11], [half * 0.22, y + 0.12, z + 0.11], uv.white)];
const beacon = (uv, x, y, z, colour = "amber") => { // a drum on a foot
  const m = tinted(lathe([[0, 0], [0, 0.085], [0.13, 0.075], [0.15, 0.04], [0.15, 0]], 14), uv[colour]), up = ([a, b, c]) => [-b, a, c];
  m.positions = m.positions.map(up).map(([a, b, c]) => [a + x, b + y, c + z]); m.normals = m.normals.map(up);
  return m;
};
/** Brake light, indicator and reverse light on both sides of a tail. */
const tails = (uv, x, y, z, s = 1) => both((side) => [["brake", 0.2, 0.36], ["turn", 0.1, 0.19], ["beam", 0, 0.09]]
  .map(([lamp, a, b]) => slab([side * x - 0.09 * s, y + a * s, z - 0.02], [side * x + 0.09 * s, y + b * s, z + 0.03], uv[lamp])));
/** Slanting stripes from the middle outwards. */
const chevrons = (y0, y1, colour, step = 0.36, reach = 1.6) => Array.from({ length: Math.ceil((reach + y1 - y0) / step) }, (_, i) => {
  const x = i * step;
  return [poly([x, y0], [x + step / 2, y0], [x + step / 2 - (y1 - y0), y1], [x - (y1 - y0), y1]), colour, PAINT];
});
/** The highest point of the body near `z`. */
const roofline = (nodes, z) => nodes[0].parts[0][1].positions.reduce((top, p) => (abs(p[2] - z) < 0.2 && abs(p[0]) < 0.5 ? max(top, p[1]) : top), 0);
/** Adds bodywork to a finished shell. */
const equip = (build, panels) => async (nodes, skins) => {
  const { uv, skin } = await bodywork(panels);
  skins.kit = skin;
  nodes[0].parts.push(["kit", all(build(uv, nodes))]);
};
/** A vehicle made only of bodywork: `axles` are [z, radius, track, width]. */
async function machine(name, axles, build, panels) {
  const { uv, skin } = await bodywork(panels);
  glb(name, centred([{ name: "Body", parts: [["kit", all(build(uv))]] },
    ...axles.map(([z, r, x, w, hub], i) => ({ name: `Axle_${i}`, translation: [0, r, z], parts: [["kit", wheels(uv, x, r, w, hub)]] }))]), { kit: skin }, true);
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
