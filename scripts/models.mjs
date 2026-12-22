// models: builds the generic vehicles and the pedestrian in assets/models
// from curves (`npm run models`; the output is committed). Nothing here is
// traced from a real car. Car coordinates: metres, +X right, +Y up, -Z
// forward, wheels on Y 0. The renderer relies on
//   - node names for moving parts (viewer/src/render/wheels.rs),
//   - material names and `extras.role` (viewer/src/render/material.rs),
//   - lamp positions of layout 0 (viewer/src/render/layers/indicators.rs),
//   - profiles for traffic glazing (viewer/src/analysis/traffic_body.rs).
import { mkdirSync, writeFileSync } from "node:fs";

const { PI, cos, sin, hypot, min, max, abs, sign, sqrt } = Math;
const clamp = (x, a = 0, b = 1) => min(max(x, a), b);
const mix = (a, b, t) => a + (b - a) * t;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a)); return t * t * (3 - 2 * t); };
const sub = (a, b) => a.map((v, i) => v - b[i]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = (v) => { const l = hypot(...v) || 1; return v.map((x) => x / l); };

/** Monotone interpolation through [z, value] knots, flat beyond the ends. */
function curve(knots) {
  const n = knots.length;
  const slope = knots.slice(1).map(([z, v], i) => (v - knots[i][1]) / (z - knots[i][0]));
  const tangent = knots.map((_, i) => {
    const [a, b] = [slope[i - 1], slope[i]];
    if (a === undefined || b === undefined || a * b <= 0) return 0;
    return (2 * a * b) / (a + b);
  });
  return (z) => {
    if (z <= knots[0][0]) return knots[0][1];
    if (z >= knots[n - 1][0]) return knots[n - 1][1];
    const i = knots.findIndex(([k]) => k > z) - 1;
    const h = knots[i + 1][0] - knots[i][0], t = (z - knots[i][0]) / h;
    return (2 * t ** 3 - 3 * t * t + 1) * knots[i][1] + (t ** 3 - 2 * t * t + t) * h * tangent[i]
      + (3 * t * t - 2 * t ** 3) * knots[i + 1][1] + (t ** 3 - t * t) * h * tangent[i + 1];
  };
}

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

// Rows of a cross-section, from the middle of the floor to the middle of
// the roof: 0–3 floor, 4–11 side, 12–17 pillar and side glass, 18–24 roof.
const FLOOR = 3, SIDE = 11, GLASS = 17, ROWS = 24;

/**
 * A car body lofted along Z. `s` gives curves of z: `top` (roof line),
 * `belt`, `bottom`, `half` (plan width) and the axles with their arch radius.
 */
function loft(s, stations = 84) {
  const { z0, z1, top, belt, bottom, half, axles, arch, lean = 0.74, cuts = [] } = s;
  // Bunch the sections at both ends to round the bumpers, and snap one to
  // each cut so panel gaps and pillars stay straight.
  const zs = Array.from({ length: stations + 1 }, (_, i) => {
    const t = i / stations;
    return mix(z0, z1, mix(t, (1 - cos(PI * t)) / 2, 0.72));
  });
  for (const c of cuts) {
    let best = 1;
    for (let i = 1; i < stations; i++) if (abs(zs[i] - c) < abs(zs[best] - c)) best = i;
    zs[best] = c;
  }
  const grid = zs.map((z, i) => {
    const w = half(z), yt = top(z), yb = min(bottom(z), yt - 0.02), sill = min(belt(z), yt - 0.004);
    const glassy = clamp((yt - sill) / 0.38);
    const ring = [];
    for (let r = 0; r <= ROWS; r++) {
      let x, y;
      if (r <= FLOOR) {
        x = w * 0.9 * (r / FLOOR); y = yb;
      } else if (r <= SIDE) {
        const t = (r - FLOOR) / (SIDE - FLOOR);
        x = w * (0.9 + 0.1 * sin(min(1, t * 2.3) * PI / 2) - 0.045 * smooth(0.55, 1, t));
        y = mix(yb, sill, t);
      } else if (r <= GLASS) {
        const t = (r - SIDE) / (GLASS - SIDE);
        x = w * mix(0.955, mix(0.8, lean, glassy), t ** 1.12);
        y = mix(sill, yt - 0.055 * glassy - 0.012, t);
      } else {
        const t = (r - GLASS) / (ROWS - GLASS);
        const edge = w * mix(0.8, lean, glassy);
        x = edge * (1 - t);
        y = yt - (0.055 * glassy + 0.012) * (1 - t) ** 2.6;
      }
      // Wheel arches push the lower side up into the body.
      if (r >= 1 && r <= SIDE)
        for (const a of axles) {
          const d = abs(z - a);
          if (d < arch) y = max(y, min(s.hub + sqrt(arch * arch - d * d), sill - 0.03 + 0.03 * (r / SIDE)));
        }
      ring.push([x, y, z]);
    }
    return { ring, u: i / stations };
  });
  return { grid, zs, stations };
}

/**
 * The faces of a loft that `pick(z, row, side)` keeps; both sides. Every
 * panel takes the whole body's normals, so light flows across the gaps.
 */
function skin(body, pick, uv = (u, v) => [u, v], caps = true) {
  const mesh = faces(body, pick, uv, caps);
  const key = (p) => p.map((v) => Math.round(v * 1e4)).join();
  if (!body.normals) {
    const all = faces(body, () => true, uv, true).smooth();
    body.normals = new Map(all.positions.map((p, i) => [key(p), all.normals[i]]));
  }
  mesh.normals = mesh.positions.map((p) => body.normals.get(key(p)));
  return mesh;
}

function faces(body, pick, uv, caps) {
  const mesh = new Mesh();
  const { grid, stations } = body;
  for (const side of [1, -1]) {
    const at = (i, r) => {
      const [x, y, z] = grid[i].ring[r];
      return mesh.vertex([x * side, y, z], uv(grid[i].u, r / ROWS));
    };
    const face = (a, b, c, d) => (side > 0 ? mesh.quad(a, b, c, d) : mesh.quad(d, c, b, a));
    for (let i = 0; i < stations; i++)
      for (let r = 0; r < ROWS; r++)
        if (pick((grid[i].ring[r][2] + grid[i + 1].ring[r][2]) / 2, r, side))
          face(at(i, r), at(i, r + 1), at(i + 1, r + 1), at(i + 1, r));
    // Close both ends row by row: floor points pair with roof points.
    if (caps)
      for (const i of [0, stations]) {
        if (!pick(grid[i].ring[0][2], SIDE - 1, side)) continue;
        for (let r = 0; r < ROWS / 2; r++) {
          const q = [at(i, r), at(i, r + 1), at(i, ROWS - r - 1), at(i, ROWS - r)];
          if (i === 0) face(...q.reverse()); else face(...q);
        }
      }
  }
  return mesh;
}

/** Nearest hit of a ray with a mesh, or null. */
function cast(mesh, origin, dir) {
  let best = Infinity;
  for (let i = 0; i < mesh.indices.length; i += 3) {
    const [a, b, c] = [0, 1, 2].map((k) => mesh.positions[mesh.indices[i + k]]);
    const e1 = sub(b, a), e2 = sub(c, a), p = cross(dir, e2), det = e1[0] * p[0] + e1[1] * p[1] + e1[2] * p[2];
    if (abs(det) < 1e-10) continue;
    const s = sub(origin, a), u = (s[0] * p[0] + s[1] * p[1] + s[2] * p[2]) / det;
    if (u < 0 || u > 1) continue;
    const q = cross(s, e1), v = (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2]) / det;
    if (v < 0 || u + v > 1) continue;
    const t = (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) / det;
    if (t > 0 && t < best) best = t;
  }
  return best < Infinity ? origin.map((o, i) => o + dir[i] * best) : null;
}

/**
 * A patch laid onto a body: `point(u, v)` gives a point in front of it and
 * the ray's direction, `lift` how far the patch stands proud.
 */
function decal(body, point, nu, nv, lift = 0.006) {
  const mesh = new Mesh(), at = [];
  for (let j = 0; j <= nv; j++)
    for (let i = 0; i <= nu; i++) {
      const [origin, dir] = point(i / nu, j / nv);
      const hit = cast(body, origin, dir);
      at.push(hit && mesh.vertex(hit.map((h, k) => h - dir[k] * lift), [i / nu, j / nv]));
    }
  for (let j = 0; j < nv; j++)
    for (let i = 0; i < nu; i++) {
      const q = [j * (nu + 1) + i, j * (nu + 1) + i + 1, (j + 1) * (nu + 1) + i + 1, (j + 1) * (nu + 1) + i].map((k) => at[k]);
      if (q.some((k) => k == null)) continue;
      const [a, b, c] = q.map((k) => mesh.positions[k]);
      const n = cross(sub(b, a), sub(c, a)), [, dir] = point(0.5, 0.5);
      if (n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2] < 0) mesh.quad(...q); else mesh.quad(...q.reverse());
    }
  return mesh;
}

const role = (name, kind, color, metallic, roughness, more = {}) => ({
  name, extras: { role: kind },
  pbrMetallicRoughness: { baseColorFactor: color, metallicFactor: metallic, roughnessFactor: roughness }, ...more,
});
const MATERIALS = {
  paint: role("Paint", "paint", [0.03, 0.09, 0.3, 1], 0.3, 0.3, { doubleSided: true }),
  glass: role("GlassSkybox", "glass", [0.01, 0.015, 0.02, 0.8], 0, 0.05, { alphaMode: "BLEND" }),
  trim: role("Exterior", "trim", [0.02, 0.021, 0.024, 1], 0.1, 0.5, { doubleSided: true }),
  bare: role("Underbody", "trim", [0.012, 0.012, 0.014, 1], 0, 0.6, { doubleSided: true }),
  silver: role("Lights", "light", [0.36, 0.39, 0.43, 1], 0.4, 0.25),
  clear: role("Lights_Reverse", "light", [0.75, 0.77, 0.8, 1], 0.3, 0.25),
  red: role("Lights_Rear", "light", [0.55, 0.012, 0.016, 1], 0.2, 0.25),
  tyre: role("Tyre", "tyre", [0.02, 0.02, 0.022, 1], 0, 0.8),
  rim: role("Rim", "wheel", [0.24, 0.255, 0.275, 1], 0.6, 0.3),
  well: role("Rim_Dark", "wheel", [0.012, 0.013, 0.015, 1], 0.3, 0.5),
  brake: role("Brake", "brake", [0.3, 0.3, 0.32, 1], 0.9, 0.3),
  cabin: role("Cabin", "interior", [0.16, 0.17, 0.19, 1], 0, 0.9, { doubleSided: true }),
  seat: role("Seats", "interior", [0.34, 0.35, 0.38, 1], 0, 0.9),
  body: role("body", "trim", [1, 1, 1, 1], 0.4, 0.3),
  ground: role("Ground_Plane", "ground", [0, 0, 0, 0.5], 0, 1, { alphaMode: "BLEND" }),
};

/** GLB writer: tightly packed f32×3, snorm8×3 (+pad), f32×2 and u16. */
function glb(name, nodes) {
  const chunks = [], bufferViews = [], accessors = [], meshes = [], materials = [], used = new Map(), out = [];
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
  const primitive = ([key, raw]) => {
    const m = raw.compact(), n = m.positions.length;
    if (!used.has(key)) used.set(key, materials.push(MATERIALS[key]) - 1);
    const axis = (f) => [0, 1, 2].map((i) => Math.fround(m.positions.reduce((v, p) => f(v, Math.fround(p[i])), f === min ? Infinity : -Infinity)));
    const wide = n > 65535;
    return {
      attributes: {
        POSITION: accessor({ bufferView: view(new Float32Array(m.positions.flat()), 34962), componentType: 5126, count: n, type: "VEC3", min: axis(min), max: axis(max) }),
        NORMAL: accessor({ bufferView: view(new Int8Array(m.normals.flatMap((v) => [...v.map((x) => Math.round(x * 127)), 0])), 34962, 4), componentType: 5120, normalized: true, count: n, type: "VEC3" }),
        TEXCOORD_0: accessor({ bufferView: view(new Float32Array(m.uvs.flat()), 34962), componentType: 5126, count: n, type: "VEC2" }),
      },
      indices: accessor({ bufferView: view(wide ? new Uint32Array(m.indices) : new Uint16Array(m.indices), 34963), componentType: wide ? 5125 : 5123, count: m.indices.length, type: "SCALAR" }),
      material: used.get(key),
    };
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
    scene: 0, scenes: [{ name, nodes: roots }], nodes: out, meshes, materials, accessors, bufferViews, buffers: [{ byteLength: size }],
  };
  let text = JSON.stringify(json);
  text += " ".repeat((4 - (Buffer.byteLength(text) % 4)) % 4);
  const header = Buffer.alloc(20), bin = Buffer.alloc(8), body = Buffer.from(text);
  header.write("glTF", 0); header.writeUInt32LE(2, 4); header.writeUInt32LE(28 + body.length + size, 8);
  header.writeUInt32LE(body.length, 12); header.write("JSON", 16);
  bin.writeUInt32LE(size, 0); bin.write("BIN\0", 4);
  writeFileSync(new URL(`../assets/models/${name}.glb`, import.meta.url), Buffer.concat([header, body, bin, ...chunks]));
  const triangles = accessors.filter((a) => a.type === "SCALAR").reduce((n, a) => n + a.count / 3, 0);
  console.log(`${name}.glb  ${((28 + body.length + size) / 1024).toFixed(0)} KiB, ${triangles} triangles`);
}

/** A tyre, a dark well and spokes around the X axis; `side` faces out. */
function wheel(radius, width, side, spokes = 5) {
  const w = width / 2, rim = radius * 0.72;
  const outward = (points) => (side > 0 ? points : points.map(([x, r]) => [-x, r]).reverse());
  const tyre = lathe(outward([[w * 0.72, rim], [w * 0.95, rim * 1.06], [w, radius * 0.88], [w * 0.8, radius * 0.985], [w * 0.4, radius], [-w * 0.4, radius], [-w * 0.8, radius * 0.985], [-w, radius * 0.88], [-w * 0.9, rim]].reverse()));
  const well = lathe(outward([[w * 0.1, 0.001], [w * 0.1, rim * 0.8], [w * 0.7, rim]].reverse()));
  const face = lathe(outward([[w * 0.78, rim * 0.93], [w * 0.86, rim * 0.97], [w * 0.74, rim * 1.02]].reverse()));
  face.append(lathe(outward([[w * 0.8, 0.001], [w * 0.76, rim * 0.17], [w * 0.4, rim * 0.21]].reverse()), 0));
  for (let k = 0; k < spokes; k++) {
    const a = (2 * PI * k) / spokes, spoke = new Mesh();
    const put = (r, t, x) => spoke.vertex([side * x, r * cos(a) - t * sin(a), r * sin(a) + t * cos(a)]);
    for (const [s0, s1] of [[-1, -0.12], [0.12, 1]]) {
      const [i0, i1, o1, o0] = [put(rim * 0.12, s0 * rim * 0.13, w * 0.76), put(rim * 0.12, s1 * rim * 0.13, w * 0.76), put(rim * 0.96, s1 * rim * 0.24, w * 0.8), put(rim * 0.96, s0 * rim * 0.24, w * 0.8)];
      if (side > 0) spoke.quad(i0, i1, o1, o0); else spoke.quad(o0, o1, i1, i0);
    }
    face.append(spoke.flat());
  }
  return [["tyre", tyre], ["well", well], ["rim", face]];
}

const rotation = (axis, angle) => {
  const c = cos(angle), s = sin(angle);
  return axis === "y" ? [c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0] : [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0];
};

/** The recording car: closed panels hinge, wheels turn, lamps light. */
function car() {
  const axles = [-1.43, 1.445], hub = 0.338;
  const cuts = [-0.98, 0.1, 0.2, 1.02, 1.42];
  const s = {
    z0: -2.335, z1: 2.345, hub, axles, arch: 0.385, lean: 0.7, cuts,
    top: curve([[-2.335, 0.56], [-2.3, 0.67], [-2.17, 0.75], [-1.7, 0.855], [-1.12, 0.945], [-0.86, 1.0], [-0.12, 1.385], [0.3, 1.445], [0.75, 1.42], [1.45, 1.205], [1.86, 1.075], [2.2, 1.045], [2.3, 1.0], [2.345, 0.8]]),
    belt: curve([[-2.335, 0.55], [-2.17, 0.71], [-1.6, 0.84], [-0.9, 0.93], [0.4, 0.965], [1.5, 0.995], [2.2, 0.98], [2.345, 0.78]]),
    bottom: curve([[-2.335, 0.36], [-2.25, 0.235], [-1.9, 0.19], [1.9, 0.2], [2.25, 0.3], [2.345, 0.45]]),
    half: curve([[-2.335, 0.6], [-2.28, 0.72], [-2.12, 0.835], [-1.75, 0.9], [-0.9, 0.925], [1.2, 0.925], [1.9, 0.885], [2.2, 0.81], [2.31, 0.73], [2.345, 0.66]]),
  };
  const body = loft(s, 96);
  const shell = skin(body, () => true);
  const [cowl, b0, b1, rear, tail] = [-0.98, 0.1, 0.2, 1.02, 1.42];
  const window = (z, r) => r >= SIDE + 1 && r < GLASS && ((z > cowl + 0.18 && z < b0) || (z > b1 && z < 1.36));
  const screen = (z, r) => r >= GLASS + 1 && ((z > cowl + 0.1 && z < -0.14) || (z > -0.02 && z < 0.72) || (z > 0.84 && z < 1.76));
  const glazed = (z, r) => window(z, r) || screen(z, r);
  const door = (z, r) => (r < 5 || r >= GLASS || z < cowl || z >= rear ? -1 : z < (b0 + b1) / 2 ? 0 : 1);
  const hood = (z, r) => r >= SIDE + 2 && z > -2.14 && z < cowl;
  const trunk = (z, r) => r >= GLASS && z > 0.84 && z < 2.24;
  const port = (z, r, side) => side < 0 && r >= SIDE - 2 && r < SIDE && z > 1.76 && z < 1.94;
  const floor = (z, r) => r < FLOOR + 1;
  const fixed = (z, r, side) => door(z, r) < 0 && !hood(z, r) && !trunk(z, r) && !port(z, r, side);
  // The rear plate faces z ≈ 2.26 (glb.rs `rear_plate`).
  const patch = (z, x0, x1, y0, y1, nu, nv, lift) => decal(shell, (u, v) => {
    const x = mix(x0, x1, u);
    return [[x, mix(y0(x), y1(x), v), z], [0, 0, -sign(z)]];
  }, nu, nv, lift);
  const both = (f) => { const m = f(1); return m.append(f(-1)); };
  const guide = (x) => 0.634 + 1.18 * (x - 0.6) ** 2;
  const head = both((k) => patch(-4, k * 0.47, k * 0.79, (x) => guide(abs(x)) - 0.028, (x) => 0.728 - 0.09 * (abs(x) - 0.55) ** 2, 22, 7, 0.008));
  const lens = both((k) => patch(4, k * 0.385, k * 0.75, () => 0.828, (x) => 0.958 - 0.32 * (abs(x) - 0.65) ** 2, 22, 9, 0.006));
  const turn = both((k) => patch(4, k * 0.601, k * 0.696, () => 0.875, () => 0.905, 6, 2, 0.011));
  const reverse = both((k) => patch(4, k * 0.42, k * 0.585, () => 0.856, () => 0.9, 8, 2, 0.011));
  const stop = decal(shell, (u, v) => [[mix(-0.2, 0.2, u), 3, mix(1.66, 1.7, v)], [0, -1, 0]], 8, 1, 0.012);
  const low = patch(4, -0.68, 0.68, () => 0.36, () => 0.5, 20, 3, 0.007);
  const intake = patch(-4, -0.6, 0.6, () => 0.3, () => 0.43, 20, 3, 0.007);
  const badge = both((k) => decal(shell, (u, v) => [[k * 3, mix(0.727, 0.761, v), mix(-1.125, -1.025, u)], [-k, 0, 0]], 8, 4, 0.006));
  const handles = (i, side) => decal(shell, (u, v) => [[side * 3, mix(0.862, 0.886, v), (i ? 0.8 : -0.12) + mix(0, 0.17, u)], [-side, 0, 0]], 6, 1, 0.01);

  const wheels = [["LF", -1, 0], ["RF", 1, 0], ["LR", -1, 1], ["RR", 1, 1]].map(([id, side, axle]) => {
    const at = [side * 0.795, hub, axles[axle]];
    const caliper = blob([-side * 0.01, 0.13, side * 0], [0.04, 0.05, 0.1], 0.6, 10, 6);
    return [
      { name: `Wheel_${id}`, translation: at, parts: wheel(hub - 0.002, 0.235, side) },
      { name: `Brakes_${id}`, translation: at, parts: [["brake", caliper]] },
    ];
  }).flat();
  const hinge = (name, pivot, turnBy, parts, children = []) => ({
    name, translation: pivot,
    extras: { open: { matrix: [...turnBy, ...pivot, 1] } },
    parts: parts.map(([k, m]) => [k, m.compact().move(pivot.map((v) => -v))]), children,
  });
  const panels = [[0, -1, "LF"], [0, 1, "RF"], [1, -1, "LR"], [1, 1, "RR"]].map(([i, side, id]) => {
    const mine = (z, r, k) => k === side && door(z, r) === i;
    const card = skin(body, (z, r, k) => mine(z, r, k) && r < SIDE, undefined, false);
    card.positions = card.positions.map(([x, y, z]) => [x - side * 0.045, y, z]);
    const parts = [
      ["paint", skin(body, (z, r, k) => mine(z, r, k) && !window(z, r) && r <= SIDE, undefined, false)],
      ["trim", skin(body, (z, r, k) => mine(z, r, k) && !window(z, r) && r > SIDE, undefined, false).append(handles(i, side))],
      ["glass", skin(body, (z, r, k) => mine(z, r, k) && window(z, r), undefined, false)],
      ["cabin", card],
    ];
    if (i === 0) {
      parts[0][1].append(blob([side * 0.985, 0.995, -0.66], [0.105, 0.066, 0.075], 0.7));
      parts[1][1].append(limb([side * 0.85, 0.94, -0.68], [side * 0.93, 0.965, -0.67], 0.03, 0.025));
    }
    return hinge(`Door_${id}_Spatial`, [side * 0.9, 0.6, i ? (b0 + b1) / 2 : cowl], rotation("y", side * -1.12), parts);
  });
  const steering = { name: "Steering_Wheel_Spatial", translation: [-0.37, 0.9, -0.36], parts: [["cabin", (() => {
    const ring = lathe(Array.from({ length: 11 }, (_, i) => [0.014 * sin((2 * PI * i) / 10), 0.175 + 0.014 * cos((2 * PI * i) / 10)]), 28);
    return ring.append(blob([0, 0, 0], [0.025, 0.055, 0.07], 0.7, 10, 6)).append(box([-0.008, -0.018, -0.17], [0.008, 0.018, 0.17]));
  })()]] };
  // The column's local +X points forward and slightly down.
  const [c, k] = [cos(0.42), sin(0.42)];
  steering.matrix = [0, -k, -c, 0, 0, c, -k, 0, 1, 0, 0, 0, ...steering.translation, 1];
  delete steering.translation;
  const seat = (x, z) => blob([x, 0.5, z], [0.25, 0.09, 0.26], 0.55).append(limb([x - 0.1, 0.55, z + 0.24], [x - 0.09, 1.04, z + 0.42], 0.1, 0.075))
    .append(limb([x + 0.1, 0.55, z + 0.24], [x + 0.09, 1.04, z + 0.42], 0.1, 0.075)).append(blob([x, 1.17, z + 0.45], [0.12, 0.08, 0.05], 0.7));
  const interior = box([-0.74, 0.3, -0.9], [0.74, 0.34, 1.75]).append(blob([0, 0.84, -0.78], [0.76, 0.1, 0.26], 0.5))
    .append(box([-0.13, 0.34, -0.7], [0.13, 0.6, 0.45])).append(box([-0.2, 0.93, -0.55], [0.2, 1.12, -0.53]));
  const seats = seat(-0.37, -0.02).append(seat(0.37, -0.02)).append(blob([0, 0.5, 0.9], [0.66, 0.1, 0.27], 0.45)).append(blob([0, 0.82, 1.2], [0.66, 0.29, 0.09], 0.45));
  glb("car", [
    { name: "Body", parts: [
      ["paint", skin(body, (z, r, k) => fixed(z, r, k) && !floor(z, r) && !glazed(z, r))],
      ["bare", skin(body, (z, r) => floor(z, r) && door(z, r) < 0, undefined, false)],
      ["glass", skin(body, (z, r, k) => fixed(z, r, k) && glazed(z, r), undefined, false)],
      ["trim", low.append(intake).append(badge)],
      ["silver", head], ["red", lens.append(stop)], ["clear", turn.append(reverse)],
    ] },
    { name: "Interior", parts: [["cabin", interior], ["seat", seats]] },
    steering, ...wheels, ...panels,
    hinge("Hood_Spatial", [0, 0.96, cowl], rotation("x", 0.95), [["paint", skin(body, hood, undefined, false)]]),
    hinge("Trunk_Spatial", [0, 1.4, 0.84], rotation("x", -0.95), [
      ["paint", skin(body, (z, r) => trunk(z, r) && !glazed(z, r), undefined, false)],
      ["glass", skin(body, (z, r) => trunk(z, r) && glazed(z, r), undefined, false)],
    ]),
    hinge("Charge_Cap_Spatial", [-0.9, 0.9, 1.76], rotation("y", 1.5), [["paint", skin(body, port, undefined, false)]]),
  ]);
}

/** A road user's one-material shell. The renderer paints glass and lamps. */
function shell(name, spec, extra = []) {
  const { axles, radius, width } = spec;
  const mesh = skin(loft({ hub: radius, arch: radius + 0.055, ...spec }, 72), () => true, (u, v) => [u * 0.98 + 0.01, v * 0.88 + 0.01]);
  mesh.smooth();
  for (const z of axles)
    for (const side of [-1, 1]) {
      const tyre = new Mesh();
      for (const [, m] of wheel(radius - 0.004, 0.23, side, 5)) tyre.append(m);
      mesh.append(tyre.move([side * (width / 2 - 0.125), radius, z]));
    }
  for (const m of extra) mesh.append(m);
  glb(name, [{ name, parts: [["body", mesh], ["ground", ground(width, spec.z1 - spec.z0)]] }]);
}
const ground = (w, l) => {
  const m = new Mesh();
  m.quad(...[[-1, 1], [1, 1], [1, -1], [-1, -1]].map(([x, z]) => m.vertex([x * w * 0.55, 0.01, z * l * 0.52], [(x + 1) / 2, (z + 1) / 2])));
  return m;
};
const plan = (z0, z1, w, nose = 0.28, tail = 0.2) => curve([[z0, w * 0.68], [z0 + nose * 0.35, w * 0.84], [z0 + nose, w * 0.95], [z0 + nose * 3, w], [z1 - tail * 3, w], [z1 - tail, w * 0.96], [z1 - tail * 0.3, w * 0.87], [z1, w * 0.74]]);
const under = (z0, z1, y) => curve([[z0, y + 0.18], [z0 + 0.12, y + 0.03], [z0 + 0.5, y], [z1 - 0.5, y], [z1 - 0.12, y + 0.06], [z1, y + 0.22]]);

function traffic() {
  shell("sedan", {
    z0: -2.42, z1: 2.42, width: 1.86, radius: 0.365, axles: [-1.576, 1.412],
    top: curve([[-2.42, 0.6], [-2.36, 0.72], [-2.1, 0.82], [-1.3, 0.96], [-1.12, 0.99], [-0.35, 1.4], [0.2, 1.47], [0.85, 1.43], [1.75, 1.1], [2.2, 1.06], [2.36, 1.0], [2.42, 0.82]]),
    belt: curve([[-2.42, 0.58], [-2.1, 0.78], [-1.1, 0.95], [1.6, 1.02], [2.2, 1.0], [2.42, 0.8]]),
    bottom: under(-2.42, 2.42, 0.2), half: plan(-2.42, 2.42, 0.93),
  });
  shell("suv", {
    z0: -2.42, z1: 2.44, width: 1.94, radius: 0.397, axles: [-1.536, 1.34], lean: 0.78,
    top: curve([[-2.42, 0.78], [-2.35, 0.96], [-2.1, 1.05], [-1.45, 1.14], [-1.3, 1.18], [-0.62, 1.63], [0, 1.73], [1.3, 1.72], [1.95, 1.63], [2.28, 1.22], [2.38, 1.12], [2.44, 0.9]]),
    belt: curve([[-2.42, 0.76], [-2.1, 1.0], [-1.3, 1.12], [1.9, 1.18], [2.28, 1.12], [2.44, 0.88]]),
    bottom: under(-2.42, 2.44, 0.25), half: plan(-2.42, 2.44, 0.97),
  });
  shell("pickup", {
    z0: -2.86, z1: 2.86, width: 2.0, radius: 0.397, axles: [-1.816, 1.683], lean: 0.79, cuts: [0.72, 0.8],
    top: curve([[-2.86, 0.86], [-2.8, 1.08], [-2.5, 1.17], [-1.6, 1.25], [-1.45, 1.28], [-0.92, 1.72], [-0.5, 1.83], [0.45, 1.82], [0.66, 1.74], [0.8, 1.3], [2.74, 1.29], [2.82, 1.24], [2.86, 1.0]]),
    belt: curve([[-2.86, 0.84], [-2.5, 1.1], [-1.5, 1.23], [2.7, 1.27], [2.86, 0.98]]),
    bottom: under(-2.86, 2.86, 0.34), half: plan(-2.86, 2.86, 1.0, 0.24, 0.12),
  });
  shell("van", {
    z0: -2.72, z1: 2.72, width: 2.0, radius: 0.354, axles: [-1.795, 1.632], lean: 0.84,
    top: curve([[-2.72, 0.76], [-2.66, 0.98], [-2.45, 1.12], [-2.12, 1.26], [-1.52, 1.9], [-1.2, 2.1], [-0.6, 2.2], [2.45, 2.2], [2.62, 2.1], [2.7, 1.7], [2.72, 1.2]]),
    belt: curve([[-2.72, 0.74], [-2.45, 1.05], [-2.1, 1.19], [2.6, 1.24], [2.72, 1.1]]),
    bottom: under(-2.72, 2.72, 0.24), half: plan(-2.72, 2.72, 1.0, 0.24, 0.1),
  });
  // A cab, a load box behind z -2.77 and a chassis under both. Each gets
  // its own corner of the shell texture.
  const [w, z0, z1, radius] = [1.26, -7.1, 7.1, 0.482];
  const cab = skin(loft({
    z0, z1: -3.2, hub: radius, axles: [-5.906], arch: 0.55, lean: 0.9,
    top: curve([[z0, 1.2], [z0 + 0.05, 1.5], [z0 + 0.35, 1.68], [-5.98, 1.82], [-5.5, 2.62], [-5.2, 2.8], [-4.2, 3.0], [-3.2, 3.1]]),
    belt: curve([[z0, 1.1], [z0 + 0.35, 1.55], [-5.98, 1.78], [-3.2, 1.87]]),
    bottom: curve([[z0, 0.5], [z0 + 0.3, 0.38], [-3.2, 0.42]]), half: plan(z0, -3.2, 1.14, 0.35, 0.02),
  }, 44), () => true, (u, v) => [u * 0.46 + 0.01, v * 0.46 + 0.01]);
  cab.smooth();
  // Side, top and ends of the box share no texels, so its ribs stay put.
  const cargo = (p) => (abs(p[0]) >= w - 1e-6 ? [0.51 + 0.48 * (p[2] + 2.77) / (z1 + 2.77), 0.02 + 0.45 * (p[1] - 1.06) / 2.9] : [0.51, 0.02]);
  const roofUv = (p) => [0.02 + 0.44 * (p[0] + w) / (2 * w), 0.52 + 0.45 * (p[2] + 2.77) / (z1 + 2.77)];
  const load = box([-w, 1.06, -2.77], [w, 3.96, z1], cargo);
  load.uvs = load.uvs.map((uv, i) => (abs(load.normals[i][1]) > 0.5 ? roofUv(load.positions[i]) : abs(load.normals[i][2]) > 0.5 ? [0.55 + 0.4 * (load.positions[i][0] + w) / (2 * w), 0.52 + 0.45 * (load.positions[i][1] - 1.06) / 2.9] : uv));
  const frame = box([-0.42, 0.62, -5.4], [0.42, 1.0, z1 - 0.05], () => [0.99, 0.99]);
  for (const z of [-1.843, -0.692, 5.095, 6.246])
    for (const side of [-1, 1])
      for (const [, m] of wheel(radius - 0.004, 0.5, side, 6)) frame.append(m.move([side * (w - 0.27), radius, z]));
  for (const side of [-1, 1])
    for (const [, m] of wheel(radius - 0.004, 0.32, side, 6)) frame.append(m.move([side * (1.14 - 0.17), radius, -5.906]));
  glb("truck", [{ name: "truck", parts: [["body", cab.append(load).append(frame)], ["ground", ground(2 * w, z1 - z0)]] }]);
}

/** Mid-stride. The renderer dresses it by height (`pedestrian`). */
function pedestrian() {
  const m = limb([-0.09, 0.9, 0], [-0.1, 0.5, -0.12], 0.088, 0.062)
    .append(limb([-0.1, 0.5, -0.12], [-0.1, 0.1, -0.24], 0.06, 0.042))
    .append(blob([-0.1, 0.05, -0.3], [0.045, 0.05, 0.125], 0.8))
    .append(limb([0.09, 0.9, 0], [0.1, 0.5, 0.02], 0.088, 0.062))
    .append(limb([0.1, 0.5, 0.02], [0.1, 0.11, 0.24], 0.06, 0.042))
    .append(blob([0.1, 0.06, 0.2], [0.045, 0.055, 0.12], 0.8))
    .append(blob([0, 0.92, 0], [0.165, 0.11, 0.11], 0.85))
    .append(limb([0, 0.98, 0], [0, 1.31, 0.005], 0.145, 0.165, 16))
    .append(blob([0, 1.36, 0.005], [0.205, 0.095, 0.105], 0.85))
    .append(limb([0, 1.42, 0], [0, 1.52, -0.01], 0.055, 0.05))
    .append(blob([0, 1.625, -0.015], [0.078, 0.115, 0.095]));
  for (const side of [-1, 1])
    m.append(limb([side * 0.215, 1.38, 0], [side * 0.25, 1.1, side * -0.07], 0.056, 0.046))
      .append(limb([side * 0.25, 1.1, side * -0.07], [side * 0.25, 0.86, side * -0.17], 0.043, 0.034))
      .append(blob([side * 0.25, 0.79, side * -0.19], [0.03, 0.065, 0.04]));
  glb("pedestrian", [{ name: "pedestrian", parts: [["body", m]] }]);
}

mkdirSync(new URL("../assets/models/", import.meta.url), { recursive: true });
car();
traffic();
pedestrian();
