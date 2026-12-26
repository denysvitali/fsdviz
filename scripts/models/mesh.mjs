// Triangle meshes: solids to make them from, and ways to cut, thin and smooth them.
import { MeshoptSimplifier } from "meshoptimizer";

const { PI, cos, sin, hypot, min, max, abs, sign } = Math;

export const clamp = (x, a = 0, b = 1) => min(max(x, a), b);
export const mix = (a, b, t) => a + (b - a) * t;
export const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a)); return t * t * (3 - 2 * t); };
const sub = (a, b) => a.map((v, i) => v - b[i]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const unit = (v) => { const l = hypot(...v) || 1; return v.map((x) => x / l); };

/** Triangles with shared, smoothed vertices. */
export class Mesh {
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
export function blob([x, y, z], [rx, ry, rz], power = 1, n = 16, m = 10) {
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
export function limb(a, b, ra, rb, n = 10) {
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
export function loft(rings, n = 14, upright = true) {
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
export function lathe(outline, n = 36) {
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

export function box([x0, y0, z0], [x1, y1, z1], uv = () => [0, 0]) {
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

export const rotation = (axis, angle) => {
  const c = cos(angle), s = sin(angle);
  return axis === "y" ? [c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0] : [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0];
};

/** Cuts triangles where the linear `side(point)` is 0, if `where(centre)`. */
export function slice(mesh, side, where = () => true) {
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
export function sort(mesh, pick) {
  const out = {};
  for (let i = 0; i < mesh.indices.length; i += 3) {
    const t = mesh.indices.slice(i, i + 3), [a, b, c] = t.map((j) => mesh.positions[j]);
    const m = (out[pick([0, 1, 2].map((k) => (a[k] + b[k] + c[k]) / 3), unit(cross(sub(b, a), sub(c, a))), [a, b, c])] ??= Object.assign(new Mesh(), { normals: [] }));
    m.tri(...t.map((j) => { m.normals.push(mesh.normals[j]); return m.vertex(mesh.positions[j], mesh.uvs[j]); }));
  }
  return out;
}

/** Fewer triangles, keeping texture seams and the shape within ~1 cm. */
export function reduce(mesh, triangles) {
  const m = mesh.compact(), n = m.positions.length;
  if (m.indices.length <= triangles * 3) return m;
  const attributes = new Float32Array(m.normals.flatMap((v, i) => [...v, ...m.uvs[i]]));
  const [indices] = MeshoptSimplifier.simplifyWithAttributes(
    new Uint32Array(m.indices), new Float32Array(m.positions.flat()), 3, attributes, 5, [0.5, 0.5, 0.5, 1, 1], null, triangles * 3, 0.01);
  if (!n) throw Error("empty mesh");
  m.indices = [...indices];
  return m.compact();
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
export function place({ mesh }, length, [sx, sy] = [1, 1]) {
  const span = [0, 1, 2].map((k) => mesh.positions.reduce(([a, b], p) => [min(a, p[k]), max(b, p[k])], [Infinity, -Infinity]));
  const s = length / (span[2][1] - span[2][0]), mid = span.map(([a, b]) => (a + b) / 2);
  mesh.positions = mesh.positions.map(([x, y, z]) => [-(x - mid[0]) * s * sx, (y - span[1][0]) * s * sy, -(z - mid[2]) * s]);
  mesh.normals = mesh.normals.map(([x, y, z]) => unit([-x / sx, y / sy, -z]));
  relax(mesh);
}
