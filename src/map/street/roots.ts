import type { Prop } from "./furniture";

type Mesh = { name: string; values: Float32Array };
type Root = { prop: Prop; x: number; z: number; ground: number; ceiling: number };

// The source DEM is finer than the streamed floor. A second sample at the
// trunk can differ from the actual floor triangle by metres on a hillside.
// Match PlaneGeometry's NE–SW diagonal, then test any raised surface above it.
function floor(heights: Int16Array, i: number, j: number, u: number, v: number) {
  const k = j * 33 + i;
  const nw = heights[k], ne = heights[k + 1], sw = heights[k + 33], se = heights[k + 34];
  return u + v <= 1
    ? nw + u * (ne - nw) + v * (sw - nw)
    : se + (1 - u) * (sw - se) + (1 - v) * (ne - se);
}

// Update the decoded props once, before either tree LOD or its shadow is built.
export function groundPlants(
  props: Prop[],
  meshes: Mesh[],
  heights: Int16Array,
  base: number,
  west: number,
  north: number,
  width: number,
) {
  // Recover the encoded centimetres before testing shared edges. Float32
  // coordinates kilometres from the origin can disagree at a paving seam.
  const cm = (x: number) => Math.round(x * 100);
  const scale = 32 / (width * 100);
  const left = cm(west), top = cm(north);
  const bins: Root[][] = [];
  const cell = (t: number) => Math.min(31, Math.max(0, Math.floor(t)));
  for (const prop of props) {
    if (prop[0] !== "tree" && prop[0] !== "hedge" && prop[0] !== "grate") continue;
    const x = cm(prop[1]), z = cm(prop[3]);
    const u = (x - left) * scale, v = (z - top) * scale;
    if (!(u >= 0 && u <= 32 && v >= 0 && v <= 32)) continue;
    const i = cell(u), j = cell(v);
    const ground = base + floor(heights, i, j, u - i, v - j) / 100;
    (bins[j * 32 + i] ??= []).push({ prop, x, z, ground, ceiling: Infinity });
  }
  if (!bins.length) return props;

  // The compiler emits the underside of a bridge as 'gutter'. Inspect it
  // first so that deck paving never lifts vegetation from the lower street.
  function sample(a: Float32Array, underside: boolean) {
    for (let k = 0; k < a.length; k += 15) {
      const x = cm(a[k]), z = cm(a[k + 2]);
      const dx = cm(a[k + 5]) - x, dz = cm(a[k + 7]) - z;
      const ex = cm(a[k + 10]) - x, ez = cm(a[k + 12]) - z;
      const det = dx * ez - dz * ex;
      if (!det) continue;
      const i0 = cell((Math.min(x, x + dx, x + ex) - left) * scale);
      const i1 = cell((Math.max(x, x + dx, x + ex) - left) * scale);
      const j0 = cell((Math.min(z, z + dz, z + ez) - top) * scale);
      const j1 = cell((Math.max(z, z + dz, z + ez) - top) * scale);
      for (let j = j0; j <= j1; j++) {
        for (let i = i0; i <= i1; i++) {
          const bin = bins[j * 32 + i];
          if (!bin) continue;
          for (const root of bin) {
            const sx = root.x - x, sz = root.z - z;
            const u = (sx * ez - sz * ex) / det, v = (sz * dx - sx * dz) / det;
            if (u < 0 || v < 0 || u + v > 1) continue;
            const y = a[k + 1] + u * (a[k + 6] - a[k + 1]) + v * (a[k + 11] - a[k + 1]);
            if (underside) root.ceiling = Math.min(root.ceiling, y);
            else if (y < root.ceiling) root.ground = Math.max(root.ground, y);
          }
        }
      }
    }
  }
  for (const { name, values } of meshes) if (name === "gutter") sample(values, true);
  for (const { name, values } of meshes) {
    if (name === "grass" || name === "paving" || name === "earth" || name.startsWith("court_")) {
      sample(values, false);
    }
  }
  const blocked = new Set<Prop>();
  for (const bin of bins) {
    if (!bin) continue;
    for (const { prop, ground, ceiling } of bin) {
      // Older packs predate the compiler's bridge clearance check.
      if (ceiling < Infinity && prop[0] !== "hedge") blocked.add(prop);
      prop[2] = ground - (prop[0] === "tree" ? 0.05 : 0);
    }
  }
  return blocked.size ? props.filter((prop) => !blocked.has(prop)) : props;
}
