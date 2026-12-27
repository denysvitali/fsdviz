import * as T from "three";
import { MODERN, PALAZZO, PLAIN, pick, random, type Design, type Facade } from "./facades";
import { instances, type Instance } from "./instances";

const iron = 0x2c3032,
  stone = 0xd6cdbb,
  timber = 0x6d5a48,
  copper = 0x5b4f47;
const cloth = [0xe9dfca, 0x9c2f2c, 0x3b5147, 0xd8cdb8, 0x39465a, 0xeeeae0];

type Kind = "box" | "trim" | "bar" | "louvre";

// Everything that stands proud of a wall, as instanced boxes. Walls away
// from the route keep the flat version drawn by the facade shader.
export function ornament(scene: T.Scene, facades: Facade[], designs: Design[], street: boolean[]) {
  const batches: Record<Kind, Instance[]> = { box: [], trim: [], bar: [], louvre: [] };
  const up = new T.Vector3(0, 1, 0);
  // Where a wall meets the next one round a corner, for mitred cornices.
  const key = (building: number, x: number, z: number) =>
    `${building} ${Math.round(x * 5)} ${Math.round(z * 5)}`;
  const starts = new Map<string, T.Vector3>(),
    ends = new Map<string, T.Vector3>();
  const segments = facades.map(([building, , , , , p]) => {
    const list = [];
    let from = 0;
    for (let i = 2; i < p.length; i += 2) {
      const right = new T.Vector3(p[i] - p[i - 2], 0, p[i + 1] - p[i - 1]);
      const length = right.length();
      right.normalize();
      list.push({ x: p[i - 2], z: p[i - 1], right, out: new T.Vector3(-right.z, 0, right.x), from, length });
      from += length;
    }
    starts.set(key(building, p[0], p[1]), list[0].right);
    ends.set(key(building, p.at(-2)!, p.at(-1)!), list.at(-1)!.right);
    return list;
  });
  // How far a strip of unit depth reaches past a convex corner.
  const mitre = (a?: T.Vector3, b?: T.Vector3) => {
    if (!a || !b) return 0;
    const turn = Math.atan2(a.z * b.x - a.x * b.z, a.dot(b));
    return turn > 0 ? Math.min(1, Math.tan(turn / 2)) : 0;
  };

  facades.forEach(([building, , , level, , p], index) => {
    const d = designs[index];
    if (!d.bays) return;
    const parts = segments[index];
    const roll = (n: number, m = 0) => random(building, n, m);
    // Centre of the box: metres along the wall, height, distance from the wall.
    const box = (
      u: number,
      y: number,
      out: number,
      w: number,
      h: number,
      depth: number,
      color: number,
      kind: Kind = "box",
      slope = 0,
    ) => {
      const s = parts.find((s) => u < s.from + s.length) ?? parts[parts.length - 1];
      const tall = up.clone().multiplyScalar(Math.cos(slope)).addScaledVector(s.out, -Math.sin(slope));
      const face = s.out.clone().multiplyScalar(Math.cos(slope)).addScaledVector(up, Math.sin(slope));
      batches[kind].push([
        new T.Matrix4()
          .makeBasis(s.right.clone().multiplyScalar(w), tall.multiplyScalar(h), face.multiplyScalar(depth))
          .setPosition(
            s.x + s.right.x * (u - s.from) + s.out.x * out,
            y,
            s.z + s.right.z * (u - s.from) + s.out.z * out,
          ),
        new T.Color(color),
      ]);
    };
    const strip = (y: number, h: number, depth: number, color: number) =>
      parts.forEach((s, i) => {
        const a = mitre(i ? parts[i - 1].right : ends.get(key(building, p[0], p[1])), s.right) * depth;
        const b =
          mitre(s.right, parts[i + 1]?.right ?? starts.get(key(building, p.at(-2)!, p.at(-1)!))) * depth;
        box(s.from + (s.length + b - a) / 2, y, depth / 2, s.length + a + b, h, depth, color);
      });

    const old = d.style < MODERN;
    // An annex has a terrace or a flat roof, whatever the main roof does.
    const eaves = level && old && d.storeys > 0;
    if (eaves) {
      const deep = d.style === PALAZZO ? 0.85 : 0.65;
      strip(d.eave + 0.02, 0.1, deep, d.style === PALAZZO ? stone : timber);
      strip(d.eave + 0.09, 0.11, deep + 0.1, copper);
      strip(d.eave - 0.2, 0.28, 0.2, d.style === PALAZZO ? stone : d.wall);
    } else if (level) strip(d.eave + 0.03, 0.14, 0.12, 0xaaa9a4);
    if (!street[index]) return;

    if (eaves)
      for (let u = 0.45; u < d.length - 0.2; u += d.style === PALAZZO ? 0.78 : 0.95)
        box(u, d.eave - 0.12, 0.3, 0.12, 0.18, 0.56, d.style === PALAZZO ? stone : timber, "trim");
    if (d.ground && d.storeys) {
      const y = d.base + d.ground;
      if (old) {
        strip(y - 0.06, 0.2, 0.2, stone);
        strip(y - 0.23, 0.14, 0.11, stone);
      } else strip(y - 0.05, 0.16, 0.08, 0xaaa9a4);
      if (d.style === PALAZZO && d.storeys > 2)
        strip(y + d.storey * (d.storeys - 1) - 0.05, 0.13, 0.12, stone);
    }
    // A rain pipe from the gutter, at one end of the longer walls.
    if (eaves && d.length > 6) box(0.2, (d.base + d.eave) / 2, 0.09, 0.09, d.eave - d.base, 0.09, copper);
    const centre = (bay: number) => d.margin + (bay + 0.5) * d.pitch;
    // A few buildings run balconies along the whole front.
    const decks = d.style === MODERN && roll(20) < 0.6 && d.length > 7;
    const every = 2 + Math.floor(roll(21) * 2);
    for (let row = 0; row < d.storeys; row++) {
      const floor = d.base + d.ground + row * d.storey;
      const sill = floor + d.sill;
      if (decks) {
        const wide = d.length - 0.6,
          mid = d.length / 2;
        if (parts.length === 1) {
          box(mid, floor + 0.02, 0.6, wide, 0.18, 1.2, 0xd5d4cf);
          if (roll(22) < 0.5) {
            box(mid, floor + 0.6, 1.17, wide, 0.88, 0.03, 0xa9babd);
            box(mid, floor + 1.08, 1.17, wide, 0.05, 0.06, 0x8f9699);
          } else
            for (let k = 1; k <= 6; k++)
              box(mid, floor + 0.12 + k * 0.155, 1.17, wide, 0.03, 0.03, iron, "trim");
          for (let u = 0.3; u <= d.length - 0.29; u += (d.length - 0.6) / Math.max(1, Math.round(wide / 4)))
            box(u, floor + 0.6, 1.14, 0.05, 1, 0.05, iron, "trim");
        }
      }
      for (let bay = 0; bay < d.bays; bay++) {
        const u = centre(bay);
        // Rigid frames can't bend round a corner. The shader's flat ones do.
        if (parts.some((s) => s.from && Math.abs(s.from - u) < d.width + 0.1)) continue;
        const jitter = roll(30 + bay, row);
        box(u, sill - 0.06, 0.09, d.width + 0.34, 0.1, 0.2, old ? stone : 0xb9b8b3, "trim");
        if (!old) {
          // Shading boxes over some of the punched windows.
          if (d.style === PLAIN)
            box(u, sill + d.high + 0.05, 0.05, d.width + 0.12, 0.1, 0.1, 0xa5a5a0, "trim");
          continue;
        }
        for (const side of [-1, 1])
          box(u + side * (d.width / 2 + 0.07), sill + d.high / 2, 0.025, 0.14, d.high, 0.05, stone, "trim");
        box(u, sill + d.high + 0.08, 0.035, d.width + 0.28, 0.16, 0.07, stone, "trim");
        if (d.style === PALAZZO && row < d.storeys - 1) {
          box(u, sill + d.high + 0.28, 0.13, d.width + 0.6, 0.09, 0.26, stone, "trim");
          box(u, sill + d.high + 0.2, 0.07, d.width + 0.4, 0.09, 0.14, stone, "trim");
        }
        if (d.shutter !== undefined) {
          // Mostly folded back on the wall. A few are pulled to.
          const closed = jitter < 0.07;
          for (const side of [-1, 1]) {
            const leaf = d.width / 2;
            const at = closed ? leaf / 2 : d.width / 2 + leaf / 2 + 0.05;
            box(
              u + side * at,
              sill + d.high / 2,
              closed ? 0.03 : 0.085,
              leaf - 0.02,
              d.high,
              0.045,
              d.shutter,
              "louvre",
            );
          }
        }
        const balcony = roll(23) < 0.75 && row < d.storeys - 1 && bay % every === Math.floor(every / 2);
        if (balcony) {
          const wide = Math.min(d.pitch * 0.92, d.width + 1.3),
            deep = 0.85;
          box(u, floor + 0.12, deep / 2, wide, 0.16, deep, stone);
          for (const side of [-1, 1]) {
            box(u + side * wide * 0.36, floor - 0.12, 0.24, 0.16, 0.34, 0.48, stone);
            box(u + side * (wide / 2 - 0.03), floor + 1.14, deep / 2, 0.045, 0.045, deep, iron, "trim");
            for (let k = 0; k < 6; k++)
              box(
                u + side * (wide / 2 - 0.03),
                floor + 0.66,
                0.08 + k * 0.14,
                0.018,
                0.94,
                0.018,
                iron,
                "bar",
              );
          }
          box(u, floor + 1.14, deep - 0.03, wide, 0.05, 0.055, iron, "trim");
          box(u, floor + 0.28, deep - 0.03, wide, 0.03, 0.03, iron, "trim");
          const bars = Math.round(wide / 0.13);
          for (let k = 0; k <= bars; k++)
            box(u - wide / 2 + (k * wide) / bars, floor + 0.66, deep - 0.03, 0.018, 0.94, 0.018, iron, "bar");
        }
      }
    }
    if (!d.shops) return;
    const color = pick(cloth, roll(24));
    for (let bay = 0; bay < d.bays; bay++) {
      const u = centre(bay);
      if (old) box(u - d.pitch / 2, d.base + d.ground / 2 - 0.2, 0.06, 0.46, d.ground - 0.4, 0.12, stone);
      // Neighbouring bays usually share a shop, so they share an awning.
      if (roll(25, bay >> 1) < 0.55) {
        const wide = d.pitch - 0.3;
        const y = d.base + d.ground * 0.74;
        box(u, y, 0.6, wide, 1.32, 0.025, color, "box", 1.12);
        box(u, y - 0.38, 1.19, wide, 0.22, 0.02, color);
      }
    }
  });

  const cube = new T.BoxGeometry();
  const slats = new Uint8Array(64 * 4);
  for (let i = 0; i < 64; i++) {
    const t = (i % 16) / 16;
    slats.fill(255 * (t < 0.2 ? 0.38 : 0.62 + 0.38 * t), i * 4, i * 4 + 4);
  }
  const louvre = new T.DataTexture(slats, 1, 64);
  louvre.wrapT = T.RepeatWrapping;
  louvre.repeat.y = 6;
  louvre.generateMipmaps = true;
  louvre.minFilter = T.LinearMipmapLinearFilter;
  louvre.magFilter = T.LinearFilter;
  louvre.anisotropy = 8;
  louvre.needsUpdate = true;
  // Balusters are a few pixels wide. Leave off the ends and their shadows.
  const bar = new T.CylinderGeometry(0.7, 0.7, 1, 4, 1, true, Math.PI / 4);
  const plain = new T.MeshStandardMaterial({ roughness: 0.85 });
  instances(scene, cube, plain, batches.box);
  // The shader paints the same frames on the wall, so these can go early.
  instances(scene, cube, plain, batches.trim, { reach: 90 });
  instances(scene, bar, plain, batches.bar, { cast: false, reach: 75 });
  instances(scene, cube, new T.MeshStandardMaterial({ roughness: 0.85, map: louvre }), batches.louvre, {
    reach: 130,
  });
}
