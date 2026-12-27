import * as T from "three";
import { instances, type Instance } from "./instances";

/**
 * Kind, x, y, z and heading, then sizes. A model's x axis points along its
 * heading, away from the road for most things beside it.
 */
export type Prop = [kind: string, x: number, y: number, z: number, heading: number, ...sizes: number[]];
/** Two ends: x, y, z and x, y, z. */
export type Strand = [number, number, number, number, number, number];

/** A hull of unit length and width: pointed at the bow, open at the top. */
function hull() {
  const plan = [
    [-0.5, 0.38],
    [-0.2, 0.5],
    [0.15, 0.47],
    [0.36, 0.28],
    [0.5, 0],
  ];
  const deck = [
    ...plan,
    ...plan
      .slice(0, -1)
      .reverse()
      .map(([x, z]) => [x, -z]),
  ];
  const position: number[] = [];
  const put = ([x, z]: number[], y: number, k: number) => position.push(x * k, y, z * k);
  deck.forEach((a, i) => {
    const b = deck[(i + 1) % deck.length];
    // Sides flare out from the keel. The deck lies a little below the rim.
    (put(a, 1, 1), put(b, 1, 1), put(a, 0, 0.78));
    (put(b, 1, 1), put(b, 0, 0.78), put(a, 0, 0.78));
    (put(a, 0.86, 0.97), put([0, 0], 0.86, 0), put(b, 0.86, 0.97));
  });
  const geometry = new T.BufferGeometry();
  geometry.setAttribute("position", new T.Float32BufferAttribute(position, 3));
  geometry.setAttribute("uv", new T.Float32BufferAttribute(new Float32Array((position.length / 3) * 2), 2));
  geometry.computeVertexNormals();
  return geometry;
}

/** How far a vault one metre wide rises above its eaves. */
const RISE = 0.28;

const RADIUS = (0.25 + RISE * RISE) / (2 * RISE),
  HALF = Math.asin(0.5 / RADIUS);

/** Offset and height on such a vault, from -1 at one eave to 1 at the other. */
function arc(k: number) {
  return [Math.sin(k * HALF) * RADIUS, Math.cos(k * HALF) * RADIUS + RISE - RADIUS];
}

/** A barrel vault a metre wide, spanning z, and a metre deep. */
function vault(thickness: number) {
  const [from, to] = [Math.PI / 2 - HALF, Math.PI / 2 + HALF];
  const shape = new T.Shape()
    .absarc(0, RISE - RADIUS, RADIUS + thickness, from, to, false)
    .absarc(0, RISE - RADIUS, RADIUS, to, from, true);
  return new T.ExtrudeGeometry(shape, { depth: 1, bevelEnabled: false, curveSegments: 18 })
    .translate(0, 0, -0.5)
    .rotateY(Math.PI / 2);
}

/** Cobbles around the soil of a tree, two rows deep. */
function cobbles() {
  const position: number[] = [],
    color: number[] = [];
  const quad = (a: number, b: number, inner: number, outer: number, y: number, tone: T.Color) => {
    const at = (angle: number, r: number) => [Math.cos(angle) * r, y, Math.sin(angle) * r];
    for (const p of [at(a, inner), at(b, inner), at(a, outer), at(b, inner), at(b, outer), at(a, outer)]) {
      position.push(...p);
      color.push(tone.r, tone.g, tone.b);
    }
  };
  const stones = [0x8d7568, 0x7d6a60, 0x9a8172, 0x86756c, 0x74655d].map((c) => new T.Color(c));
  const joint = new T.Color(0x4e4843),
    soil = new T.Color(0x6b6052);
  const step = (2 * Math.PI) / 26;
  for (let i = 0; i < 26; i++) {
    const a = i * step;
    quad(a, a + step, 0, 0.66, 0.012, soil);
    quad(a, a + step, 0.64, 1, 0.014, joint);
    for (const row of [0, 1]) {
      const from = a + row * 0.5 * step,
        inner = 0.66 + row * 0.17;
      const tone = stones[(i * 7 + row * 3) % 5];
      quad(from + 0.012, from + step - 0.012, inner, inner + 0.15, 0.02, tone);
    }
  }
  const geometry = new T.BufferGeometry();
  geometry.setAttribute("position", new T.Float32BufferAttribute(position, 3));
  geometry.setAttribute("color", new T.Float32BufferAttribute(color, 3));
  geometry.computeVertexNormals();
  return geometry;
}

const covers = [0xe9e7e0, 0x274066, 0xd9d2c0, 0x8f2a28, 0xf0f0ec, 0x3a5a78];
// The centre of each tree crown is dense enough for an opaque leaf canopy.
// Use different leaves on opposite faces and round the clipped shrub back
// towards its stem. The ends overlap slightly where two panels meet.
function hedgePanel() {
  const mesh = new T.BoxGeometry(0.76, 1.2, 2.28, 2, 3, 4);
  const { position, normal, uv } = mesh.attributes;
  const colors = [];
  const p = new T.Vector3(),
    edge = new T.Vector3();
  for (let i = 0; i < position.count; i++) {
    p.fromBufferAttribute(position, i);
    const variation = Math.sin(37 * p.x + 51 * p.y + 21 * p.z);
    // Project the box corners onto a rounded edge. Duplicate vertices at a
    // UV seam must receive exactly the same displacement and normal.
    edge.set(
      p.x - T.MathUtils.clamp(p.x, -0.23, 0.23),
      p.y - T.MathUtils.clamp(p.y, -0.45, 0.45),
      p.z - T.MathUtils.clamp(p.z, -0.99, 0.99),
    );
    p.sub(edge);
    p.addScaledVector(edge.normalize(), 0.15 + variation * 0.026);
    position.setXYZ(i, p.x, p.y, p.z);
    const tone = 0.73 + 0.41 * p.y + 0.12 * variation;
    colors.push(tone, tone, tone);
    // Mirror a small crop per half metre. Vary the corners to break up
    // repeats while sharing the same UV along each edge.
    const u = Math.round(uv.getX(i) * (normal.getX(i) ? 4 : 2));
    const v = Math.round(uv.getY(i) * (normal.getY(i) ? 4 : 3));
    const cell = normal.getX(i) < 0 ? 0.75 : 0.25;
    uv.setXY(i, cell + (u % 2 ? 0.16 : -0.16) + 0.03 * variation, (v % 2 ? 0.88 : 0.62) - 0.03 * variation);
    normal.setXYZ(i, edge.x, edge.y, edge.z);
  }
  mesh.setAttribute("color", new T.Float32BufferAttribute(colors, 3));
  return mesh;
}

// Kinds whose size stretches them along the kerb.
const LENGTHS = new Set(["balcony", "fence", "guard", "hedge", "rail", "pontoon"]);

// One draw per primitive type. All anchors and kerb orientations come from
// the compiled scene, so the repeated hardware need not be sent per vertex.
export function furniture(scene: T.Object3D, props: Prop[], leaves?: T.Texture) {
  let hedge: T.BufferGeometry | undefined;
  const box = new T.BoxGeometry(),
    pole = new T.CylinderGeometry(0.5, 0.5, 1, 12);
  const canopy = new T.CylinderGeometry(0.07, Math.SQRT1_2, 1, 4).rotateY(Math.PI / 4);
  const ring = new T.TorusGeometry(0.24, 0.012, 5, 16);
  const rackBend = new T.TorusGeometry(0.1, 0.0205, 6, 5, Math.PI / 2);
  const mast = new T.CylinderGeometry(0.36, 0.5, 1, 12),
    ball = new T.SphereGeometry(0.5, 10, 7),
    wall = new T.CylinderGeometry(0.5, 0.5, 1, 40, 1, true),
    boat = hull(),
    roof = vault(0.006),
    arch = vault(0.02),
    pit = cobbles();
  // Bars of railings and grates, which vanish a few houses away.
  const bar = new T.BoxGeometry(),
    loop = new T.TorusGeometry(0.24, 0.013, 3, 14);
  const glass = new T.BoxGeometry(),
    basin = new T.CylinderGeometry(0.5, 0.5, 1, 40);
  const lens = new T.CylinderGeometry(0.5, 0.5, 1, 16).rotateX(Math.PI / 2);
  const lit = lens.clone();
  const hood = new T.CylinderGeometry(0.5, 0.5, 1, 16, 1, true, -Math.PI / 2, Math.PI).rotateX(-Math.PI / 2);
  const ivory = 0xf4ebd6;
  const batches = new Map<T.BufferGeometry, Instance[]>();
  const parent = new T.Object3D(),
    part = new T.Object3D();
  const iron = 0x262b2d,
    steel = 0x939a9c,
    zinc = 0x7d8587,
    slate = 0x4c565d,
    cast = 0x8b908e,
    concrete = 0xbdb6a8,
    floor = 0x8b8780,
    red = 0x96201c;
  function add(
    g: T.BufferGeometry,
    color: number,
    x: number,
    y: number,
    z: number,
    w: number,
    h: number,
    l: number,
    angle = 0,
    tilt = 0,
  ) {
    part.position.set(x, y, z);
    part.scale.set(w, h, l);
    part.rotation.set(0, angle, tilt);
    part.updateMatrix();
    const group = batches.get(g) ?? [];
    group.push([new T.Matrix4().multiplyMatrices(parent.matrix, part.matrix), new T.Color(color)]);
    batches.set(g, group);
  }
  for (const [index, [kind, x, y, z, angle, size = 1, breadth = size, ...heights]] of props.entries()) {
    parent.position.set(x, y, z);
    parent.rotation.y = angle;
    parent.scale.z = LENGTHS.has(kind) ? size : 1;
    parent.updateMatrix();
    if (kind === "balcony") {
      add(box, 0xc9bdac, 0.36, -0.065, 0, 0.77, 0.13, 1.1);
      for (const h of [0.12, 0.88, 0.97]) {
        add(box, iron, 0.69, h, 0, 0.045, 0.042, 1);
        for (const side of [-0.5, 0.5]) add(box, iron, 0.35, h, side, 0.69, 0.042, 0.02);
      }
      for (let k = -6; k <= 6; k++) add(box, iron, 0.69, 0.49, k / 12, 0.028, 0.95, 0.014);
      for (const side of [-0.5, 0.5])
        for (let k = 1; k < 4; k++) add(box, iron, k * 0.17, 0.49, side, 0.025, 0.95, 0.014);
    } else if (kind === "grate") {
      add(pit, 0xffffff, 0, 0, 0, size, 1, size);
    } else if (kind === "cafe") {
      add(canopy, index % 3 ? 0xf0e9da : 0xe7dcc4, 0, 2.75, 0, 3, 0.55, 3);
      for (const side of [-1.49, 1.49]) {
        add(box, 0xe4dac4, 0, 2.42, side, 2.96, 0.17, 0.02);
        add(box, 0xe4dac4, side, 2.42, 0, 0.02, 0.17, 2.96);
      }
      add(pole, 0xcfcabd, 0, 1.4, 0, 0.05, 2.8, 0.05);
      for (const end of [-0.85, 0.85]) {
        add(pole, 0xe9e6db, 0, 0.74, end, 0.72, 0.035, 0.72);
        add(pole, iron, 0, 0.37, end, 0.06, 0.74, 0.06);
        for (const side of [-0.72, 0.72]) {
          add(box, 0x7a4b32, side, 0.45, end, 0.42, 0.04, 0.42);
          add(box, 0x7a4b32, side * 1.29, 0.7, end, 0.035, 0.44, 0.42);
          for (const dx of [-0.18, 0.18])
            for (const dz of [-0.18, 0.18]) add(bar, iron, side + dx, 0.22, end + dz, 0.025, 0.44, 0.025);
        }
      }
    } else if (kind === "fence") {
      add(box, iron, 0, 1.13, -1.05, 0.057, 2.26, 0.057);
      for (const h of [0.22, 2.06]) add(box, iron, 0, h, 0, 0.042, 0.044, 2.1);
      for (let j = 1; j <= 12; j++) add(box, iron, 0, 1.16, -1.05 + (j * 2.1) / 13, 0.019, 2.17, 0.018);
    } else if (kind === "hedge") {
      hedge ??= hedgePanel();
      const mix = Math.sin(31 * x + 43 * z);
      add(hedge, leaves ? 0x9fd2fa : 0x4a642f, 0, 0.56, 0, 1, 1 + 0.04 * mix, 1, mix < 0 ? Math.PI : 0);
    } else if (kind === "rail") {
      add(pole, iron, 0, 0.56, 1.05, 0.075, 1.12, 0.075);
      for (const level of [0.14, 0.88, 1.05]) add(box, iron, 0, level, 0, 0.05, 0.042, 2.12);
      for (let k = -3; k <= 3; k++) if (k) add(bar, iron, 0, 0.52, k * 0.26, 0.016, 0.74, 0.018);
      add(loop, iron, 0, 0.51, 0, 1, 1, 1, Math.PI / 2);
      for (const k of [-0.52, 0.52]) add(loop, iron, 0, 0.96, k, 0.34, 0.34, 0.8, Math.PI / 2);
    } else if (kind === "bench") {
      for (const end of [-0.82, 0.82]) {
        add(box, cast, -0.02, 0.43, end, 0.5, 0.045, 0.05);
        add(box, cast, -0.2, 0.21, end, 0.05, 0.43, 0.05, 0, -0.14);
        add(box, cast, 0.2, 0.42, end, 0.05, 0.92, 0.05, 0, -0.16);
        add(box, cast, -0.02, 0.64, end, 0.46, 0.035, 0.05);
      }
      for (let i = 0; i < 5; i++) {
        add(box, red, i * 0.095 - 0.22, 0.475, 0, 0.082, 0.032, 1.95);
        if (i < 4) add(box, red, 0.215 + i * 0.017, 0.56 + i * 0.098, 0, 0.03, 0.082, 1.95, 0, -0.16);
      }
    } else if (kind === "bin") {
      add(pole, 0x545755, 0, 0.51, 0, 0.46, 1.02, 0.46);
      add(pole, iron, 0, 0.89, 0, 0.47, 0.17, 0.47);
      add(pole, 0x14191c, 0, 1.02, 0, 0.33, 0.02, 0.33);
      add(pole, steel, 0, 0.16, 0, 0.465, 0.044, 0.465);
    } else if (kind === "rack") {
      for (let i = -2; i <= 2; i++) {
        const dz = i * 0.62;
        add(pole, steel, 0, 0.87, dz, 0.041, 0.56, 0.041, 0, Math.PI / 2);
        for (const side of [-1, 1]) {
          add(rackBend, steel, 0.28 * side, 0.77, dz, 1, 1, 1, side < 0 ? Math.PI : 0);
          add(pole, steel, 0.38 * side, 0.35, dz, 0.041, 0.84, 0.041);
        }
      }
    } else if (kind === "tap") {
      add(pole, iron, 0, 0.63, 0, 0.19, 1.26, 0.19);
      add(box, steel, -0.11, 1.11, 0, 0.27, 0.045, 0.06);
      add(pole, steel, -0.21, 0.94, 0, 0.38, 0.13, 0.38);
      add(pole, iron, -0.21, 1.01, 0, 0.34, 0.01, 0.34);
    } else if (kind === "fountain") {
      // Two radii. The ring on the wall is made of short straight stones.
      const [a, b] = [size * 2, breadth * 2];
      add(wall, concrete, 0, 0.2, 0, a, 0.6, b);
      add(wall, concrete, 0, 0.2, 0, a - 0.7, 0.6, b - 0.7);
      add(basin, 0x4a9dbd, 0, 0.36, 0, a - 0.4, 0.02, b - 0.4);
      add(basin, 0x8d8577, 0, 0.42, 0, a * 0.24, 0.5, b * 0.24);
      add(basin, 0x9b9383, 0, 0.95, 0, a * 0.12, 0.7, b * 0.12);
      const stones = 36;
      for (let i = 0; i < stones; i++) {
        const u = ((i + 0.5) / stones) * 2 * Math.PI;
        const dx = Math.cos(u) * (size - 0.18),
          dz = Math.sin(u) * (breadth - 0.18);
        const turn = Math.atan2(Math.cos(u) * b, -Math.sin(u) * a) + Math.PI / 2;
        add(box, 0xd2cabb, dx, 0.52, dz, 0.46, 0.09, (Math.PI * (size + breadth)) / stones + 0.05, turn);
      }
    } else if (kind === "kiosk") {
      // A cabin with hatches towards the street: width, depth and height.
      const [high = 2.5] = heights;
      const front = -breadth / 2,
        tint = [0x8f3b2d, 0x4b6a60, 0x3b5a73][index % 3];
      add(box, floor, 0, -0.8, 0, breadth + 0.2, 1.6, size + 0.2);
      add(box, 0xdad5c8, 0, high / 2, 0, breadth - 0.3, high, size - 0.3);
      add(box, tint, 0, 0.42, 0, breadth - 0.27, 0.84, size - 0.27);
      add(box, zinc, 0, high - 0.07, 0, breadth, 0.14, size);
      const hatches = Math.max(1, Math.round(size / 2.4)),
        span = (size - 0.5) / hatches;
      for (let i = 0; i < hatches; i++) {
        const dz = (i + 0.5 - hatches / 2) * span;
        add(box, 0x272d30, front + 0.14, 1.42, dz, 0.05, 0.92, span - 0.3);
        add(box, 0x8b6a4a, front + 0.12, 1.1, dz, 0.05, 0.22, span - 0.5);
        add(box, steel, front + 0.02, 0.94, dz, 0.4, 0.05, span - 0.15);
        add(box, tint, front - 0.32, high - 0.42, dz, 1, 0.04, span - 0.08, 0, 0.28);
      }
      for (const side of [-1, 1]) {
        add(box, 0x39464c, 0, 1.45, side * (size / 2 - 0.14), breadth * 0.45, 0.8, 0.04);
        add(box, 0xdad5c8, 0, 1.45, side * (size / 2 - 0.13), 0.05, 0.8, 0.04);
      }
    } else if (kind === "hall") {
      // A vault on iron columns at a landing stage, open at both ends: width,
      // depth, height of the eaves and rise.
      const [eaves = 2.4, rise = RISE * size] = heights;
      const bays = Math.round(breadth / 3),
        up = rise / RISE,
        side = size / 2 - 0.12;
      add(box, floor, 0, -0.8, 0, breadth + 0.1, 1.6, size + 0.1);
      add(roof, 0x6f7678, 0, eaves, 0, breadth + 0.5, up, size);
      // Battens below the sheets.
      for (let k = -4; k <= 4; k++) {
        const [dz, dy] = arc(k / 5);
        add(box, slate, 0, eaves + dy * up - 0.05, dz * (size - 0.1), breadth + 0.4, 0.06, 0.06);
      }
      for (let i = 0; i <= bays; i++) {
        const dx = (i / bays - 0.5) * (breadth - 0.4);
        add(arch, iron, dx, eaves - 0.12, 0, 0.1, up * 0.96, size * 0.96);
        add(box, iron, dx, eaves, 0, 0.05, 0.05, size);
        for (const dz of [-side, side]) {
          add(mast, iron, dx, eaves / 2, dz, 0.16, eaves, 0.16);
          add(pole, iron, dx, 0.18, dz, 0.26, 0.36, 0.26);
          add(canopy, iron, dx, eaves - 0.12, dz, 0.3, -0.24, 0.3);
        }
      }
      for (const dz of [-side, side]) add(box, iron, 0, eaves, dz, breadth + 0.5, 0.16, 0.14);
      // A name board at either end, and a timetable.
      for (const end of [-1, 1]) {
        const dx = end * (breadth / 2 - 0.12);
        add(box, 0x24507f, dx, eaves + 0.3, 0, 0.05, 0.42, 2.3);
        for (const [dz, long] of [
          [-0.52, 0.86],
          [0.48, 0.94],
        ])
          add(box, 0xdfe3e2, dx, eaves + 0.3, dz, 0.07, 0.15, long);
      }
      const board = -0.28 * breadth,
        by = 0.3 * size;
      for (const dz of [-0.5, 0.5]) add(pole, steel, board, 1.05, by + dz, 0.06, 2.1, 0.06);
      add(box, 0xddd9cd, board, 1.45, by, 0.05, 1.2, 0.94);
      add(box, 0x24507f, board, 1.94, by, 0.07, 0.2, 0.94);
      for (let i = 0; i < 9; i++) add(bar, 0x747d83, board, 1.76 - i * 0.1, by, 0.06, 0.018, 0.8);
    } else if (kind === "ship") {
      // A lake steamer, afloat with its bow along the heading: length and beam.
      const white = 0xeeeeea,
        blue = 0x2a549c,
        dark = 0x232d34,
        deck = 0xa9573c;
      const along = (u: number) => u * size;
      add(boat, blue, 0, -0.55, 0, size * 1.002, 0.95, breadth * 1.012);
      add(boat, white, 0, -0.5, 0, size, 2.5, breadth);
      // Saloon, open deck above it, then its roof and the bridge.
      for (const [from, to, wide, low, tall] of [
        [-0.4, 0.13, 0.84, 1.6, 2.2],
        [0.13, 0.27, 0.62, 1.6, 2.2],
        [-0.17, 0.05, 0.72, 3.9, 2.2],
        [0.17, 0.235, 0.42, 3.9, 2.3],
      ]) {
        const middle = along((from + to) / 2),
          long = along(to - from);
        add(box, white, middle, low + tall / 2, 0, long, tall, breadth * wide);
        add(box, dark, middle, low + tall * 0.6, 0, long - 0.5, tall * 0.42, breadth * wide + 0.05);
        add(box, dark, middle, low + tall * 0.6, 0, long + 0.05, tall * 0.42, breadth * wide - 0.8);
        for (let u = from + 0.02; u < to; u += 0.032)
          add(bar, white, along(u), low + tall * 0.6, 0, 0.14, tall * 0.44, breadth * wide + 0.09);
      }
      add(box, white, along(-0.065), 3.84, 0, along(0.71), 0.16, breadth * 0.9);
      add(box, deck, along(-0.065), 3.93, 0, along(0.7), 0.02, breadth * 0.88);
      add(box, blue, along(-0.06), 6.18, 0, along(0.27), 0.16, breadth * 0.86);
      add(box, blue, along(0.2), 6.28, 0, along(0.085), 0.12, breadth * 0.5);
      for (const side of [-1, 1]) {
        const dz = side * breadth * 0.44;
        for (const h of [4.2, 4.5, 4.85]) add(box, white, along(-0.065), h, dz, along(0.7), 0.035, 0.035);
        for (let u = -0.41; u < 0.285; u += 0.0345) add(bar, white, along(u), 4.38, dz, 0.04, 0.95, 0.04);
      }
      add(pole, white, along(0.15), 6.5, 0, 0.12, 5.2, 0.12);
      add(pole, white, along(-0.47), 3.2, 0, 0.06, 3.4, 0.06);
      add(box, 0xc8281e, along(-0.47) - 0.55, 4.4, 0, 1, 1, 0.03);
      add(box, white, along(-0.47) - 0.55, 4.4, 0, 0.62, 0.19, 0.04);
      add(box, white, along(-0.47) - 0.55, 4.4, 0, 0.19, 0.62, 0.04);
    } else if (kind === "pierhouse") {
      // Timber and glass shelters at the landing stages. Keep the underside
      // open so the piers meet the lower water level.
      parent.scale.x = parent.scale.z = size;
      parent.updateMatrix();
      add(box, 0x837467, 0, -0.15, 0, 6.65, 0.32, 8.03);
      add(box, 0xe5e4db, 0, 3.03, 0, 7.58, 0.3, 8.52);
      add(box, 0x64767d, 0, 3.24, 0, 7.62, 0.14, 8.55);
      for (let s = -1; s <= 1; s += 2) {
        add(glass, 0xaabdc1, s * 3.14, 1.5, 0, 0.035, 2.88, 7.9);
        for (let i = -3; i <= 3; i++) {
          add(box, ivory, s * 3.15, 1.46, i * 1.3, 0.11, 2.9, 0.11);
          if (i % 3 == 0) add(pole, iron, s * 3, -1.1, i * 1.3, 0.39, 2, 0.39);
        }
        for (const h of [0.33, 2.55]) add(box, ivory, s * 3.15, h, 0, 0.13, 0.12, 7.88);
      }
      add(box, 0xd4c2a1, -1.85, 1.01, -1.75, 2.14, 2.05, 3.22);
      add(box, 0x45545b, -1.85, 1.68, -0.13, 1.68, 0.91, 0.05);
    } else if (kind === "landing" || kind === "gangway") {
      const half = kind === "landing" ? 1.57 : 0.7;
      add(box, 0x574e43, 0, -0.155, 0, 2 * half, 0.23, size);
      const planks = Math.ceil(size / 0.24);
      for (let i = 0; i < planks; i++) {
        const tone = [0x968575, 0x877562, 0x9b8975][i % 3];
        const dz = size * ((i + 0.5) / planks - 0.5);
        add(box, tone, 0, -0.025, dz, 2 * half - 0.07, 0.06, size / planks - 0.008);
      }
      for (const side of [-1, 1]) {
        add(box, steel, half * side, -0.06, 0, 0.045, 0.13, size);
        for (const end of [-1, 1]) {
          const offset = end * (size / 2 - 0.2);
          add(pole, iron, half * side, -0.48, offset, 0.14, 2.25, 0.14);
          add(pole, ivory, half * side, 0.6, offset, 0.15, 0.16, 0.15);
        }
      }
    } else if (kind === "pontoon") {
      add(box, 0x836c57, 0, 0, 0, 3.37, 0.41, 1.42);
      for (const s of [-1, 1]) {
        for (const dz of [-0.49, 0, 0.5]) {
          add(pole, iron, 1.52 * s, -0.31, dz, 0.16, 2.85, 0.018);
          add(pole, ivory, 1.52 * s, 0.95, dz, 0.175, 0.36, 0.019);
        }
        for (const h of [0.42, 1]) add(box, steel, 1.52 * s, h, 0, 0.067, 0.064, 1);
      }
    } else if (kind === "stop" || kind === "shelter") {
      const ox = kind === "stop" ? 0 : -0.81;
      const oz = kind === "stop" ? 0 : 2.42;
      add(pole, steel, ox, 1.6, oz, 0.074, 3.2, 0.074);
      add(box, 0x184880, ox, 2.91, oz, 0.67, 0.51, 0.074);
      add(box, ivory, ox, 2.86, oz, 0.58, 0.31, 0.079);
      add(box, 0x242b32, ox, 1.45, oz, 0.42, 0.74, 0.097);
      add(box, 0xeee6d4, ox, 1.46, oz, 0.384, 0.71, 0.105);
      for (let i = 0; i < 6; i++) add(box, 0x74818b, ox, 1.69 - i * 0.09, oz, 0.31, 0.015, 0.108);
      if (kind === "shelter") {
        const frame = 0x354751;
        add(box, frame, 0, 2.57, 0, 2.09, 0.13, 5.54);
        add(box, 0x69797e, 0, 2.66, 0, 2.03, 0.05, 5.49);
        add(box, ivory, -0.91, 2.45, 0, 0.061, 0.058, 4.91);
        add(glass, 0x889fa6, 0.79, 1.34, 0, 0.029, 2.32, 5.16);
        for (const side of [-1, 1]) {
          add(glass, 0xa5bbc1, 0.08, 1.34, side * 2.52, 1.45, 2.32, 0.036);
          for (const dx of [-0.65, 0.79]) add(box, frame, dx, 1.26, side * 2.53, 0.078, 2.52, 0.077);
          add(box, frame, 0.79, 1.26, side * 0.91, 0.073, 2.52, 0.077);
          add(box, frame, 0.29, 0.24, side * 0.87, 0.088, 0.48, 0.088);
        }
        for (let j = -2; j <= 2; j++) add(box, 0x87573b, 0.27 + j * 0.092, 0.48, 0.1, 0.082, 0.055, 3.2);
        add(box, frame, 0.29, 0.74, 0.1, 0.071, 0.072, 3.21);
        add(box, frame, 0.07, 1.32, -2.5, 1.24, 1.83, 0.114);
        add(box, 0xe6ded1, 0.07, 1.32, -2.5, 1.12, 1.71, 0.132);
        add(box, 0x285365, 0.07, 1.85, -2.5, 1.06, 0.53, 0.135);
        add(box, 0xaf633d, -0.13, 1.11, -2.5, 0.6, 0.81, 0.135);
      }
    } else if (kind === "post") {
      add(pole, 0x484844, 0, 0.41, 0, 0.071, 0.82, 0.071);
      add(pole, 0xe2e1dc, 0, 0.74, 0, 0.074, 0.04, 0.074);
    } else if (kind === "mast") {
      const height = Math.min(18, Math.max(4, size));
      add(mast, zinc, 0, height / 2 - 0.18, 0, 0.2, height + 0.36, 0.2);
      add(pole, iron, 0, 0.51, 0, 0.24, 1.06, 0.24);
      add(pole, steel, 0, height - 0.04, 0, 0.17, 0.08, 0.17);
    } else if (kind === "lamp") {
      add(pole, steel, 0, 4, 0, 0.126, 8, 0.126);
      add(pole, iron, 0, 0.45, 0, 0.18, 0.9, 0.18);
      add(box, steel, -1.45, 7.93, 0, 3, 0.065, 0.077);
      add(box, iron, -2.96, 7.89, 0, 1, 0.12, 0.29);
      add(box, 0xfff3d9, -2.96, 7.81, 0, 0.88, 0.04, 0.25);
    } else if (kind === "drain") {
      add(box, iron, 0, 0, 0, 0.35, 0.008, 0.56);
      for (let k = -5; k <= 5; k++) add(bar, 0x101517, 0, 0.005, k * 0.048, 0.28, 0.008, 0.024);
    } else if (kind === "keep_right") {
      add(pole, steel, 0, 0.54, 0, 0.072, 1.08, 0.072);
      add(lens, 0xe8edec, 0, 1.06, 0, 0.58, 0.58, 0.052);
      add(lens, 0x1061ab, 0, 1.06, 0.018, 0.533, 0.533, 0.044);
      for (let k = -7; k <= 7; k++)
        add(box, 0xfcfcf3, k * 0.018, 1.06 - k * 0.018, 0.045, 0.075, 0.06, 0.014);
      add(box, 0xfcfcf3, 0.067, 0.929, 0.046, 0.194, 0.052, 0.015);
      add(box, 0xfcfcf3, 0.138, 1.0, 0.046, 0.052, 0.19, 0.015);
    } else if (kind === "crossing") {
      add(pole, steel, 0, 1.49, 0, 0.06, 2.98, 0.06);
      add(box, 0xf2f3ee, 0, 2.76, 0, 0.66, 0.66, 0.056);
      add(box, 0x185591, 0, 2.76, 0, 0.606, 0.606, 0.059);
      for (let j = 0; j < 16; j++) add(box, 0xfdfdf8, 0, 2.55 + j * 0.027, 0, 0.5 - j * 0.03, 0.029, 0.061);
      add(box, iron, 0, 2.72, 0, 0.053, 0.18, 0.065);
      add(box, iron, 0, 2.84, 0, 0.054, 0.052, 0.065);
    } else if (kind === "signal" || kind === "light" || kind === "gantry") {
      const arm = { signal: 5, light: 0, gantry: size }[kind];
      const height = arm ? 6.3 : 3.5;
      add(pole, steel, 0, height / 2, 0, 0.14, height, 0.14);
      if (arm) add(box, steel, -arm / 2, 6.2, 0, arm, 0.11, 0.11);
      // Along the arm, height, and -1 above the lane that comes the other way.
      const heads = {
        light: [[0, 3.2, 1]],
        signal: [
          [0, 3.2, 1],
          [-arm, 6.2, 1],
        ],
        gantry: [
          [-0.4 * arm, 6.2, 1],
          [-arm, 6.2, -1],
        ],
      }[kind];
      for (const [u, v, face] of heads) {
        const turn = face > 0 ? 0 : Math.PI;
        add(box, iron, u, v, 0, 0.36, 0.96, 0.25);
        add(box, 0x1c2021, u, v, 0.118 * face, 0.39, 1.01, 0.03);
        for (let j = 0; j < 3; j++) {
          const cy = v - 0.29 + j * 0.29;
          add(hood, 0x171919, u, cy, 0.235 * face, 0.26, 0.26, 0.23, turn);
          add(j == 0 ? lit : lens, j === 0 ? 0x12e892 : 0x0b1012, u, cy, 0.145 * face, 0.206, 0.206, 0.041);
        }
      }
    } else if (kind === "pole") {
      add(mast, steel, 0, size / 2, 0, 0.3, size, 0.3);
      add(pole, zinc, 0, 0.12, 0, 0.38, 0.24, 0.38);
    } else if (kind === "pendant") {
      add(box, zinc, 0, 0.03, 0, 0.3, 0.14, 0.72);
      add(box, 0xf6efdf, 0, -0.05, 0, 0.24, 0.05, 0.62);
      add(pole, iron, 0, 0.17, 0, 0.03, 0.22, 0.03);
    } else if (kind === "lantern") {
      // Pale ones carry a 1.
      const paint = size ? 0xa9afae : iron;
      add(pole, paint, 0, 0.3, 0, 0.2, 0.6, 0.2);
      add(mast, paint, 0, 1.75, 0, 0.11, 2.9, 0.11);
      add(ball, paint, 0, 3.16, 0, 0.16, 0.12, 0.16);
      for (const [h, side] of [
        [3.46, 0],
        [2.94, 0.62],
        [2.94, -0.62],
      ]) {
        add(ball, 0xf7f0de, 0, h, side, 0.3, 0.34, 0.3);
        add(canopy, paint, 0, h + 0.2, side, 0.24, 0.12, 0.24);
        if (side) add(ring, paint, 0, 3.12, side / 2, 1.25, 0.62, 1, Math.PI / 2);
      }
    } else if (kind === "guard") {
      add(box, slate, 0, 0.55, 1.05, 0.05, 1.1, 0.05);
      for (const level of [0.12, 1.08]) add(box, slate, 0, level, 0, 0.045, 0.04, 2.1);
      for (let k = -7; k <= 7; k++) add(bar, slate, 0, 0.6, k * 0.131, 0.014, 0.94, 0.014);
    } else if (kind === "stanchion") {
      add(pole, steel, 0, 0.42, 0, 0.085, 0.84, 0.085);
      add(ball, steel, 0, 0.84, 0, 0.085, 0.05, 0.085);
    } else if (kind === "mooring") {
      add(pole, 0xe4e2da, 0, size / 2 - 0.3, 0, 0.13, size + 0.6, 0.13);
    } else if (kind === "cover") {
      // Some lids are filled with concrete.
      add(basin, 0x3a3d3e, 0, 0.004, 0, 0.76, 0.014, 0.76);
      add(basin, size ? 0x8f8e88 : 0x505254, 0, 0.006, 0, 0.62, 0.014, 0.62);
    } else if (kind === "bust") {
      add(box, concrete, 0, 0.18, 0, 2, 0.36, 2);
      add(box, 0xc9c2b4, 0, 1.25, 0, 0.95, 1.8, 0.95);
      add(box, concrete, 0, 2.2, 0, 1.15, 0.14, 1.15);
      add(ball, 0x3d4a42, 0, 2.55, 0, 0.42, 0.7, 0.72);
      add(ball, 0x3d4a42, 0.03, 3.08, 0, 0.36, 0.44, 0.33);
    } else if (kind === "pedalo") {
      const seat = index % 3 ? 0xe2682f : 0xd9541e;
      for (const side of [-0.52, 0.52]) add(boat, 0xf3f2ee, 0, 0.04, side, 3.4, 0.42, 0.62);
      add(box, 0xf3f2ee, -0.1, 0.4, 0, 2.5, 0.1, 1.45);
      for (const dx of [-0.75, 0.25]) {
        add(box, seat, dx, 0.52, 0, 0.42, 0.14, 1.2);
        add(box, seat, dx - 0.26, 0.76, 0, 0.1, 0.46, 1.2, 0, 0.2);
      }
    } else if (kind === "boat") {
      add(boat, index % 4 ? 0xeff0ee : 0x35516b, 0, -0.2, 0, size, 0.95, breadth);
      add(
        boat,
        covers[(index * 5) % covers.length],
        -0.06 * size,
        0.38,
        0,
        size * 0.74,
        0.44,
        breadth * 0.84,
      );
      if (size > 6) {
        add(box, 0xf2f2ef, 0.02 * size, 1.1, 0, size * 0.3, 0.75, breadth * 0.6);
        add(box, 0x26333b, 0.02 * size, 1.2, 0, size * 0.31, 0.3, breadth * 0.62);
      }
    }
  }
  const material = new T.MeshStandardMaterial({ roughness: 0.66, metalness: 0.16 });
  const panes = new T.MeshStandardMaterial({
    roughness: 0.22,
    metalness: 0.2,
    transparent: true,
    opacity: 0.47,
    depthWrite: false,
  });
  const glow = new T.MeshBasicMaterial();
  const stones = new T.MeshStandardMaterial({ roughness: 0.95, vertexColors: true, side: T.DoubleSide });
  const special = new Map<T.BufferGeometry, [T.Material, Parameters<typeof instances>[4]]>([
    [glass, [panes, { cast: false }]],
    [lit, [glow, { cast: false }]],
    [pit, [stones, { cast: false, reach: 80 }]],
    [bar, [material, { reach: 75 }]],
    [loop, [material, { reach: 75 }]],
  ]);
  if (hedge) {
    const foliage = new T.MeshLambertMaterial({ map: leaves ?? null, alphaTest: 0.25, vertexColors: true });
    special.set(hedge, [foliage, {}]);
  }
  for (const [geometry, items] of batches) {
    const [look, options] = special.get(geometry) ?? [material];
    instances(scene, geometry, look, items, { block: 65, ...options });
  }
}

/** Taut wires, and chains that sag between their posts. */
export function strands(scene: T.Object3D, wires: Strand[], chains: Strand[]) {
  const line = new T.CylinderGeometry(0.5, 0.5, 1, 4);
  const items: Instance[] = [];
  const from = new T.Vector3(),
    to = new T.Vector3(),
    up = new T.Vector3(0, 1, 0);
  function strand(width: number, color: number) {
    const length = from.distanceTo(to);
    const turn = new T.Quaternion().setFromUnitVectors(up, to.clone().sub(from).normalize());
    const size = new T.Vector3(width, length, width);
    items.push([new T.Matrix4().compose(from.clone().lerp(to, 0.5), turn, size), new T.Color(color)]);
  }
  for (const [a, b, c, d, e, f] of wires) {
    from.set(a, b, c);
    to.set(d, e, f);
    strand(0.022, 0x3d4245);
  }
  const sag = [0, 0.18, 0.24, 0.18, 0];
  for (const [a, b, c, d, e, f] of chains)
    for (let i = 0; i < 4; i++) {
      [from, to].forEach((v, side) => {
        const k = i + side;
        v.set(a + ((d - a) * k) / 4, b + ((e - b) * k) / 4 - sag[k], c + ((f - c) * k) / 4);
      });
      strand(0.024, 0x565c5e);
    }
  // Lines this thin would only add noise to the shadows.
  instances(scene, line, new T.MeshStandardMaterial({ roughness: 0.62, metalness: 0.12 }), items, {
    cast: false,
  });
}
