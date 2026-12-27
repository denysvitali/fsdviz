import * as T from "three";
import { instances, type Instance } from "./instances";

export type Prop = [string, number, number, number, number, number?];

// One draw per primitive type. All anchors and kerb orientations come from
// the compiled scene, so the repeated hardware need not be sent per vertex.
export function furniture(scene: T.Object3D, props: Prop[]) {
  const box = new T.BoxGeometry(),
    pole = new T.CylinderGeometry(0.5, 0.5, 1, 12);
  const umbrella = new T.CylinderGeometry(0.06, 0.5, 1, 8);
  const ring = new T.TorusGeometry(0.24, 0.012, 5, 16);
  const glass = new T.BoxGeometry(),
    basin = new T.CylinderGeometry(0.5, 0.5, 1, 40);
  const lens = new T.CylinderGeometry(0.5, 0.5, 1, 16).rotateX(Math.PI / 2);
  const lit = lens.clone();
  const hood = new T.CylinderGeometry(0.5, 0.5, 1, 16, 1, true, -Math.PI / 2, Math.PI).rotateX(-Math.PI / 2);
  const ivory = 0xf4ebd6;
  const batches = new Map<T.BufferGeometry, Instance[]>();
  const parent = new T.Object3D(),
    part = new T.Object3D();
  const iron = 0x343b3d,
    steel = 0x939a9c,
    red = 0x982922;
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
  ) {
    part.position.set(x, y, z);
    part.scale.set(w, h, l);
    part.rotation.set(0, angle, 0);
    part.updateMatrix();
    const group = batches.get(g) ?? [];
    group.push([new T.Matrix4().multiplyMatrices(parent.matrix, part.matrix), new T.Color(color)]);
    batches.set(g, group);
  }
  for (const [kind, x, y, z, angle, width = 1] of props) {
    parent.position.set(x, y, z);
    parent.rotation.y = angle;
    parent.scale.z = width;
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
      add(pole, 0x4c463b, 0, 0, 0, 1.33, 0.04, 1.33);
      add(pole, 0x35291f, 0, 0.022, 0, 0.66, 0.018, 0.66);
    } else if (kind === "cafe") {
      add(umbrella, 0xe1ceb1, 0, 2.76, 0, 4.9, 0.62, 4.9);
      add(pole, iron, 0, 1.52, 0, 0.092, 3.04, 0.092);
      for (const end of [-1, 1]) {
        add(pole, 0xf1efdf, 0, 0.82, end, 0.91, 0.06, 0.91);
        add(pole, iron, 0, 0.42, end, 0.092, 0.84, 0.092);
        for (const side of [-1, 1]) {
          add(box, 0x7c4931, side * 0.73, 0.46, end, 0.46, 0.05, 0.47);
          add(box, 0x8b573a, side * 0.94, 0.73, end, 0.046, 0.46, 0.47);
          for (const dz of [-0.18, 0.18]) add(pole, iron, side * 0.73, 0.22, end + dz, 0.042, 0.46, 0.042);
        }
      }
    } else if (kind === "fence") {
      add(box, iron, 0, 1.13, -1.05, 0.057, 2.26, 0.057);
      for (const h of [0.22, 2.06]) add(box, iron, 0, h, 0, 0.042, 0.044, 2.1);
      for (let j = 1; j <= 12; j++) add(box, iron, 0, 1.16, -1.05 + (j * 2.1) / 13, 0.019, 2.17, 0.018);
    } else if (kind === "hedge") {
      add(box, 0x4a642f, 0, 0.6, 0, 0.76, 1.22, 2.11);
    } else if (kind === "rail") {
      add(pole, iron, 0, 0.54, 0, 0.074, 1.08, 0.074);
      for (const level of [0.16, 0.88, 1.04]) add(box, iron, 0, level, 0, 0.054, 0.046, 2.09);
      for (let k = -3; k <= 3; k++) add(box, iron, 0, 0.53, k * 0.25, 0.016, 0.76, 0.02);
      add(ring, iron, 0, 0.53, 0, 1, 1, 1, Math.PI / 2);
    } else if (kind === "bench") {
      for (const end of [-0.78, 0.78]) {
        add(box, iron, 0, 0.43, end, 0.55, 0.05, 0.052);
        for (const dx of [-0.2, 0.2]) add(pole, iron, dx, 0.22, end, 0.058, 0.44, 0.058);
        add(pole, iron, 0.27, 0.67, end, 0.048, 0.56, 0.048);
      }
      for (let i = 0; i < 5; i++) {
        add(box, red, i * 0.105 - 0.21, 0.48, 0, 0.098, 0.045, 2);
        add(box, red, 0.242, 0.57 + i * 0.082, 0, 0.042, 0.073, 2);
      }
    } else if (kind === "bin") {
      add(pole, 0x545755, 0, 0.51, 0, 0.46, 1.02, 0.46);
      add(pole, iron, 0, 0.89, 0, 0.47, 0.17, 0.47);
      add(pole, 0x14191c, 0, 1.02, 0, 0.33, 0.02, 0.33);
      add(pole, steel, 0, 0.16, 0, 0.465, 0.044, 0.465);
    } else if (kind === "rack") {
      for (let i = -2; i <= 2; i++) {
        add(ring, steel, 0, 0.59, i * 0.62, 1.6, 1.22, 1);
        for (const dx of [-0.38, 0.38]) add(pole, steel, dx, 0.3, i * 0.62, 0.041, 0.62, 0.041);
      }
    } else if (kind === "tap") {
      add(pole, iron, 0, 0.63, 0, 0.19, 1.26, 0.19);
      add(box, steel, -0.11, 1.11, 0, 0.27, 0.045, 0.06);
      add(pole, steel, -0.21, 0.94, 0, 0.38, 0.13, 0.38);
      add(pole, iron, -0.21, 1.01, 0, 0.34, 0.01, 0.34);
    } else if (kind === "fountain") {
      parent.scale.x = width;
      parent.updateMatrix();
      add(basin, 0xbfb5a1, 0, 0.24, 0, 2, 0.48, 2);
      add(basin, 0x53979e, 0, 0.49, 0, 1.9, 0.025, 1.9);
      add(basin, 0x676662, 0, 0.72, 0, 0.39, 0.5, 0.39);
      add(basin, 0x465253, 0, 1.43, 0, 0.2, 1.4, 0.2);
      add(basin, 0xc5bca6, 0, 2.1, 0, 0.55, 0.15, 0.55);
    } else if (kind === "pierhouse") {
      // Timber and glass shelters at the landing stages. Keep the underside
      // open so the piers meet the lower water level.
      parent.scale.x = width;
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
      parent.scale.z = 1;
      parent.updateMatrix();
      add(box, 0x574e43, 0, -0.155, 0, 2 * half, 0.23, width);
      const planks = Math.ceil(width / 0.24);
      for (let i = 0; i < planks; i++)
        add(
          box,
          [0x968575, 0x877562, 0x9b8975][i % 3],
          0,
          -0.025,
          width * ((i + 0.5) / planks - 0.5),
          2 * half - 0.07,
          0.06,
          width / planks - 0.008,
        );
      for (const side of [-1, 1]) {
        add(box, steel, half * side, -0.06, 0, 0.045, 0.13, width);
        for (const end of [-1, 1]) {
          const offset = end * (width / 2 - 0.2);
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
    } else if (kind === "lamp") {
      add(pole, steel, 0, 4, 0, 0.126, 8, 0.126);
      add(pole, iron, 0, 0.45, 0, 0.18, 0.9, 0.18);
      add(box, steel, -1.45, 7.93, 0, 3, 0.065, 0.077);
      add(box, iron, -2.96, 7.89, 0, 1, 0.12, 0.29);
      add(box, 0xfff3d9, -2.96, 7.81, 0, 0.88, 0.04, 0.25);
    } else if (kind === "drain") {
      add(box, iron, 0, 0, 0, 0.35, 0.008, 0.56);
      for (let k = -5; k <= 5; k++) add(box, 0x101517, 0, 0.005, k * 0.048, 0.28, 0.008, 0.024);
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
    } else if (kind === "signal" || kind === "light") {
      const height = kind === "signal" ? 6.3 : 3.5;
      add(pole, steel, 0, height / 2, 0, 0.14, height, 0.14);
      if (kind === "signal") add(box, steel, -2.5, 6.2, 0, 5, 0.11, 0.11);
      for (const [u, v] of [
        [0, 3.2],
        [-5, 6.2],
      ]) {
        if (u !== 0 && kind === "light") continue;
        add(box, iron, u, v, 0, 0.36, 0.96, 0.25);
        add(box, 0x1c2021, u, v, 0.118, 0.39, 1.01, 0.03);
        for (let j = 0; j < 3; j++) {
          const cy = v - 0.29 + j * 0.29;
          add(hood, 0x171919, u, cy, 0.235, 0.26, 0.26, 0.23);
          add(j == 0 ? lit : lens, j === 0 ? 0x12e892 : 0x0b1012, u, cy, 0.145, 0.206, 0.206, 0.041);
        }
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
  for (const [geometry, items] of batches) {
    instances(
      scene,
      geometry,
      geometry === glass ? panes : geometry === lit ? glow : material,
      items,
      geometry !== glass && geometry !== lit,
      65,
    );
  }
}
