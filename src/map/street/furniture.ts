import * as T from "three";

export type Prop = [string, number, number, number, number];

// One draw per primitive type. All anchors and kerb orientations come from
// the compiled scene, so the repeated hardware need not be sent per vertex.
export function furniture(scene: T.Scene, props: Prop[]) {
  const box = new T.BoxGeometry(),
    pole = new T.CylinderGeometry(0.5, 0.5, 1, 12);
  const umbrella = new T.CylinderGeometry(0.06, 0.5, 1, 8);
  const ring = new T.TorusGeometry(0.24, 0.012, 5, 16);
  const batches = new Map<T.BufferGeometry, [T.Matrix4, T.Color][]>();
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
  for (const [kind, x, y, z, angle] of props) {
    parent.position.set(x, y, z);
    parent.rotation.y = angle;
    parent.updateMatrix();
    if (kind === "grate") {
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
    } else if (kind === "post") {
      add(pole, steel, 0, 0.41, 0, 0.071, 0.82, 0.071);
      add(pole, iron, 0, 0.74, 0, 0.074, 0.04, 0.074);
    } else if (kind === "lamp") {
      add(pole, steel, 0, 4, 0, 0.126, 8, 0.126);
      add(pole, iron, 0, 0.45, 0, 0.18, 0.9, 0.18);
      add(box, steel, -1.45, 7.93, 0, 3, 0.065, 0.077);
      add(box, iron, -2.96, 7.89, 0, 1, 0.12, 0.29);
      add(box, 0xfff3d9, -2.96, 7.81, 0, 0.88, 0.04, 0.25);
    } else if (kind === "drain") {
      add(box, iron, 0, 0, 0, 0.35, 0.008, 0.56);
      for (let k = -5; k <= 5; k++) add(box, 0x101517, 0, 0.005, k * 0.048, 0.28, 0.008, 0.024);
    } else if (kind === "crossing") {
      add(pole, steel, 0, 1.49, 0, 0.06, 2.98, 0.06);
      add(box, 0xf2f3ee, 0, 2.76, 0, 0.66, 0.66, 0.056);
      add(box, 0x185591, 0, 2.76, 0, 0.606, 0.606, 0.059);
      for (let j = 0; j < 16; j++) add(box, 0xfdfdf8, 0, 2.55 + j * 0.027, 0, 0.5 - j * 0.03, 0.029, 0.061);
      add(box, iron, 0, 2.72, 0, 0.053, 0.18, 0.065);
      add(box, iron, 0, 2.84, 0, 0.054, 0.052, 0.065);
    } else if (kind === "signal") {
      add(pole, steel, 0, 3.15, 0, 0.14, 6.3, 0.14);
      add(box, steel, -2.5, 6.2, 0, 5, 0.11, 0.11);
      for (const [u, v] of [
        [0, 3.2],
        [-5, 6.2],
      ]) {
        add(box, iron, u, v, 0, 0.36, 0.96, 0.25);
        for (let j = 0; j < 3; j++)
          add(box, j === 0 ? 0x16c88a : 0x0d1012, u, v - 0.29 + j * 0.29, 0.14, 0.21, 0.21, 0.06);
      }
    }
  }
  const material = new T.MeshStandardMaterial({ roughness: 0.66, metalness: 0.16 });
  for (const [geometry, instances] of batches) {
    const mesh = new T.InstancedMesh(geometry, material, instances.length);
    instances.forEach(([matrix, color], i) => {
      mesh.setMatrixAt(i, matrix);
      mesh.setColorAt(i, color);
    });
    mesh.castShadow = mesh.receiveShadow = true;
    scene.add(mesh);
  }
}
