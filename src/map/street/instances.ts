import * as T from "three";

export type Instance = [T.Matrix4, T.Color];

// One draw per block of the street. The camera and the sun's shadow then
// skip whatever is out of view instead of drawing the full route.
export function instances(
  scene: T.Object3D,
  geometry: T.BufferGeometry,
  material: T.Material,
  items: Instance[],
  cast = true,
  block = 45,
) {
  const blocks = new Map<string, Instance[]>();
  for (const item of items) {
    const [x, , z] = item[0].elements.slice(12);
    const key = `${Math.floor(x / block)} ${Math.floor(z / block)}`;
    const group = blocks.get(key) ?? [];
    group.push(item);
    blocks.set(key, group);
  }
  for (const group of blocks.values()) {
    const mesh = new T.InstancedMesh(geometry, material, group.length);
    group.forEach(([matrix, color], i) => {
      mesh.setMatrixAt(i, matrix);
      mesh.setColorAt(i, color);
    });
    mesh.computeBoundingSphere();
    mesh.castShadow = cast;
    mesh.receiveShadow = true;
    scene.add(mesh);
  }
}
