import * as T from "three";

export type Instance = [T.Matrix4, T.Color];

// One draw per block of the street. The camera and the sun's shadow then
// skip whatever is out of view instead of drawing the full route.
export function byBlock<V>(items: V[], site: (item: V) => [x: number, z: number], block = 45) {
  const blocks = new Map<string, V[]>();
  for (const item of items) {
    const [x, z] = site(item);
    const key = `${Math.floor(x / block)} ${Math.floor(z / block)}`;
    const group = blocks.get(key) ?? [];
    group.push(item);
    blocks.set(key, group);
  }
  return blocks.values();
}

type Options = {
  cast?: boolean;
  /** Side of a block in metres. */
  block?: number;
  /** Metres. Farther away these parts are thinner than a pixel and not drawn. */
  reach?: number;
};

export function instances(
  parent: T.Object3D,
  geometry: T.BufferGeometry,
  material: T.Material,
  items: Instance[],
  { cast = true, block, reach }: Options = {},
) {
  for (const group of byBlock(items, ([{ elements }]) => [elements[12], elements[14]], block)) {
    const mesh = new T.InstancedMesh(geometry, material, group.length);
    group.forEach(([matrix, color], i) => {
      mesh.setMatrixAt(i, matrix);
      mesh.setColorAt(i, color);
    });
    mesh.computeBoundingSphere();
    mesh.castShadow = cast;
    mesh.receiveShadow = true;
    mesh.userData.reach = reach;
    parent.add(mesh);
  }
}

/** Drops the meshes that are farther from the viewer than their `reach`. */
export function dropDistant(scene: T.Scene) {
  const small = scene.children.filter((o): o is T.Mesh => o.userData.reach);
  return ({ position }: T.Camera) => {
    for (const mesh of small) {
      const bounds = mesh instanceof T.InstancedMesh ? mesh.boundingSphere : mesh.geometry.boundingSphere;
      mesh.visible = bounds!.distanceToPoint(position) < mesh.userData.reach;
    }
  };
}
