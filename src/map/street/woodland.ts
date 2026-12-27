import * as T from "three";
import type { Prop } from "./furniture";

type Crown = { point: T.Vector3; radius: number; tint: T.Color };
type Stem = { base: T.Vector3; height: number; leaves: Crown[] };

const up = new T.Vector3(0, 1, 0);
const unit = new T.CylinderGeometry(0.79, 1, 1, 9);

// The planes sit in fixed, differently oriented pairs at survey voxels. Their
// normals follow the volume of the crown, independent of the camera or sun.
class Copse {
  wood: [T.Matrix4, T.Color][] = [];
  positions: number[] = [];
  normals: number[] = [];
  colors: number[] = [];
  uvs: number[] = [];
  indices: number[] = [];

  limb(a: T.Vector3, b: T.Vector3, radius: number, tint: T.Color) {
    const axis = b.clone().sub(a);
    const length = axis.length();
    if (length < 0.05) return;
    this.wood.push([
      new T.Matrix4().compose(
        a.clone().lerp(b, 0.5),
        new T.Quaternion().setFromUnitVectors(up, axis.normalize()),
        new T.Vector3(radius, length + Math.min(radius, 0.13), radius),
      ),
      tint,
    ]);
  }

  cluster(center: T.Vector3, leaf: Crown, cell: number, angle: number, tilt: number) {
    const { point, radius, tint } = leaf;
    const across = new T.Vector3(Math.cos(angle), 0, Math.sin(angle)).multiplyScalar(radius);
    const along = new T.Vector3(
      -Math.sin(angle) * Math.sin(tilt),
      Math.cos(tilt),
      Math.cos(angle) * Math.sin(tilt),
    ).multiplyScalar(radius);
    const i = this.positions.length / 3;
    for (const u of [-1, 1])
      for (const v of [-1, 1]) {
        const pos = point.clone().addScaledVector(across, u).addScaledVector(along, v);
        const normal = pos.clone().sub(center);
        normal.y = normal.y * 0.6 + radius;
        normal.normalize();
        this.positions.push(pos.x, pos.y, pos.z);
        this.normals.push(normal.x, normal.y, normal.z);
        this.colors.push(tint.r, tint.g, tint.b);
        this.uvs.push((cell % 2) * 0.5 + 0.25 + u * 0.248, (cell < 2 ? 0.5 : 0) + 0.25 + v * 0.248);
      }
    this.indices.push(i, i + 2, i + 1, i + 2, i + 3, i + 1);
  }

  add({ base, height: h, leaves }: Stem) {
    // Seed from the site. Loading a neighbouring tile cannot rearrange branches.
    let seed = (base.x * 1153 + base.z * 72131) | 0;
    const rand = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 4294967296;
    const thick = T.MathUtils.clamp(h * 0.028, 0.115, 0.51);
    const trunk = new T.Color(0x847868).multiplyScalar(0.68 + rand() * 0.48);
    const middle = base.clone().add(new T.Vector3((rand() - 0.5) * 0.22, h * 0.24, (rand() - 0.5) * 0.2));
    const fork = base.clone().add(new T.Vector3((rand() - 0.5) * 0.4, h * 0.43, (rand() - 0.5) * 0.4));
    this.limb(base.clone().addScaledVector(up, -0.28), middle, thick * 1.22, trunk);
    this.limb(middle, fork, thick, trunk);
    const top = base.clone().addScaledVector(up, h * 0.74);
    const pine = h > 14 && rand() < 0.65;
    const sectors = Array.from({ length: h > 10 ? 8 : 5 }, () => [] as T.Vector3[]);
    for (const leaf of leaves) {
      const delta = leaf.point.clone().sub(base);
      const a = Math.atan2(delta.z, delta.x);
      sectors[Math.floor((a / (2 * Math.PI) + 1) * sectors.length) % sectors.length].push(leaf.point);
      const angle = rand() * Math.PI;
      const pick = pine ? 3 : Math.floor(rand() * 2.23);
      this.cluster(top, leaf, pick, angle, (rand() - 0.5) * 1.1);
      this.cluster(top, leaf, pick, angle + Math.PI * 0.5, (rand() - 0.5) * 1.8);
    }
    for (const points of sectors) {
      if (!points.length) continue;
      const end = new T.Vector3();
      for (const p of points) end.add(p);
      end.multiplyScalar(1 / points.length);
      const joint = fork.clone().lerp(end, 0.42);
      joint.y -= (0.03 + rand() * 0.06) * h;
      this.limb(fork, joint, thick * 0.52, trunk);
      this.limb(joint, end, thick * 0.32, trunk);
      for (let i = 0; i < points.length; i += 4) {
        const start = joint.clone().lerp(end, rand() * 0.6);
        this.limb(start, points[i], thick * 0.15, trunk);
      }
    }
  }

  geometry() {
    const geo = new T.BufferGeometry();
    for (const [key, data, size] of [
      ["position", this.positions, 3],
      ["normal", this.normals, 3],
      ["color", this.colors, 3],
      ["uv", this.uvs, 2],
    ] as const)
      geo.setAttribute(key, new T.Float32BufferAttribute(data, size));
    geo.setIndex(this.indices);
    return geo;
  }
}

function materials(image: T.Texture, surface: T.Texture) {
  image.wrapS = image.wrapT = T.ClampToEdgeWrapping;
  image.anisotropy = 2;
  const leaves = new T.MeshLambertMaterial({
    map: image,
    vertexColors: true,
    alphaTest: 0.43,
    side: T.DoubleSide,
  });
  leaves.onBeforeCompile = (shader) => {
    shader.fragmentShader = shader.fragmentShader.replace(
      "#include <normal_fragment_begin>",
      "#include <normal_fragment_begin>\nnormal=normalize(vNormal);",
    );
  };
  const bark = new T.MeshStandardMaterial({ roughness: 0.98, bumpMap: surface, bumpScale: 0.026 });
  bark.onBeforeCompile = (shader) => {
    shader.fragmentShader = shader.fragmentShader.replace(
      "#include <color_fragment>",
      `
      #include <color_fragment>
      float bark=texture2D(bumpMap,vBumpMapUv*vec2(.44,.19)).r;
      diffuseColor.rgb*=clamp(.29+4.4*bark,.4,1.62);
    `,
    );
  };
  return { bark, leaves };
}

// Outside the laser survey, instance a small library of whole trees at
// mapped trunk positions. Each tree has fixed branches and clusters so that
// a side view and its shadow agree when the camera circles it.
export function woodland(image: T.Texture, ground: T.Texture) {
  const { bark, leaves } = materials(image, ground);
  const forms = [0.82, 1.01, 0.67].map((shape, k) => {
    const tree = new Copse();
    const clusters: Crown[] = [];
    for (let n = 0; n < 21; n++) {
      const v = n / 21,
        a = n * 2.39996 + Math.sin(n + k * 9) * 0.45;
      const distance = shape * Math.sqrt(Math.max(0.01, 1 - (2 * v - 1) ** 2)) * (n % 3 === 0 ? 1.4 : 2.47);
      const tint = new T.Color().setRGB(0.52 + v * 0.35, 0.58 + v * 0.31, 0.48 + v * 0.32);
      clusters.push({
        point: new T.Vector3(Math.cos(a) * distance, 4.48 + 4.5 * v, Math.sin(a) * distance),
        radius: 1.62 + 0.46 * Math.sin(k + n * 0.87),
        tint,
      });
    }
    tree.add({ base: new T.Vector3(), height: 10, leaves: clusters });
    return { crown: tree.geometry(), wood: tree.wood };
  });
  const simple = new T.CylinderGeometry(0.16, 0.27, 5.1, 6, 1, true).translate(0, 2.3, 0);
  const distant = new Copse();
  for (let i = 0; i < 6; i++) {
    const p = new T.Vector3(Math.cos(i) * 1.18, 6.4 + Math.sin(i * 3.5), Math.sin(i) * 1.18);
    distant.cluster(
      new T.Vector3(0, 6.4, 0),
      { point: p, radius: 2.8, tint: new T.Color(0.57, 0.67, 0.52) },
      i % 2,
      i * 2.39,
      0.17 * Math.sin(i),
    );
  }
  const farCrown = distant.geometry();
  function instantiate(parent: T.Object3D, sites: Prop[]) {
    if (!sites.length) return;
    const trunk = new T.InstancedMesh(
      unit,
      bark,
      sites.length * Math.max(...forms.map((f) => f.wood.length)),
    );
    trunk.count = 0;
    const temp = new T.Object3D(),
      matrix = new T.Matrix4();
    const simplified = new T.InstancedMesh(farCrown, leaves, sites.length);
    const stems = new T.InstancedMesh(simple, bark, sites.length);
    const crowns = forms.map(({ crown }) => {
      const mesh = new T.InstancedMesh(crown, leaves, sites.length);
      mesh.count = 0;
      return mesh;
    });
    for (const [j, [, x, y, z, , height = 8]] of sites.entries()) {
      const seed = Math.abs(Math.floor(733 * x + 1099 * z));
      const i = seed % forms.length;
      const radius = (height / 10) * (0.75 + ((seed >> 4) % 29) * 0.01);
      temp.scale.set(radius, height / 10, radius);
      temp.position.set(x, y, z);
      temp.rotation.y = seed * 0.061;
      temp.updateMatrix();
      simplified.setMatrixAt(j, temp.matrix);
      stems.setMatrixAt(j, temp.matrix);
      stems.setColorAt(j, forms[i].wood[0][1]);
      const crown = crowns[i];
      crown.setMatrixAt(crown.count, temp.matrix);
      const color = new T.Color().setRGB(
        0.82 + Math.cos(seed) * 0.24,
        0.89 + Math.cos(seed * 13) * 0.15,
        0.87 + Math.sin(seed) * 0.15,
      );
      crown.setColorAt(crown.count++, color);
      simplified.setColorAt(j, color);
      for (const [m, c] of forms[i].wood) {
        trunk.setMatrixAt(trunk.count, matrix.multiplyMatrices(temp.matrix, m));
        trunk.setColorAt(trunk.count++, c);
      }
    }
    const near = new T.Group(),
      far = new T.Group();
    for (const mesh of [...crowns, trunk])
      if (mesh.count) {
        mesh.castShadow = mesh.receiveShadow = true;
        near.add(mesh);
      }
    far.add(simplified, stems);
    const lod = new T.LOD();
    const x = Math.floor(sites[0][1] / 54) * 54 + 27;
    const z = Math.floor(sites[0][3] / 54) * 54 + 27;
    lod.position.set(x, sites[0][2], z);
    near.position.copy(lod.position).negate();
    far.position.copy(near.position);
    lod.addLevel(near, 0).addLevel(far, 120, 0.12);
    parent.add(lod);
  }
  return (group: T.Object3D, props: Prop[]) => {
    const blocks = new Map<string, Prop[]>();
    for (const item of props) {
      if (item[0] !== "tree") continue;
      const key = Math.floor(item[1] / 54) + "," + Math.floor(item[3] / 54);
      const block = blocks.get(key) ?? [];
      block.push(item);
      blocks.set(key, block);
    }
    for (const items of blocks.values()) instantiate(group, items);
  };
}
