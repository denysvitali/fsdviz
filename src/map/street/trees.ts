import * as T from "three";
import leafAtlas from "../../../explorer/pictures/leaves.webp?url";
import barkPhoto from "../../../explorer/pictures/bark.webp?url";
import { byBlock } from "./instances";
import type { Sky } from "./sky";

// Foot x, y, z, height, lowest leaves, crown radius, kind, sRGB leaf colour, clump count.
export type Tree = [
  x: number,
  y: number,
  z: number,
  height: number,
  base: number,
  radius: number,
  kind: number,
  red: number,
  green: number,
  blue: number,
  clumps: number,
];
type Clump = [x: number, y: number, z: number, size: number];
type Plant = { tree: Tree; clumps: Clump[]; colour: T.Color; random: (n: number) => number };

const PINE = 2,
  CONIFER = 3,
  PALM = 4;
const BARK = [0x625b54, 0x69625a, 0x866752, 0x6c6159, 0x7b6b58];

// The first clumps of every tree already cover its whole crown. Distant trees
// draw only those, enlarged to close the gaps.
const place = `
attribute vec4 clump;
attribute vec4 look;
attribute vec3 outward;
uniform vec3 eye;
vec2 leafCell;
vec2 leafCorner;
vec4 leafPosition() {
  float share=clamp(34./distance(eye,clump.xyz),.22,1.);
  float size=clump.w*pow(share,-.42)*clamp((share-look.z)*9.+.15,0.,1.);
  vec4 middle=viewMatrix*vec4(clump.xyz,1.);
  vec2 corner=position.xy;
  vec2 across, along;
  if(look.x>6.5) {
    // A palm leaf points away from the trunk and shortens as it turns to us.
    vec2 stalk=(viewMatrix*vec4(outward,0.)).xy;
    float seen=length(stalk);
    along=seen>.05?stalk/seen:vec2(0.,1.);
    across=vec2(along.y,-along.x);
    along*=max(.45,seen);
  } else {
    along=vec2(-sin(look.y),cos(look.y));
    across=vec2(along.y,-along.x);
    if(look.x>5.5) along*=.62;
  }
  leafCorner=across*corner.x+along*corner.y;
  middle.xy+=leafCorner*size;
  leafCell=(vec2(mod(look.x,4.),1.-floor(look.x*.25))+corner+.5)*vec2(.25,.5);
  return middle;
}`;

function leafMaterials(atlas: T.Texture, eye: T.IUniform<T.Vector3>, sunward: Sky["sunward"]) {
  // Cards always face the viewer, which is the sun while it draws shadows.
  const material = new T.MeshLambertMaterial({
    map: atlas,
    alphaTest: 0.42,
    alphaToCoverage: true,
    shadowSide: T.DoubleSide,
  });
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, { eye, sunward });
    shader.vertexShader = `${place}
      attribute vec3 tint;
      uniform vec3 sunward;
      varying vec3 vTint;
      varying vec3 vRound;
      ${shader.vertexShader}`
      .replace(
        "#include <project_vertex>",
        `vec4 mvPosition=leafPosition();
        gl_Position=projectionMatrix*mvPosition;
        vMapUv=leafCell;
        vTint=tint*look.w;
        vRound=(viewMatrix*vec4(outward,0.)).xyz+vec3(leafCorner*1.3,.25);`,
      )
      // Look for shadows well in front of the crown, so that its own leaves
      // don't cover it with noise.
      .replace(
        "#include <worldpos_vertex>",
        "vec4 worldPosition=vec4(clump.xyz+vec3(leafCorner,0.)*mat3(viewMatrix)*clump.w+sunward*(1.+clump.w*.6),1.);",
      );
    shader.fragmentShader = `
      varying vec3 vTint;
      varying vec3 vRound;
      ${shader.fragmentShader}`
      .replace(
        "#include <map_fragment>",
        `vec4 leaf=texture2D(map,vMapUv);
        // Averaging thins out small leaves in the distance.
        vec2 texel=vMapUv*vec2(1024.,512.);
        float mip=max(0.,.5*log2(max(dot(dFdx(texel),dFdx(texel)),dot(dFdy(texel),dFdy(texel)))));
        diffuseColor=vec4(mix(leaf.rgb,vec3(.22),.25)*vTint,leaf.a*(1.+mip*.28));`,
      )
      .replace(
        "#include <normal_fragment_maps>",
        `vec3 round_=normalize(vRound);
        vec3 sun=directionalLights[0].direction;
        float facing=dot(round_,sun);
        // Thin leaves glow when the sun stands behind them.
        float behind=max(0.,dot(-normalize(vViewPosition),sun));
        float lit=clamp(facing*.62+.38,0.,1.);
        lit=min(1.,lit+(1.-lit)*pow(behind,3.)*.55);
        vec3 side=round_-sun*facing;
        normal=normalize(sun*lit+side*(sqrt(1.-lit*lit)/max(.05,length(side))));`,
      )
      // Light seeps through the leaves above.
      .replace(
        "#include <lights_fragment_begin>",
        T.ShaderChunk.lights_fragment_begin.replace(
          /\? (getShadow\( directional.*?\)) : 1/s,
          "? mix(.42,1.,$1) : 1",
        ),
      );
  };
  const depth = new T.MeshDepthMaterial({ map: atlas });
  depth.onBeforeCompile = (shader) => {
    shader.uniforms.eye = eye;
    shader.vertexShader = `${place}
      ${shader.vertexShader}`.replace(
      "#include <project_vertex>",
      // Cards that shrink a little let spots of sun through.
      `vec4 mvPosition=leafPosition();
      mvPosition.xy-=leafCorner*clump.w*.2;
      gl_Position=projectionMatrix*mvPosition;
      vMapUv=leafCell;`,
    );
  };
  return { material, depth };
}

function crown(
  { tree, clumps, colour, random }: Plant,
  out: Record<"clump" | "look" | "outward" | "tint", number[]>,
) {
  const [x, y, z, height, base, radius, kind] = tree;
  const middle = kind === PALM ? height - radius * 0.7 : (height + base) / 2,
    tall = Math.max(0.8, (height - base) / 2),
    wide = Math.max(0.8, radius);
  clumps.forEach(([u, v, w, size], i) => {
    const dx = u / wide,
      dy = (v - middle) / tall,
      dz = w / wide;
    const away = Math.max(0.01, Math.hypot(dx, dy, dz));
    const tile = kind === PALM ? 7 : kind === CONIFER ? 6 : kind === PINE ? 4 + (i % 2) : i % 4;
    const roll = kind === CONIFER ? (random(i) - 0.5) * 0.6 : random(i) * 2 * Math.PI;
    // Little skylight reaches the inside and the underside of a crown.
    const open =
      (0.62 + 0.38 * T.MathUtils.smoothstep(away, 0.2, 1)) * (0.86 + 0.14 * T.MathUtils.clamp(dy, -1, 1));
    const shift = 0.86 + 0.28 * random(i + 500);
    out.clump.push(x + u, y + v, z + w, size * (0.9 + 0.25 * random(i + 900)));
    out.look.push(tile, roll, i / clumps.length, open);
    out.outward.push(dx / away, dy / away, dz / away);
    out.tint.push(colour.r * shift * (0.94 + 0.12 * random(i + 300)), colour.g * shift, colour.b * shift);
  });
}

type Wood = { position: number[]; normal: number[]; uv: number[]; color: number[]; index: number[] };

/** A tapered tube through the points, with metres of bark in its texture coordinates. */
function limb(out: Wood, points: T.Vector3[], radii: number[], sides: number, colour: T.Color) {
  const first = out.position.length / 3;
  const u = new T.Vector3(),
    v = new T.Vector3(),
    along = new T.Vector3();
  let run = 0;
  points.forEach((point, i) => {
    along.subVectors(points[Math.min(i + 1, points.length - 1)], points[Math.max(i - 1, 0)]).normalize();
    u.set(along.y, -along.x, along.z * 0.01 + 0.001)
      .cross(along)
      .normalize();
    v.crossVectors(along, u);
    if (i) run += point.distanceTo(points[i - 1]);
    for (let k = 0; k <= sides; k++) {
      const a = (k / sides) * 2 * Math.PI;
      const nx = u.x * Math.cos(a) + v.x * Math.sin(a),
        ny = u.y * Math.cos(a) + v.y * Math.sin(a),
        nz = u.z * Math.cos(a) + v.z * Math.sin(a);
      out.position.push(point.x + nx * radii[i], point.y + ny * radii[i], point.z + nz * radii[i]);
      out.normal.push(nx, ny, nz);
      out.uv.push((k / sides) * Math.max(1, Math.round(radii[0] * 7)), run * 0.62);
      out.color.push(colour.r, colour.g, colour.b);
      if (i && k) {
        const c = first + i * (sides + 1) + k,
          d = c - sides - 1;
        out.index.push(d - 1, c - 1, d, d, c - 1, c);
      }
    }
  });
}

type Timber = Record<"trunks" | "limbs" | "twigs", Wood>;

function wood({ tree, clumps, random }: Plant, { trunks, limbs, twigs }: Timber, detail: boolean) {
  const [x, y, z, height, base, radius, kind] = tree;
  const bark = new T.Color(BARK[kind]).multiplyScalar(0.85 + 0.3 * random(1));
  const girth = kind === PALM ? 0.12 : T.MathUtils.clamp(0.022 * height + 0.045, 0.08, 0.6);
  const lean = (n: number, reach: number) => (random(n) - 0.5) * reach;
  // Conifers keep one stem to the top. Others split below their leaves.
  const single = kind === CONIFER || kind === PINE;
  const fork =
    kind === PALM
      ? height - radius
      : kind === CONIFER
        ? height * 0.92
        : kind === PINE
          ? base + (height - base) * 0.25
          : base * 0.86;
  const spine = [0, 0.03, 0.25, 0.6, 1].map(
    (f, i) =>
      new T.Vector3(
        x + (i > 1 ? lean(i, 0.04 * height) : 0),
        y - 0.15 + (fork + 0.15) * f,
        z + (i > 1 ? lean(i + 9, 0.04 * height) : 0),
      ),
  );
  const taper =
    kind === PALM
      ? [1.25, 1.1, 1, 0.95, 0.9]
      : kind === CONIFER
        ? [1.35, 1.08, 0.86, 0.5, 0.1]
        : [1.4, 1.1, 0.95, 0.9, single ? 0.4 : 0.85];
  const top = spine[4].clone().setY(spine[4].y + 0.7 * girth);
  limb(
    trunks,
    [...spine, top],
    [...taper, taper[4] * 0.55].map((k) => k * girth),
    detail ? 8 : 5,
    bark,
  );
  if (kind === PALM || !detail) return;
  const at = ([u, v, w]: Clump, wide: number, high: number) =>
    new T.Vector3(x + u * wide, y + v * high, z + w * wide);
  /** A branch that leaves in its own direction and bends up towards its leaves. */
  const branch = (
    into: Wood,
    from: T.Vector3,
    to: T.Vector3,
    thick: number,
    thin: number,
    sag: number,
    n: number,
    sides: number,
  ) => {
    const length = from.distanceTo(to);
    const point = (f: number, k: number) =>
      from
        .clone()
        .lerp(to, f)
        .add(new T.Vector3(lean(n + k, 0.14), sag, lean(n + k + 7, 0.14)).multiplyScalar(length));
    const path = [from, point(0.33, 1), point(0.67, 2), to];
    limb(
      into,
      path,
      [thick, T.MathUtils.lerp(thick, thin, 0.4), T.MathUtils.lerp(thick, thin, 0.75), thin],
      sides,
      bark,
    );
    return path;
  };
  if (single) {
    const rise = kind === CONIFER ? 0.12 : 0.45;
    for (const clump of clumps.slice(0, kind === CONIFER ? 14 : 5 + Math.round(radius))) {
      const [u, v, w] = clump;
      const reach = Math.hypot(u, w);
      // Those of a cedar stay level.
      const share = T.MathUtils.clamp((v - reach * rise) / fork, kind === CONIFER ? 0.15 : 0.55, 0.97);
      const from =
        share < 0.6
          ? spine[2].clone().lerp(spine[3], (share - 0.25) / 0.35)
          : spine[3].clone().lerp(spine[4], (share - 0.6) / 0.4);
      const thick = girth * T.MathUtils.clamp(0.3 + 0.03 * reach, 0.3, 0.5);
      if (reach > 0.4)
        branch(
          limbs,
          from,
          at(clump, 0.75, 0.97),
          thick,
          0.015,
          kind === CONIFER ? -0.02 : 0.05,
          20 + reach,
          5,
        );
    }
    return;
  }
  // A few heavy limbs carry the crown, each with branches of its own.
  const main = T.MathUtils.clamp(Math.round(radius * 1.2) + 2, 4, 8);
  const heart = spine[4].clone().setY(spine[4].y - girth);
  const paths = clumps
    .slice(0, main)
    .map((clump, i) =>
      branch(limbs, heart, at(clump, 0.66, 0.9), girth * 0.68, girth * 0.16, -0.06, 40 + i * 5, 6),
    );
  clumps.slice(main, main * 4).forEach((clump, i) => {
    const to = at(clump, 0.84, 0.97);
    const from = paths
      .flatMap((path) => path.slice(1, 3))
      .reduce((a, b) => (a.distanceTo(to) < b.distanceTo(to) ? a : b));
    if (from.distanceTo(to) > 0.35) branch(twigs, from, to, girth * 0.24, 0.012, 0.03, 90 + i * 3, 4);
  });
}

export async function trees(
  scene: T.Scene,
  sites: Tree[],
  clumps: Int16Array,
  { sunward }: Sky,
  near: (x: number, z: number) => number,
) {
  const loader = new T.TextureLoader();
  const [atlas, bark] = await Promise.all([loader.loadAsync(leafAtlas), loader.loadAsync(barkPhoto)]);
  atlas.colorSpace = bark.colorSpace = T.SRGBColorSpace;
  atlas.anisotropy = 4;
  bark.wrapS = bark.wrapT = T.RepeatWrapping;
  let start = 0;
  const plants = sites.map((tree, n): Plant => {
    const own = clumps.subarray(start, (start += tree[10] * 4));
    const random = (i: number) => {
      const s = Math.sin(n * 91.7 + i * 47.3) * 43758.5453;
      return s - Math.floor(s);
    };
    return {
      tree,
      random,
      // Tiles average 22 % grey, so that the colour of the tree tints them.
      colour: new T.Color()
        .setRGB(tree[7] / 255, tree[8] / 255, tree[9] / 255, T.SRGBColorSpace)
        .multiplyScalar(1 / 0.22),
      clumps: Array.from({ length: tree[10] }, (_, i): Clump => {
        const [x, z, y, size] = own.subarray(i * 4, i * 4 + 4);
        return [x / 100, y / 100, z / 100, size / 100];
      }),
    };
  });
  const eye = { value: new T.Vector3() };
  const { material, depth } = leafMaterials(atlas, eye, sunward);
  const timber = new T.MeshLambertMaterial({ map: bark, vertexColors: true });
  timber.color.setScalar(1 / 0.22);
  const card = new T.PlaneGeometry();
  for (const group of byBlock(plants, ({ tree }) => [tree[0], tree[2]])) {
    const leaves = { clump: [], look: [], outward: [], tint: [] };
    const wooden = (): Wood => ({ position: [], normal: [], uv: [], color: [], index: [] });
    const timbers: Timber = { trunks: wooden(), limbs: wooden(), twigs: wooden() };
    for (const plant of group) {
      crown(plant, leaves);
      wood(plant, timbers, near(plant.tree[0], plant.tree[2]) < 45);
    }
    const geometry = new T.InstancedBufferGeometry();
    geometry.index = card.index;
    geometry.setAttribute("position", card.getAttribute("position"));
    geometry.setAttribute("normal", card.getAttribute("normal"));
    geometry.setAttribute("uv", card.getAttribute("uv"));
    for (const [name, values] of Object.entries(leaves))
      geometry.setAttribute(
        name,
        new T.InstancedBufferAttribute(new Float32Array(values), name === "clump" || name === "look" ? 4 : 3),
      );
    geometry.instanceCount = leaves.clump.length / 4;
    const bounds = new T.Box3();
    for (const { tree } of group) {
      const [x, y, z, height, , radius] = tree;
      bounds.expandByPoint(new T.Vector3(x - radius, y, z - radius));
      bounds.expandByPoint(new T.Vector3(x + radius, y + height, z + radius));
    }
    geometry.boundingSphere = bounds.getBoundingSphere(new T.Sphere());
    geometry.boundingSphere.radius += 2;
    const foliage = new T.Mesh(geometry, material);
    foliage.customDepthMaterial = depth;

    const add = (mesh: T.Mesh, reach?: number) => {
      mesh.castShadow = mesh.receiveShadow = true;
      mesh.userData.reach = reach;
      scene.add(mesh);
    };
    add(foliage);
    for (const [part, reach] of [[timbers.trunks], [timbers.limbs, 110], [timbers.twigs, 60]] as [
      Wood,
      number?,
    ][]) {
      if (!part.index.length) continue;
      const geometry = new T.BufferGeometry();
      for (const [name, size] of Object.entries({ position: 3, normal: 3, uv: 2, color: 3 }))
        geometry.setAttribute(name, new T.Float32BufferAttribute(part[name as keyof Wood], size));
      geometry.setIndex(part.index);
      geometry.computeBoundingSphere();
      add(new T.Mesh(geometry, timber), reach);
    }
  }
  return (camera: T.Camera) => eye.value.copy(camera.position);
}
