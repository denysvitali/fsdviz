import * as T from "three";
import interiors from "../../../explorer/pictures/facades.webp?url";
import { photo, surface } from "./environment";
import { design, facadeMaterial, type Building, type Facade } from "./facades";
import { furniture, strands, type Prop, type Strand } from "./furniture";
import { groundMaterial } from "./ground";
import { dropDistant } from "./instances";
import { hills, water } from "./lake";
import { ornament } from "./ornament";
import { daylight, loadSky } from "./sky";
import type { Paths, traffic } from "./traffic";
import { trees, type Tree } from "./trees";

export type Track = [number, number, number, number, number][];
type Layout = {
  meshes: Record<string, number>;
  trees: Tree[];
  props: Prop[];
  wires: Strand[];
  chains: Strand[];
  /** Parked: x, y, z, heading, length and width. */
  cars: number[][];
  route: Track;
  paths: Paths;
  buildings: Building[];
  facades: Facade[];
};

async function file(name: string) {
  const r = await fetch("./riva/" + name, { cache: "no-cache" });
  if (!r.ok) throw Error("Missing scene file " + name);
  return r;
}

// Aerial photos include haze and shade, so only borrow part of the contrast.
function roofColours(geo: T.BufferGeometry, buildings: Building[]) {
  const uv = geo.getAttribute("uv");
  const palette = buildings.map(([pitched, photo]) =>
    photo
      ? new T.Color().setRGB(photo[0] / 255, photo[1] / 255, photo[2] / 255, T.SRGBColorSpace)
      : new T.Color(pitched ? 0x9c634b : 0xa9a7a1),
  );
  const data = new Float32Array(uv.count * 3);
  for (let i = 0; i < uv.count; i++) palette[uv.getX(i)].toArray(data, i * 3);
  return new T.BufferAttribute(data, 3);
}

// Walls close enough to show their relief, seen from the front.
function facesRoute([, , , , , p]: Facade, route: Track) {
  const n = p.length;
  const x = (p[0] + p[n - 2]) / 2,
    z = (p[1] + p[n - 1]) / 2;
  const dx = p[n - 2] - p[0],
    dz = p[n - 1] - p[1];
  return route.some(([u, , v]) => Math.hypot(u - x, v - z) < 75 && dx * (v - z) - dz * (u - x) > 0);
}

export async function loadScene(scene: T.Scene) {
  const [layout, stream, grain, rooms, sky, heights, satellite, tones, shade] = await Promise.all([
    file("street.json").then((r) => r.json() as Promise<Layout>),
    file("street.bin").then((r) =>
      new Response(r.body!.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer(),
    ),
    photo("./riva/asphalt.webp"),
    photo(interiors),
    loadSky(scene, photo),
    file("relief.bin").then((r) => r.arrayBuffer()),
    photo("./riva/relief.webp"),
    photo("./riva/ground.webp"),
    photo("./riva/shade.webp"),
  ]);
  shade.colorSpace = T.NoColorSpace;
  grain.anisotropy = 4;
  for (const atlas of [tones, shade]) atlas.wrapS = atlas.wrapT = T.ClampToEdgeWrapping;
  scene.fog = new T.FogExp2(0xaabdcc, 0.00018);
  hills(scene, new Int16Array(heights), satellite);
  const flow = water(scene, sky);
  const { route } = layout;
  const street = layout.facades.map((f) => facesRoute(f, route));
  const designs = layout.facades.map((f, i) => {
    const [pitched, , floors, finish] = layout.buildings[f[0]];
    return design(f, pitched === 1, street[i], floors, finish);
  });
  let offset = 0;
  for (const [key, count] of Object.entries(layout.meshes)) {
    const vertices = new T.InterleavedBuffer(new Float32Array(stream, offset, count * 5), 5);
    offset += count * 20;
    const geo = new T.BufferGeometry();
    geo.setAttribute("position", new T.InterleavedBufferAttribute(vertices, 3, 0));
    geo.setAttribute("uv", new T.InterleavedBufferAttribute(vertices, 2, 3));
    geo.computeVertexNormals();
    if (key === "wall") {
      surface(geo, facadeMaterial(designs, rooms, sky), scene, true);
    } else if (key === "roof") {
      geo.setAttribute("color", roofColours(geo, layout.buildings));
      const tiles = new T.MeshStandardMaterial({ roughness: 0.88, vertexColors: true, side: T.DoubleSide });
      surface(geo, tiles, scene, true);
    } else {
      surface(geo, groundMaterial(key, tones, shade, grain), scene, key === "timber");
    }
  }
  const near = (x: number, z: number) => Math.min(...route.map(([u, , v]) => Math.hypot(u - x, v - z)));
  const leaves = new Int16Array(stream, offset);
  if (leaves.length !== 4 * layout.trees.reduce((sum, tree) => sum + tree[10], 0))
    throw Error("Unexpected street pack");
  ornament(scene, layout.facades, designs, street);
  furniture(scene, layout.props);
  strands(scene, layout.wires, layout.chains);
  const follow = await trees(scene, layout.trees, leaves, sky, near);
  const shine = daylight(scene);
  const drop = dropDistant(scene);
  let live: Awaited<ReturnType<typeof traffic>> | undefined;
  return {
    route,
    /** Adds cars and people once the street itself is on screen. */
    async populate() {
      const { traffic } = await import("./traffic");
      live = await traffic(scene, layout.paths, layout.cars, sky);
    },
    /** `station` is the place on the route, `seconds` the time spent moving. */
    update(camera: T.Camera, station: number, seconds: number) {
      follow(camera);
      drop(camera);
      flow(seconds);
      shine(camera);
      live?.(camera, station, seconds);
    },
  };
}
