import * as T from "three";
import { environment, photo, surface, type Environment } from "./environment";
import { grove, plantings } from "./trees";
import { metres } from "../riva";
import { furniture, type Prop } from "./furniture";

import { design, facadeMaterial, type Building, type Facade } from "./facades";
import { ornament } from "./ornament";

export type Track = [number, number, number, number, number][];
type Layout = {
  meshes: Record<string, number>;
  props: Prop[];
  route: Track;
  buildings: Building[];
  facades: Facade[];
};
async function file(name: string) {
  const r = await fetch("./riva/" + name, { cache: "no-cache" });
  if (!r.ok) throw Error("Missing scene file " + name);
  return r;
}

function land(scene: T.Scene, heights: Int16Array, image: T.Texture, palette: Environment) {
  const width = 6 * 4096 * metres;
  const g = new T.PlaneGeometry(width, width, 384, 384);
  g.rotateX(-Math.PI / 2);
  g.translate(-1280 * metres, 0, (4096 - 3032) * metres);
  const p = g.getAttribute("position");
  for (let i = 0; i < p.count; i++) {
    const d = Math.hypot(p.getX(i) - 70, p.getZ(i) + 80);
    const level = heights[i] / 4 - 272;
    p.setY(i, Math.min(level <= -1.1 ? level - 1.3 : level, (d - 490) * 0.69 - 4));
  }
  const mesh = surface(g, new T.MeshBasicMaterial({ map: image }), scene);
  mesh.receiveShadow = false;
  const waterPlane = new T.PlaneGeometry(8000, 8000);
  waterPlane.rotateX(-Math.PI / 2);
  palette.lake.terrain(g, image);
  const lake = surface(waterPlane, palette.lake.material, scene);
  lake.position.y = -1.48;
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
function facesRoute([, , , , p]: Facade, route: Track) {
  const n = p.length;
  const x = (p[0] + p[n - 2]) / 2,
    z = (p[1] + p[n - 1]) / 2;
  const dx = p[n - 2] - p[0],
    dz = p[n - 1] - p[1];
  return route.some(([u, , v]) => Math.hypot(u - x, v - z) < 75 && dx * (v - z) - dz * (u - x) > 0);
}

export async function loadScene(scene: T.Scene) {
  const routeData = file("street.json").then((r) => r.json() as Promise<Layout>);
  const [layout, stream, sites, heights, satellite, palette] = await Promise.all([
    routeData,
    file("street.bin").then((r) =>
      new Response(r.body!.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer(),
    ),
    routeData.then(({ route }) => plantings(route)),
    file("relief.bin").then((r) => r.arrayBuffer()),
    photo("./riva/relief.webp"),
    environment(scene, "./riva/shade.webp"),
  ]);
  scene.fog = new T.FogExp2(0xa8c2d7, 0.000185);
  land(scene, new Int16Array(heights), satellite, palette);
  const street = layout.facades.map((f) => facesRoute(f, layout.route));
  const designs = layout.facades.map((f, i) => {
    const building = layout.buildings[f[0]];
    return design(f, building[0] === 1, street[i], building[2], building[3]);
  });
  let offset = 0;
  for (const [key, count] of Object.entries(layout.meshes)) {
    const mesh = palette.add(scene, key, new Float32Array(stream, offset, count * 5));
    if (key === "wall") {
      mesh.material = facadeMaterial(
        designs,
        palette.windows,
        palette.background,
        scene.backgroundRotation.y,
        new T.Vector3(66, 68, 31),
      );
    }
    if (key === "roof") {
      mesh.geometry.setAttribute("color", roofColours(mesh.geometry, layout.buildings));
      mesh.material = new T.MeshStandardMaterial({ roughness: 0.9, vertexColors: true, side: T.DoubleSide });
    }
    offset += count * 20;
  }
  if (offset !== stream.byteLength) throw Error("Unexpected street mesh length");
  ornament(scene, layout.facades, designs, street);
  furniture(scene, layout.props);
  grove(scene, sites, palette.leaves, palette.ground);
  return { route: layout.route, update: palette.update };
}
