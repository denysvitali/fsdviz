import * as T from "three";
import { environment, photo, surface, type Environment } from "./environment";
import { furniture } from "./furniture";
import { parking } from "./parking";
import { woodland } from "./woodland";
import { Stream, asset, loadGraph, read, type Tile } from "./stream";
import { project, type City, type Location, type Position } from "./catalog";
import { Network } from "./network";
import { detailSwitch, skyline } from "./skyline";

async function backdrop(city: City, signal?: AbortSignal) {
  const [bytes, imagery] = await Promise.all([
    read(city, city.elevation, signal),
    photo(asset(city, city.photo, "webp")),
  ]);
  const heights = new Int16Array(bytes);
  const plane = new T.PlaneGeometry(city.horizon * 2, city.horizon * 2, 384, 384).rotateX(-Math.PI / 2);
  const points = plane.getAttribute("position");
  if (heights.length !== points.count) throw Error("Unexpected regional elevation data");
  for (let i = 0; i < points.count; i++) points.setY(i, heights[i] / 4);
  const mat = new T.MeshBasicMaterial({ map: imagery, fog: false });
  mat.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader.replace(
      "#include <begin_vertex>",
      `
      #include <begin_vertex>
      float distanceToCamera=length(position.xz-cameraPosition.xz);
      float edge=${city.radius.toFixed(1)}-max(abs(position.x),abs(position.z));
      float close=1.-smoothstep(230.,370.,distanceToCamera);
      transformed.y-=.6+close*mix(5.,57.,smoothstep(-50.,55.,edge));
    `,
    );
    shader.fragmentShader = shader.fragmentShader.replace(
      "#include <opaque_fragment>",
      `
      float depth=gl_FragCoord.z/gl_FragCoord.w;
      outgoingLight=mix(outgoingLight,vec3(.49,.61,.71),.22+.56*smoothstep(300.,5700.,depth));
      #include <opaque_fragment>
    `,
    );
  };
  return new T.Mesh(plane, mat);
}

function landscape(
  x: number,
  z: number,
  width: number,
  data: Tile,
  planet: Environment,
  plant: ReturnType<typeof woodland>,
  park: Awaited<ReturnType<typeof parking>>,
) {
  const group = new T.Group();
  const floor = new T.PlaneGeometry(width, width, 32, 32).rotateX(-Math.PI / 2).translate(x, 0, z);
  const points = floor.getAttribute("position"),
    uv = floor.getAttribute("uv");
  for (let i = 0; i < points.count; i++) {
    points.setY(i, data.base + data.heights[i] / 100);
    uv.setXY(i, points.getX(i) / 7, points.getZ(i) / 7);
  }
  floor.computeVertexNormals();
  surface(floor, planet.material("earth"), group);
  for (const { name, values } of data.meshes) planet.add(group, name, values);

  const trees = new T.Group(),
    fittings = new T.Group(),
    cars = new T.Group();
  plant(trees, data.props);
  park(cars, data.props);
  furniture(
    fittings,
    data.props.filter(([kind]) => kind !== "tree" && kind !== "car"),
    planet.leaves,
  );
  group.add(trees, fittings, cars);
  return {
    group,
    update(camera: T.Camera) {
      for (const mesh of fittings.children)
        if (mesh instanceof T.InstancedMesh && mesh.boundingSphere) {
          mesh.visible = mesh.boundingSphere.distanceToPoint(camera.position) < (mesh.userData.reach ?? 132);
        }
      for (const mesh of cars.children)
        if (mesh instanceof T.InstancedMesh && mesh.boundingSphere) {
          mesh.visible = mesh.boundingSphere.distanceToPoint(camera.position) < 96;
        }
    },
    dispose() {
      group.removeFromParent();
      // Tree templates and the environment materials span multiple tiles.
      for (const m of group.children) if (m instanceof T.Mesh) m.geometry.dispose();
      trees.traverse((m) => {
        if (m instanceof T.InstancedMesh) m.dispose();
      });
      for (const car of cars.children) if (car instanceof T.InstancedMesh) car.dispose();
      const materials = new Set<T.Material>();
      for (const m of fittings.children)
        if (m instanceof T.InstancedMesh) {
          m.geometry.dispose();
          m.dispose();
          materials.add(m.material as T.Material);
        }
      for (const m of materials) m.dispose();
    },
  };
}

export function neighborhood({ x, z }: Position, size: number) {
  const cells: { key: string; i: number; j: number; distance: number }[] = [];
  const u = Math.floor(x / size),
    v = Math.floor(z / size);
  for (let i = u - 2; i <= u + 2; i++)
    for (let j = v - 2; j <= v + 2; j++) {
      const dx = Math.max(0, Math.abs(x - (i + 0.5) * size) - size / 2);
      const dz = Math.max(0, Math.abs(z - (j + 0.5) * size) - size / 2);
      const distance = Math.hypot(dx, dz);
      if (distance <= 295) cells.push({ key: i + "," + j, i, j, distance });
    }
  return cells.sort((a, b) => a.distance - b.distance);
}

// Prepare only one adjoining district. Until its graph, backdrop, lighting
// and closest streets have arrived, the overlap in the current one is live.
export async function prepare(city: City, where: Location, signal: AbortSignal) {
  const [graph, horizon, shade, cover] = await Promise.all([
    loadGraph(city, signal),
    backdrop(city, signal),
    photo(asset(city, city.shade, "webp")),
    city.surface ? photo(asset(city, city.surface, "webp")) : null,
  ]);
  signal.throwIfAborted();
  const stream = new Stream(city, graph);
  const near = neighborhood(project(city, where), city.tile)
    .filter((c) => graph.tiles[c.key])
    .slice(0, 4);
  const tiles = await Promise.all(
    near.map(async (cell) => ({
      ...cell,
      data: await stream.tile(cell.i, cell.j, signal),
    })),
  );
  signal.throwIfAborted();
  return { stream, network: new Network(graph), horizon, shade, cover, tiles };
}

export async function district(scene: T.Scene, stream: Stream, redraw: () => void) {
  const { city } = stream;
  const detail = detailSwitch();
  const [palette, park, initial] = await Promise.all([
    environment(
      scene,
      asset(city, city.shade, "webp"),
      city.radius,
      city.surface && asset(city, city.surface, "webp"),
      detail.setup,
    ),
    parking(),
    backdrop(city),
  ]);
  let horizon = initial;
  palette.lake.terrain(horizon.geometry, horizon.material.map!);
  let distant: ReturnType<typeof skyline> | undefined;
  let fetching: AbortController | undefined;
  let attempted = false;

  // Give the first navigable cell priority. Older packs and a missing or
  // interrupted skyline retain the ordinary street mesh and terrain.
  function loadSkyline(city: City) {
    if (attempted || !city.skyline) return;
    attempted = true;
    const controller = (fetching = new AbortController());
    read(city, city.skyline, controller.signal)
      .then((data) => {
        if (controller.signal.aborted) return;
        distant = skyline(data, city);
        scene.add(distant.mesh);
        detail.enabled.value = true;
      })
      .catch((error) => {
        if (!controller.signal.aborted) console.warn("Skyline unavailable", error);
      })
      .finally(() => {
        if (fetching === controller) {
          fetching = undefined;
          redraw();
        }
      });
  }
  scene.add(horizon);
  scene.fog = new T.FogExp2(0xbdd2e2, 0.0027);
  const plant = woodland(palette.leaves, palette.ground);
  const loaded = new Map<string, ReturnType<typeof landscape>>();
  const pending = new Map<string, AbortController>();
  const failed = new Map<string, number>();
  let size = stream.city.tile;
  let cells: ReturnType<typeof neighborhood> = [];
  let focus = "",
    shadow = "",
    shadowsDirty = true;

  function insert(key: string, i: number, j: number, data: Tile) {
    const tile = landscape((i + 0.5) * size, (j + 0.5) * size, size, data, palette, plant, park);
    loaded.set(key, tile);
    scene.add(tile.group);
  }

  function pump() {
    for (const { key, i, j } of cells) {
      if (pending.size >= 4) break;
      if (loaded.has(key) || pending.has(key) || failed.has(key)) continue;
      const controller = new AbortController();
      pending.set(key, controller);
      stream
        .tile(i, j, controller.signal)
        .then((data) => {
          if (controller.signal.aborted) return;
          insert(key, i, j, data);
          if (cells.some((c) => c.key === key && c.distance < 155)) shadowsDirty = true;
          if (key === cells[0]?.key) redraw();
        })
        .catch((error) => {
          if (controller.signal.aborted) return;
          console.warn("Street cell unavailable", key, error);
          failed.set(key, Date.now());
        })
        .finally(() => {
          if (pending.get(key) !== controller) return;
          pending.delete(key);
          pump();
          if (!pending.size) redraw();
        });
    }
  }
  return {
    enter(next: Awaited<ReturnType<typeof prepare>>) {
      for (const controller of pending.values()) controller.abort();
      pending.clear();
      for (const tile of loaded.values()) tile.dispose();
      loaded.clear();
      failed.clear();
      fetching?.abort();
      fetching = undefined;
      attempted = false;
      distant?.dispose();
      distant = undefined;
      detail.enabled.value = false;
      horizon.removeFromParent();
      horizon.geometry.dispose();
      horizon.material.map?.dispose();
      horizon.material.dispose();
      stream = next.stream;
      size = stream.city.tile;
      horizon = next.horizon;
      palette.lake.terrain(horizon.geometry, horizon.material.map!);
      scene.add(horizon);
      palette.region(next.shade, stream.city.radius, next.cover);
      for (const { key, i, j, data } of next.tiles) insert(key, i, j, data);
      focus = shadow = "";
      shadowsDirty = true;
    },
    update(camera: T.Camera) {
      const { x, z } = camera.position;
      const key = Math.floor(x / 16) + "," + Math.floor(z / 16);
      if (focus !== key) {
        focus = key;
        cells = neighborhood({ x, z }, size).filter((c) => stream.graph.tiles[c.key]);
        const visible = new Set(cells.map((c) => c.key));
        for (const [key, request] of pending)
          if (!visible.has(key)) {
            request.abort();
            pending.delete(key);
          }
        for (const [key, tile] of loaded)
          if (!visible.has(key)) {
            tile.dispose();
            loaded.delete(key);
          }
        for (const [key, time] of failed)
          if (!visible.has(key) || Date.now() - time > 10000) failed.delete(key);
        pump();
      }
      const update = shadowsDirty || shadow !== key;
      if (update) {
        shadow = key;
        for (const t of loaded.values()) t.update(camera);
        palette.update(camera);
        shadowsDirty = false;
      }
      const keyAtCamera = Math.floor(x / size) + "," + Math.floor(z / size);
      const ready = loaded.has(keyAtCamera);
      if (ready) loadSkyline(stream.city);
      distant?.update(camera, loaded);
      const remaining = cells.filter((c) => !loaded.has(c.key) && !failed.has(c.key)).length;
      return { update, remaining: remaining + Number(!!fetching), errors: failed.size, ready };
    },
    retry() {
      failed.clear();
      pump();
      redraw();
    },
  };
}
