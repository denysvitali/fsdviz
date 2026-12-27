import * as T from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import bus from "../../../assets/models/bus.glb?url";
import pedestrian from "../../../assets/models/pedestrian.glb?url";
import sedan from "../../../assets/models/sedan.glb?url";
import suv from "../../../assets/models/suv.glb?url";
import { pick, random } from "./facades";
import { skyGlsl, type Sky } from "./sky";

/** Points a metre apart: x, y, z. */
export type Path = number[][];
export type Paths = Record<"ride" | "oncoming" | "promenade" | "town", Path>;

// Metres along the path at the start, model and paint.
type Car = [at: number, model: keyof typeof MODELS, paint: number];
type Walker = {
  path: Path;
  at: number;
  aside: number;
  /** Metres per second along the path. Zero stands and looks across the street. */
  pace: number;
  tall: number;
  /** Colours by the names of the model's materials. */
  wear: Record<string, number>;
};

// Length, width and height of the body for its shadow, wheel radius.
const MODELS = {
  sedan: { url: sedan, size: [4.6, 1.8, 1.4], wheel: 0.34 },
  suv: { url: suv, size: [4.7, 1.9, 1.62], wheel: 0.37 },
  bus: { url: bus, size: [9, 2.5, 3.1], wheel: 0.55 },
};
// Metres. Farther away nobody notices a car or a person.
const SIGHT = 170,
  FACES = 110;
// The rider moves at 5 m/s, see view.ts. Cars in the same lane keep their gap.
const AHEAD = 5,
  TOWARDS = 8;
const ahead: Car[] = [
  [64, "suv", 0x2e3135],
  [118, "sedan", 0xb4b8bc],
  [247, "suv", 0xe2e1dd],
  [312, "sedan", 0x1c2b45],
  [396, "sedan", 0x8b8f94],
  [470, "suv", 0x5a1418],
  [571, "sedan", 0xd4d8dc],
  [664, "suv", 0xb4b8bc],
];
// Counted from the far end.
const towards: Car[] = [
  [18, "sedan", 0x6b6f75],
  [87, "suv", 0xd4d8dc],
  [168, "sedan", 0x17191c],
  [252, "bus", 0xffffff],
  [331, "suv", 0x9da1a5],
  [401, "sedan", 0x7d1f22],
  [462, "suv", 0x1c2b45],
  [533, "sedan", 0xe2e1dd],
  [588, "sedan", 0x2e3135],
  [676, "suv", 0xe2e1dd],
];
const paints = [0xd4d8dc, 0x17191c, 0x6b6f75, 0xb4b8bc, 0x1c2b45, 0xe2e1dd, 0x5a1418];
const shirts = [
  0xe6e4de, 0x5f7fa0, 0xb9c6cf, 0x8c2f2c, 0xd9c9a8, 0x2a3242, 0x6f8a6a, 0xf0efe9, 0xc58a4a, 0x3c3f42,
];
const trousers = [0x2a3242, 0x3c3f42, 0xa89a80, 0x4d5b6b, 0x232426, 0xc4b89f];
const skins = [0xd9a98a, 0xc08a68, 0x8a5a3e],
  hairs = [0x2b2019, 0x5a4030, 0x9a7b52, 0x8d8a86],
  shoes = 0x2a2624;
// Metres covered by a left and a right step together.
const STRIDE = 1.36;

/** Paint that takes a colour, dark glass and lamps, told apart by the model's mask. */
function bodywork(source: T.MeshStandardMaterial, sky: Sky) {
  const material = new T.MeshLambertMaterial({ map: source.map });
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, sky, { mask: { value: source.metalnessMap } });
    shader.vertexShader =
      "varying vec3 vPlace; varying vec3 vFacing;\n" +
      shader.vertexShader.replace(
        "#include <worldpos_vertex>",
        `#include <worldpos_vertex>
        mat4 body=modelMatrix*instanceMatrix;
        vPlace=(body*vec4(transformed,1.)).xyz;
        vFacing=mat3(body)*objectNormal;`,
      );
    shader.fragmentShader =
      `varying vec3 vPlace; varying vec3 vFacing; uniform sampler2D mask; ${skyGlsl}` +
      shader.fragmentShader
        // The colour of the instance only belongs on the paint.
        .replace("#include <color_fragment>", "")
        .replace(
          "#include <map_fragment>",
          `vec3 part=texture2D(mask,vMapUv).rgb;
          vec3 texel=texture2D(map,vMapUv).rgb;
          vec3 coat=min(texel,vec3(part.r));
          diffuseColor.rgb=mix(texel-coat+coat*vColor.rgb,vec3(.012,.016,.02),part.g);`,
        )
        .replace(
          "#include <opaque_fragment>",
          `vec3 ray=normalize(vPlace-cameraPosition), out_=normalize(vFacing);
          vec3 up=reflect(ray,out_);
          float grazing=pow(1.-max(0.,dot(-ray,out_)),5.);
          // Below the horizon it mirrors the road, above it the street first.
          vec3 seen=mix(vec3(.1,.095,.09),skyAlong(up,3.)*.85,smoothstep(-.06,.4,up.y));
          outgoingLight+=seen*mix(.045+.6*grazing,.1+.9*grazing,part.g)*max(part.r,part.g);
          outgoingLight+=vec3(1.,.93,.82)*pow(max(0.,dot(up,sunward)),240.)*3.*max(part.r,part.g);
          outgoingLight=mix(outgoingLight,texel*1.25,part.b);
          #include <opaque_fragment>`,
        );
  };
  return material;
}

// Legs and arms swing around the hips and shoulders. The model was caught in
// mid-stride with its left leg in front, so 1 keeps it and -1 swaps the sides.
const gait = `
#include <begin_vertex>
float side=sign(position.x);
float leg=smoothstep(.98,.8,position.y);
float arm=smoothstep(.15,.21,abs(position.x))*smoothstep(1.42,1.2,position.y)*step(.6,position.y);
float swing=(stride-1.)*side*(leg*.23-arm*.24);
float pivot=mix(1.38,.92,step(arm,leg));
vec2 limb=vec2(transformed.y-pivot,transformed.z);
transformed.yz=vec2(pivot,0.)+vec2(limb.x*cos(swing)-limb.y*sin(swing),limb.x*sin(swing)+limb.y*cos(swing));
transformed.y+=(1.-abs(stride))*.022;`;

function clothing() {
  const material = new T.MeshLambertMaterial();
  material.onBeforeCompile = (shader) => {
    shader.vertexShader =
      "attribute float stride;\n" + shader.vertexShader.replace("#include <begin_vertex>", gait);
  };
  return material;
}

/**
 * Soft shadows of whatever moves. The sun's shadow map only holds still things.
 * Each is a box, traced from the ground towards the sun. Where the map already
 * has shade, only the darkness right below the box remains.
 */
function shades(sky: Sky) {
  const material = new T.ShadowMaterial({ color: 0x0b0e14 });
  material.polygonOffset = true;
  material.polygonOffsetFactor = material.polygonOffsetUnits = -4;
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, { sunward: sky.sunward });
    shader.vertexShader =
      "attribute vec3 box; varying vec2 vSpot; varying vec3 vBox; varying vec2 vToSun; uniform vec3 sunward;\n" +
      shader.vertexShader.replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
        vBox=box;
        vToSun=(sunward*mat3(instanceMatrix)).xz/sunward.y;
        // Leave room for the shadow on the side away from the sun.
        transformed.xz=transformed.xz*(box.xy+1.2)-vToSun*box.z*(step(0.,-transformed.xz*vToSun));
        vSpot=transformed.xz;`,
      );
    shader.fragmentShader =
      "varying vec2 vSpot; varying vec3 vBox; varying vec2 vToSun;\n" +
      shader.fragmentShader
        .replace(
          "void main() {",
          `float below(vec2 p,vec2 size,float soft){
            vec2 d=abs(p)-size*.5;
            vec2 a=1.-smoothstep(-soft,soft,d);
            return a.x*a.y;
          }
          void main() {`,
        )
        .replace(
          "gl_FragColor = vec4( color, opacity * ( 1.0 - getShadowMask() ) );",
          `float cast_=0.;
          for(int i=0;i<6;i++){
            float h=vBox.z*(float(i)+.5)/6.;
            // Cars narrow towards the roof.
            vec2 size=vBox.xy*(vBox.z<2.&&vBox.x>1.&&i>3?vec2(.86,.6):vec2(1.));
            cast_=max(cast_,below(vSpot+vToSun*h,size,.04+.05*h));
          }
          float close=below(vSpot,vBox.xy*.96,.32);
          gl_FragColor=vec4(color,max(close*.62,cast_*getShadowMask()*.5));`,
        );
  };
  return material;
}

/** Instances that are chosen again for every frame. */
class Crowd {
  meshes: T.InstancedMesh[] = [];
  count = 0;
  constructor(readonly room: number) {}
  add(scene: T.Object3D, geometry: T.BufferGeometry, material: T.Material) {
    const mesh = new T.InstancedMesh(geometry, material, this.room);
    mesh.instanceColor = new T.InstancedBufferAttribute(new Float32Array(this.room * 3).fill(1), 3);
    // Their places change all the time, so there are no bounds to test.
    mesh.frustumCulled = false;
    mesh.receiveShadow = true;
    this.meshes.push(mesh);
    scene.add(mesh);
    return mesh;
  }
  /** Shows the instances written since the last call. */
  show() {
    for (const mesh of this.meshes) {
      mesh.count = this.count;
      mesh.visible = this.count > 0;
      mesh.instanceMatrix.needsUpdate = mesh.instanceColor!.needsUpdate = true;
    }
    this.count = 0;
  }
}

async function load(loader: GLTFLoader, url: string) {
  const { scene } = await loader.loadAsync(url);
  const parts: T.Mesh<T.BufferGeometry, T.MeshStandardMaterial>[] = [];
  scene.updateMatrixWorld();
  scene.traverse((node) => {
    if (node instanceof T.Mesh) parts.push(node as (typeof parts)[number]);
  });
  return parts;
}

/** Position and heading a number of metres along a path. */
function follow(path: Path, at: number, place: T.Object3D, back = false) {
  const last = path.length - 1;
  const s = T.MathUtils.clamp(back ? last - at : at, 0, last - 0.001);
  const i = Math.floor(s),
    f = s - i;
  const a = path[i],
    b = path[i + 1];
  place.position.set(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f);
  // Average over a few metres. A car does not turn at every point.
  const p = path[Math.max(0, i - 2)],
    q = path[Math.min(last, i + 3)];
  const sign = back ? 1 : -1;
  place.rotation.set(0, Math.atan2(sign * (q[0] - p[0]), sign * (q[2] - p[2])), 0);
}

/** Cars and people. `parked` holds x, y, z, heading, length and width. */
export async function traffic(scene: T.Scene, paths: Paths, parked: number[][], sky: Sky) {
  const loader = new GLTFLoader();
  const [person, ...bodies] = await Promise.all(
    [pedestrian, ...Object.values(MODELS).map((m) => m.url)].map((url) => load(loader, url)),
  );
  const group = new T.Group();
  const shade = new Crowd(64);
  const ground = new T.PlaneGeometry().rotateX(-Math.PI / 2);
  const boxes = new T.InstancedBufferAttribute(new Float32Array(shade.room * 3), 3);
  ground.setAttribute("box", boxes);
  shade.add(group, ground, shades(sky)).renderOrder = 1;

  const fleet = new Map(
    Object.entries(MODELS).map(([name, model], k) => {
      const crowd = new Crowd(20);
      const finish = new Map<T.Material, T.Material>();
      for (const { geometry, material } of bodies[k]) {
        if (!finish.has(material)) finish.set(material, bodywork(material, sky));
        crowd.add(group, geometry, finish.get(material)!);
      }
      const parts = bodies[k].map((part) => ({
        turns: part.name.startsWith("Axle"),
        rest: part.matrixWorld,
      }));
      return [name, { ...model, crowd, parts }];
    }),
  );

  const people = new Crowd(40);
  const strides = new T.InstancedBufferAttribute(new Float32Array(people.room), 1);
  const outfit = clothing();
  const layers = person.map(({ geometry, material }) => {
    geometry.setAttribute("stride", strides);
    return { mesh: people.add(group, geometry, outfit), layer: material.name };
  });
  const walkers = Array.from({ length: 46 }, (_, n): Walker => {
    // Some walk beside the person four before, who is on the same side.
    const pair = n % 5 === 4 && random(n, 0) > 0.3;
    const lead = pair ? n - 4 : n;
    const path = n % 4 === 3 ? paths.town : paths.promenade;
    const pace = (random(lead, 1) > 0.5 ? 1 : -1) * (0.95 + 0.5 * random(lead, 2));
    return {
      path,
      at: random(lead, 3) * path.length,
      aside: (random(lead, 4) - 0.5) * 0.9 + (pair ? 0.62 : 0),
      pace: random(lead, 5) < 0.12 ? 0 : pace,
      tall: 0.92 + 0.13 * random(n, 6),
      wear: {
        jacket: pick(shirts, random(n, 7)),
        trousers: pick(trousers, random(n, 8)),
        skin: pick(skins, random(n, 9)),
        hair: pick(hairs, random(n, 10)),
      },
    };
  });

  const place = new T.Object3D(),
    matrix = new T.Matrix4(),
    spin = new T.Matrix4(),
    colour = new T.Color(),
    look = new T.Vector3();
  const seen = (camera: T.Camera, sight: number) => {
    const dx = place.position.x - camera.position.x,
      dz = place.position.z - camera.position.z;
    return Math.hypot(dx, dz) < sight && dx * look.x + dz * look.z > -9;
  };
  const darken = (length: number, width: number, height: number) => {
    if (shade.count >= shade.room) return;
    place.position.y += 0.02;
    place.updateMatrix();
    shade.meshes[0].setMatrixAt(shade.count, place.matrix);
    boxes.setXYZ(shade.count++, width, length, height);
  };
  const drive = (camera: T.Camera, model: string, paint: number, run: number) => {
    if (!seen(camera, SIGHT)) return;
    const { crowd, parts, wheel, size } = fleet.get(model)!;
    if (crowd.count >= crowd.room) return;
    place.updateMatrix();
    crowd.meshes.forEach((mesh, i) => {
      matrix.multiplyMatrices(place.matrix, parts[i].rest);
      if (parts[i].turns) matrix.multiply(spin.makeRotationX(-run / wheel));
      mesh.setMatrixAt(crowd.count, matrix);
      mesh.setColorAt(crowd.count, colour.set(paint));
    });
    crowd.count++;
    darken(size[0], size[1], size[2]);
  };
  scene.add(group);

  /** `station` is the rider's own place on the lane, `seconds` the time spent moving. */
  return (camera: T.Camera, station: number, seconds: number) => {
    camera.getWorldDirection(look);
    const length = paths.ride.length - 1;
    for (const [at, model, paint] of ahead) {
      const s = (at + AHEAD * seconds) % length;
      // Never sit inside another car after a jump along the street.
      if (s > station - 9 && s < station + 11) continue;
      follow(paths.ride, s, place);
      drive(camera, model, paint, s);
    }
    for (const [at, model, paint] of towards) {
      const s = (at + TOWARDS * seconds) % length;
      follow(paths.oncoming, s, place, true);
      drive(camera, model, paint, s);
    }
    parked.forEach(([x, y, z, angle], i) => {
      place.position.set(x, y, z);
      place.rotation.set(0, angle - Math.PI / 2 + (i % 2) * Math.PI, 0);
      drive(camera, i % 3 ? "sedan" : "suv", paints[i % paints.length], 0);
    });
    walkers.forEach(({ path, at, aside, pace, tall, wear }, n) => {
      const last = path.length - 1;
      const s = (((at + pace * seconds) % last) + last) % last;
      follow(path, s, place);
      if (pace < 0) place.rotation.y += Math.PI;
      if (!pace) place.rotation.y -= Math.PI / 2;
      if (!seen(camera, FACES) || people.count >= people.room) return;
      place.translateX(aside);
      place.scale.setScalar(tall);
      place.updateMatrix();
      strides.setX(people.count, pace ? Math.cos((s / STRIDE) * 2 * Math.PI + n) : 0);
      for (const { mesh, layer } of layers) {
        mesh.setMatrixAt(people.count, place.matrix);
        mesh.setColorAt(people.count, colour.set(wear[layer] ?? shoes));
      }
      people.count++;
      place.scale.setScalar(1);
      darken(0.42, 0.5, 1.7);
    });
    for (const { crowd } of fleet.values()) crowd.show();
    people.show();
    shade.show();
    strides.needsUpdate = boxes.needsUpdate = true;
  };
}
