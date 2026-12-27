import * as T from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { mergeGeometries } from "three/examples/jsm/utils/BufferGeometryUtils.js";
import sedan from "../../../assets/models/sedan.glb?url";
import suv from "../../../assets/models/suv.glb?url";
import { instances, type Instance } from "./instances";
import type { Prop } from "./furniture";

// Same original models and shell maps used by the replay renderer. The
// channels of the second texture identify paint, glazing and lamps.
async function car(url: string) {
  const { scene } = await new GLTFLoader().loadAsync(url);
  scene.updateMatrixWorld();
  const parts: T.BufferGeometry[] = [];
  const shell = (scene.getObjectByName("Body") as T.Mesh<T.BufferGeometry, T.MeshStandardMaterial>).material;
  scene.traverse((node) => {
    if (node instanceof T.Mesh) parts.push(node.geometry.applyMatrix4(node.matrixWorld));
  });
  const geometry = mergeGeometries(parts);
  if (!geometry) throw Error("Cannot join vehicle parts");
  geometry.computeBoundingBox();
  const box = geometry.boundingBox!;
  const span = box.getSize(new T.Vector3());
  geometry.translate(0, -box.min.y, 0);
  geometry.scale(1.81 / span.x, 4.48 / span.z, 4.48 / span.z);
  const material = new T.MeshStandardMaterial({ map: shell.map, roughness: 0.46 });
  material.onBeforeCompile = (shader) => {
    shader.uniforms.shellMask = { value: shell.metalnessMap };
    shader.fragmentShader =
      "uniform sampler2D shellMask;\n" +
      shader.fragmentShader
        .replace(
          "#include <color_fragment>",
          `
        vec3 masks=texture2D(shellMask,vMapUv).rgb;
        diffuseColor.rgb*=mix(vec3(1.),vColor.rgb,masks.r);
      `,
        )
        .replace(
          "#include <opaque_fragment>",
          `
        // Glints from the sky above the local horizon on windows and paint.
        vec3 reflection=inverseTransformDirection(reflect(-normalize(vViewPosition),normal),viewMatrix);
        float facing=clamp(dot(normal,normalize(vViewPosition)),0.,1.);
        float sky=smoothstep(-.14,.46,reflection.y);
        outgoingLight+=mix(vec3(.09,.083,.068),vec3(.42,.6,.83),sky)
          *(.05+.7*pow(1.-facing,3.)+.23*sky)*(masks.g+.38*masks.r);
        #include <opaque_fragment>
      `,
        );
  };
  return { geometry, material };
}

const finishes = [
  0xe7e7e4, 0x383839, 0x252931, 0xbfc4c8, 0x1d2b45, 0x937f74, 0x7f1a20, 0x496075, 0x575e68, 0xf6f4f1,
];

export async function parking() {
  const models = await Promise.all([car(sedan), car(suv)]);
  return (group: T.Group, props: Prop[]) => {
    const batches: Instance[][] = [[], []];
    const pose = new T.Object3D();
    for (const [kind, x, y, z, heading, pitch = 0] of props) {
      if (kind !== "car") continue;
      const seed = Math.abs(Math.round(x * 139 + z * 31));
      pose.position.set(x, y, z);
      pose.rotation.set(pitch / 10, heading, 0, "YXZ");
      pose.scale.setScalar(0.94 + 0.01 * (seed % 7));
      pose.updateMatrix();
      batches[seed % 3 === 0 ? 1 : 0].push([
        pose.matrix.clone(),
        new T.Color(finishes[seed % finishes.length]),
      ]);
    }
    models.forEach(({ geometry, material }, i) =>
      instances(group, geometry, material, batches[i], { block: 32 }),
    );
  };
}
