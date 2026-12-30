import * as T from "three";
import panorama from "../../../explorer/pictures/hills.webp?url";

const SUN = new T.Vector3(66, 68, 31);
const TURN = 2.5;

/** The uniforms of `skyGlsl`, shared by every material that mirrors the sky. */
export type Sky = {
  sky: T.IUniform<T.Texture>;
  skyTurn: T.IUniform<number>;
  sunward: T.IUniform<T.Vector3>;
};

/** Colour of the sky along a ray. `blur` counts halvings of the panorama. */
export const skyGlsl = `
uniform sampler2D sky; uniform float skyTurn; uniform vec3 sunward;
vec3 skyAlong(vec3 ray,float blur){
  vec2 at=vec2(atan(ray.z,ray.x)*.15915494+.5+skyTurn,asin(clamp(ray.y,-1.,1.))*.31830989+.5);
  return textureLod(sky,at,blur).rgb;
}
`;

export function loadSky(scene: T.Scene, load: (path: string) => Promise<T.Texture>) {
  return load(panorama).then((texture): Sky => {
    texture.mapping = T.EquirectangularReflectionMapping;
    scene.background = texture;
    scene.backgroundRotation.y = TURN;
    return {
      sky: { value: texture },
      skyTurn: { value: TURN / (2 * Math.PI) },
      sunward: { value: SUN.clone().normalize() },
    };
  });
}

/** Sun and sky light. The sun casts shadows around the point it follows. */
export function daylight(scene: T.Scene) {
  const sun = new T.DirectionalLight(0xffeed6, 3.7);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -54, right: 54, top: 54, bottom: -54, near: 1, far: 240 });
  sun.shadow.camera.updateProjectionMatrix();
  sun.shadow.normalBias = 0.021;
  sun.shadow.bias = -0.00012;
  // Nothing that casts these shadows moves. Draw them again only once the
  // viewer has left the middle of the lit area.
  sun.shadow.autoUpdate = false;
  scene.add(sun, sun.target, new T.HemisphereLight(0xd8e2f5, 0xbba890, 2.3));
  const middle = new T.Vector3(),
    lit = new T.Vector3(Infinity);
  return (camera: T.Camera) => {
    camera.getWorldDirection(middle).setY(0).normalize().multiplyScalar(24).add(camera.position);
    if (lit.distanceTo(middle) < 7) return;
    lit.copy(middle);
    sun.target.position.copy(middle);
    sun.position.copy(middle).add(SUN);
    sun.shadow.needsUpdate = true;
  };
}
