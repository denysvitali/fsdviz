import * as T from "three";
import { metres } from "../riva";
import { skyGlsl, type Sky } from "./sky";

const LEVEL = -1.5;
const CELLS = 384;
const CHUNK = 48;

/** The hills around the lake, in chunks so that only those in view are drawn. */
export function hills(scene: T.Scene, heights: Int16Array, image: T.Texture) {
  const width = 6 * 4096 * metres;
  const plane = new T.PlaneGeometry(width, width, CELLS, CELLS);
  plane.rotateX(-Math.PI / 2);
  plane.translate(-1280 * metres, 0, (4096 - 3032) * metres);
  const position = plane.getAttribute("position");
  for (let i = 0; i < position.count; i++) {
    // The street has its own ground. Sink the coarse one below it.
    const away = Math.hypot(position.getX(i) - 70, position.getZ(i) + 80);
    position.setY(i, Math.min(heights[i] / 4 - 272, (away - 490) * 0.69 - 4));
  }
  const material = new T.MeshBasicMaterial({ map: image, toneMapped: false });
  material.onBeforeCompile = (shader) => {
    // The photo is taken from above in full sun. Seen from the shore, forest
    // hides most of the bright roofs and roads.
    shader.fragmentShader = shader.fragmentShader.replace(
      "#include <map_fragment>",
      `#include <map_fragment>
      float bright=dot(diffuseColor.rgb,vec3(.3,.6,.1));
      diffuseColor.rgb=mix(diffuseColor.rgb,vec3(.05,.085,.05)*(.6+bright*3.),.55);`,
    );
  };
  const index = plane.index!.array;
  for (let row = 0; row < CELLS; row += CHUNK)
    for (let column = 0; column < CELLS; column += CHUNK) {
      const bounds = new T.Box3(),
        corner = new T.Vector3(),
        own: number[] = [];
      for (let z = row; z < row + CHUNK; z++)
        for (let x = column; x < column + CHUNK; x++)
          for (let k = 0; k < 6; k += 3) {
            const face = Array.from(index.slice((z * CELLS + x) * 6 + k, (z * CELLS + x) * 6 + k + 3));
            // Skip the bed of the lake.
            if (face.every((i) => position.getY(i) < LEVEL - 1)) continue;
            own.push(...face);
            for (const i of face) bounds.expandByPoint(corner.fromBufferAttribute(position, i));
          }
      if (!own.length) continue;
      const chunk = new T.BufferGeometry();
      chunk.setAttribute("position", position);
      chunk.setAttribute("uv", plane.getAttribute("uv"));
      chunk.setIndex(own);
      chunk.boundingSphere = bounds.getBoundingSphere(new T.Sphere());
      scene.add(new T.Mesh(chunk, material));
    }
}

export function water(scene: T.Scene, sky: Sky) {
  const time = { value: 0 };
  const plane = new T.PlaneGeometry(8000, 8000);
  plane.rotateX(-Math.PI / 2);
  plane.translate(0, LEVEL, 0);
  const material = new T.ShaderMaterial({
    uniforms: {
      ...sky,
      time,
      haze: { value: (scene.fog as T.FogExp2).color },
      density: { value: (scene.fog as T.FogExp2).density },
    },
    vertexShader: `varying vec3 site;
    void main(){ site=position; gl_Position=projectionMatrix*viewMatrix*vec4(position,1.); }`,
    fragmentShader: `${skyGlsl}
    varying vec3 site;
    uniform float time, density;
    uniform vec3 haze;
    float dice(vec2 p){ return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5453); }
    float noise(vec2 p){
      vec2 i=floor(p),f=fract(p);
      f=f*f*(3.-2.*f);
      return mix(mix(dice(i),dice(i+vec2(1,0)),f.x),mix(dice(i+vec2(0,1)),dice(i+vec2(1,1)),f.x),f.y);
    }
    // Slope of ripples that travel along their own direction.
    vec2 ripples(vec2 p,float scale,float speed){
      p=p*scale+vec2(time*speed,time*speed*.6);
      float h=noise(p);
      return vec2(noise(p+vec2(.35,0.))-h,noise(p+vec2(0.,.35))-h)/.35;
    }
    void main(){
      vec3 ray=site-cameraPosition;
      float far=length(ray);
      ray/=far;
      // Ripples smaller than a pixel only blur the reflection.
      float pixel=max(length(dFdx(site.xz)),length(dFdy(site.xz)));
      vec2 slope=ripples(site.xz,.33,.12)*.07*(1.-smoothstep(1.,4.,pixel))
        +ripples(site.zx+7.,1.3,-.5)*.1*(1.-smoothstep(.25,1.,pixel))
        +ripples(site.xz+31.,4.1,1.1)*.075*(1.-smoothstep(.08,.33,pixel));
      // Wind leaves smooth streaks between rougher water.
      float calm=.35+.9*noise(site.xz*vec2(.013,.03)+time*.01);
      slope*=calm;
      vec3 normal=normalize(vec3(-slope.x,1.,-slope.y));
      vec3 up=reflect(ray,normal);
      up.y=abs(up.y)+.03+.1*calm;
      up=normalize(up);
      vec3 seen=skyAlong(up,3.5);
      // The hills across the lake stand in front of the lowest sky.
      float ridge=.1+.05*noise(up.xz*9.+3.);
      seen=mix(vec3(.075,.105,.1)+haze*.12,seen,smoothstep(ridge-.09,ridge+.16,up.y));
      float mirror=.02+.98*pow(1.-max(0.,dot(-ray,normal)),5.);
      mirror=min(mirror,.72);
      vec3 depth=vec3(.012,.052,.05);
      vec3 c=mix(depth,seen,mirror);
      c+=vec3(1.,.93,.8)*pow(max(0.,dot(up,sunward)),350.)*2.5;
      gl_FragColor=vec4(mix(c,haze,1.-exp(-density*density*far*far)),1.);
      #include <colorspace_fragment>
    }`,
  });
  scene.add(new T.Mesh(plane, material));
  return (seconds: number) => (time.value = seconds);
}
