import * as T from "three";
import asphalt from "../../../assets/landscape/asphalt.webp?url";
import palazzo from "../../../assets/landscape/palazzo.webp?url";
import facade from "../../../assets/landscape/facades.webp?url";
import tree from "../../../assets/landscape/plane-tree.webp?url";
import sky from "../../../assets/landscape/hills.webp?url";
import { metres, type Tree } from "../riva";
import { furniture, type Prop } from "./furniture";

export type Track = [number, number, number, number, number][];
type Layout = { meshes: Record<string, number>; props: Prop[]; route: Track };

async function file(name: string) {
  const r = await fetch("./riva/" + name, { cache: "no-cache" });
  if (!r.ok) throw Error("Missing scene file " + name);
  return r;
}

async function photo(path: string) {
  const t = await new T.TextureLoader().loadAsync(path);
  t.colorSpace = T.SRGBColorSpace;
  t.wrapS = t.wrapT = T.RepeatWrapping;
  t.anisotropy = 8;
  return t;
}

function surface(geometry: T.BufferGeometry, material: T.Material, scene: T.Scene, cast = false) {
  const mesh = new T.Mesh(geometry, material);
  mesh.castShadow = cast;
  mesh.receiveShadow = true;
  scene.add(mesh);
  return mesh;
}

function land(scene: T.Scene, heights: Int16Array, image: T.Texture) {
  const width = 6 * 4096 * metres;
  const g = new T.PlaneGeometry(width, width, 384, 384);
  g.rotateX(-Math.PI / 2);
  g.translate(-1280 * metres, 0, (4096 - 3032) * metres);
  const p = g.getAttribute("position");
  for (let i = 0; i < p.count; i++) {
    const d = Math.hypot(p.getX(i) - 70, p.getZ(i) + 80);
    p.setY(i, Math.min(heights[i] / 4 - 272, (d - 490) * 0.69 - 4));
  }
  const mesh = surface(g, new T.MeshBasicMaterial({ map: image }), scene);
  mesh.receiveShadow = false;
  const water = new T.PlaneGeometry(8000, 8000);
  water.rotateX(-Math.PI / 2);
  const lake = surface(
    water,
    new T.ShaderMaterial({
      vertexShader: `varying vec3 world;
      void main(){world=position;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}`,
      fragmentShader: `varying vec3 world;
      void main(){
        vec3 v=normalize(cameraPosition-world);
        float ripples=sin(world.z*26.+sin(world.x*1.3)*2.)*.06+sin(world.z*41.+world.x*3.)*.025;
        vec3 c=mix(vec3(.18,.32,.41),vec3(.012,.071,.088),smoothstep(.0,.29,v.y+ripples));
        gl_FragColor=vec4(c,1.);
        #include <colorspace_fragment>
      }`,
    }),
    scene,
  );
  lake.position.y = -1.48;
}

function grove(scene: T.Scene, sites: Tree[], image: T.Texture, route: Track) {
  image.wrapS = image.wrapT = T.ClampToEdgeWrapping;
  const group = new T.Group();
  const trunk = new T.PlaneGeometry(1, 1);
  trunk.translate(0, 0.5, 0);
  const leaves = new T.MeshLambertMaterial({ map: image, alphaTest: 0.58, side: T.DoubleSide });
  const instances = new T.InstancedMesh(trunk, leaves, sites.length);
  const items: T.Object3D[] = [];
  for (const [x, z, h] of sites) {
    let dist = Infinity,
      base = 0;
    for (const [u, y, v] of route) {
      const d = (u - x) ** 2 + (v - z) ** 2;
      if (d < dist) {
        dist = d;
        base = y + 0.13;
      }
    }
    if (dist > 105 ** 2) continue;
    const obj = new T.Object3D();
    obj.position.set(x, base, z);
    const j = items.length;
    obj.scale.set(h * (0.83 + 0.17 * Math.sin(j * 42)), h * 1.18, 1);
    instances.setColorAt(j, new T.Color().setRGB(0.51 + 0.19 * Math.sin(j), 0.52 + 0.15 * Math.cos(j * 4), 0.65));
    items.push(obj);
  }
  instances.count = items.length;
  instances.castShadow = true;
  instances.frustumCulled = false;
  group.add(instances);
  scene.add(group);
  return (camera: T.Camera) => {
    items.forEach((obj, i) => {
      obj.rotation.y = Math.atan2(camera.position.x - obj.position.x, camera.position.z - obj.position.z);
      obj.updateMatrix();
      instances.setMatrixAt(i, obj.matrix);
    });
    instances.instanceMatrix.needsUpdate = true;
  };
}

// A light atlas in local metres keeps the soft shade stable while moving.
// The higher frequency stone and paint detail uses world-scale UVs.
function shadeGround(mat: T.MeshStandardMaterial, key: string, atlas: T.Texture, asphalt: T.Texture) {
  mat.customProgramCacheKey = () => key;
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.occlusion = { value: atlas };
    shader.uniforms.grain = { value: asphalt };
    shader.vertexShader =
      "varying vec3 localSite;\n" +
      shader.vertexShader.replace("#include <begin_vertex>", "#include <begin_vertex>\nlocalSite=position;");
    shader.fragmentShader =
      "varying vec3 localSite; uniform sampler2D occlusion; uniform sampler2D grain;\n" +
      shader.fragmentShader.replace(
        "#include <color_fragment>",
        `
        #include <color_fragment>
        vec2 site=localSite.xz;
        vec2 lightUV=(site+vec2(120.,380.))/vec2(480.,640.);
        float light=texture2D(occlusion,vec2(lightUV.x,1.-lightUV.y)).r;
        float detail=texture2D(grain,site*.21).r;
        diffuseColor.rgb*=mix(.16,1.,light);
        ${
          key === "paving" || key === "stone"
            ? `
          vec2 stone=site*vec2(1.2,1.86);
          stone.x+=mod(floor(stone.y),2.)*.5;
          vec2 seam=abs(fract(stone)-.5);
          vec2 mask=smoothstep(vec2(.485),vec2(.5),seam);
          float marble=fract(sin(dot(floor(stone),vec2(85.17,51.82)))*917.32);
          diffuseColor.rgb*=(.62+detail*1.55+marble*.15)*(1.-.28*max(mask.x,mask.y));
        `
            : key === "asphalt"
              ? `
          // Blend out the repeating seam in the longitudinal texture.
          vec3 aggregate=texture2D(grain,site*.088).rgb;
          diffuseColor.rgb=mix(diffuseColor.rgb,aggregate,.36)*1.09+.034;
        `
              : key === "white" || key === "yellow"
                ? `
          // Weather both colours with the same aggregate and repaired cracks
          // as the asphalt underneath, in road coordinates.
          float base=texture2D(grain,vBumpMapUv).r;
          float wear=smoothstep(.025,.17,base)*smoothstep(.025,.14,detail);
          diffuseColor.rgb*=mix(.41,.95,wear)+detail*.3;
        `
                : `
          diffuseColor.rgb*=.84+detail*.8;
        `
        }
      `,
      );
  };
}

export async function loadScene(scene: T.Scene) {
  const [layout, stream, ground, windows, background, leaves, sites, heights, satellite, stucco, shade] =
    await Promise.all([
      file("street.json").then((r) => r.json() as Promise<Layout>),
      file("street.bin").then((r) =>
        new Response(r.body!.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer(),
      ),
      photo(asphalt),
      photo(facade),
      photo(sky),
      photo(tree),
      file("trees.json").then((r) => r.json() as Promise<Tree[]>),
      file("relief.bin").then((r) => r.arrayBuffer()),
      photo("./riva/relief.webp"),
      photo(palazzo),
      photo("./riva/shade.webp"),
    ]);
  background.mapping = T.EquirectangularReflectionMapping;
  scene.background = background;
  scene.backgroundRotation.y = 2.5;
  shade.colorSpace = T.NoColorSpace;
  shade.wrapS = shade.wrapT = T.ClampToEdgeWrapping;
  scene.fog = new T.FogExp2(0xa8c2d7, 0.000185);
  land(scene, new Int16Array(heights), satellite);
  const colors: Record<string, number> = {
    trim: 0xd2c6b2,
    linen: 0xf4e4ca,
    wine: 0x772123,
    asphalt: 0x92959b,
    paving: 0x969393,
    gutter: 0x68635e,
    stone: 0xc4bcaf,
    roof: 0x9c634b,
    white: 0xf4f4ec,
    yellow: 0xeec46a,
    wall0: 0xfff9ed,
    wall1: 0xfffafa,
    wall2: 0xffeac1,
    wall3: 0xd6dce0,
  };
  let offset = 0;
  for (const [key, count] of Object.entries(layout.meshes)) {
    const wall = key.startsWith("wall");
    const vertices = new T.InterleavedBuffer(new Float32Array(stream, offset, count * 5), 5);
    offset += count * 20;
    const geo = new T.BufferGeometry();
    geo.setAttribute("position", new T.InterleavedBufferAttribute(vertices, 3, 0));
    geo.setAttribute("uv", new T.InterleavedBufferAttribute(vertices, 2, 3));
    geo.computeVertexNormals();
    const mat = new T.MeshStandardMaterial({
      color: colors[key],
      map: wall ? (key === "wall1" ? windows : stucco) : key === "asphalt" ? ground : null,
      roughness: 0.88,
      side: T.DoubleSide,
    });
    if (wall) {
      // The lowest quarter of the facade has shops. Tile only the upper
      // three storeys above the first four floors.
      mat.onBeforeCompile = (shader) => {
        shader.fragmentShader = shader.fragmentShader.replace(
          "#include <map_fragment>",
          `
          vec2 bay=vMapUv;
          if(bay.y>=1.)bay.y=.25+mod(bay.y-1.,.75);
          diffuseColor*=texture2D(map,bay);
          diffuseColor.rgb*=.63+.37*smoothstep(0.,.16,bay.y);
        `,
        );
      };
    } else if (["asphalt", "paving", "gutter", "stone", "white", "yellow"].includes(key)) {
      shadeGround(mat, key, shade, ground);
      mat.bumpMap = ground;
      mat.bumpScale = 0.032;
      if (key === "asphalt") mat.color.set(0xf8faff);
    }
    surface(geo, mat, scene, wall || ["roof", "linen", "wine", "trim"].includes(key));
  }
  if (offset !== stream.byteLength) throw Error("Unexpected street mesh length");
  furniture(scene, layout.props);
  const faceCamera = grove(scene, sites, leaves, layout.route);
  const sun = new T.DirectionalLight(0xfff2de, 2.45);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -54, right: 54, top: 54, bottom: -54, near: 1, far: 240 });
  sun.shadow.camera.updateProjectionMatrix();
  sun.shadow.normalBias = 0.021;
  sun.shadow.bias = -0.00012;
  scene.add(sun, sun.target, new T.HemisphereLight(0xd3e3ff, 0xceb49a, 1.47));
  return {
    route: layout.route,
    update(camera: T.Camera) {
      faceCamera(camera);
      sun.target.position.copy(camera.position);
      sun.position.copy(camera.position).add(new T.Vector3(66, 68, 31));
    },
  };
}
