import * as T from "three";
import turf from "../../../assets/landscape/turf.webp?url";
import asphalt from "../../../assets/landscape/asphalt.webp?url";
import architectural from "../../../assets/landscape/bays.webp?url";
import palazzo from "../../../assets/landscape/palazzo.webp?url";
import facade from "../../../assets/landscape/facades.webp?url";
import tree from "../../../assets/landscape/crowns.webp?url";
import sky from "../../../assets/landscape/hills.webp?url";

export async function photo(path: string) {
  const t = await new T.TextureLoader().loadAsync(path);
  t.colorSpace = T.SRGBColorSpace;
  t.wrapS = t.wrapT = T.RepeatWrapping;
  t.anisotropy = 8;
  return t;
}

export function surface(geometry: T.BufferGeometry, material: T.Material, scene: T.Object3D, cast = false) {
  const mesh = new T.Mesh(geometry, material);
  mesh.castShadow = cast;
  mesh.receiveShadow = true;
  scene.add(mesh);
  return mesh;
}

// Suppress the subpixel ripples near the horizon, where they would alias.
export function water() {
  return new T.ShaderMaterial({
    side: T.DoubleSide,
    vertexShader: `varying vec3 world;
      void main(){world=(modelMatrix*vec4(position,1.)).xyz;gl_Position=projectionMatrix*viewMatrix*vec4(world,1.);}`,
    fragmentShader: `varying vec3 world;
    void main(){
      vec3 view=cameraPosition-world;
      vec3 v=normalize(view);
      vec2 p=world.xz;
      float footprint=length(fwidth(p));
      float fine=sin(p.y*23.+sin(p.x*1.37)*2.1)*.053+sin(p.y*46.+p.x*3.6)*.028;
      float mid=sin(p.y*6.2+sin(p.x*.93+p.y*.73)*2.)*.023;
      float ripples=fine*(1.-smoothstep(.05,.31,footprint))+mid*(1.-smoothstep(.12,1.3,footprint));
      vec3 n=normalize(vec3(.2*ripples,1.,ripples));
      float horizon=pow(1.-clamp(dot(v,n),0.,1.),5.);
      vec3 light=normalize(vec3(66.,68.,31.));
      vec3 r=reflect(-v,n);
      float spec=pow(max(.0,dot(r,light)),260.);
      vec3 c=mix(vec3(.013,.082,.097),vec3(.16,.32,.43),horizon)+vec3(.64,.6,.52)*spec;
      c=mix(c,vec3(.43,.56,.63),smoothstep(500.,5800.,length(view)));
      gl_FragColor=vec4(c,1.);
      #include <colorspace_fragment>
    }`,
  });
}

// A light atlas in local metres keeps the soft shade stable while moving.
// The higher frequency stone and paint detail uses world-scale UVs.
function shadeGround(
  mat: T.MeshStandardMaterial,
  key: string,
  atlas: T.Texture,
  asphalt: T.Texture,
  bounds: T.Vector4,
  cover: T.Uniform<T.Texture | null>,
) {
  mat.customProgramCacheKey = () => key;
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.occlusion = { value: atlas };
    shader.uniforms.bounds = { value: bounds };
    shader.uniforms.landCover = cover;
    shader.uniforms.grain = { value: asphalt };
    shader.vertexShader =
      "varying vec3 localSite;\n" +
      shader.vertexShader.replace("#include <begin_vertex>", "#include <begin_vertex>\nlocalSite=position;");
    shader.fragmentShader =
      "varying vec3 localSite; uniform sampler2D occlusion; uniform sampler2D grain; uniform sampler2D landCover; uniform vec4 bounds;\n" +
      shader.fragmentShader.replace(
        "#include <color_fragment>",
        `
        #include <color_fragment>
        vec2 site=localSite.xz;
        vec2 lightUV=(site+bounds.xy)/bounds.zw;
        float light=texture2D(occlusion,vec2(lightUV.x,1.-lightUV.y)).r;
        vec2 fade=smoothstep(vec2(.0),vec2(.02),min(lightUV,1.-lightUV));
        light=mix(1.,light,fade.x*fade.y);
        float detail=texture2D(grain,site*.21).r;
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
                : key === "earth" || key === "grass"
                  ? `
          // The downsampled image supplies soil and vegetation colour. Use
          // separate grain and lighting so details hold up close to the road.
          vec3 ground=texture2D(landCover,vec2(lightUV.x,1.-lightUV.y)).rgb;
          float colour=smoothstep(.002,.022,max(ground.r,max(ground.g,ground.b)));
          float green=smoothstep(.004,.043,ground.g-max(ground.r,ground.b));
          float fine=texture2D(grain,site*.89).r;
          vec3 pigment=ground*1.06+vec3(.041,.04,.031);
          ${
            key === "grass"
              ? "diffuseColor.rgb=mix(diffuseColor.rgb,pigment*vec3(.75,1.13,.71),colour*.49);"
              : "diffuseColor.rgb=mix(diffuseColor.rgb,pigment,colour*(.64+.31*green));"
          }
          diffuseColor.rgb*=.69+detail*.88+fine*.73;
        `
                  : `
          diffuseColor.rgb*=.84+detail*.8;
        `
        }
        diffuseColor.rgb*=mix(.16,1.,light);
      `,
      );
  };
}

// Wall UVs are expressed in architectural bays and actual storeys. Atlas
// sampling keeps the ground floor separate, even on a seven-storey building.
function frontage(
  mat: T.MeshStandardMaterial,
  kind: string,
  bays: T.Texture,
  stucco: T.Texture,
  windows: T.Texture,
  grain: T.Texture,
  sky: T.Texture,
) {
  const styles = ["civic", "hotel", "office", "palace", "cream", "flat", "masonry", "marble", "glass"];
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.kind = { value: styles.indexOf(kind) };
    shader.uniforms.stucco = { value: stucco };
    shader.uniforms.windows = { value: windows };
    shader.uniforms.bays = { value: bays };
    shader.uniforms.grain = { value: grain };
    shader.uniforms.skyReflection = { value: sky };
    shader.fragmentShader =
      `
      uniform int kind;
      uniform sampler2D stucco, windows, bays, grain, skyReflection;
    ` +
      shader.fragmentShader.replace(
        "#include <map_fragment>",
        `
      vec2 p=vMapUv;
      float storey=max(0.,floor(p.y));
      float row=storey<1.?0.:1.+mod(storey-1.,3.);
      vec2 inBay=vec2(fract(p.x),fract(max(p.y,0.)));
      vec2 dx=dFdx(p)*.25,dy=dFdy(p)*.25;
      float shift=mod(storey*3.,4.);
      vec2 uv=vec2(p.x+shift,row+.014+inBay.y*.972)*.25;
      // Sample using continuous derivatives across the floor breaks.
      vec3 shop=textureGrad(windows,uv,dx,dy).rgb;
      vec3 palace=textureGrad(stucco,uv-vec2(shift*.25,0.),dx,dy).rgb;
      float type=kind==2 ? 3. : (kind==1 ? 2. : 1.);
      vec2 atlas=vec2(uv.x,(type+.02+.96*inBay.y)*.25);
      if(storey==0.) atlas.y=(.007+.98*inBay.y)*.25;
      vec3 panel=textureGrad(bays,atlas,dx,dy).rgb;
      vec3 albedo = kind==3 ? palace : kind==5 ? shop : panel;
      if(storey==0. && (kind==2 || kind==4)) albedo=shop;
      if(kind==4) albedo*=vec3(1.07,.88,.75);
      if(kind==0) albedo*=1.09;
      float stone = texture2D(grain,p*vec2(.23,.38)).r;
      if(kind==6 || kind==7) {
        vec2 grid=fract(p*vec2(2.,3.));
        vec2 edge=smoothstep(vec2(.474),vec2(.5),abs(grid-.5));
        vec3 tile=kind==6 ? vec3(.7,.62,.5) : vec3(.085,.154,.139);
        float vein=sin(p.y*38.+p.x*10.+stone*14.);
        albedo=tile*(.78+1.24*stone+.11*vein)*(1.-.25*max(edge.x,edge.y));
      }
      float plinth=.42+.58*smoothstep(-.035,.21,p.y);
      albedo*=plinth*(.93+.42*stone);
      // Cool skylight in the darker glazed areas, with small variations
      // between bays. Keep the plaster matte in the same light.
      vec3 v=normalize(vViewPosition);
      float facing=abs(dot(normalize(vNormal),v));
      float glazing=1.-smoothstep(.06,.24,albedo.g);
      float unit=fract(sin(dot(floor(p),vec2(21.4,31.1)))*1814.61);
      if(kind<6) albedo+=vec3(.033,.053,.072)*glazing*(.32+unit*.52+pow(1.-facing,3.));
      if(kind==8) {
        // The glass follows the sky dome as the camera turns. Thin mullions
        // merge into the glazing as soon as a pane becomes subpixel.
        vec3 r=inverseTransformDirection(reflect(-v,normalize(vNormal)),viewMatrix);
        float h=asin(clamp(r.y,-1.,1.))*.31830989;
        vec2 mirror=vec2(.5+(atan(r.z,r.x)+2.5)*.15915494,.568+.856*max(0.,h));
        vec3 cloud=texture2D(skyReflection,mirror).rgb;
        vec2 footprint=max(fwidth(p),vec2(.001));
        vec2 seam=min(inBay,1.-inBay);
        vec2 panes=smoothstep(vec2(.022,.013)-footprint*.5,vec2(.022,.013)+footprint*.5,seam);
        float frame=mix(1.-panes.x*panes.y,.07,smoothstep(.25,.92,max(footprint.x,footprint.y)));
        float slab=1.-smoothstep(.075-footprint.y*.5,.075+footprint.y*.5,seam.y);
        vec3 pane=mix(vec3(.033,.069,.083),cloud*vec3(.61,.76,.82),
          (.29+.55*pow(1.-facing,2.))*smoothstep(-.06,.05,h));
        pane*=.81+unit*.26;
        pane+=vec3(.047,.039,.023)*smoothstep(.72,.84,unit)*(1.-slab);
        albedo=mix(pane*(1.-.38*slab),vec3(.056,.061,.063),frame)*plinth;
      }
      diffuseColor.rgb*=albedo;
    `,
      );
  };
}

function skyDome(scene: T.Scene, image: T.Texture) {
  // Sample only clear sky above the horizon of the lighting panorama.
  // All visible mountains are part of the regional elevation mesh.
  const mat = new T.ShaderMaterial({
    uniforms: { sky: { value: image } },
    side: T.BackSide,
    depthWrite: false,
    vertexShader: `varying vec3 direction;
      void main(){
        direction=position;
        vec4 p=projectionMatrix*vec4(mat3(viewMatrix)*position,1.);
        gl_Position=p.xyww;
      }`,
    fragmentShader: `varying vec3 direction;
      uniform sampler2D sky;
      void main(){
        vec3 d=normalize(direction);
        float u=.5+atan(d.z,d.x)*.15915494+2.5*.15915494;
        float h=asin(clamp(d.y,-1.,1.))*.31830989;
        vec3 c=texture2D(sky,vec2(u,.568+.856*max(h,0.))).rgb;
        vec3 haze=vec3(.65,.735,.805);
        c=mix(haze,c,.07+.89*smoothstep(-.018,.17,h));
        gl_FragColor=vec4(c,1.);
        #include <colorspace_fragment>
      }`,
  });
  const mesh = new T.Mesh(new T.SphereGeometry(1, 48, 24), mat);
  mesh.frustumCulled = false;
  mesh.renderOrder = 50;
  scene.add(mesh);
}

export async function environment(scene: T.Scene, shadeUrl?: string, radius?: number, coverUrl?: string) {
  const [ground, windows, background, leaves, stucco, lawn, bays, shade, tint] = await Promise.all([
    photo(asphalt),
    photo(facade),
    photo(sky),
    photo(tree),
    photo(palazzo),
    photo(turf),
    photo(architectural),
    shadeUrl ? photo(shadeUrl) : new T.DataTexture(new Uint8Array([255, 255, 255, 255]), 1, 1),
    coverUrl ? photo(coverUrl) : null,
  ]);
  const cover = new T.Uniform<T.Texture | null>(tint);
  skyDome(scene, background);
  scene.backgroundRotation.y = 2.5;
  shade.colorSpace = T.NoColorSpace;
  shade.wrapS = shade.wrapT = T.ClampToEdgeWrapping;
  shade.needsUpdate = true;
  const bounds = radius
    ? new T.Vector4(radius, radius, 2 * radius, 2 * radius)
    : new T.Vector4(120, 380, 480, 640);
  const materials = new Map<string, T.Material>();
  const colors: Record<string, number> = {
    trim: 0xd2c6b2,
    steel: 0xcbd1d5,
    groove: 0x202329,
    wire: 0x262727,
    linen: 0xf4e4ca,
    wine: 0x772123,
    asphalt: 0x92959b,
    paving: 0xa9a6a1,
    grass: 0x9bda92,
    court_green: 0x54785a,
    court_red: 0xa25e48,
    court_white: 0xdcdcd7,
    gutter: 0x68635e,
    stone: 0xc4bcaf,
    roof_metal: 0x96969a,
    roof_slate: 0x514f55,
    roof_green: 0x697b54,
    earth: 0xafa99e,
    roof: 0x9c634b,
    white: 0xf4f4ec,
    yellow: 0xeec46a,
  };
  function material(key: string) {
    const known = materials.get(key);
    if (known) return known;
    if (key === "water") {
      const lake = water();
      materials.set(key, lake);
      return lake;
    }
    const wall = key.startsWith("wall");
    const mat = new T.MeshStandardMaterial({
      color: colors[key] ?? 0xffffff,
      map: wall ? bays : key === "asphalt" ? ground : key === "grass" ? lawn : null,
      vertexColors: key === "roof_sampled",
      roughness: 0.88,
      side: T.DoubleSide,
    });
    if (wall) {
      frontage(mat, key.slice(5), bays, stucco, windows, ground, background);
    } else if (key === "roof_sampled") {
      mat.bumpMap = ground;
      mat.bumpScale = 0.063;
    } else if (key === "steel") {
      mat.roughness = 0.28;
      mat.metalness = 0.48;
      // A little sky in the polished rail even in the shadow of facades.
      mat.emissive.set(0x475264);
    } else if (
      key.startsWith("court_") ||
      ["asphalt", "earth", "grass", "paving", "gutter", "stone", "white", "yellow"].includes(key)
    ) {
      shadeGround(mat, key, shade, ground, bounds, cover);
      mat.bumpMap = ground;
      mat.bumpScale = 0.032;
      if (key === "asphalt") mat.color.set(0xf8faff);
    }
    materials.set(key, mat);
    return mat;
  }
  function add(group: T.Object3D, key: string, values: Float32Array) {
    const vertices = new T.InterleavedBuffer(values, 5);
    const geo = new T.BufferGeometry();
    geo.setAttribute("position", new T.InterleavedBufferAttribute(vertices, 3, 0));
    geo.setAttribute("uv", new T.InterleavedBufferAttribute(vertices, 2, 3));
    if (key === "roof_sampled") {
      const colors = new Float32Array(vertices.count * 3);
      const tint = new T.Color();
      for (let i = 0; i < vertices.count; i++) {
        const offset = i * 5;
        const rg = values[offset + 3] * 64 + 32768;
        tint
          .setRGB((rg >> 8) / 255, (rg & 255) / 255, values[offset + 4] / 255, T.SRGBColorSpace)
          .toArray(colors, i * 3);
        values[offset + 3] = values[offset] * 0.21;
        values[offset + 4] = values[offset + 2] * 0.21;
      }
      geo.setAttribute("color", new T.BufferAttribute(colors, 3));
    }
    geo.computeVertexNormals();
    return surface(
      geo,
      material(key),
      group,
      key.startsWith("wall") || key.startsWith("roof") || ["linen", "wine", "trim"].includes(key),
    );
  }
  const sun = new T.DirectionalLight(0xfff2de, 2.45);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -54, right: 54, top: 54, bottom: -54, near: 1, far: 240 });
  sun.shadow.camera.updateProjectionMatrix();
  sun.shadow.normalBias = 0.021;
  sun.shadow.bias = -0.00012;
  scene.add(sun, sun.target, new T.HemisphereLight(0xd3e3ff, 0xceb49a, 1.47));
  return {
    add,
    material,
    leaves,
    ground,
    sun,
    windows,
    background,
    region(next: Awaited<ReturnType<typeof photo>>, radius: number, tint: T.Texture | null) {
      shade.dispose();
      shade.image = next.image;
      shade.needsUpdate = true;
      cover.value?.dispose();
      cover.value = tint;
      bounds.set(radius, radius, radius * 2, radius * 2);
    },
    update(camera: T.Camera) {
      sun.target.position.copy(camera.position);
      sun.position.copy(camera.position).add(new T.Vector3(66, 68, 31));
    },
  };
}

export type Environment = Awaited<ReturnType<typeof environment>>;
