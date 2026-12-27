import * as T from "three";

// [building, base, eave, level roofline, x and z along the foot of the wall], in metres.
export type Facade = [number, number, number, number, number[]];
// [pitched, surveyed roof colour, registered storeys, estimated wall finish]
export type Building = [number, [number, number, number] | null, number, string];

export const PALAZZO = 0,
  STUCCO = 1,
  MODERN = 2,
  PLAIN = 3;

// Illustrative Ticino colours. Nothing here identifies a real building.
const walls = [
  [0xe6cd96, 0xdcbd8a, 0xd9d2c1, 0xe8dfc9, 0xc9c5bb, 0xdcc5ab, 0xe9d8a6],
  [0xeadba9, 0xddb77f, 0xe9e0cb, 0xd8c9ab, 0xdcc6b0, 0xecebe2, 0xcda78e],
  [0xd9d8d2, 0xc4c3bc, 0xe6e4dc, 0xcbbfae, 0xb9bcba],
  [0xf0efe9, 0xe3ddd0, 0xd3d2cc, 0xe8e0d0],
];
const shutters = [0x3d5445, 0x6b5a47, 0x8e9187, 0x4b5a5e, 0xb9b29c, 0x5d6b52];

export function random(...values: number[]) {
  let h = 2166136261;
  for (const v of values) h = Math.imul(h ^ (v + 1), 16777619);
  h = Math.imul(h ^ (h >>> 15), 2246822519);
  return ((h ^ (h >>> 13)) >>> 0) / 2 ** 32;
}
export function pick<V>(list: V[], r: number) {
  return list[Math.floor(r * list.length)];
}

// Fit whole bays and storeys to one surveyed wall. The shader and the
// geometry in front of it both read this, so they always line up.
export function design(
  [building, base, eave, , path]: Facade,
  pitched: boolean,
  street: boolean,
  floors = 0,
  finish = "",
) {
  let length = 0;
  for (let i = 2; i < path.length; i += 2)
    length += Math.hypot(path[i] - path[i - 2], path[i + 1] - path[i - 1]);
  const r = (n: number) => random(building, n);
  const stone = finish === "marble" || finish === "masonry";
  const style = stone
    ? PLAIN
    : finish === "office"
      ? MODERN
      : finish === "palace" || finish === "hotel"
        ? PALAZZO
        : finish === "civic"
          ? STUCCO
          : pitched
            ? r(1) < 0.55
              ? PALAZZO
              : STUCCO
            : r(1) < 0.6
              ? MODERN
              : PLAIN;
  const [bay, tall, width, high, sill] = [
    [3.15, 3.7, 1.15, 2.05, 0.75],
    [2.95, 3.25, 1.05, 1.65, 0.8],
    [3.9, 3.15, 3.2, 2.2, 0.45],
    [2.75, 3.3, 1.45, 1.85, 0.75],
  ][style];
  const grounded = base < 0.2;
  const height = eave - base - 0.45;
  // A low annex along the pavement is all ground floor.
  const ground = !grounded ? 0 : height < 5.4 ? Math.max(0, height) : 4.3;
  // Stretch every level a little instead of cutting a window at the roof.
  // A register entry can describe the main building and several annexes.
  // Use it only when this elevation has room for plausible storeys.
  const count = floors - Number(ground > 0),
    step = (height - ground) / count;
  const storeys =
    grounded && step >= 2.65 && step <= 4.45 ? count : Math.max(0, Math.round((height - ground) / tall));
  const storey = storeys ? (height - ground) / storeys : tall;
  const margin = Math.min(0.55, length * 0.1);
  const bays = stone || height < 2.4 || length < 2 ? 0 : Math.max(1, Math.floor((length - 2 * margin) / bay));
  const pitch = bays ? (length - 2 * margin) / bays : bay;
  const opening = Math.min(high, storey - 0.75);
  return {
    building,
    base,
    eave,
    length,
    style,
    ground,
    storey,
    storeys,
    margin,
    bays,
    pitch,
    width: style === MODERN ? pitch - 0.7 : Math.min(width, pitch * 0.55),
    high: opening,
    sill: Math.min(sill, storey - opening - 0.3),
    shops: ground > 2.7 && (street || r(2) < 0.35),
    wall: finish === "marble" ? 0x48695f : finish === "masonry" ? 0xd5c6b3 : pick(walls[style], r(3)),
    shutter: style === PALAZZO || (style === STUCCO && r(4) < 0.85) ? pick(shutters, r(5)) : undefined,
    seed: r(6),
  };
}
export type Design = ReturnType<typeof design>;

const TEXELS = 8,
  COLUMNS = 512;
function table(designs: Design[]) {
  const rows = Math.ceil((designs.length * TEXELS) / COLUMNS);
  const data = new Float32Array(rows * COLUMNS * 4);
  const color = new T.Color();
  designs.forEach((d, i) => {
    const wall = color.set(d.wall).toArray();
    const shutter = color.set(d.shutter ?? 0).toArray();
    data.set(
      [
        [d.base, d.ground, d.storey, d.storeys],
        [d.margin, d.pitch, d.bays, d.style],
        [...wall, d.seed],
        [d.width, d.high, d.sill, d.eave],
        [...shutter, Number(d.shutter !== undefined) + 2 * Number(d.shops)],
      ].flat(),
      i * TEXELS * 4,
    );
  });
  const texture = new T.DataTexture(data, COLUMNS, rows, T.RGBAFormat, T.FloatType);
  texture.needsUpdate = true;
  return texture;
}

const vertex = `
uniform highp sampler2D facades;
varying vec2 vWall; varying vec3 vSite; flat varying vec3 vOut;
flat varying vec4 f0; flat varying vec4 f1; flat varying vec4 f2; flat varying vec4 f3; flat varying vec4 f4;
`;

const fragment = `
uniform sampler2D rooms; uniform sampler2D sky; uniform vec3 sunward; uniform float skyTurn;
varying vec2 vWall; varying vec3 vSite; flat varying vec3 vOut;
flat varying vec4 f0; flat varying vec4 f1; flat varying vec4 f2; flat varying vec4 f3; flat varying vec4 f4;
vec3 wallNormal; vec3 mirror; float shine;
float dice(vec2 p){ vec3 q=fract(vec3(p.xyx)*.1031); q+=dot(q,q.yzx+33.33); return fract((q.x+q.y)*q.z); }
float noise(vec2 p){
  vec2 i=floor(p),f=fract(p); f*=f*(3.-2.*f);
  return mix(mix(dice(i),dice(i+vec2(1,0)),f.x),mix(dice(i+vec2(0,1)),dice(i+vec2(1,1)),f.x),f.y);
}
// Soft edged rectangle. The softness follows the size of a pixel.
float rect(vec2 p,vec2 lo,vec2 hi,vec2 w){
  vec2 a=smoothstep(lo-w,lo+w,p)*(1.-smoothstep(hi-w,hi+w,p));
  return a.x*a.y;
}
float groove(float x,float period,float thick,float w){
  float d=abs(fract(x/period+.5)-.5)*period;
  // Fade once a pixel covers a good part of the pattern.
  return (1.-smoothstep(thick-w,thick+w,d))*(1.-smoothstep(.2,.5,w/period));
}
vec3 facade(){
  vec2 px=max(fwidth(vWall)*.7,vec2(.002));
  vec3 along=vec3(vOut.z,0.,-vOut.x);
  vec3 ray=normalize(vSite-cameraPosition);
  vec3 dir=vec3(dot(ray,along),ray.y,min(dot(ray,vOut),-.04));
  float style=f1.w, h=vWall.y-f0.x, seed=f2.w*97.;
  bool hinged=mod(f4.w,2.)>.5, shops=f4.w>1.5, old=style<1.5, modern=abs(style-2.)<.5;
  float column=(vWall.x-f1.x)/f1.y, bay=floor(column);
  bool ground=h<f0.y;
  float level=ground?-1.:floor((h-f0.y)/f0.z);
  vec2 cell=vec2(bay+seed,level+3.);
  float luck=dice(cell), luck2=dice(cell+41.7);
  // The opening in this bay, from its bottom centre.
  vec2 size=f3.xy; float sill=f3.z;
  if(ground){
    if(shops){ size=vec2(f1.y-(old?.75:.4),f0.y-min(1.35,f0.y*.31)); sill=min(.4,f0.y*.1); }
    else { size.y=min(size.y,f0.y*.5); sill=f0.y*.3; }
  }
  vec2 q=vec2((fract(column)-.5)*f1.y,(ground?h:h-f0.y-level*f0.z)-sill);
  bool real=bay>=0.&&bay<f1.z&&level<f0.w&&f1.z>0.&&h>0.;
  float half_=size.x*.5;

  // Plaster, stains and stone courses.
  vec3 stone=mix(vec3(.62,.59,.53),f2.rgb,.35);
  vec3 c=f2.rgb;
  float fine=1.-smoothstep(.01,.05,px.y);
  c*=.93+.1*noise(vWall*.31+seed)+.05*noise(vWall*vec2(2.7,.22)+seed)+fine*.07*(noise(vWall*38.)-.5);
  float edge=min(vWall.x,2.*f1.x+f1.y*f1.z-vWall.x);
  if(old&&f0.y>0.){
    float stoneBase=style<.5?1.-smoothstep(f0.y-px.y,f0.y+px.y,h):1.-smoothstep(.9-px.y,.9+px.y,h);
    vec3 rough=stone*(.86+.2*noise(vWall*vec2(1.1,2.)+seed)+fine*.12*(noise(vWall*23.)-.5));
    if(style<.5){
      float course=floor(h/.48);
      float joints=max(groove(h,.48,.012,px.y),groove(vWall.x+mod(course,2.)*.55,1.1,.009,px.x));
      rough*=1.-.45*joints;
    }
    c=mix(c,rough,stoneBase);
    if(style<.5&&h>f0.y&&f1.z>1.){
      float block=floor(h/.42);
      float wide=.36+.2*mod(block,2.);
      c=mix(c,stone*1.08*(1.-.35*groove(h,.42,.012,px.y)),1.-smoothstep(wide-px.x,wide+px.x,edge));
    }
  }
  if(!old){
    // Cladding panels and floor joints.
    float seams=max(groove(h-f0.y,f0.z,.012,px.y),groove(vWall.x-f1.x,f1.y,.008,px.x));
    c*=1.-.3*seams*step(f0.y,h);
  }
  // Rain runs off the ends of the sills. Streets splash the foot of the wall.
  if(real&&!ground){
    float run=smoothstep(-1.1,-.05,q.y)*(1.-smoothstep(-.05,0.,q.y))*(1.-smoothstep(half_,half_+.22,abs(q.x)));
    c*=1.-.2*run*noise(vec2(vWall.x*9.,vWall.y*.6));
  }
  c*=1.-.16*(1.-smoothstep(.0,1.1,h));
  c*=.7+.3*smoothstep(0.,1.5,f3.w-vWall.y);
  if(!real) return c;

  float hole=rect(q,vec2(-half_,0.),vec2(half_,size.y),px);
  if(old&&!ground){
    float trim=rect(q,vec2(-half_-.15,-.12),vec2(half_+.15,size.y+.17),px);
    c=mix(c,stone*1.12,trim);
    if(hinged){
      float leaf=size.x*.5;
      vec2 side=vec2(abs(q.x)-half_-.04,q.y);
      float flap=rect(side,vec2(0.,.0),vec2(leaf,size.y),px);
      c=mix(c,f4.rgb*(1.-.4*groove(q.y,.09,.022,px.y)),flap);
    }
  }
  if(ground&&shops){
    // The dark fascia that carries a shop's sign.
    float band=rect(q,vec2(-half_,size.y),vec2(half_,size.y+.42),px);
    c=mix(c,mix(vec3(.035,.04,.043),vec3(.18,.16,.13),step(.6,luck2)),band);
  }
  if(hole<.003) return c;

  // Trace the view into the recess, to its side or to the glass.
  float deep=modern?.32:.24;
  vec2 g=q+dir.xy*(deep/-dir.z);
  vec3 inside;
  vec3 facing=vOut;
  float glass=0.;
  if(g.y<0.){ inside=stone; facing=vec3(0,1,0); }
  else if(g.y>size.y){ inside=f2.rgb*.62; facing=vec3(0,-1,0); }
  else if(abs(g.x)>half_){ inside=f2.rgb*.85; facing=-along*sign(g.x); }
  else {
    vec2 uv=vec2(g.x/size.x+.5,g.y/size.y);
    float variant=floor(luck*3.999);
    vec4 box=ground&&shops?vec4(.041,.006,.171,.208):style<2.5&&!old?vec4(.052,.268,.15,.19):vec4(.061,.806,.128,.144);
    vec2 at=uv; if(luck2>.5) at.x=1.-at.x;
    vec2 scale=box.zw/size;
    inside=textureGrad(rooms,box.xy+vec2(variant*.25,0.)+clamp(at,.02,.98)*box.zw,dFdx(vWall)*scale,dFdy(vWall)*scale).rgb;
    inside*=ground&&shops?1.05:.55;
    glass=1.;
    if(!(ground&&shops)&&luck2>.62){
      // A blind, lowered part of the way.
      float drop=size.y*(luck<.35?.04:.25+.6*luck);
      float blind=smoothstep(drop-px.y,drop+px.y,g.y);
      inside=mix(inside,vec3(.55,.53,.48)*(1.-.35*groove(g.y,.07,.012,px.y)),blind);
      glass=1.-.45*blind;
    }
    float bar=ground&&shops?.045:old?.06:.045;
    float rim=1.-rect(g,vec2(-half_+bar,bar),vec2(half_-bar,size.y-bar),px);
    float split=modern||(ground&&shops)?size.x/3.:0.;
    float mullion=1.-smoothstep(bar*.6-px.x,bar*.6+px.x,abs(abs(g.x)-split*.5));
    float sash=max(rim,mullion);
    if(style<.5&&!ground) sash=max(sash,1.-smoothstep(.028-px.y,.028+px.y,abs(g.y-size.y*.72)));
    vec3 paint=ground&&shops?vec3(.05,.052,.055):old?vec3(.72,.7,.64):vec3(.09,.095,.1);
    inside=mix(inside,paint,sash);
    glass*=1.-sash;
    // The edge of the opening shades the glass on the sunny side.
    float sun=dot(sunward,vOut);
    if(sun>.02){
      vec2 s=g+vec2(dot(sunward,along),sunward.y)*(deep/sun);
      inside*=mix(.5,1.,rect(s,vec2(-half_,0.),vec2(half_,size.y),vec2(.015)));
    } else inside*=.8;
    // Panes never sit quite flat, so neighbours reflect different clouds.
    vec3 tilt=normalize(vOut+along*(luck-.5)*.05+vec3(0.,(luck2-.5)*.035,0.));
    vec3 r=reflect(ray,tilt);
    float turn=atan(r.z,r.x)*.15915494+.5+skyTurn;
    vec3 seen=textureLod(sky,vec2(turn,asin(clamp(r.y,-1.,1.))*.31830989+.5),2.).rgb;
    seen=mix(vec3(.09,.095,.1),seen,smoothstep(-.02,.03,r.y));
    shine=glass*hole*(.17+.83*pow(1.-clamp(dot(-ray,tilt),0.,1.),4.));
    mirror=seen;
    inside*=1.-shine;
  }
  wallNormal=normalize(mix(wallNormal,facing,hole));
  return mix(c,inside,hole);
}
`;

export function facadeMaterial(
  designs: Design[],
  rooms: T.Texture,
  sky: T.Texture,
  skyTurn: number,
  sun: T.Vector3,
) {
  const material = new T.MeshStandardMaterial({ roughness: 0.92 });
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, {
      facades: { value: table(designs) },
      rooms: { value: rooms },
      sky: { value: sky },
      skyTurn: { value: skyTurn / (2 * Math.PI) },
      sunward: { value: sun.clone().normalize() },
    });
    shader.vertexShader =
      vertex +
      shader.vertexShader.replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
        int id=int(uv.y+.5)*${TEXELS};
        ivec2 texel=ivec2(id%${COLUMNS},id/${COLUMNS});
        f0=texelFetch(facades,texel,0); f1=texelFetch(facades,texel+ivec2(1,0),0);
        f2=texelFetch(facades,texel+ivec2(2,0),0); f3=texelFetch(facades,texel+ivec2(3,0),0);
        f4=texelFetch(facades,texel+ivec2(4,0),0);
        vWall=vec2(uv.x,position.y); vSite=position; vOut=normal;`,
      );
    shader.fragmentShader =
      fragment +
      shader.fragmentShader
        .replace(
          "#include <map_fragment>",
          "wallNormal=vOut; mirror=vec3(0.); shine=0.;\ndiffuseColor.rgb=facade();",
        )
        .replace("#include <normal_fragment_maps>", "normal=normalize((viewMatrix*vec4(wallNormal,0.)).xyz);")
        .replace("#include <emissivemap_fragment>", "totalEmissiveRadiance+=mirror*shine;");
  };
  return material;
}
