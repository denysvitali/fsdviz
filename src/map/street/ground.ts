import * as T from "three";

// Texture coordinates are metres to the right of the route and along it. The
// two atlases use the same frame, see scripts/surfaces/riva_ground.py. Beyond
// them the ground has these plain colours.
const COLOURS: Record<string, number> = {
  asphalt: 0x5a5c61,
  paving: 0x908f8e,
  grass: 0x445a38,
  cobbles: 0x8d7669,
  timber: 0x9b8873,
  gutter: 0x7d7870,
  stone: 0xc9c0b0,
  white: 0xc8c8c2,
  yellow: 0xd7b155,
};

// Each sets the colour `c` and the height `bump`, where 1 is about 3 cm.
// `light` is the baked shade.
const GRAIN = "float detail=texture2D(grain,lane*.42).r; bump=detail;";
const LAWN = "vec3(1.1,1.15,.8)*(.45+detail*5.)";
const LOOK: Record<string, string> = {
  asphalt: `
    bump=texture2D(grain,lane/3.5).r;
    c=mix(c,texture2D(tones,atlas).rgb,known)*(.56+7.*bump);`,
  paving: `${GRAIN}
    c=mix(c,texture2D(tones,atlas).rgb,known);
    float bright=dot(c,vec3(.3,.6,.1));
    float lawn=smoothstep(1.25,1.7,c.g/max(c.r,.01));
    float slabs=smoothstep(.215,.265,bright)*(1.-lawn);
    vec2 stone=lane*vec2(1.2,.8);
    stone.y+=mod(floor(stone.x),2.)*.5;
    vec2 seam=abs(fract(stone)-.5)/vec2(1.2,.8);
    vec2 soft=max(fwidth(lane),vec2(.004));
    vec2 joint=smoothstep(vec2(.4167,.625)-.012-soft,vec2(.4167,.625)-.004,seam);
    float tone=fract(sin(dot(floor(stone),vec2(85.17,51.82)))*917.32);
    float close=1.-smoothstep(.1,.5,max(soft.x,soft.y));
    c*=mix(.9+detail*1.7,(.8+detail*1.3+tone*.16)*(1.-.4*close*max(joint.x,joint.y)),slabs);
    c=mix(c,c*${LAWN},lawn);`,
  grass: `${GRAIN} c*=${LAWN};`,
  // Rows of small stones in arcs that span 1.3 m.
  cobbles: `${GRAIN}
    c=mix(c,texture2D(tones,atlas).rgb,known);
    float q=(fract(lane.x/1.3)-.5)*1.3, bow=sqrt(.845-q*q);
    float row=(lane.y-bow)/.1, k=floor(row);
    float turn=atan(q,bow)*9.2+.5*mod(k,2.);
    float tone=fract(sin(dot(vec2(floor(turn)+19.*floor(lane.x/1.3),k),vec2(12.99,78.23)))*4375.85);
    vec2 rim=.5-abs(fract(vec2(turn,row))-.5);
    float blur=max(fwidth(lane.x),fwidth(lane.y))*10.;
    float close=1.-smoothstep(.22,.8,blur), dome=smoothstep(0.,.16+blur*.5,min(rim.x,rim.y));
    c*=mix(vec3(1.),mix(vec3(.72,.66,.7),vec3(1.32,1.24,1.14),tone),close*.8);
    c*=(.86+detail*1.1)*mix(1.,.52+.56*dome,close);
    bump=mix(detail,detail*.4+.45*dome,close);`,
  timber: `${GRAIN}
    float plank=lane.x/.145;
    c*=.7+.35*fract(sin(floor(plank)*43.7)*517.3)+detail*1.4;
    c*=1.-.55*smoothstep(.86-fwidth(plank),.97,abs(fract(plank)-.5)*2.)*(1.-smoothstep(.2,.7,fwidth(plank)));`,
  gutter: `${GRAIN} c*=.84+detail*.8;`,
  stone: `${GRAIN}
    float slab=lane.y/1.05;
    float end=smoothstep(.985-fwidth(slab)*2.,.995,abs(fract(slab)-.5)*2.);
    c*=(.72+detail*1.3+.12*fract(sin(floor(slab)*78.2)*437.5))*(1.-.45*end);`,
};
// Traffic wears paint down to the stones of the asphalt below it.
LOOK.white = LOOK.yellow = `${GRAIN}
    bump=texture2D(grain,lane/3.5).r;
    c=c*mix(.41,.95,smoothstep(.025,.17,bump)*smoothstep(.025,.14,detail))+detail*.3;`;

export function groundMaterial(key: string, tones: T.Texture, shade: T.Texture, grain: T.Texture) {
  const material = new T.MeshLambertMaterial({ color: COLOURS[key], side: T.DoubleSide });
  material.customProgramCacheKey = () => key;
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, {
      tones: { value: tones },
      shade: { value: shade },
      grain: { value: grain },
    });
    shader.vertexShader =
      "varying vec2 lane;\n" +
      shader.vertexShader.replace("#include <begin_vertex>", "#include <begin_vertex>\nlane=uv;");
    shader.fragmentShader =
      "varying vec2 lane; uniform sampler2D tones; uniform sampler2D shade; uniform sampler2D grain;\n" +
      shader.fragmentShader
        .replace(
          "#include <color_fragment>",
          `
          vec2 atlas=vec2(lane.y/768.,1.-(lane.x+66.)/96.);
          vec2 inside=smoothstep(vec2(0.),vec2(5.),min(lane.yx+vec2(0.,66.),vec2(731.,30.)-lane.yx));
          float known=inside.x*inside.y;
          float light=mix(1.,texture2D(shade,atlas).r,known), bump;
          vec3 c=diffuseColor.rgb;
          ${LOOK[key]}
          diffuseColor.rgb=c*mix(.16,1.,light);`,
        )
        .replace(
          "#include <normal_fragment_maps>",
          // The slope between neighbouring pixels saves more texture reads.
          `vec3 right_=dFdx(vViewPosition), down=dFdy(vViewPosition);
          vec3 across=cross(down,normal), along=cross(normal,right_);
          float area=dot(right_,across);
          normal=normalize(abs(area)*normal-sign(area)*.032*(dFdx(bump)*across+dFdy(bump)*along));`,
        )
        .replace(
          "#include <opaque_fragment>",
          // Even rough ground mirrors a little of the sky at a low angle.
          `float low=1.-max(0.,dot(nonPerturbedNormal,normalize(vViewPosition)));
          outgoingLight+=vec3(.08,.095,.115)*light*pow(low,5.);
          #include <opaque_fragment>`,
        );
  };
  return material;
}
