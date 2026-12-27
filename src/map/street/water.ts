import * as T from "three";

// Use the same cloud direction and haze as the sky dome above the terrain.
export const skySample = `
  uniform sampler2D sky;
  vec3 skylight(vec3 d){
    float u=.5+atan(d.z,d.x)*.15915494+2.5*.15915494;
    float h=asin(clamp(d.y,-1.,1.))*.31830989;
    vec3 c=texture2D(sky,vec2(u,.568+.856*max(h,0.))).rgb;
    return mix(vec3(.65,.735,.805),c,.07+.89*smoothstep(-.018,.17,h));
  }
`;

// Trace reflected rays against the existing 385-square relief. The far
// shore and clouds follow the camera without a second scene render.
export function water(sky: T.Texture) {
  const relief = new T.Uniform<T.DataTexture | null>(null);
  const photograph = new T.Uniform<T.Texture | null>(null);
  const region = new T.Vector3();
  const material = new T.ShaderMaterial({
    side: T.DoubleSide,
    uniforms: { sky: { value: sky }, relief, photograph, region: { value: region } },
    vertexShader: `
      varying vec3 world;
      void main() {
        world=(modelMatrix*vec4(position,1.)).xyz;
        gl_Position=projectionMatrix*viewMatrix*vec4(world,1.);
      }`,
    fragmentShader: `
      varying vec3 world;
      uniform sampler2D relief, photograph;
      uniform vec3 region;
      ${skySample}
      float wave(vec2 p, vec2 k, float amplitude, vec2 phase) {
        // Do not erase cross-shore ripples just because the footprint of
        // a pixel projected along the viewing direction is long.
        float a=dot(p,k)+sin(dot(p,phase))*1.7;
        return amplitude*sin(a)*(1.-smoothstep(.65,3.7,fwidth(a)));
      }
      vec3 landscape(vec3 ray) {
        vec3 light=vec3(0.);
        vec3 cloud=skylight(ray);
        float distanceAlong=46.;
        float seen=0.;
        for(int i=0;i<12;i++){
          vec3 point=world+ray*distanceAlong;
          vec2 uv=(point.xz-region.xy)*region.z;
          if(any(lessThan(uv,vec2(0.)))||any(greaterThan(uv,vec2(1.))))break;
          vec2 raw=textureLod(relief,(uv*384.+.5)/385.,0.).rg;
          float land=dot(raw,vec2(256.,1.))*63.75-8192.;
          // Ignore small differences between the coarse DEM and the water
          // level. Blend across the horizon and keep the nearest hit.
          float w=smoothstep(1.5,6.+.012*distanceAlong,land-point.y)*(1.-seen);
          if(w>.001){
            vec3 albedo=textureLod(photograph,vec2(uv.x,1.-uv.y),1.).rgb;
            vec3 slope=mix(albedo,vec3(.46,.56,.63),.09+.46*smoothstep(350.,5900.,distanceAlong));
            light+=w*slope;
            seen+=w;
          }
          if(seen>.998)break;
          distanceAlong*=1.57;
        }
        return light+(1.-seen)*cloud;
      }
      void main(){
        vec3 view=cameraPosition-world;
        vec3 v=normalize(view);
        vec2 p=world.xz;
        float a=wave(p,vec2(3.83,9.2),.043,vec2(.41,-.7));
        float b=wave(p,vec2(-6.27,20.1),.034,vec2(1.61,.1));
        float c=wave(p,vec2(11.9,37.7),.029,vec2(-1.2,1.3));
        float d=wave(p,vec2(-1.45,2.47),.019,vec2(.18,.28));
        vec3 normal=normalize(vec3(.46*a-.52*b+.32*c-.71*d,1.,a+b+c+d));
        float cosine=clamp(dot(v,normal),0.,1.);
        vec3 ray=reflect(-v,normal);
        ray.y=max(.008,ray.y);
        float fresnel=.025+.88*pow(1.-cosine,5.);
        float glitter=pow(max(0.,dot(ray,normalize(vec3(66.,68.,31.)))),290.);
        vec3 reflection=landscape(normalize(ray));
        vec3 deep=vec3(.008,.052,.058)*(1.+1.4*a+.6*d);
        vec3 colour=mix(deep,reflection*vec3(.66,.79,.85),fresnel)+vec3(.67,.62,.52)*glitter;
        colour=mix(colour,vec3(.43,.56,.63),smoothstep(380.,4900.,length(view)));
        gl_FragColor=vec4(colour,1.);
        #include <colorspace_fragment>
      }`,
  });
  return {
    material,
    terrain(plane: T.PlaneGeometry, image: T.Texture) {
      const points = plane.getAttribute("position");
      const bytes = new Uint8Array(points.count * 2);
      for (let i = 0; i < points.count; i++) {
        const value = Math.round(points.getY(i) * 4) + 32768;
        bytes[i * 2] = value >> 8;
        bytes[i * 2 + 1] = value;
      }
      const heights = new T.DataTexture(bytes, 385, 385, T.RGFormat);
      heights.minFilter = heights.magFilter = T.LinearFilter;
      heights.needsUpdate = true;
      relief.value?.dispose();
      relief.value = heights;
      photograph.value = image;
      region.set(points.getX(0), points.getZ(0), 1 / plane.parameters.width);
    },
  };
}
