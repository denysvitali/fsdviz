import * as T from "three";
import type { City } from "./catalog";

type Grid = Pick<City, "radius" | "tile">;
type Cell = {
  key: string;
  box: T.Box3;
  first: number;
  count: number;
  start: number;
  end: number;
  visible: boolean;
  loaded: boolean;
};

// Each cell owns whole buildings, including their overhang into adjacent cells.
// Coordinates are quarter metres. The fourth word is class and RGB444 roof tint.
export function decodeSkyline(data: ArrayBuffer, city: Grid) {
  if (data.byteLength < 16) throw Error("Missing skyline header");
  const bytes = new Uint8Array(data);
  const head = new DataView(data);
  const side = head.getUint32(4, true);
  const vertices = head.getUint32(8, true);
  const indices = head.getUint32(12, true);
  let pos = 16 + 8 * side * side;
  if (
    head.getUint32(0, false) !== 0x534b5931 || // SKY1
    side * city.tile !== city.radius * 2 ||
    pos + 8 * vertices + 2 * indices !== bytes.length
  )
    throw Error("Invalid skyline grid");
  // The source cells use local, signed 2 cm XZ coordinates. Account for
  // their maximum overhang while packing the region into one GPU buffer.
  const unit = Math.ceil((city.radius + 656) / 8191) / 4;
  const points = new Int16Array(4 * vertices);
  const elements = new Uint32Array(indices);
  const cells: Cell[] = [];
  let first = 0,
    start = 0;
  for (let id = 0; id < side * side; id++) {
    const count = head.getUint32(16 + id * 8, true);
    const size = head.getUint32(20 + id * 8, true);
    if (!count && !size) continue;
    if (!count || !size || count > 65535 || size % 3 || first + count > vertices || start + size > indices)
      throw Error("Invalid skyline cell");
    const i = (id % side) - side / 2,
      j = Math.floor(id / side) - side / 2;
    const box = new T.Box3();
    for (let c = 0; c < 4; c++) {
      const base = c === 0 ? (i + 0.5) * city.tile : c === 2 ? (j + 0.5) * city.tile : 0;
      let value = 0,
        lo = Infinity,
        hi = -Infinity;
      for (let k = 0; k < count; k++, pos++) {
        const word = bytes[pos] | (bytes[pos + 4 * count] << 8);
        value = ((value + ((word >>> 1) ^ -(word & 1))) << 16) >> 16;
        const p = c === 3 ? value & 65535 : base + value / 4;
        points[4 * (first + k) + c] = c === 3 ? p : Math.round(p / unit);
        lo = Math.min(lo, p);
        hi = Math.max(hi, p);
      }
      if (c < 3) {
        box.min.setComponent(c, lo);
        box.max.setComponent(c, hi);
      }
    }
    pos += 4 * count;
    let index = 0;
    for (let k = 0; k < size; k++, pos++) {
      const word = bytes[pos] | (bytes[pos + size] << 8);
      index = (index + ((word >>> 1) ^ -(word & 1))) & 65535;
      if (index >= count) throw Error("Invalid skyline triangle");
      elements[start + k] = first + index;
    }
    pos += size;
    cells.push({
      key: i + "," + j,
      first,
      count,
      start,
      end: start + size,
      box,
      loaded: false,
      visible: false,
    });
    first += count;
    start += size;
  }
  if (first !== vertices || start !== indices) throw Error("Incomplete skyline data");
  return { points, elements, cells, unit };
}

// Complements use identical screen coordinates and eye distances. Each pixel
// belongs to one mesh throughout the transition, with no depth bias or blending.
const transition = `
  float skylineDither() {
    return fract(52.982*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715))));
  }
  bool useSkyline(float d) {
    return skylineDither() < smoothstep(230.,280.,d);
  }
`;

export function detailSwitch() {
  const enabled = { value: false };
  return {
    enabled,
    setup(material: T.MeshStandardMaterial) {
      const previous = material.onBeforeCompile;
      const key = material.customProgramCacheKey();
      material.customProgramCacheKey = () => key + "/skyline";
      material.onBeforeCompile = (shader, renderer) => {
        previous.call(material, shader, renderer);
        shader.uniforms.hasSkyline = enabled;
        shader.fragmentShader =
          "uniform bool hasSkyline;\n" +
          transition +
          shader.fragmentShader.replace(
            "#include <clipping_planes_fragment>",
            `
            #include <clipping_planes_fragment>
            if (hasSkyline && useSkyline(length(vViewPosition))) discard;
          `,
          );
      };
    },
  };
}

const far = 2850;

function material() {
  return new T.ShaderMaterial({
    side: T.DoubleSide,
    vertexShader: `
      attribute float finish;
      attribute float resident;
      varying vec3 point;
      varying vec3 roof;
      varying float style;
      varying float fine;
      void main(){
        point=(modelMatrix*vec4(position,1.)).xyz;
        fine=resident;
        style=floor(mod(finish,65536.)/4096.);
        roof=mod(floor(finish/vec3(256.,16.,1.)),16.)/15.;
        gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);
      }`,
    fragmentShader:
      transition +
      `
      varying vec3 point;
      varying vec3 roof;
      varying float style;
      varying float fine;
      void main() {
        float d=length(point-cameraPosition);
        vec3 n=normalize(cross(dFdx(point),dFdy(point)));
        vec2 bay=vec2(abs(n.x)>abs(n.z)?point.z:point.x,point.y)/3.35;
        vec2 width=clamp(fwidth(bay),.04,.49);
        if((fine>.5 && !useSkyline(d)) || skylineDither()<smoothstep(2370.,${far.toFixed(1)},d)) discard;
        vec3 wall=style==2. ? vec3(.7,.69,.66) : style==8. ? vec3(.33,.42,.48)
          : mix(vec3(.76,.7,.62),vec3(.84,.82,.77),mod(style,3.)*.5);
        vec2 window=1.-smoothstep(vec2(.18,.27)-width,vec2(.18,.27)+width,abs(fract(bay)-.5));
        if(style!=6. && style!=7.) wall*=1.-.55*window.x*window.y;
        vec3 sun=normalize(vec3(66.,68.,31.));
        vec3 pigment=abs(n.y)>.18 ? roof : wall;
        vec3 colour=pigment*(.73+.32*max(dot(n,sun),0.));
        float fog=.4+.42*smoothstep(255.,2350.,d);
        colour=mix(colour,vec3(.74,.82,.89),fog);
        gl_FragColor=vec4(pow(colour,vec3(2.2)),1.);
        #include <colorspace_fragment>
      }`,
  });
}

export function skyline(data: ArrayBuffer, city: Grid) {
  const { points, elements, cells, unit } = decodeSkyline(data, city);
  const geometry = new T.BufferGeometry();
  const attributes = new T.InterleavedBuffer(points, 4);
  geometry.setAttribute("position", new T.InterleavedBufferAttribute(attributes, 3, 0));
  geometry.setAttribute("finish", new T.InterleavedBufferAttribute(attributes, 1, 3));
  const resident = new T.BufferAttribute(new Uint8Array(points.length / 4), 1).setUsage(T.DynamicDrawUsage);
  geometry.setAttribute("resident", resident);
  const index = new T.BufferAttribute(new Uint32Array(elements.length), 1).setUsage(T.DynamicDrawUsage);
  geometry.setIndex(index);
  geometry.setDrawRange(0, 0);
  const mesh = new T.Mesh(geometry, material());
  mesh.scale.setScalar(unit);
  mesh.renderOrder = 1;
  mesh.frustumCulled = false;
  const frustum = new T.Frustum(),
    matrix = new T.Matrix4();
  return {
    mesh,
    update(camera: T.Camera, loaded: ReadonlyMap<string, unknown>) {
      camera.updateMatrixWorld();
      frustum.setFromProjectionMatrix(
        matrix.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse),
      );
      let changed = false,
        owner = false;
      for (const cell of cells) {
        const fine = loaded.has(cell.key);
        if (fine !== cell.loaded) {
          cell.loaded = fine;
          resident.array.fill(+fine, cell.first, cell.first + cell.count);
          resident.addUpdateRange(cell.first, cell.count);
          owner = true;
        }
        const visible = frustum.intersectsBox(cell.box) && cell.box.distanceToPoint(camera.position) < far;
        if (visible !== cell.visible) {
          cell.visible = visible;
          changed = true;
        }
      }
      if (owner) resident.needsUpdate = true;
      // Batches share a single draw. Only update its active prefix when a
      // cell enters or leaves the frustum, never re-upload vertex positions.
      if (!changed) return;
      let count = 0;
      for (const cell of cells)
        if (cell.visible) {
          index.array.set(elements.subarray(cell.start, cell.end), count);
          count += cell.end - cell.start;
        }
      geometry.setDrawRange(0, count);
      if (count) {
        index.clearUpdateRanges();
        index.addUpdateRange(0, count);
        index.needsUpdate = true;
      }
    },
    dispose() {
      mesh.removeFromParent();
      geometry.dispose();
      mesh.material.dispose();
    },
  };
}
