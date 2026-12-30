import { MercatorCoordinate, type CustomLayerInterface, type Map as MapView } from "maplibre-gl";
import palace from "../../assets/landscape/palazzo.webp?url";
import facade from "../../explorer/pictures/facades.webp?url";
import { link, texture } from "./gl";
import { swissImage } from "./imagery";

const vertex = `#version 300 es
layout(location=0) in vec4 point;
uniform mat4 matrix;
uniform float scale;
out vec3 local;
out vec2 uv;
out float above;
void main() {
  uv = point.xy / 8192.;
  // Ground and survey have different resolution. Skirt the foot of the wall.
  float z = point.z - (point.z - point.w < .08 ? 4. : 0.);
  above = z - point.w;
  local = vec3(point.xy * scale, z);
  gl_Position = matrix * vec4(point.xy, z, 1.);
}`;

const fragment = `#version 300 es
precision highp float;
in vec3 local;
in vec2 uv;
in float above;
uniform sampler2D walls;
uniform sampler2D stucco;
uniform sampler2D shadow;
uniform bool shaded;
uniform bool registered;
uniform sampler2D photo;
uniform bool ready;
out vec4 color;
void main() {
  // Tile y runs south. Reverse WebGL's screen derivative normal.
  vec3 n = -normalize(cross(dFdx(local), dFdy(local)));
  float sun = max(0.,dot(n, normalize(vec3(-.5, .62, .65))));
  float id = fract(floor((local.z-above)*10.+.5)*.618034);
  vec3 paint;
  if (abs(n.z) > .42) {
    vec3 ortho = texture(photo, clamp(registered ? uv*.8+.1 : uv,.002,.998)).rgb;
    vec3 tile = mix(vec3(.52,.32,.24),vec3(.76,.52,.38),id);
    paint = ready ? mix(tile,ortho,registered ? 1. : .89) : tile;
    // Fine roof courses follow the slope. Fade before the ridges alias.
    vec2 downslope = length(n.xy)>.1 ? normalize(n.xy) : vec2(1.,0.);
    vec2 p = vec2(dot(local.xy,downslope),dot(local.xy,vec2(-downslope.y,downslope.x)));
    float edge = smoothstep(.0,.12,fract(p.x*3.));
    float rhythm = sin(26.*p.y);
    float strength = 1.-smoothstep(.04,.26,length(fwidth(p)));
    paint *= 1. + strength*(.15*edge+.055*rhythm-.10);
    paint *= registered ? .90+.17*sun : .69+.48*sun;
  } else {
    vec2 along = normalize(vec2(-n.y,n.x));
    // Match wall courses across coplanar triangles. In the traditional
    // finish only the first floor has storefronts.
    vec2 p = vec2(dot(local.xy,along)/(13.+floor(id*4.)),-above/14.);
    vec2 gradX=dFdx(p), gradY=dFdy(p);
    if (p.y < -1.) p.y=-.25-mod(-p.y-1.,.75);
    vec3 historic = textureGrad(stucco,p,gradX,gradY).rgb;
    vec3 modern = textureGrad(walls,p,gradX,gradY).rgb;
    paint = (id<.67?historic:modern);
    paint *= mix(vec3(1.,.9,.81),vec3(.93,.98,1.03),id);
    float course = fract(above/3.5);
    float fade = 1.-smoothstep(.02,.20,fwidth(above/3.5));
    paint *= 1.-.18*fade*(1.-smoothstep(.0,.07,course));
    if (shaded) {
      // Bias away from the wall to avoid self-shadowing at roof edges.
      vec2 q=uv*.8+.1+vec2(-.63,.78)*.002;
      float ceiling=dot(textureLod(shadow,q,0.).rg,vec2(65280.,255.));
      sun*=smoothstep(-1.,1.,local.z+1.-ceiling);
    }
    paint *= mix(vec3(.34,.40,.50),vec3(1.16,1.12,1.05),sun);
    paint *= .37+.63*smoothstep(-2.,11.,above);
  }
  color = vec4(mix(paint,vec3(.73,.81,.89),smoothstep(0.,2200.,gl_FragCoord.z/gl_FragCoord.w)*.36),1.);
}`;

// One floor datum and vertex count per solid, then packed xyz triangles.
export function unpack(bytes: ArrayBuffer) {
  const data = new DataView(bytes);
  const points = new Float32Array(Math.floor(bytes.byteLength / 6) * 4);
  let p = 0,
    out = 0;
  while (p < bytes.byteLength) {
    const count = data.getUint32(p, true);
    const floor = data.getFloat32(p + 4, true);
    p += 8;
    if (count % 3 || p + count * 6 > bytes.byteLength) throw Error("Invalid building mesh");
    for (let i = 0; i < count; i++, p += 6) {
      points[out++] = data.getInt16(p, true);
      points[out++] = data.getInt16(p + 2, true);
      points[out++] = data.getUint16(p + 4, true) / 20;
      points[out++] = floor;
    }
  }
  return points.subarray(0, out);
}

type Material = [string, string, string];
type Block = {
  x: number;
  y: number;
  controller: AbortController;
  points?: Float32Array;
  buffer?: WebGLBuffer;
  count?: number;
  material?: Material;
  preview?: WebGLTexture;
  shadow?: WebGLTexture;
  mask?: ImageBitmap;
  low?: ImageBitmap;
  high?: ImageBitmap;
  pending?: AbortController;
};

async function load(block: Block, name: string, map: MapView) {
  const { signal } = block.controller;
  const file = await fetch(`./buildings/${name}.bin`, { signal });
  if (!file.ok || !file.body) return;
  const raw = file.body.pipeThrough(new DecompressionStream("gzip"));
  block.points = unpack(await new Response(raw).arrayBuffer());
  map.triggerRepaint();
  if (block.material) {
    void material(block, 2, signal)
      .then((mask) => {
        if (signal.aborted) return mask.close();
        block.mask = mask;
        map.triggerRepaint();
      })
      .catch(() => {});
  }
  const image = await material(block, 0, signal);
  if (signal.aborted) return image.close();
  block.low = image;
  map.triggerRepaint();
}

async function material(block: Block, level: 0 | 1 | 2, signal: AbortSignal) {
  const id = block.material?.[level];
  if (id && /^[a-f0-9]{16}$/.test(id)) {
    const response = await fetch(`./detail/${id}.webp`, { signal });
    if (!response.ok) throw Error("Missing roof material");
    return createImageBitmap(await response.blob());
  }
  if (level === 2) throw Error("Missing shadow texture");
  const size = level === 0 ? 1 : 4;
  const canvas = new OffscreenCanvas(256 * size, 256 * size);
  const ctx = canvas.getContext("2d")!;
  for (let y = 0; y < size; y++) {
    await Promise.all(
      Array.from({ length: size }, async (_, x) => {
        const url = swissImage(level === 0 ? 16 : 18, block.x * size + x, block.y * size + y);
        const response = await fetch(url, { signal, referrerPolicy: "no-referrer" });
        if (!response.ok) throw Error("Missing roof texture");
        const bitmap = await createImageBitmap(await response.blob());
        ctx.drawImage(bitmap, x * 256, y * 256);
        bitmap.close();
      }),
    );
  }
  return canvas.transferToImageBitmap();
}

export function architecture(map: MapView): CustomLayerInterface {
  const blocks = new Map<string, Block>();
  let materials: Record<string, Material> = {};
  let traditional: WebGLTexture;
  // Only one full-size atlas is resident, even on long flights.
  let focus: Block | undefined;
  let full: WebGLTexture | undefined;
  let catalog: Record<string, string> = {};
  let program: WebGLProgram, vao: WebGLVertexArrayObject, walls: WebGLTexture;
  let scale: WebGLUniformLocation | null, matrix: WebGLUniformLocation | null, ready: WebGLUniformLocation | null;
  const controller = new AbortController();
  function release(gl: WebGL2RenderingContext, block: Block) {
    block.controller.abort();
    block.low?.close();
    block.mask?.close();
    if (block.shadow) gl.deleteTexture(block.shadow);
    block.high?.close();
    block.pending?.abort();
    if (block.buffer) gl.deleteBuffer(block.buffer);
    if (block.preview) gl.deleteTexture(block.preview);
  }
  return {
    id: "architecture",
    type: "custom",
    renderingMode: "3d",
    onAdd(_, gl) {
      program = link(gl, vertex, fragment);
      vao = gl.createVertexArray()!;
      scale = gl.getUniformLocation(program, "scale");
      matrix = gl.getUniformLocation(program, "matrix");
      ready = gl.getUniformLocation(program, "ready");
      gl.useProgram(program);
      gl.uniform1i(gl.getUniformLocation(program, "photo"), 1);
      gl.uniform1i(gl.getUniformLocation(program, "stucco"), 2);
      gl.uniform1i(gl.getUniformLocation(program, "shadow"), 3);
      const { signal } = controller;
      void Promise.all([
        fetch("./buildings/index.json", { signal, cache: "no-cache" }).then((r) => r.json()),
        fetch("./detail/index.json", { signal })
          .then((r) => r.json())
          .catch(() => ({})),
        fetch(palace, { signal })
          .then((r) => r.blob())
          .then((blob) => createImageBitmap(blob)),
        fetch(facade, { signal })
          .then((r) => r.blob())
          .then((image) => createImageBitmap(image)),
      ])
        .then(([index, detail, house, image]) => {
          if (!signal.aborted) {
            catalog = index;
            materials = detail;
            traditional = texture(gl, house, true);
            walls = texture(gl, image, true);
            map.triggerRepaint();
          }
          house.close();
          image.close();
        })
        .catch(() => {});
    },
    render(gl, frame) {
      if (!walls || map.getZoom() < 16) return;
      const center = MercatorCoordinate.fromLngLat(map.getCenter().wrap());
      const cx = Math.floor(center.x * 65536),
        cy = Math.floor(center.y * 65536);
      for (const [key, block] of blocks) {
        if (Math.abs(block.x - cx) <= 1 && Math.abs(block.y - cy) <= 1) continue;
        release(gl, block);
        blocks.delete(key);
      }
      for (let x = cx - 1; x <= cx + 1; x++) {
        for (let y = cy - 1; y <= cy + 1; y++) {
          const key = x + "-" + y;
          const name = catalog[key];
          if (!name || blocks.has(key) || !/^[0-9a-f]{16}$/.test(name)) continue;
          const block = { x, y, material: materials[name], controller: new AbortController() };
          blocks.set(key, block);
          void load(block, name, map).catch(() => {});
        }
      }
      const next = map.getZoom() >= 17 ? blocks.get(cx + "-" + cy) : undefined;
      if (next !== focus) {
        focus?.pending?.abort();
        if (focus) {
          focus.high?.close();
          focus.high = undefined;
          focus.pending = undefined;
        }
        if (full) gl.deleteTexture(full);
        full = undefined;
        focus = next;
      }
      if (!blocks.size) return;
      gl.activeTexture(gl.TEXTURE2);
      gl.bindTexture(gl.TEXTURE_2D, traditional);
      gl.activeTexture(gl.TEXTURE0);
      gl.useProgram(program);
      gl.bindVertexArray(vao);
      gl.enableVertexAttribArray(0);
      gl.disable(gl.CULL_FACE);
      gl.uniform1f(scale, 1 / (8192 * 65536 * center.meterInMercatorCoordinateUnits()));
      for (const block of blocks.values()) {
        const { x, y } = block;
        if (block.points) {
          block.buffer = gl.createBuffer()!;
          gl.bindBuffer(gl.ARRAY_BUFFER, block.buffer);
          gl.bufferData(gl.ARRAY_BUFFER, block.points, gl.STATIC_DRAW);
          block.count = block.points.length / 4;
          block.points = undefined;
        }
        if (!block.buffer) continue;
        if (block.low) {
          block.preview = texture(gl, block.low);
          block.low.close();
          block.low = undefined;
        }
        if (block === focus && !block.pending && !full && !map.isZooming()) {
          const { signal } = (block.pending = new AbortController());
          void material(block, 1, signal)
            .then((image) => {
              if (signal.aborted) return image.close();
              block.high = image;
              map.triggerRepaint();
            })
            .catch(() => {});
        }
        if (block === focus && block.high) {
          full = texture(gl, block.high);
          block.high.close();
          block.high = undefined;
        }
        if (block.mask) {
          block.shadow = texture(gl, block.mask);
          block.mask.close();
          block.mask = undefined;
        }
        gl.uniform1i(gl.getUniformLocation(program, "shaded"), Number(!!block.shadow));
        gl.activeTexture(gl.TEXTURE3);
        gl.bindTexture(gl.TEXTURE_2D, block.shadow ?? walls);
        const roof = block === focus && full ? full : block.preview;
        gl.uniform1i(gl.getUniformLocation(program, "registered"), Number(!!block.material));
        gl.activeTexture(gl.TEXTURE1);
        gl.bindTexture(gl.TEXTURE_2D, roof ?? walls);
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, walls);
        gl.uniform1i(ready, Number(!!roof));
        gl.bindBuffer(gl.ARRAY_BUFFER, block.buffer);
        gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 0, 0);
        const projection = frame.getProjectionData({ tileID: { canonical: { z: 16, x, y } } });
        gl.uniformMatrix4fv(matrix, false, projection.mainMatrix);
        gl.drawArrays(gl.TRIANGLES, 0, block.count!);
      }
      gl.bindVertexArray(null);
    },
    onRemove(_, gl) {
      controller.abort();
      for (const block of blocks.values()) release(gl, block);
      if (walls) gl.deleteTexture(walls);
      if (traditional) gl.deleteTexture(traditional);
      if (full) gl.deleteTexture(full);
      gl.deleteVertexArray(vao);
      gl.deleteProgram(program);
    },
  };
}
