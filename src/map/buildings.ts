import { MercatorCoordinate, type CustomLayerInterface, type Map as MapView } from "maplibre-gl";
import facade from "../../assets/landscape/facades.webp?url";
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
    vec3 ortho = texture(photo, clamp(uv,.002,.998)).rgb;
    vec3 tile = mix(vec3(.52,.32,.24),vec3(.76,.52,.38),id);
    paint = ready ? mix(tile,ortho,.89) : tile;
    // Fine roof courses follow the slope. Fade before the ridges alias.
    vec2 downslope = length(n.xy)>.1 ? normalize(n.xy) : vec2(1.,0.);
    vec2 p = vec2(dot(local.xy,downslope),dot(local.xy,vec2(-downslope.y,downslope.x)));
    float edge = smoothstep(.0,.12,fract(p.x*3.));
    float rhythm = sin(26.*p.y);
    float strength = 1.-smoothstep(.04,.26,length(fwidth(p)));
    paint *= 1. + strength*(.15*edge+.055*rhythm-.10);
    paint *= .69+.48*sun;
  } else {
    vec2 along = normalize(vec2(-n.y,n.x));
    vec2 p = vec2(dot(local.xy,along)/(11.+floor(id*4.)),-above/12.8);
    vec2 cell = fract(p*4.);
    vec2 d = abs(cell-.5);
    vec3 original = texture(walls,p).rgb;
    vec3 stucco = mix(vec3(.88,.64,.47),vec3(1.02,.94,.79),smoothstep(.05,.52,id));
    stucco = mix(stucco,vec3(.74,.78,.74),smoothstep(.72,.98,id));
    float trim = 1.-smoothstep(.31,.36,max(d.x,d.y*.96));
    vec3 wall = stucco * (.85 + .18*original.r);
    if (id < .48 && d.x>.32 && d.x<.47 && d.y<.33) {
      wall = mix(vec3(.17,.24,.20),vec3(.36,.19,.14),id*2.)*(.85+.15*sin(cell.y*105.));
    }
    paint = mix(wall, original, trim);
    paint = mix(stucco*.62,paint,smoothstep(.15,.42,above));
    paint *= .86 + .14*smoothstep(.0,.06,cell.y);
    paint *= mix(vec3(.54,.59,.66),vec3(1.24,1.19,1.12),sun);
    paint *= .55+.45*smoothstep(.0,4.,above);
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

type Block = {
  x: number;
  y: number;
  controller: AbortController;
  points?: Float32Array;
  buffer?: WebGLBuffer;
  count?: number;
  detail?: boolean;
  highRes?: boolean;
  image?: ImageBitmap;
  roof?: WebGLTexture;
};

async function load(block: Block, name: string, map: MapView) {
  const { signal } = block.controller;
  const file = await fetch(`./buildings/${name}.bin`, { signal });
  if (!file.ok || !file.body) return;
  const raw = file.body.pipeThrough(new DecompressionStream("gzip"));
  block.points = unpack(await new Response(raw).arrayBuffer());
  map.triggerRepaint();
  await roofs(block, map, false);
}

// Use the aerial image for the roof material. Fetch extra detail only near
// the camera. Each overlay shares immutable WMTS URLs with the terrain.
async function roofs(block: Block, map: MapView, detail: boolean) {
  const { signal } = block.controller;
  const size = detail ? 4 : 1;
  const canvas = new OffscreenCanvas(256 * size, 256 * size);
  const ctx = canvas.getContext("2d")!;
  const stamp = async (i: number) => {
    const x = i % size,
      y = Math.floor(i / size);
    const url = swissImage(detail ? 18 : 16, block.x * size + x, block.y * size + y);
    const image = await fetch(url, { signal, referrerPolicy: "no-referrer" });
    if (!image.ok) throw Error("Missing roof texture");
    const bitmap = await createImageBitmap(await image.blob());
    ctx.drawImage(bitmap, 256 * x, 256 * y);
    bitmap.close();
  };
  for (let i = 0; i < size * size; i += 4) {
    await Promise.all(Array.from({ length: Math.min(4, size * size - i) }, (_, k) => stamp(i + k)));
  }
  if (signal.aborted || (!detail && block.highRes)) return;
  block.highRes = detail;
  block.image?.close();
  block.image = canvas.transferToImageBitmap();
  map.triggerRepaint();
}

export function architecture(map: MapView): CustomLayerInterface {
  const blocks = new Map<string, Block>();
  let catalog: Record<string, string> = {};
  let program: WebGLProgram, vao: WebGLVertexArrayObject, walls: WebGLTexture;
  let scale: WebGLUniformLocation | null, matrix: WebGLUniformLocation | null, ready: WebGLUniformLocation | null;
  const controller = new AbortController();
  function release(gl: WebGL2RenderingContext, block: Block) {
    block.controller.abort();
    block.image?.close();
    if (block.buffer) gl.deleteBuffer(block.buffer);
    if (block.roof) gl.deleteTexture(block.roof);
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
      const { signal } = controller;
      void Promise.all([
        fetch("./buildings/index.json", { signal, cache: "no-cache" }).then((r) => r.json()),
        fetch(facade, { signal })
          .then((r) => r.blob())
          .then((image) => createImageBitmap(image)),
      ])
        .then(([index, image]) => {
          if (!signal.aborted) {
            catalog = index;
            walls = texture(gl, image, true);
            map.triggerRepaint();
          }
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
          const block = { x, y, controller: new AbortController() };
          blocks.set(key, block);
          void load(block, name, map).catch(() => {});
        }
      }
      if (!blocks.size) return;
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
        if (!block.detail && map.getZoom() >= 17 && cx === x && cy === y && !map.isZooming()) {
          block.detail = true;
          void roofs(block, map, true).catch(() => {});
        }
        if (block.image) {
          if (block.roof) gl.deleteTexture(block.roof);
          block.roof = texture(gl, block.image);
          block.image.close();
          block.image = undefined;
        }
        gl.activeTexture(gl.TEXTURE1);
        gl.bindTexture(gl.TEXTURE_2D, block.roof ?? walls);
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, walls);
        gl.uniform1i(ready, Number(!!block.roof));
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
      gl.deleteVertexArray(vao);
      gl.deleteProgram(program);
    },
  };
}
