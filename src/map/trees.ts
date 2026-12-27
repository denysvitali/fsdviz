// Reuse the replay's range reader and its transfer budget. Keep only the
// high points of each canopy tile in memory, in local MapLibre tile units.
import { MercatorCoordinate, type CustomLayerInterface, type Map as MapView } from "maplibre-gl";
// @ts-expect-error JavaScript shared with wasm-bindgen
import { canopyTile } from "../../viewer/src/scenery/canopy.js";

const across = 65536;
const side = 512;
type Grove = { x: number; y: number; instances?: Float32Array; buffer?: WebGLBuffer };

export function crowns(heights: Uint8Array) {
  const points = [];
  // One peak per eight pixels. Break ties consistently on plateaus.
  for (let y = 0; y < side; y += 8) {
    for (let x = 0; x < side; x += 8) {
      let peak = y * side + x;
      for (let row = y; row < y + 8; row++) {
        for (let i = row * side + x; i < row * side + x + 8; i++) {
          if (heights[i] > heights[peak]) peak = i;
        }
      }
      const h = heights[peak];
      if (h < 4) continue;
      const u = peak % side, v = Math.floor(peak / side);
      // Reject thin fringes of a taller neighbour.
      if (u > 2 && v > 2 && u < 509 && v < 509 &&
          Math.max(heights[peak-3], heights[peak+3], heights[peak-side*3], heights[peak+side*3]) > h + 1) continue;
      points.push((u + 0.5) * 16, (v + 0.5) * 16, 0, Math.min(35, h));
    }
  }
  return new Float32Array(points);
}

// A tapered trunk and three bands around a rounded crown. Tile positions use
// 8192 units per side, elevations use metres. Each instance is one tree.
const vertex = `#version 300 es
layout(location=0) in vec4 tree;
uniform mat4 matrix;
uniform float units;
out vec3 color;
void main(){
  int band = gl_VertexID / 14;
  int row = gl_VertexID % 2;
  float angle = float((gl_VertexID / 2) % 7) * 1.04719755;
  vec2 dir = vec2(cos(angle),sin(angle));
  float seed = fract(dot(tree.xy,vec2(0.01397,0.02473)));
  vec4 levels = vec4(0.26,0.48,0.76,1.0);
  vec4 width = vec4(0.12,0.88,0.96,0.12);
  int k = max(0,band-1)+row;
  float radius = min(5.5,tree.w*0.36) * width[k] * (0.9+seed*0.25);
  float z = tree.w*levels[k];
  vec3 leaf = mix(vec3(0.18,0.35,0.21),vec3(0.43,0.57,0.25),seed);
  color = leaf*(0.68 + levels[k]*0.41 + dot(dir,vec2(-0.22,0.12)));
  if (band == 0) {
    radius=0.16;
    z = row==0 ? -1.0 : tree.w*0.42;
    color=vec3(0.33,0.26,0.17);
  }
  gl_Position = matrix * vec4(tree.xy + dir*radius*units,tree.z+z,1.0);
}`;
const fragment = `#version 300 es
precision mediump float;
in vec3 color;
out vec4 outColor;
void main(){outColor=vec4(color,1.);}`;

export function trees(map: MapView): CustomLayerInterface {
  const groves = new Map<string, Grove>();
  let pending = 0;
  let program: WebGLProgram, vao: WebGLVertexArrayObject;
  let matrix: WebGLUniformLocation | null, units: WebGLUniformLocation | null;
  let enabled = true;
  const stale = new Set<Grove>();
  const invalidate = () => {
    for (const grove of groves.values()) {
      if (grove.buffer) stale.add(grove);
    }
  };
  const terrain = (event: { sourceId?: string; sourceDataType?: string }) => {
    if (event.sourceId === "elevation" && event.sourceDataType === "content") invalidate();
  };
  const update = (gl: WebGL2RenderingContext) => {
    const center = MercatorCoordinate.fromLngLat(map.getCenter().wrap());
    const cx = Math.floor(center.x * across), cy = Math.floor(center.y * across);
    for (const [key, grove] of groves) {
      if (Math.abs(grove.x-cx) <= 1 && Math.abs(grove.y-cy) <= 1) continue;
      if (grove.buffer) gl.deleteBuffer(grove.buffer);
      stale.delete(grove);
      groves.delete(key);
    }
    // Keep the immediate neighbours warm during pans. Only fetch visible tiles.
    const bounds = map.getBounds();
    const nw = MercatorCoordinate.fromLngLat(bounds.getNorthWest());
    const se = MercatorCoordinate.fromLngLat(bounds.getSouthEast());
    const offset = Math.round(map.getCenter().lng / 360) * across;
    for (const radius of [0, 1]) {
      for (let x = cx-radius; x <= cx+radius; x++) {
        for (let y = cy-radius; y <= cy+radius; y++) {
          if (pending >= 3) return;
          if (x + offset + 1 < nw.x * across || x + offset > se.x * across ||
              y + 1 < nw.y * across || y > se.y * across) continue;
          const key = x + "/" + y;
          if (groves.has(key) || x < 0 || y < 0 || x >= across || y >= across) continue;
          const grove: Grove = { x, y };
          groves.set(key, grove);
          pending++;
          void canopyTile(x,y).then((bytes?: Uint8Array) => {
            if (groves.get(key) === grove && bytes) grove.instances = crowns(bytes);
          }).catch(() => {}).finally(() => { pending--; if (enabled) map.triggerRepaint(); });
        }
      }
    }
  };
  return {
    id: "trees", type: "custom", renderingMode: "3d",
    onAdd(_, gl) {
      enabled = true;
      program = gl.createProgram()!;
      for (const [stage, source] of [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, fragment]] as const) {
        const shader = gl.createShader(stage)!;
        gl.shaderSource(shader,source);
        gl.compileShader(shader);
        gl.attachShader(program,shader);
        gl.deleteShader(shader);
      }
      gl.linkProgram(program);
      if (!gl.getProgramParameter(program,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program) ?? "Tree shader failed");
      vao = gl.createVertexArray()!;
      matrix = gl.getUniformLocation(program,"matrix");
      units = gl.getUniformLocation(program,"units");
      map.on("sourcedata", terrain);
      map.on("terrain", invalidate);
    },
    render(gl, frame) {
      if (map.getZoom() < 15) return;
      if (!map.isZooming()) update(gl);
      gl.useProgram(program);
      gl.bindVertexArray(vao);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribDivisor(0,1);
      gl.disable(gl.CULL_FACE);
      gl.uniform1f(units,8192 * across * MercatorCoordinate.fromLngLat(map.getCenter()).meterInMercatorCoordinateUnits());
      for (const grove of groves.values()) {
        const { x,y,instances } = grove;
        if (!instances?.length) continue;
        if (!grove.buffer || stale.delete(grove)) {
          for (let i=0;i<instances.length;i+=4) {
            const p = new MercatorCoordinate((x+instances[i]/8192)/across,(y+instances[i+1]/8192)/across);
            instances[i+2] = map.queryTerrainElevation(p.toLngLat()) ?? 0;
          }
          grove.buffer ??= gl.createBuffer()!;
          gl.bindBuffer(gl.ARRAY_BUFFER,grove.buffer);
          gl.bufferData(gl.ARRAY_BUFFER,instances,gl.STATIC_DRAW);
        }
        gl.bindBuffer(gl.ARRAY_BUFFER,grove.buffer);
        gl.vertexAttribPointer(0,4,gl.FLOAT,false,0,0);
        const projection = frame.getProjectionData({tileID:{canonical:{z:16,x,y}}});
        gl.uniformMatrix4fv(matrix,false,projection.mainMatrix);
        for (let band=0;band<4;band++) gl.drawArraysInstanced(gl.TRIANGLE_STRIP,band*14,14,instances.length/4);
      }
      gl.bindVertexArray(null);
    },
    onRemove(_,gl) {
      enabled = false;
      map.off("sourcedata", terrain);
      map.off("terrain", invalidate);
      for (const grove of groves.values()) if (grove.buffer) gl.deleteBuffer(grove.buffer);
      groves.clear();
      stale.clear();
      gl.deleteVertexArray(vao);
      gl.deleteProgram(program);
    },
  };
}
