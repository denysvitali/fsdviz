import { link, texture } from "./gl";
import { MercatorCoordinate, type CustomLayerInterface, type Map as MapView } from "maplibre-gl";
import { toTile, type Tree } from "./riva";
import asset from "../../assets/landscape/plane-tree.webp?url";

const across = 65536;
type Grove = { x: number; y: number; instances: Float32Array; buffer?: WebGLBuffer };

const vertex = `#version 300 es
layout(location=0) in vec4 tree;
uniform mat4 matrix;
uniform float units;
uniform vec2 right;
uniform float pitch;
out vec2 uv;
out vec3 tint;
void main(){
  vec2 corner = vec2(gl_VertexID % 2, gl_VertexID / 2);
  float seed = fract(dot(tree.xy,vec2(0.01397,0.02473)));
  float width = min(15.,tree.w*(.72+seed*.55));
  float height = tree.w*(.9+seed*.16);
  vec2 across = right * (corner.x-.5) * width;
  vec2 forward = vec2(right.y,-right.x) * (corner.y-.5) * width * cos(pitch);
  float z = tree.z + height * mix(.73,corner.y,sin(pitch)) - .35;
  gl_Position = matrix * vec4(tree.xy + (across + forward)*units,z,1.);
  uv = vec2(corner.x,1.-corner.y);
  tint = mix(vec3(.48,.56,.68),vec3(.95,.91,1.05),seed);
}`;
const fragment = `#version 300 es
precision mediump float;
in vec2 uv;
in vec3 tint;
uniform sampler2D canopy;
out vec4 outColor;
void main(){
  vec4 leaf = texture(canopy,uv);
  if (leaf.a < .57) discard;
  outColor = vec4(leaf.rgb*tint,1.);
}`;

export function trees(map: MapView): CustomLayerInterface {
  const groves = new Map<string, Grove>();
  let loading = false;
  let leaves: WebGLTexture;
  let bitmap: ImageBitmap | undefined;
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
  // Render only sites checked against the road surface by the offline build.
  async function load() {
    const [sites, image] = await Promise.all([
      fetch("./riva/trees.json").then((r) => r.json() as Promise<Tree[]>),
      fetch(asset)
        .then((r) => r.blob())
        .then((blob) => createImageBitmap(blob)),
    ]);
    if (!enabled) return image.close();
    bitmap = image;
    const points = new Map<string, number[]>();
    for (const [east, south, height] of sites) {
      const [u, v] = toTile(east, south);
      const x = Math.floor(u),
        y = Math.floor(v);
      const key = x + "/" + y;
      const row = points.get(key) ?? [];
      row.push((u - x) * 8192, (v - y) * 8192, 0, height);
      points.set(key, row);
    }
    for (const [key, values] of points) {
      const [x, y] = key.split("/").map(Number);
      groves.set(key, { x, y, instances: new Float32Array(values) });
    }
    map.triggerRepaint();
  }
  return {
    id: "trees",
    type: "custom",
    renderingMode: "3d",
    onAdd(_, gl) {
      enabled = true;
      program = link(gl, vertex, fragment);

      vao = gl.createVertexArray()!;
      matrix = gl.getUniformLocation(program, "matrix");
      units = gl.getUniformLocation(program, "units");
      map.on("sourcedata", terrain);
      map.on("terrain", invalidate);
    },
    render(gl, frame) {
      if (map.getZoom() < 15) return;
      const center = MercatorCoordinate.fromLngLat(map.getCenter().wrap());
      if (Math.abs(center.x * across - 34397) > 4 || Math.abs(center.y * across - 23315) > 4) return;
      if (!loading) {
        loading = true;
        void load().catch(() => {});
      }
      if (bitmap) {
        leaves = texture(gl, bitmap);
        bitmap.close();
        bitmap = undefined;
      }
      if (!leaves) return;
      gl.useProgram(program);
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, leaves);
      const angle = (map.getBearing() * Math.PI) / 180;
      gl.uniform2f(gl.getUniformLocation(program, "right"), Math.cos(angle), Math.sin(angle));
      gl.uniform1f(gl.getUniformLocation(program, "pitch"), (map.getPitch() * Math.PI) / 180);
      gl.bindVertexArray(vao);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribDivisor(0, 1);
      gl.disable(gl.CULL_FACE);
      gl.uniform1f(
        units,
        8192 * across * MercatorCoordinate.fromLngLat(map.getCenter()).meterInMercatorCoordinateUnits(),
      );
      for (const grove of groves.values()) {
        const { x, y, instances } = grove;
        if (!instances?.length) continue;
        if (!grove.buffer || stale.delete(grove)) {
          for (let i = 0; i < instances.length; i += 4) {
            const p = new MercatorCoordinate(
              (x + instances[i] / 8192) / across,
              (y + instances[i + 1] / 8192) / across,
            );
            instances[i + 2] = map.queryTerrainElevation(p.toLngLat()) ?? 0;
          }
          grove.buffer ??= gl.createBuffer()!;
          gl.bindBuffer(gl.ARRAY_BUFFER, grove.buffer);
          gl.bufferData(gl.ARRAY_BUFFER, instances, gl.STATIC_DRAW);
        }
        gl.bindBuffer(gl.ARRAY_BUFFER, grove.buffer);
        gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 0, 0);
        const projection = frame.getProjectionData({ tileID: { canonical: { z: 16, x, y } } });
        gl.uniformMatrix4fv(matrix, false, projection.mainMatrix);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, instances.length / 4);
      }
      gl.bindVertexArray(null);
    },
    onRemove(_, gl) {
      enabled = false;
      map.off("sourcedata", terrain);
      map.off("terrain", invalidate);
      for (const grove of groves.values()) if (grove.buffer) gl.deleteBuffer(grove.buffer);
      groves.clear();
      stale.clear();
      gl.deleteVertexArray(vao);
      bitmap?.close();
      if (leaves) gl.deleteTexture(leaves);
      gl.deleteProgram(program);
    },
  };
}
