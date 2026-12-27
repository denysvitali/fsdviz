import { link, texture } from "./gl";
import { MercatorCoordinate, type CustomLayerInterface, type Map as MapView } from "maplibre-gl";

import asset from "../../assets/landscape/plane-tree.webp?url";

type Grove = {
  x: number;
  y: number;
  controller: AbortController;
  trunks?: Float32Array;
  clusters?: ArrayBuffer;
  trunkBuffer?: WebGLBuffer;
  clusterBuffer?: WebGLBuffer;
};

const vertex = `#version 300 es
layout(location=0) in vec4 point;
layout(location=1) in vec4 paint;
uniform mat4 matrix;
uniform float units;
uniform vec2 right;
uniform float pitch;
uniform bool ground;
uniform bool clusters;
out vec2 uv;
out vec3 tint;
void main(){
  vec2 corner=vec2(gl_VertexID%2,gl_VertexID/2);
  vec2 forward=vec2(right.y,-right.x);
  float seed=fract(dot(point.xy,vec2(.0097,.0043)));
  vec2 p=point.xy;
  float z;
  if(clusters){
    float radius=paint.w/110.;
    vec2 offset=(corner-.5)*2.*radius;
    p+=(right*offset.x+forward*offset.y*cos(pitch))*units;
    z=(ground?point.z:point.w)*.05+offset.y*sin(pitch);
    uv=vec2(corner.x, (1.-corner.y)*.76);
    tint=paint.rgb/255.;
  }else{
    float height=point.w;
    p+=right*(corner.x-.5)*height*.78*units;
    z=point.z+corner.y*(height+.5)-.5;
    uv=vec2(corner.x,1.-corner.y);
    tint=mix(vec3(.49,.55,.65),vec3(.94,.94,1.1),seed);
  }
  gl_Position=matrix*vec4(p,z,1.);
}`;
const fragment = `#version 300 es
precision mediump float;
in vec2 uv;
in vec3 tint;
uniform sampler2D leaves;
uniform bool clusters;
out vec4 color;
void main(){
  vec4 part=texture(leaves,uv);
  if(part.a<.52)discard;
  vec3 rgb=part.rgb*tint;
  if(clusters){
    if(distance(uv*vec2(1.,1.31579),vec2(.5))>.32+.48*part.g)discard;
    rgb=tint*clamp(.28+2.28*part.g,.4,1.72);
  }
  color=vec4(rgb,1.);
}`;

export function trees(map: MapView): CustomLayerInterface {
  const groves = new Map<string, Grove>();

  const controller = new AbortController();
  let catalog: Record<string, string> = {};
  let loading = false,
    dirty = true;
  let bitmap: ImageBitmap | undefined, leaves: WebGLTexture, program: WebGLProgram, vao: WebGLVertexArrayObject;
  const invalidate = () => {
    dirty = true;
  };
  const elevation = (e: { sourceId?: string }) => {
    if (e.sourceId === "elevation") invalidate();
  };
  async function load() {
    const { signal } = controller;
    const [index, image] = await Promise.all([
      fetch("./foliage/index.json", { signal }).then((r) => r.json()),
      fetch(asset, { signal })
        .then((r) => r.blob())
        .then((b) => createImageBitmap(b)),
    ]);
    if (signal.aborted) return image.close();
    bitmap = image;
    catalog = index;
    map.triggerRepaint();
  }
  async function clusters(grove: Grove, name: string) {
    const { signal } = grove.controller;
    const file = await fetch("./foliage/" + name + ".bin", { signal });
    if (!file.ok || !file.body) return;
    const data = await new Response(file.body.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
    if (signal.aborted || data.byteLength < 4) return;
    const count = new DataView(data).getUint32(0, true);
    const offset = 4 + count * 16;
    if (offset > data.byteLength || (data.byteLength - offset) % 12) return;
    grove.trunks = new Float32Array(data, 4, count * 4);
    grove.clusters = data.slice(offset);
    map.triggerRepaint();
  }
  function release(gl: WebGL2RenderingContext, grove: Grove) {
    grove.controller.abort();
    if (grove.trunkBuffer) gl.deleteBuffer(grove.trunkBuffer);
    if (grove.clusterBuffer) gl.deleteBuffer(grove.clusterBuffer);
  }
  return {
    id: "trees",
    type: "custom",
    renderingMode: "3d",
    onAdd(_, gl) {
      program = link(gl, vertex, fragment);
      vao = gl.createVertexArray()!;
      map.on("terrain", invalidate);
      map.on("sourcedata", elevation);
    },
    render(gl, frame) {
      const center = MercatorCoordinate.fromLngLat(map.getCenter().wrap());
      const cx = Math.floor(center.x * 65536),
        cy = Math.floor(center.y * 65536);
      for (const [key, grove] of groves) {
        if (map.getZoom() >= 15 && Math.abs(grove.x - cx) <= 1 && Math.abs(grove.y - cy) <= 1) continue;
        release(gl, grove);
        groves.delete(key);
      }
      if (map.getZoom() < 15) return;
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
      for (let x = cx - 1; x <= cx + 1; x++)
        for (let y = cy - 1; y <= cy + 1; y++) {
          const key = x + "-" + y;
          if (groves.has(key) || !catalog[key]) continue;
          const grove: Grove = { x, y, controller: new AbortController() };
          groves.set(key, grove);
          if (/^[a-f0-9]{16}$/.test(catalog[key])) void clusters(grove, catalog[key]).catch(() => {});
        }
      gl.useProgram(program);
      gl.bindVertexArray(vao);
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, leaves);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribDivisor(0, 1);
      gl.disable(gl.CULL_FACE);
      const location = (key: string) => gl.getUniformLocation(program, key);
      const angle = (map.getBearing() * Math.PI) / 180;
      gl.uniform2f(location("right"), Math.cos(angle), Math.sin(angle));
      gl.uniform1f(location("pitch"), (map.getPitch() * Math.PI) / 180);
      gl.uniform1i(location("ground"), Number(!!map.getTerrain()));
      gl.uniform1f(location("units"), 8192 * 65536 * center.meterInMercatorCoordinateUnits());
      for (const grove of groves.values()) {
        const { x, y } = grove;
        const projection = frame.getProjectionData({ tileID: { canonical: { z: 16, x, y } } });
        gl.uniformMatrix4fv(location("matrix"), false, projection.mainMatrix);
        const data = grove.trunks;
        if (!data) continue;
        if (!grove.trunkBuffer || dirty) {
          for (let i = 0; i < data.length; i += 4) {
            const point = new MercatorCoordinate((x + data[i] / 8192) / 65536, (y + data[i + 1] / 8192) / 65536);
            data[i + 2] = map.queryTerrainElevation(point.toLngLat()) ?? 0;
          }
          grove.trunkBuffer ??= gl.createBuffer()!;
          gl.bindBuffer(gl.ARRAY_BUFFER, grove.trunkBuffer);
          gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
        }
        gl.disableVertexAttribArray(1);
        gl.uniform1i(location("clusters"), 0);
        gl.bindBuffer(gl.ARRAY_BUFFER, grove.trunkBuffer);
        gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 0, 0);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, data.length / 4);
        if (!grove.clusters) continue;
        if (!grove.clusterBuffer) {
          grove.clusterBuffer = gl.createBuffer()!;
          gl.bindBuffer(gl.ARRAY_BUFFER, grove.clusterBuffer);
          gl.bufferData(gl.ARRAY_BUFFER, grove.clusters, gl.STATIC_DRAW);
        }
        gl.uniform1i(location("clusters"), 1);
        gl.bindBuffer(gl.ARRAY_BUFFER, grove.clusterBuffer);
        gl.vertexAttribPointer(0, 4, gl.SHORT, false, 12, 0);
        gl.enableVertexAttribArray(1);
        gl.vertexAttribDivisor(1, 1);
        gl.vertexAttribPointer(1, 4, gl.UNSIGNED_BYTE, false, 12, 8);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, grove.clusters.byteLength / 12);
      }
      dirty = false;
      gl.bindVertexArray(null);
    },
    onRemove(_, gl) {
      controller.abort();
      map.off("terrain", invalidate);
      map.off("sourcedata", elevation);
      for (const grove of groves.values()) release(gl, grove);
      bitmap?.close();
      if (leaves) gl.deleteTexture(leaves);
      gl.deleteVertexArray(vao);
      gl.deleteProgram(program);
    },
  };
}
