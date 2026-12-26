// Reads the pinned source models and writes ours.
import { createHash } from "node:crypto";
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { MeshoptSimplifier } from "meshoptimizer";
import { Mesh } from "./mesh.mjs";

const { min, max } = Math;

const role = (name, kind, color, metallic, roughness, more = {}) => ({
  name, extras: { role: kind },
  pbrMetallicRoughness: { baseColorFactor: color, metallicFactor: metallic, roughnessFactor: roughness }, ...more,
});
const MATERIALS = {
  bare: role("Underbody", "trim", [0.012, 0.012, 0.014, 1], 0, 0.6, { doubleSided: true }),
  cabin: role("Cabin", "interior", [0.16, 0.17, 0.19, 1], 0, 0.9, { doubleSided: true }),
  seat: role("Seats", "interior", [0.34, 0.35, 0.38, 1], 0, 0.9),
  // The renderer colours these by name.
  ...Object.fromEntries(["shoes", "trousers", "jacket", "skin", "hair"].map((name) => [name, role(name, "trim", [1, 1, 1, 1], 0, 0.9)])),
};

/**
 * GLB writer: tightly packed f32×3, snorm8×3 (+pad), f32×2 and u16.
 * `skins` maps a shell material to its encoded [base, mask] textures.
 */
export function glb(name, nodes, skins = {}, traffic = false) {
  const chunks = [], bufferViews = [], accessors = [], meshes = [], materials = [], images = [], used = new Map(), out = [];
  let size = 0;
  const view = (typed, target, stride) => {
    const bytes = Buffer.from(typed.buffer, typed.byteOffset, typed.byteLength);
    const pad = (4 - (bytes.length % 4)) % 4;
    bufferViews.push({ buffer: 0, byteOffset: size, byteLength: bytes.length, target, ...(stride && { byteStride: stride }) });
    chunks.push(bytes, Buffer.alloc(pad));
    size += bytes.length + pad;
    return bufferViews.length - 1;
  };
  const accessor = (a) => accessors.push(a) - 1;
  const shell = (key, textures) => {
    const [base, mask] = textures.map((bytes) => ({ index: images.push({ bufferView: view(bytes), mimeType: "image/webp" }) - 1 }));
    return { name: key, extras: { role: "shell" }, doubleSided: name === "car", pbrMetallicRoughness: { baseColorTexture: base, metallicRoughnessTexture: mask } };
  };
  const primitive = ([key, raw]) => {
    const m = raw.compact(), n = m.positions.length;
    if (!used.has(key)) used.set(key, materials.push(skins[key] ? shell(key, skins[key]) : MATERIALS[key]) - 1);
    const axis = (f) => [0, 1, 2].map((i) => Math.fround(m.positions.reduce((v, p) => f(v, Math.fround(p[i])), f === min ? Infinity : -Infinity)));
    const wide = n > 65535;
    const result = {
      attributes: {
        POSITION: accessor({ bufferView: view(new Float32Array(m.positions.flat()), 34962), componentType: 5126, count: n, type: "VEC3", min: axis(min), max: axis(max) }),
        NORMAL: accessor({ bufferView: view(new Int8Array(m.normals.flatMap((v) => [...v.map((x) => Math.round(x * 127)), 0])), 34962, 4), componentType: 5120, normalized: true, count: n, type: "VEC3" }),
        TEXCOORD_0: accessor({ bufferView: view(new Float32Array(m.uvs.flat()), 34962), componentType: 5126, count: n, type: "VEC2" }),
      },
      indices: accessor({ bufferView: view(wide ? new Uint32Array(m.indices) : new Uint16Array(m.indices), 34963), componentType: wide ? 5125 : 5123, count: m.indices.length, type: "SCALAR" }),
      material: used.get(key),
    };
    // A second triangle list shares the original vertices, UVs and rig.
    // A 24 mm error projects to about a pixel on an 80 px wide car. Our own
    // car only casts its shadow with it, where nothing but the shape counts.
    // Pedestrians use the same switch distance. Allow less error to keep
    // the silhouette of the face and limbs, including in the shadow.
    const person = name === "pedestrian";
    if (!wide && (person || (key === "shell" && m.indices.length >= 600))) {
      const [all, positions] = [new Uint32Array(m.indices), new Float32Array(m.positions.flat())];
      const attributes = new Float32Array(m.normals.flatMap((v, i) => [...v, ...m.uvs[i]]));
      const few = 3 * Math.floor(m.indices.length / 12), flags = ["Permissive", "ErrorAbsolute"];
      const weights = person ? [0.04, 0.04, 0.04, 0, 0] : [0.08, 0.08, 0.08, 0.8, 0.8];
      const [far] = traffic || person
        ? MeshoptSimplifier.simplifyWithAttributes(all, positions, 3, attributes, 5, weights, null, few, person ? 0.007 : 0.024, flags)
        : MeshoptSimplifier.simplify(all, positions, 3, few, 0.012, flags);
      if (far.length && far.length < m.indices.length) {
        result.extras = { farIndices: accessor({ bufferView: view(new Uint16Array(far), 34963), componentType: 5123, count: far.length, type: "SCALAR" }) };
      }
    }
    return result;
  };
  const add = ({ parts = [], children = [], ...node }) => {
    const index = out.push(node) - 1;
    if (parts.length) node.mesh = meshes.push({ name: node.name, primitives: parts.map(primitive) }) - 1;
    if (children.length) node.children = children.map(add);
    return index;
  };
  const roots = nodes.map(add);
  const json = {
    asset: { version: "2.0", generator: "fsdviz scripts/models.mjs" },
    extensionsUsed: ["KHR_mesh_quantization"], extensionsRequired: ["KHR_mesh_quantization"],
    scene: 0, scenes: [{ name, nodes: roots }], nodes: out, meshes, materials, accessors, bufferViews,
    ...(images.length && { images, textures: images.map((_, source) => ({ source })) }), buffers: [{ byteLength: size }],
  };
  let text = JSON.stringify(json);
  text += " ".repeat((4 - (Buffer.byteLength(text) % 4)) % 4);
  const header = Buffer.alloc(20), bin = Buffer.alloc(8), body = Buffer.from(text);
  header.write("glTF", 0); header.writeUInt32LE(2, 4); header.writeUInt32LE(28 + body.length + size, 8);
  header.writeUInt32LE(body.length, 12); header.write("JSON", 16);
  bin.writeUInt32LE(size, 0); bin.write("BIN\0", 4);
  writeFileSync(new URL(`../../assets/models/${name}.glb`, import.meta.url), Buffer.concat([header, body, bin, ...chunks]));
  const triangles = meshes.flatMap((m) => m.primitives).reduce((n, p) => n + accessors[p.indices].count / 3, 0);
  console.log(`${name}.glb  ${((28 + body.length + size) / 1024).toFixed(0)} KiB, ${triangles} triangles`);
}

/** A pinned source model: its mesh and its colour and roughness textures. */
export async function source(slug, sha256) {
  const cache = new URL("../../node_modules/.cache/models/", import.meta.url), file = new URL(`${slug}.glb`, cache);
  if (!existsSync(file)) {
    const response = await fetch(`https://mint.gg/free-3d-models/download/${slug}.glb`);
    if (!response.ok) throw Error(`${slug}: HTTP ${response.status}`);
    mkdirSync(cache, { recursive: true });
    writeFileSync(file, Buffer.from(await response.arrayBuffer()));
  }
  const bytes = readFileSync(file);
  if (createHash("sha256").update(bytes).digest("hex") !== sha256) throw Error(`${slug}: not the pinned file (${file.pathname})`);
  const size = bytes.readUInt32LE(12), json = JSON.parse(bytes.subarray(20, 20 + size)), start = 28 + size;
  const slot = (view) => bytes.subarray(start + (view.byteOffset ?? 0), start + (view.byteOffset ?? 0) + view.byteLength);
  const [primitive] = json.meshes[0].primitives;
  const read = (index, width) => {
    const a = json.accessors[index], view = slot(json.bufferViews[a.bufferView]).subarray(a.byteOffset ?? 0);
    return Array.from({ length: a.count }, (_, i) => Array.from({ length: width }, (_, k) =>
      a.componentType === 5126 ? view.readFloatLE((i * width + k) * 4) : view.readUInt32LE((i * width + k) * 4)));
  };
  const mesh = new Mesh();
  mesh.positions = read(primitive.attributes.POSITION, 3);
  mesh.normals = read(primitive.attributes.NORMAL, 3);
  mesh.uvs = read(primitive.attributes.TEXCOORD_0, 2);
  mesh.indices = read(primitive.indices, 1).flat();
  const image = (name) => slot(json.bufferViews[json.images.find((i) => i.name === name).bufferView]);
  return { mesh, colour: image("diffuse"), rough: image("orm") };
}
