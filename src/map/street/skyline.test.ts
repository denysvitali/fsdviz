import * as T from "three";
import { expect, it, vi } from "vitest";
import { decodeSkyline, detailSwitch, skyline } from "./skyline";

const grid = { radius: 256, tile: 256 };

function fixture() {
  const data = new ArrayBuffer(16 + 4 * 8 + 3 * 8 + 3 * 2);
  const bytes = new Uint8Array(data);
  bytes.set([83, 75, 89, 49]);
  const head = new DataView(data);
  head.setUint32(4, 2, true);
  head.setUint32(8, 3, true);
  head.setUint32(12, 3, true);
  head.setUint32(16 + 2 * 8, 3, true);
  head.setUint32(20 + 2 * 8, 3, true);
  // Three points in cell -1,0. The last two overhang its eastern boundary.
  const pack = (values: number[], offset: number) => {
    values.forEach((v, i) => {
      const word = (v << 1) ^ (v >> 15);
      bytes[offset + i] = word & 255;
      bytes[offset + values.length + i] = word >> 8;
    });
  };
  pack([500, 24, 0, -4, 0, 60, 0, 0, 0, -700, 0, 0], 48);
  pack([0, 1, 1], 72);
  return data;
}

it("keeps positions signed and roof colours unsigned across district seams", () => {
  const { cells, points, elements, unit } = decodeSkyline(fixture(), grid);
  expect(cells.map((c) => c.key)).toEqual(["-1,0"]);
  expect(Array.from(points, (value, i) => (i % 4 === 3 ? value & 65535 : value * unit))).toEqual([
    -3, -1, 128, 64836, 3, -1, 128, 64836, 3, 14, 128, 64836,
  ]);
  expect([...elements]).toEqual([0, 1, 2]);
  for (const n of [0, 16, 47, 76]) expect(() => decodeSkyline(fixture().slice(0, n), grid)).toThrow();
  const invalid = fixture();
  new Uint8Array(invalid)[74] = 6;
  expect(() => decodeSkyline(invalid, grid)).toThrow("Invalid skyline triangle");
});

it("changes ownership without replacing the mesh and disposes it on transfer", () => {
  const scene = new T.Scene();
  const view = skyline(fixture(), grid);
  scene.add(view.mesh);
  const camera = new T.PerspectiveCamera(67, 1, 0.1, 12000);
  camera.position.set(0, 0, 260);
  const geometry = view.mesh.geometry;
  const resident = geometry.getAttribute("resident");
  view.update(camera, new Map());
  expect(geometry.drawRange.count).toBe(3);
  expect(resident.getX(2)).toBe(0);
  const version = geometry.index!.version;
  view.update(camera, new Map([["-1,0", 1]]));
  expect(resident.getX(2)).toBe(1);
  expect(geometry.index!.version).toBe(version);
  camera.rotation.y = Math.PI;
  view.update(camera, new Map());
  expect(geometry.drawRange.count).toBe(0);
  expect(resident.getX(2)).toBe(0);
  const shape = vi.fn(),
    paint = vi.fn();
  geometry.addEventListener("dispose", shape);
  view.mesh.material.addEventListener("dispose", paint);
  view.dispose();
  expect(scene.children).toHaveLength(0);
  expect(shape).toHaveBeenCalledOnce();
  expect(paint).toHaveBeenCalledOnce();
});

it("leaves the detail renderer intact until a complete skyline is ready", () => {
  const material = new T.MeshStandardMaterial();
  const lead = vi.fn();
  material.onBeforeCompile = lead;
  const detail = detailSwitch();
  detail.setup(material);
  const shader = { uniforms: {}, fragmentShader: T.ShaderLib.standard.fragmentShader };
  material.onBeforeCompile(shader as T.WebGLProgramParametersWithUniforms, {} as T.WebGLRenderer);
  expect(lead).toHaveBeenCalledOnce();
  expect(shader.uniforms).toEqual({ hasSkyline: { value: false } });
  detail.enabled.value = true;
  expect(shader.uniforms).toEqual({ hasSkyline: { value: true } });
  expect(shader.fragmentShader).toContain("if (hasSkyline");
  expect(shader.fragmentShader).not.toContain("}#define");
});
