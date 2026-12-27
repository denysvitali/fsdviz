import { expect, it } from "vitest";
import { unpack } from "./buildings";
import { advance, coordinates } from "./camera";
import { parentKey, tileLookup } from "./surfaces";
import { toTile } from "./riva";

it("accepts a latitude-first pair within the map extent", () => {
  expect(coordinates(" 47.37, 8.54 ")).toEqual([8.54, 47.37]);
  expect(coordinates("-12 -30")).toEqual([-30, -12]);
  for (const input of ["86,0", "0,181", "12", "1,,3", "1,2,3", ""]) {
    expect(coordinates(input)).toBeUndefined();
  }
});

it("advances on the camera heading and allows reversing", () => {
  expect(advance(0, 0, 0, 111.32)[1]).toBeCloseTo(0.001, 6);
  expect(advance(0, 60, 90, -111.32)[0]).toBeCloseTo(-0.002, 6);
  expect(advance(0, 85, 0, 90)[1]).toBe(85);
});

it("fetches only catalogued tiles, including both ends of a run", () => {
  const find = tileLookup({
    "1234567890abcdef": [
      [10, 12, 14],
      [10, 16, 16],
    ],
  });
  for (const x of [12, 14, 16]) expect(find(x, 10)).toBe(`surfaces/1234567890abcdef/${x}-10.pbf`);
  expect(find(15, 10)).toBeUndefined();
  expect(find(14, 11)).toBeUndefined();
  expect(() => tileLookup({ "../bad": [] })).toThrow();
});

it("registers the street survey on the aerial tile grid", () => {
  expect(toTile(0, 0)).toEqual([34397.25, 23314.9609375]);
});

it("decodes a mesh crossing a tile boundary with a shared floor height", () => {
  const bytes = new ArrayBuffer(26);
  const data = new DataView(bytes);
  data.setUint32(0, 3, true);
  data.setFloat32(4, 410, true);
  data.setInt16(8, -3, true);
  data.setInt16(10, 8500, true);
  data.setUint16(12, 8420, true);
  expect([...unpack(bytes).slice(0, 4)]).toEqual([-3, 8500, 421, 410]);
  expect(() => unpack(bytes.slice(0, 25))).toThrow();
  data.setUint32(0, 1, true);
  expect(() => unpack(bytes)).toThrow();
});

it("selects the local photo archive across zoom levels and tile edges", () => {
  for (let z = 16; z <= 19; z++) {
    const n = 2 ** (z - 16);
    expect(parentKey(z, 42 * n - 1, 15 * n)).toBe("41-15");
    expect(parentKey(z, 42 * n, 15 * n - 1)).toBe("42-14");
  }
  expect(parentKey(15, 1, 1)).toBeUndefined();
  expect(parentKey(20, 1, 1)).toBeUndefined();
});
