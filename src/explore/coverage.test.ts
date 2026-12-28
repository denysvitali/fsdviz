import { expect, test } from "vitest";
import { covers, toEye, toFlat, units } from "./coverage";

test("reads the tiles with streets from a snapshot and skips the rest", () => {
  // format 2, a region with a name and the units 8599/5828 and 8600/5828.
  const packed = [0x97, 0x43, 0xc4, 0x2d, 0x98, 0x43, 0xc4, 0x2d];
  const region = [0x12, 2, 65, 66, 0x32, packed.length, ...packed];
  const found = units(new Uint8Array([8, 2, 0x12, region.length, ...region]));
  expect([...found]).toEqual(["8599/5828", "8600/5828"]);
  expect(covers(found, 46.003, 8.952)).toBe(true);
  expect(covers(found, 47.37, 8.54)).toBe(false);
  expect(units(new Uint8Array([8, 2]))).toEqual(new Set());
  expect(() => units(new Uint8Array([0x12, 9, 1]))).toThrow();
});

test("the same view on both maps, there and back", () => {
  const eye = { lat: 46.0008, lon: 8.9525, above: 700, heading: 120.5, pitch: -48 };
  const back = toEye(toFlat(eye, 800), 800);
  expect(back.above).toBeCloseTo(700, 0);
  expect(back.pitch).toBeCloseTo(-48, 6);
  expect(back.lat).toBeCloseTo(46.0008, 4);
  expect(back.lon).toBeCloseTo(8.9525, 4);
  // From a street the flat map shows the street itself.
  expect(toFlat({ ...eye, above: 1.6, pitch: -2 }, 800)).toMatchObject({ lat: 46.0008, lon: 8.9525 });
});
