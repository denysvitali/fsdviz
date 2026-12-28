import { expect, test } from "vitest";
import { covers, toEye, units } from "./coverage";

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

test("a saved aerial view opens in Explore with the camera behind the map centre", () => {
  const eye = toEye({ lat: 46, lon: 9, zoom: 16, bearing: 0, pitch: 45 }, 800);
  expect(eye.heading).toBe(0);
  expect(eye.pitch).toBe(-45);
  expect(eye.above).toBeCloseTo(704, 0);
  expect(eye.lat).toBeCloseTo(45.99368, 5);
  expect(eye.lon).toBe(9);
});
