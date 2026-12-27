import { expect, it } from "vitest";
import { advance, coordinates } from "./camera";
import { tileLookup } from "./surfaces";
import { crowns } from "./trees";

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
  const find = tileLookup({ "1234567890abcdef": [[10, 12, 14], [10, 16, 16]] });
  for (const x of [12, 14, 16]) expect(find(x, 10)).toBe(`surfaces/1234567890abcdef/${x}-10.pbf`);
  expect(find(15, 10)).toBeUndefined();
  expect(find(14, 11)).toBeUndefined();
  expect(() => tileLookup({ "../bad": [] })).toThrow();
});

it("locates canopy peaks at pixel centres, skipping low vegetation", () => {
  const tile = new Uint8Array(512 * 512);
  tile[0] = 6;
  tile[2] = 9;
  tile[16] = 3;
  tile[tile.length - 1] = 50;
  expect([...crowns(tile)]).toEqual([40, 8, 0, 9, 8184, 8184, 0, 35]);
});
