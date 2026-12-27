import { expect, it } from "vitest";
import type { Prop } from "./furniture";
import { groundPlants } from "./roots";

function triangle(name: string, a: number, b = a, c = a) {
  const values = new Float32Array([0, a, 0, 0, 0, 0, b, 8, 0, 0, 8, c, 0, 0, 0]);
  return { name, values };
}

it("follows the two rendered hillside triangles, including the diagonal and outermost vertex", () => {
  const heights = new Int16Array(33 * 33);
  heights[1] = 100;
  heights[33] = 200;
  heights[34] = 1000;
  heights[heights.length - 1] = -1200;
  const trees: Prop[] = [
    ["tree", -254, 2, 258, 0, 12],
    ["tree", -250, 2, 262, 0, 12],
    ["tree", -252, 2, 260, 0, 12],
    ["tree", 0, 2, 512, 0, 12],
  ];
  groundPlants(trees, [], heights, 10, -256, 256, 256);
  expect(trees.map((t) => t[2])).toEqual([10.7, 15.7, 11.45, -2.05]);
});

it("seats the trunk, grate and hedge on the highest supporting face and ignores roofs and cars", () => {
  const props: Prop[] = [
    ["tree", 2, 99, 2, 1, 8],
    ["grate", 2, 99, 2, 1, 1],
    ["hedge", 2, 99, 2, 1, 0.5],
    ["tree", 6, 99, 6, 2, 10],
    ["car", 2, 99, 2, 0, 1],
  ];
  const meshes = [
    triangle("paving", 4, 6, 8),
    triangle("grass", 2),
    triangle("roof_sampled", 22),
    triangle("asphalt", 8),
    { name: "paving", values: new Float32Array(15).fill(2) },
  ];
  expect(groundPlants(props, meshes, new Int16Array(33 * 33), 1, 0, 0, 256)).toEqual([
    ["tree", 2, 5.45, 2, 1, 8],
    ["grate", 2, 5.5, 2, 1, 1],
    ["hedge", 2, 5.5, 2, 1, 0.5],
    ["tree", 6, 0.95, 6, 2, 10],
    ["car", 2, 99, 2, 0, 1],
  ]);
});

it("keeps vegetation on the lower street and removes legacy trunks intersecting a bridge", () => {
  const props: Prop[] = [
    ["tree", 1, 0, 1, 0, 12],
    ["grate", 1, 0, 1, 0, 1],
    ["hedge", 2, 0, 2, 1, 1],
    ["tree", 8, 0, 8, 0, 12],
  ];
  const meshes = [triangle("paving", 7), triangle("gutter", 6.2), triangle("grass", 1)];
  expect(groundPlants(props, meshes, new Int16Array(33 * 33), 0, 0, 0, 256)).toEqual([
    ["hedge", 2, 1, 2, 1, 1],
    ["tree", 8, -0.05, 8, 0, 12],
  ]);
});

it("keeps a root exactly on the kerb edge after Float32 mesh expansion", () => {
  const edge = triangle("paving", 2);
  for (let i = 0; i < edge.values.length; i += 5) edge.values[i] -= 1531.54;
  const tree: Prop = ["tree", -1531.54, 9, 5, 0, 10];
  groundPlants([tree], [edge], new Int16Array(33 * 33), 0, -1536, 0, 256);
  expect(tree[2]).toEqual(1.95);
});
