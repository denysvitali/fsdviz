import { expect, it } from "vitest";
import street from "../../../public/riva/street.json?raw";
import { design, MODERN, type Building, type Facade } from "./facades";

const { facades, buildings } = JSON.parse(street) as {
  facades: Facade[];
  buildings: Building[];
};

it("fits whole windows inside every surveyed wall", () => {
  let windows = 0;
  for (const facade of facades) {
    const d = design(facade, buildings[facade[0]][0] === 1, true);
    if (!d.bays) continue;
    expect(2 * d.margin + d.bays * d.pitch).toBeCloseTo(d.length, 5);
    expect(d.width).toBeLessThan(d.pitch);
    if (!d.storeys) continue;
    expect(d.sill).toBeGreaterThan(0);
    const top = d.base + d.ground + (d.storeys - 1) * d.storey + d.sill + d.high;
    expect(top).toBeLessThan(d.eave - 0.4);
    windows += d.bays * d.storeys;
  }
  expect(windows).toBeGreaterThan(5000);
});

it("gives a building one style and picks it from the surveyed roof", () => {
  const wall = (path: number[]): Facade => [4, 0.15, 18, 1, 1, path];
  for (const pitched of [true, false]) {
    const a = design(wall([0, 0, 12, 0]), pitched, true);
    const b = design(wall([12, 0, 12, -30]), pitched, false);
    expect([a.style, a.wall, a.shutter]).toEqual([b.style, b.wall, b.shutter]);
    expect(a.style < MODERN).toBe(pitched);
  }
});

it("leaves slivers blank and turns a low annex into a ground floor", () => {
  expect(design([0, 0.15, 18, 1, 1, [0, 0, 0.6, 0]], true, true).bays).toBe(0);
  const annex = design([0, 0.15, 4.4, 1, 1, [0, 0, 14, 0]], true, true);
  expect(annex).toMatchObject({ storeys: 0, shops: true });
});
