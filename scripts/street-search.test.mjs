import { expect, it } from "vitest";
import { coordinates, region } from "../src/map/street/catalog";
import { at } from "../src/map/street/network";
import { cities, networkFor, readPack } from "./street-packs.mjs";

const indexes = cities.filter((c) => c.search);

it.skipIf(!indexes.length)("published street jumps lie on their named roads inside the destination block", () => {
  // Decode each graph once, even though search results are sorted by name.
  let budget = process.env.STREET_TEST_DIR ? Infinity : 32;
  for (const owner of indexes) {
    const blocks = Map.groupBy(readPack(owner, owner.search), (row) => row[1]);
    for (const [id, rows] of blocks) {
      if (!budget--) return;
      const city = cities.find((c) => c.id === id);
      expect(city?.group).toEqual(owner.group);
      const network = networkFor(city);
      for (const [name, , x, z, bearing] of rows) {
        const target = { x: x / 100, z: z / 100 };
        const edges = network.byStreet.get(name);
        expect(edges, id + " / " + name).toBeDefined();
        const match = network.nearest(target, bearing / 10, edges);
        const p = at(match, match.distance);
        expect(Math.hypot(target.x - p.x, target.z - p.z)).toBeLessThan(0.01);
        if (city.core) expect(region(cities, coordinates(city, target))?.id).toEqual(id);
      }
    }
  }
}, 45000);
