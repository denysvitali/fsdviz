import { afterEach, expect, it, vi } from "vitest";
import type { City } from "./catalog";
import { Network } from "./network";
import { streetIndex, StreetNames } from "./search";

afterEach(() => vi.unstubAllGlobals());

const centre = {
  id: "zurich",
  group: "zurich",
  lat: 47.37,
  lon: 8.54,
  radius: 2048,
  search: "abcde12345abcde12345",
} as City;
const east = { ...centre, id: "zurich-east", lon: 8.58, search: undefined };
const other = { ...centre, id: "other", group: "other", search: undefined };
const origin = { x: 0, z: 0 };
const network = new Network({
  names: ["Hauptstraße", "Côte d’Or", "Alte Auguststraße", "Ceštna ulica"],
  edges: [
    [1, 2, 0, 0, 550, [0, 0, 0, 1000, 0, 0]],
    [2, 3, 1, 0, 550, [1000, 0, 0, 3500, 0, 0]],
    [3, 4, 1, 1, 550, [3500, 0, 0, 3500, 0, -500]],
    [4, 5, 1, 2, 550, [3500, 0, -500, 3500, 0, -1000]],
    [5, 6, 1, 3, 550, [3500, 0, -1000, 3500, 0, -1500]],
  ],
  tiles: {},
});

function response(rows: unknown) {
  return new Response(new Blob([JSON.stringify(rows)]).stream().pipeThrough(new CompressionStream("gzip")));
}

it("keeps local jumps offline, folds accents and uses the longest local stretch", async () => {
  const fetcher = vi.fn();
  vi.stubGlobal("fetch", fetcher);
  const local = new StreetNames(centre, origin, network);
  expect(local.matches("HAUPTSTRASSE")[0]).toMatchObject({
    name: "Hauptstraße",
    point: { x: 22.5, z: 0 },
    bearing: 90,
  });
  expect(local.matches("cote d'or")[0].name).toBe("Côte d’Or");
  expect(local.matches("cestna")[0].name).toBe("Ceštna ulica");
  expect(local.matches(" ")).toEqual([]);
  expect(await streetIndex([east], east)).toEqual([]);
  expect(await streetIndex([centre], { ...centre, group: undefined })).toEqual([]);
  expect(fetcher).not.toHaveBeenCalled();
});

it("finds an exact street in a neighboring block before a local substring and keeps both namesakes", async () => {
  const fetcher = vi.fn(async () =>
    response([
      ["Auguststraße", east.id, -2500, 1500, 3040],
      ["Hauptstraße", centre.id, 0, 0, 0],
      ["Hauptstraße", east.id, 0, 0, 0],
    ]),
  );
  vi.stubGlobal("fetch", fetcher);
  const rows = await streetIndex([centre, east, other], east);
  expect(fetcher).toHaveBeenCalledOnce();
  expect(fetcher).toHaveBeenCalledWith(
    "./streets/zurich/" + centre.search + ".bin",
    expect.objectContaining({ cache: "force-cache", referrerPolicy: "no-referrer" }),
  );
  const names = new StreetNames(centre, origin, network);
  names.extend(rows);
  expect(names.matches("Auguststrasse")[0]).toMatchObject({
    city: east,
    point: { x: -25, z: 15 },
    bearing: 304,
    direction: "E",
  });
  expect(names.matches("Hauptstraße").map((item) => item.city.id)).toEqual(["zurich", "zurich-east"]);
});

it("does not follow corrupt rows or destinations from a different city group", async () => {
  const fetcher = vi
    .fn()
    .mockResolvedValueOnce(response([["Main", other.id, 0, 0, 0]]))
    .mockResolvedValueOnce(response([["Main", east.id, 300000, 0, 0]]))
    .mockResolvedValueOnce(response([["Main", east.id, 0, 0, -1]]));
  vi.stubGlobal("fetch", fetcher);
  for (let i = 0; i < 3; i++)
    await expect(streetIndex([centre, east, other], centre)).rejects.toThrow("Invalid street destination");
});
