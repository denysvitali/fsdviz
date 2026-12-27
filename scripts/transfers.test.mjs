// Probe local streets as well as the published long-distance routes.
import { it } from "vitest";
import { neighbors } from "../src/map/street/catalog";
import { Journey } from "../src/map/street/network";
import { cities, networkFor, transfer } from "./street-packs.mjs";

const regions = cities.filter((city) => city.core);

it.skipIf(regions.length < 2)("roads continue into neighboring street graphs", () => {
  // Check every region in a staged release. Bound routine CI work once
  // the bundled catalog grows beyond the initial regional pilots.
  const stride = process.env.STREET_TEST_DIR ? 1 : Math.max(1, Math.ceil(regions.length / 32));
  for (let i = 0; i < regions.length; i += stride) {
    const city = regions[i];
    const network = networkFor(city);
    const neighbor = neighbors(regions, city);
    for (const edge of network.edges) {
      function check(target, point, flip) {
        const distance = flip ? edge.length - point.d : point.d;
        transfer(new Journey(network, { edge, flip, distance }), city, target);
      }

      // Vertices are at most eight metres apart. Test the first sample
      // past each entry in both legal directions without simulating a drive.
      let previous = neighbor(edge.points[0]);
      for (let j = 1; j < edge.points.length; j++) {
        const here = neighbor(edge.points[j]);
        if (here?.enter && (!previous?.enter || previous.city !== here.city)) {
          check(here.city, edge.points[j], false);
        }
        if (!edge.oneWay && previous?.enter && (!here?.enter || here.city !== previous.city)) {
          check(previous.city, edge.points[j - 1], true);
        }
        previous = here;
      }
    }
  }
}, 45000);
