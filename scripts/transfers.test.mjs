// Probe local streets as well as the published long-distance routes.
import { expect, it } from "vitest";
import { coordinates, neighbors, project } from "../src/map/street/catalog";
import { at, Journey } from "../src/map/street/network";
import { cities, networkFor } from "./street-packs.mjs";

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
        const trip = new Journey(network, { edge, flip, distance });
        const next = trip.transfer(networkFor(target), (p) => project(target, coordinates(city, p)));
        const context = city.id + " → " + target.id + " on " + trip.road + " (way " + edge.way + ")";
        expect(next, context).toBeDefined();
        expect(next.position.edge.way, context).toBe(edge.way);
        expect(next.position.flip, context).toBe(flip);
        // Graph-only fixtures may omit the vertical datums.
        if (city.datum != null && target.datum != null) {
          const q = at(next.position, next.position.distance);
          const rise = point.y + city.datum - q.y - target.datum;
          expect(Math.abs(rise), context).toBeLessThan(1);
        }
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
