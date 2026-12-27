// Exercise each published itinerary with the same graph, fork selection
// and camera handoffs as a live browser. No remote tiles or recordings.
import { expect, it } from "vitest";
import { coordinates, neighbors, project } from "../src/map/street/catalog";
import { at, Journey } from "../src/map/street/network";
import { Ride } from "../src/map/street/ride";
import { cities, networkFor, readPack, transfer } from "./street-packs.mjs";

it("all advertised rides reach their destinations across the compiled scenery", () => {
  for (const start of cities)
    for (const item of start.rides ?? []) {
      let city = start;
      let neighbor = neighbors(cities, city);
      const ride = new Ride(readPack(city, item.file));
      const network = networkFor(city);
      const [lat, lon, heading] = item.start;
      let trip = new Journey(network, network.nearest(project(city, { lat, lon }), heading));
      const step = 2.8;
      let result;
      for (let metres = 0; metres < item.km * 1000 + 100; metres += step) {
        result = ride.advance(trip, city, step);
        if (result !== "moving") break;
        const site = neighbor(at(trip.position, trip.position.distance));
        if (!site?.enter) continue;
        trip = transfer(trip, city, site.city);
        city = site.city;
        neighbor = neighbors(cities, city);
      }
      const here = coordinates(city, at(trip.position, trip.position.distance));
      expect(result, city.id + " " + trip.road + " " + JSON.stringify(here)).toBe("arrived");
      expect(ride.remaining).toBeLessThan(0.02);
      const [goalLat, goalLon] = ride.route.arrival;
      const goal = project(city, { lat: goalLat, lon: goalLon });
      const actual = project(city, here);
      expect(Math.hypot(actual.x - goal.x, actual.z - goal.z)).toBeLessThan(1.2);
    }
}, 45000);
