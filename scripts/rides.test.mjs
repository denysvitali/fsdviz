// Exercise each published itinerary with the same graph, fork selection
// and camera handoffs as a live browser. No remote tiles or recordings.
import { expect, it } from "vitest";
import { coordinates, neighbors, project } from "../src/map/street/catalog";
import { at, Journey, turnAngle } from "../src/map/street/network";
import { Ride } from "../src/map/street/ride";
import { cities, networkFor, readPack } from "./street-packs.mjs";

it("all advertised rides reach their destinations across the compiled scenery", () => {
  for (const start of cities)
    for (const item of start.rides ?? []) {
      let city = start;
      let neighbor = neighbors(cities, city);
      const ride = new Ride(readPack(city, item.file));
      let network = networkFor(city);
      const [lat, lon, heading] = item.start;
      let trip = new Journey(network, network.nearest(project(city, { lat, lon }), heading));
      const step = 2.8;
      let result;
      for (let metres = 0; metres < item.km * 1000 + 100; metres += step) {
        result = ride.advance(trip, city, step);
        if (result !== "moving") break;
        const site = neighbor(at(trip.position, trip.position.distance));
        if (!site?.enter) continue;
        network = networkFor(site.city);
        const convert = (p) => project(site.city, coordinates(city, p));
        const before = trip.camera();
        const next = trip.transfer(network, convert);
        const context = city.id + " → " + site.city.id + " on " + trip.road;
        expect(next, context).toBeDefined();
        const p = convert(before);
        const after = next.camera();
        expect(Math.hypot(p.x - after.x, p.z - after.z), context).toBeLessThan(1.25);
        expect(Math.abs(turnAngle(((before.bearing - after.bearing) * Math.PI) / 180)), context).toBeLessThan(
          0.25,
        );
        const rise = before.y + city.datum - after.y - site.city.datum;
        if (Number.isFinite(rise)) expect(Math.abs(rise), context).toBeLessThan(2);
        city = site.city;
        neighbor = neighbors(cities, city);
        trip = next;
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
