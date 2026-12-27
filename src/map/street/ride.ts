import { link, project, type City, type Position, type RideLink } from "./catalog";
import { at, type Journey } from "./network";
import { read } from "./stream";

type Turn = [number, number, number, boolean];
type Route = {
  start: [number, number, number];
  arrival: [number, number];
  destination: string;
  turns: Turn[];
  km: number;
};

function distance(city: City, point: Position, [lat, lon]: Turn | Route["arrival"]) {
  const dst = project(city, { lat, lon });
  return Math.hypot(point.x - dst.x, point.z - dst.z);
}

// Resolve the precomputed fork against the actual local graph. Use both
// the source way and direction. Two exits can be on the same OSM way.
export class Ride {
  private cursor = 0;
  private travelled = 0;
  constructor(readonly route: Route) {}
  get remaining() {
    return Math.max(0, this.route.km - this.travelled / 1000);
  }
  select(trip: Journey, city: City) {
    const expected = this.route.turns[this.cursor];
    const decision = trip.junction();
    if (!decision || !decision.options.length || !expected) return;
    const index = decision.options.findIndex((o) => o.edge.way === expected[2] && o.flip === expected[3]);
    if (index < 0 || distance(city, decision.target, expected) > 1) return;
    trip.choose(index);
    return decision.distance;
  }

  // A fast frame can contain multiple junctions on a roundabout. Select
  // each exit before crossing the node and stop on stale instructions.
  advance(trip: Journey, city: City, metres: number) {
    while (metres > 0) {
      const turn = this.select(trip, city);
      const finished = this.cursor === this.route.turns.length;
      if (finished && distance(city, at(trip.position, trip.position.distance), this.route.arrival) < 1.2)
        return "arrived";
      const step = Math.min(metres, turn === undefined ? Infinity : turn + 0.0001, finished ? 1 : Infinity);
      if (turn === undefined && (trip.junction(step)?.distance ?? Infinity) < step) return "blocked";
      if (!trip.advance(step)) return "blocked";
      if (turn !== undefined && step > turn) this.cursor++;
      metres -= step;
      this.travelled += step;
    }
    return "moving";
  }
}

export async function loadRide(city: City, item: RideLink) {
  const data = await read(city, item.file);
  const route: Route = JSON.parse(new TextDecoder().decode(data));
  if (
    !Array.isArray(route.turns) ||
    !Array.isArray(route.arrival) ||
    !Array.isArray(route.start) ||
    route.destination !== item.name ||
    route.km !== item.km
  )
    throw Error("Inconsistent street ride");
  return new Ride(route);
}

export function listRides(container: HTMLElement, cities: City[], local = false) {
  container.replaceChildren();
  for (const city of cities)
    for (const item of city.rides ?? []) {
      const button = document.createElement("a");
      button.className = "survey-link";
      button.href =
        link(city.id) +
        "&tour=" +
        encodeURIComponent(
          city.rides!.filter((other) => other.to === item.to).length === 1 ? item.to : item.file,
        );
      const name = local ? "Ride to " + item.name : city.name + " → " + item.name;
      button.textContent = name + " · " + item.km.toFixed(1) + " km";
      container.append(button);
    }
}
