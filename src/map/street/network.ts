import { radians, degrees, type Position } from "./catalog";

type RecordEdge = [number, number, number, number, number, number[], number?, number?];
export type Graph = { names: string[]; edges: RecordEdge[]; tiles: Record<string, [string, number, number]> };
type Sample = Position & { y: number };
export type Edge = {
  a: number;
  b: number;
  name: string;
  width: number;
  oneWay: boolean;
  length: number;
  offset: [number, number];
  points: (Sample & { d: number })[];
};
// Distance is measured from the beginning in the direction of travel.
type Way = { edge: Edge; flip: boolean };
export type LocationOnRoad = Way & { distance: number };
type Option = Way & { angle: number };
export type Decision = {
  at: number;
  target: Position;
  distance: number;
  options: Option[];
  selected: number;
};

function decode([a, b, oneWay, name, width, xyz, forward = 0, back = 0]: RecordEdge, names: string[]): Edge {
  const points: Edge["points"] = [];
  let length = 0;
  for (let i = 0; i < xyz.length; i += 3) {
    const x = xyz[i] / 100,
      y = xyz[i + 1] / 100,
      z = xyz[i + 2] / 100;
    const previous = points.at(-1);
    if (previous) {
      const d = Math.hypot(x - previous.x, z - previous.z);
      if (d < 0.001) continue;
      length += d;
    }
    points.push({ x, y, z, d: length });
  }
  return {
    a,
    b,
    oneWay: !!oneWay,
    width: width / 100,
    offset: [forward / 100, back / 100],
    name: names[name],
    points,
    length,
  };
}

const start = ({ edge, flip }: Way) => (flip ? edge.b : edge.a);
const end = ({ edge, flip }: Way) => (flip ? edge.a : edge.b);
const reverse = ({ edge, flip }: Way) => ({ edge, flip: !flip });
const directed = (way: Way, d: number) => (way.flip ? way.edge.length - d : d);
const heading = (a: Position, b: Position) => Math.atan2(b.x - a.x, a.z - b.z);
export const turnAngle = (angle: number) => Math.atan2(Math.sin(angle), Math.cos(angle));
const clamp = (x: number, max: number) => Math.min(max, Math.max(0, x));

export function at(way: Way, distance: number): Sample {
  const { points, length } = way.edge;
  const d = directed(way, clamp(distance, length));
  let lo = 0,
    hi = points.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (points[mid].d > d) hi = mid;
    else lo = mid;
  }
  const a = points[lo],
    b = points[hi],
    t = (d - a.d) / (b.d - a.d);
  return { x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t, z: a.z + (b.z - a.z) * t };
}

export class Network {
  readonly edges: Edge[];
  readonly byStreet = new Map<string, Edge[]>();
  private readonly outgoing = new Map<number, Way[]>();
  private readonly incoming = new Map<number, Way[]>();

  constructor(data: Graph) {
    this.edges = data.edges.map((e) => decode(e, data.names)).filter((e) => e.length > 0);
    for (const edge of this.edges) {
      if (edge.name) {
        const list = this.byStreet.get(edge.name) ?? [];
        list.push(edge);
        this.byStreet.set(edge.name, list);
      }
      for (const flip of [false, true]) {
        if (flip && edge.oneWay) continue;
        const key = start({ edge, flip });
        const exits = this.outgoing.get(key) ?? [];
        exits.push({ edge, flip });
        this.outgoing.set(key, exits);
        const target = end({ edge, flip });
        const entries = this.incoming.get(target) ?? [];
        entries.push({ edge, flip: !flip });
        this.incoming.set(target, entries);
      }
    }
    if (!this.edges.length) throw Error("No connected roads in this area");
  }

  nearest({ x, z }: Position, bearing = 0, edges = this.edges): LocationOnRoad {
    let best = Infinity;
    let match!: LocationOnRoad;
    for (const edge of edges) {
      for (let j = 1; j < edge.points.length; j++) {
        const a = edge.points[j - 1],
          b = edge.points[j];
        const dx = b.x - a.x,
          dz = b.z - a.z,
          size = b.d - a.d;
        const t = clamp(((x - a.x) * dx + (z - a.z) * dz) / (size * size), 1);
        const dot = (Math.sin(bearing * radians) * dx - Math.cos(bearing * radians) * dz) / size;
        const flip = !edge.oneWay && dot < 0;
        // Break ties near junctions by alignment. A reverse look down a one-way
        // street keeps the travel direction and turns the view instead.
        const score = (x - a.x - t * dx) ** 2 + (z - a.z - t * dz) ** 2 + 8 * (1 - Math.abs(dot));
        if (score < best) {
          best = score;
          match = { edge, flip, distance: directed({ edge, flip }, a.d + t * size) };
        }
      }
    }
    return match;
  }

  exits(way: Way, reversing = false): Option[] {
    const p = at(way, way.edge.length);
    const angle = heading(at(way, way.edge.length - 7), p);
    const candidates = (reversing ? this.incoming : this.outgoing).get(end(way)) ?? [];
    // Reversing along the route can back onto a one-way we just travelled.
    return candidates
      .filter((next) => next.edge !== way.edge)
      .map((next) => ({ ...next, angle: turnAngle(heading(p, at(next, 7)) - angle) }))
      .sort((a, b) => a.angle - b.angle);
  }
}

function through(options: Option[], via: Way) {
  let best = Infinity,
    index = 0;
  for (const [i, option] of options.entries()) {
    const same = via.edge.name && via.edge.name === option.edge.name;
    const score = Math.abs(option.angle) - (same ? 0.33 : 0) - Math.min(option.edge.width, 10) * 0.018;
    if (score < best) {
      best = score;
      index = i;
    }
  }
  return index;
}

export class Journey {
  private readonly past: Way[] = [];
  private chosen?: { at: number; edge: Edge };

  constructor(
    readonly network: Network,
    public position: LocationOnRoad,
  ) {}

  get road() {
    return this.position.edge.name || "Unnamed street";
  }

  private choices(way: Way, distance: number): Decision {
    const options = this.network.exits(way);
    const node = end(way);
    const i =
      this.chosen?.at === node ? options.findIndex((option) => option.edge === this.chosen?.edge) : -1;
    return {
      at: node,
      target: at(way, way.edge.length),
      distance,
      options,
      selected: i >= 0 ? i : through(options, way),
    };
  }

  junction(max = 300): Decision | undefined {
    // OSM can split the same street at a speed limit, bridge or lane change.
    // Skip these breaks and offer a choice at the next actual fork.
    let via: Way = this.position;
    let distance = via.edge.length - this.position.distance;
    for (let i = 0; i < 100 && distance <= max; i++) {
      const decision = this.choices(via, distance);
      if (decision.options.length !== 1) return decision;
      via = decision.options[0];
      distance += via.edge.length;
    }
  }

  choose(index: number) {
    const turn = this.junction();
    const next = turn?.options[index];
    if (turn && next) this.chosen = { at: turn.at, edge: next.edge };
  }

  turnAround() {
    this.position = {
      ...reverse(this.position),
      distance: this.position.edge.length - this.position.distance,
    };
    this.past.length = 0;
    this.chosen = undefined;
  }

  private adjacent(way: Way, back: boolean, previous: number): Way | undefined {
    if (back) {
      const history = this.past.at(-previous - 1);
      if (history && end(history) === start(way)) return history;
      const from = reverse(way);
      const options = this.network.exits(from, true);
      return options.length ? reverse(options[through(options, from)]) : undefined;
    }
    const next = this.choices(way, 0);
    return next.options[next.selected];
  }

  advance(metres: number): boolean {
    let remaining = metres;
    while (remaining) {
      const here = this.position;
      const d = here.distance + remaining;
      here.distance = clamp(d, here.edge.length);
      remaining = d - here.distance;
      if (!remaining) return true;
      const back = remaining < 0;
      const next = this.adjacent(here, back, 0);
      if (!next) return false;
      if (back) {
        this.past.pop();
        if (this.network.exits(next).length > 1) this.chosen = { at: start(here), edge: here.edge };
      } else {
        this.past.push(here);
        if (this.past.length > 256) this.past.shift();
        if (this.chosen?.at === end(here)) this.chosen = undefined;
      }
      this.position = { ...next, distance: back ? next.edge.length : 0 };
    }
    return true;
  }

  private sample(offset: number): Sample {
    let way: Way = this.position;
    let d = this.position.distance + offset;
    for (let i = 0; i < 12 && (d < 0 || d > way.edge.length); i++) {
      const back = d < 0;
      const next = this.adjacent(way, back, i);
      if (!next) break;
      d += back ? next.edge.length : -way.edge.length;
      way = next;
    }
    return at(way, d);
  }

  private laneOffset() {
    const here = this.position;
    const lateral = (way: Way) => way.edge.offset[Number(way.flip)];
    const offset = lateral(here);
    // Meet each adjoining lane halfway at its node. Apply the resulting
    // offset along the smoothed tangent, never a single segment's normal.
    const toStart = here.distance;
    const toEnd = here.edge.length - here.distance;
    const fade = Math.min(6, here.edge.length / 2);
    const t = Math.min(toStart, toEnd) / fade;
    if (t >= 1) return offset;
    const neighbor = this.adjacent(here, toStart < toEnd, 0);
    if (!neighbor) return offset;
    return offset + (lateral(neighbor) - offset) * 0.5 * (1 - t * t * (3 - 2 * t));
  }

  camera() {
    const p = this.sample(0),
      a = this.sample(-3),
      b = this.sample(3);
    const bearing = heading(a, b);
    const offset = this.laneOffset();
    return {
      x: p.x * 0.64 + (a.x + b.x) * 0.18 + offset * Math.cos(bearing),
      y: p.y * 0.64 + (a.y + b.y) * 0.18,
      z: p.z * 0.64 + (a.z + b.z) * 0.18 + offset * Math.sin(bearing),
      bearing: bearing * degrees,
    };
  }
}
