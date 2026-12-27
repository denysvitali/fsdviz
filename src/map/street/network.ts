import { radians, degrees, type Position } from "./catalog";

type RecordEdge = [number, number, number, number, number, number[], number?, number?, number?, number?];
export type Graph = { names: string[]; edges: RecordEdge[]; tiles: Record<string, [string, number, number]> };
type Sample = Position & { y: number };
export type Edge = {
  a: number;
  b: number;
  name: string;
  way?: number;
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

function decode(
  [a, b, oneWay, name, width, xyz, forward = 0, back = 0, way]: RecordEdge,
  names: string[],
): Edge {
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
    way,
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

function segment(points: Edge["points"], d: number) {
  let lo = 0,
    hi = points.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (points[mid].d > d) hi = mid;
    else lo = mid;
  }
  return lo;
}

export function at(way: Way, distance: number): Sample {
  const { points, length } = way.edge;
  const d = directed(way, clamp(distance, length));
  const i = segment(points, d);
  const a = points[i],
    b = points[i + 1],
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

// At a hairpin the endpoints can be centimetres apart even though the
// camera has travelled several metres. Average the actual headings along
// the route, unwrapping turns that cross the south bearing.
function tangent(path: Sample[]) {
  let angle = 0,
    sum = 0,
    length = 0;
  for (let i = 1; i < path.length; i++) {
    const a = path[i - 1],
      b = path[i],
      d = Math.hypot(a.x - b.x, a.z - b.z);
    if (d < 1e-7) continue;
    angle += turnAngle(heading(a, b) - angle);
    sum += angle * d;
    length += d;
  }
  return length ? turnAngle(sum / length) : 0;
}

function remember(stack: Way[], way: Way) {
  if (stack.length >= 4096) stack.shift();
  stack.push(way);
}

export class Journey {
  // One frame may cross several forks in either direction. Rewinding
  // remembers each turn until the rider explicitly chooses a new branch.
  private readonly past: Way[] = [];
  private readonly future: Way[] = [];
  private chosen?: { at: number; edge: Edge };

  constructor(
    readonly network: Network,
    public position: LocationOnRoad,
  ) {}

  get road() {
    return this.position.edge.name || "Unnamed street";
  }

  // Node indices are local to one graph. Match the source way, travel
  // direction and location together so an overpass or opposite carriageway
  // cannot steal the ride. Keep the most recent route through the overlap.
  transfer(network: Network, project: (p: Position) => Position) {
    const source = this.position;
    const way = source.edge.way;
    if (!way) return;
    const edges = network.edges.filter((edge) => edge.way === way);
    if (!edges.length) return;
    const local = (d: number) => project(at(source, d));
    const p = local(source.distance);
    const angle = heading(local(source.distance - 0.5), local(source.distance + 0.5));
    const match = network.nearest(p, angle * degrees, edges);
    const q = at(match, match.distance);
    const nextAngle = heading(at(match, match.distance - 0.5), at(match, match.distance + 0.5));
    if (Math.hypot(p.x - q.x, p.z - q.z) > 1 || Math.abs(turnAngle(nextAngle - angle)) > 0.35) return;
    const next = new Journey(network, match);
    for (const back of [true, false]) {
      const history = back ? this.past : this.future;
      const stack: Way[] = [];
      let via: Way = match;
      for (let i = history.length - 1; i >= 0; i--) {
        const prior = history[i];
        const target = project(at(prior, back ? prior.edge.length : 0));
        const node = at(via, back ? 0 : via.edge.length);
        if (Math.hypot(target.x - node.x, target.z - node.z) > 1) break;
        const options = network.exits(back ? reverse(via) : via, back);
        const flip = back ? !prior.flip : prior.flip;
        const found = options.find((option) => option.edge.way === prior.edge.way && option.flip === flip);
        if (!found) break;
        via = back ? reverse(found) : found;
        stack.push(via);
      }
      (back ? next.past : next.future).push(...stack.reverse());
    }
    if (this.chosen) {
      const decision = this.junction();
      const turn = next.junction();
      if (turn && decision && Math.abs(turn.distance - decision.distance) < 1) {
        const wanted = decision.options[decision.selected];
        if (wanted)
          next.choose(
            turn.options.findIndex((o) => o.edge.way === wanted.edge.way && o.flip === wanted.flip),
          );
      }
    }
    return next;
  }

  private choices(way: Way, distance: number, depth: number): Decision {
    const options = this.network.exits(way);
    const node = end(way);
    const planned =
      this.future.at(-depth - 1)?.edge ?? (this.chosen?.at === node ? this.chosen.edge : undefined);
    const i = planned ? options.findIndex((option) => option.edge === planned) : -1;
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
      const decision = this.choices(via, distance, i);
      if (decision.options.length !== 1) return decision;
      via = decision.options[0];
      distance += via.edge.length;
    }
  }

  choose(index: number) {
    const turn = this.junction();
    const next = turn?.options[index];
    if (turn && next && turn.selected !== index) {
      this.future.length = 0;
      this.chosen = { at: turn.at, edge: next.edge };
    }
  }

  turnAround() {
    this.position = {
      ...reverse(this.position),
      distance: this.position.edge.length - this.position.distance,
    };
    this.past.length = 0;
    this.future.length = 0;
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
    const next = this.choices(way, 0, previous);
    return next.options[next.selected];
  }

  advance(metres: number): boolean {
    if (!Number.isFinite(metres)) return false;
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
        remember(this.future, here);
      } else {
        this.future.pop();
        remember(this.past, here);
        if (this.chosen?.at === end(here)) this.chosen = undefined;
      }
      this.position = { ...next, distance: back ? next.edge.length : 0 };
    }
    return true;
  }

  // Collect the three metres of centreline on one side of the camera.
  // Ease each lane change over six metres, including short connectors
  // where several changes can be in progress at once.
  private side(back: boolean) {
    const path: Sample[] = [];
    const lateral = (way: Way) => way.edge.offset[Number(way.flip)];
    let way: Way = this.position;
    let d = this.position.distance,
      travelled = 0,
      offset = lateral(way);
    for (let i = 0; i < 24; i++) {
      if (travelled < 3) {
        const to = clamp(d + (back ? -1 : 1) * (3 - travelled), way.edge.length);
        const { points } = way.edge;
        const a = segment(points, directed(way, d)),
          b = segment(points, directed(way, to));
        const inside = points.slice(Math.min(a, b) + 1, Math.max(a, b) + 1);
        path.push(...(a > b ? inside.reverse() : inside), at(way, to));
      }
      travelled += back ? d : way.edge.length - d;
      if (travelled >= 6) break;
      const next = this.adjacent(way, back, i);
      if (!next) break;
      const t = travelled / 6;
      offset += (lateral(next) - lateral(way)) * (1 - t * t * (3 - 2 * t));
      way = next;
      d = back ? way.edge.length : 0;
    }
    return { path, offset };
  }

  camera() {
    const p = at(this.position, this.position.distance),
      before = this.side(true),
      after = this.side(false);
    const a = before.path.at(-1)!,
      b = after.path.at(-1)!;
    const bearing = tangent([...before.path.reverse(), p, ...after.path]);
    const offset = (before.offset + after.offset) / 2;
    return {
      x: p.x * 0.64 + (a.x + b.x) * 0.18 + offset * Math.cos(bearing),
      y: p.y * 0.64 + (a.y + b.y) * 0.18,
      z: p.z * 0.64 + (a.z + b.z) * 0.18 + offset * Math.sin(bearing),
      bearing: bearing * degrees,
    };
  }
}
