"""Compile scenic rides from the hashed road graphs of a published street grid.

    python scripts/surfaces/itinerary.py public/streets \\
        --from Lugano 46.00221 8.95028 200 --to Como 45.8130368 9.0793873 260 \\
        --both --publish

For a preview, replace --publish with --out rides.json.
Each heading selects a departure direction and breaks ties when snapping the
finish. Arrival is allowed from either direction. Like the explorer, these
rides respect one-way edges but have no data about turn restrictions.
"""

import argparse
import gzip
import heapq
import json
import math
from bisect import bisect_right
from collections import defaultdict
from functools import lru_cache
from itertools import pairwise
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import NamedTuple

import streets
from check_streets import asset, catalog
from city import RADIUS, Z14


# Use complex pairs (east, south) in the global z14 grid. Each graph has
# its own scale in metres per tile, including two sides of a handoff.
def grid(lat, lon):
    north = math.asinh(math.tan(math.radians(lat)))
    return complex((lon + 180) / 360, (1 - north / math.pi) / 2) * Z14


def coordinates(p):
    lat = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * p.imag / Z14))))
    return [round(lat, 7), round(p.real * 360 / Z14 - 180, 7)]


def unit(v):
    return v / abs(v) if v else 0j


class Position(NamedTuple):
    city: str
    edge: int
    flip: bool
    distance: float = 0


class Edge:
    def __init__(self, row, graph, names):
        if len(row) < 9 or type(row[8]) is not int or row[8] <= 0:
            raise ValueError(f"Missing shared OSM way IDs in {graph.id}")
        self.a, self.b, self.oneway, name, width, xyz, _, _, self.way = row[:9]
        self.name = names[name]
        service = len(row) > 9 and row[9]
        self.weight = 5 if service else 1 + (not self.name) + max(0, 570 - width) / 800
        self.points = []
        self.distances = []
        self.length = 0
        for i in range(0, len(xyz), 3):
            p = graph.origin + complex(xyz[i], xyz[i + 2]) / (100 * graph.scale)
            if self.points:
                if p == self.points[-1]:
                    continue
                self.length += abs(p - self.points[-1]) * graph.scale
            self.points.append(p)
            self.distances.append(self.length)

    def at(self, flip, d):
        if flip:
            d = self.length - d
        if d <= 0:
            return self.points[0]
        if d >= self.length:
            return self.points[-1]
        i = bisect_right(self.distances, d)
        t = (d - self.distances[i - 1]) / (self.distances[i] - self.distances[i - 1])
        return self.points[i - 1] * (1 - t) + self.points[i] * t

    def direction(self, flip, d):
        return unit(self.at(flip, d + 0.5) - self.at(flip, d - 0.5))


class Graph:
    def __init__(self, root, city):
        self.id = city["id"]
        self.origin = grid(city["lat"], city["lon"])
        self.scale = math.tau * RADIUS * math.cos(math.radians(city["lat"])) / Z14
        self.bounds = city["core"]
        data = json.loads(gzip.decompress(asset(root / self.id, city["graph"])))
        self.edges = []
        self.ways = defaultdict(list)
        self.out = defaultdict(list)
        for row in data["edges"]:
            edge = Edge(row, self, data["names"])
            if not edge.length:
                continue
            i = len(self.edges)
            self.edges.append(edge)
            self.ways[edge.way].append(i)
            self.out[edge.a].append(Position(self.id, i, False))
            if not edge.oneway:
                self.out[edge.b].append(Position(self.id, i, True))

    def nearest(self, p, direction, way=None):
        """Match Network.nearest and the way, position and angle gates in Journey.transfer."""
        best, match = math.inf, None
        for i in range(len(self.edges)) if way is None else self.ways.get(way, ()):
            edge = self.edges[i]
            for j, (a, b) in enumerate(pairwise(edge.points)):
                delta = (p - a) / (b - a)
                t = min(1, max(0, delta.real))
                dot = (direction / unit(b - a)).real
                score = (abs(p - a - t * (b - a)) * self.scale) ** 2 + 8 * (
                    1 - abs(dot)
                )
                if score < best:
                    d = edge.distances[j] + t * abs(b - a) * self.scale
                    flip = not edge.oneway and dot < 0
                    match = Position(self.id, i, flip, edge.length - d if flip else d)
                    best = score
        if match is None or way is None:
            return match
        edge = self.edges[match.edge]
        if abs(edge.at(match.flip, match.distance) - p) * self.scale > 1:
            return None
        tangent = edge.direction(match.flip, match.distance)
        if (tangent * direction.conjugate()).real >= math.cos(0.35):
            return match

    def transfer(self, pos, owners, load):
        # As in catalog.neighbors, change regions only after leaving the
        # current core by 8 m. Sample only roads that extend past this band.
        edge = self.edges[pos.edge]
        l, t, r, b = self.bounds
        margin = 8 / self.scale

        def inside(p):
            return (
                l - margin <= p.real <= r + margin
                and t - margin <= p.imag <= b + margin
            )

        if all(map(inside, edge.points)):
            return
        for k in range(math.ceil((edge.length - pos.distance) / 2) + 1):
            d = min(edge.length, pos.distance + 2 * k)
            p = edge.at(pos.flip, d)
            if inside(p):
                continue
            owner = owners.get((int(p.real), int(p.imag)))
            if owner:
                other = load(owner)
                x0, z0, x1, z1 = other.bounds
                if x0 > r or z0 > b or x1 < l or z1 < t:
                    continue
                match = other.nearest(p, edge.direction(pos.flip, d), edge.way)
                if match:
                    return match, d


class Stop(NamedTuple):
    label: str
    pose: list
    position: Position
    point: complex


def snap(load, owners, label, *values):
    lat, lon, bearing = map(float, values)
    if not label.strip() or not (
        abs(lat) <= 85 and abs(lon) <= 180 and math.isfinite(bearing)
    ):
        raise ValueError(f"Invalid viewpoint {label}")
    p = grid(lat, lon)
    owner = owners.get((math.floor(p.real), math.floor(p.imag)))
    if owner:
        theta = math.radians(bearing % 360)
        graph = load(owner)
        pos = graph.nearest(p, complex(math.sin(theta), -math.cos(theta)))
        if pos:
            q = graph.edges[pos.edge].at(pos.flip, pos.distance)
            if abs(p - q) * graph.scale < 50:
                return Stop(label, [lat, lon, bearing % 360], pos, q)
    raise ValueError(f"No published grid road near {label}")


def route(load, owners, origin, destination):
    start = origin.position
    finish, target = destination.position, destination.point
    final = load(finish.city).edges[finish.edge]
    queue = [(0, 0, start)]
    costs = {start: 0}
    previous = {}
    while queue:
        _, cost, pos = heapq.heappop(queue)
        if cost != costs[pos]:
            continue
        graph = load(pos.city)
        edge = graph.edges[pos.edge]
        handoff = graph.transfer(pos, owners, load)
        # A destination in the first 8 m of an adjacent core may be
        # reached on its shared way before the browser hands off.
        match = finish
        if pos.city != finish.city and edge.way == final.way:
            heading = final.direction(finish.flip, finish.distance)
            match = graph.nearest(target, heading, final.way)
        if match and pos[:2] == match[:2]:
            end = (
                match.distance
                if match.flip == pos.flip
                else edge.length - match.distance
            )
            if end >= pos.distance and (not handoff or end <= handoff[1]):
                metres = end - pos.distance
                turns = []
                while pos != start:
                    pos, length, turn = previous[pos]
                    metres += length
                    if turn:
                        turns.append(turn)
                km = round(metres / 1000, 3)
                if not km:
                    raise ValueError("Departure and arrival snap to the same point")
                return {
                    "origin": origin.label,
                    "destination": destination.label,
                    "start": origin.pose,
                    "arrival": coordinates(target),
                    "km": km,
                    "turns": turns[::-1],
                }

        # A* over directed edges. Keep only identifiers in the queue so
        # visiting a new district can evict an entire old graph from memory.
        if handoff:
            step, end = handoff
            exits = [step]
        else:
            end = edge.length
            node = edge.a if pos.flip else edge.b
            exits = [step for step in graph.out[node] if step.edge != pos.edge]
        length = end - pos.distance
        p = edge.at(pos.flip, end)
        for step in exits:
            penalty, turn = 0, None
            if len(exits) > 1:
                nxt = graph.edges[step.edge]
                turn = [*coordinates(p), nxt.way, step.flip]
                incoming = unit(p - edge.at(pos.flip, end - 7))
                outgoing = unit(nxt.at(step.flip, 7) - p)
                penalty = 9 * abs(incoming - outgoing) + 5 * (nxt.name != edge.name)
            # Rank in millimetres with a conservative straight-line estimate.
            # Equal costs break ties by city ID, edge index and direction.
            score = cost + round(1000 * (edge.weight * length + penalty))
            if score < costs.get(step, math.inf):
                costs[step] = score
                previous[step] = pos, length, turn
                estimate = round(950 * abs(target - p) * graph.scale)
                heapq.heappush(queue, (score + estimate, score, step))
    raise ValueError(f"No connected ride from {origin.label} to {destination.label}")


def install(root, cities, stops, rides):
    for i, ride in enumerate(rides):
        source, target = stops[i].position.city, stops[1 - i].position.city
        folder = root / source
        digest = streets.publish(folder, streets.compressed(streets.compact(ride)))
        asset(folder, digest)
        item = {
            "to": target,
            "name": ride["destination"],
            "km": ride["km"],
            "start": ride["start"],
            "file": digest,
        }
        menu = cities[source].setdefault("rides", [])
        for j, old in enumerate(menu):
            if old["to"] == target and (
                source != target or old["start"] == item["start"]
            ):
                menu[j] = item
                break
        else:
            menu.append(item)

    # All directions have routes and readable assets before exposing either.
    with TemporaryDirectory(dir=root) as directory:
        index = Path(directory) / "index.json"
        index.write_bytes(streets.compact({"version": 1, "cities": cities}) + b"\n")
        index.replace(root / "index.json")


def itinerary(root, start, finish, both=False, publish=False):
    cities = catalog(root)
    owners = {}
    for slug, city in cities.items():
        if city.get("core"):
            l, t, r, b = city["core"]
            for x in range(l, r):
                for y in range(t, b):
                    if (x, y) in owners:
                        raise ValueError(f"Overlapping grid at {x},{y}")
                    owners[x, y] = slug

    @lru_cache(24)
    def load(slug):
        return Graph(root, cities[slug])

    stops = [snap(load, owners, *endpoint) for endpoint in (start, finish)]
    rides = [route(load, owners, *stops)]
    if both:
        rides.append(route(load, owners, *reversed(stops)))
    if publish:
        install(root, cities, stops, rides)
    return {"version": 1, "rides": rides}


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("directory", type=Path)
    for flag, dest in (("--from", "start"), ("--to", "finish")):
        parser.add_argument(
            flag,
            dest=dest,
            nargs=4,
            metavar=("NAME", "LAT", "LON", "BEARING"),
            required=True,
        )
    parser.add_argument(
        "--both", action="store_true", help="Calculate a separate return ride"
    )
    output = parser.add_mutually_exclusive_group(required=True)
    output.add_argument("--out", type=Path)
    output.add_argument(
        "--publish", action="store_true", help="Install rides in the input catalog"
    )
    args = parser.parse_args()
    try:
        data = itinerary(
            args.directory, args.start, args.finish, args.both, args.publish
        )
        if args.out:
            args.out.write_bytes(streets.compact(data) + b"\n")
        for ride in data["rides"]:
            print(
                f"{ride['origin']} → {ride['destination']} · {ride['km']:.3f} km · {len(ride['turns'])} forks"
            )
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
