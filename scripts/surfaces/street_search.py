"""Representative street positions for the explorer's place picker."""

import gzip
import json
import math
from collections import defaultdict
from dataclasses import fields
from itertools import pairwise

from city import City


def groups(cities):
    """Each group has one search file, even when published in a different order."""
    regions = defaultdict(dict)
    for key, item in cities.items():
        if group := item.get("group"):
            regions[group][key] = item
    return {
        group if group in members else min(members): members
        for group, members in regions.items()
        if len(members) > 1
    }


def positions(item, graph):
    """At most one point per street in the block, inside its owned rectangle.

    Use segment midpoints to get an unambiguous heading, in the permitted
    direction, even on curves. Prefer ordinary roads over service alleys and
    stay away from junctions and the overlapping edges of adjacent blocks.
    """
    city = City(**{f.name: item[f.name] for f in fields(City) if f.name in item})
    radius = city.radius * 100
    bounds = city.core_bounds()
    left, top, right, bottom = (
        bounds * 100 if bounds is not None else (-radius, -radius, radius, radius)
    )
    best = {}
    for edge in graph["edges"]:
        name = graph["names"][edge[3]]
        if not name or not name.strip():
            continue
        service = len(edge) > 9 and edge[9]
        xyz = edge[5]
        points = list(zip(xyz[::3], xyz[2::3], strict=True))
        lengths = [math.dist(a, b) for a, b in pairwise(points)]
        length = sum(lengths)
        distance = 0
        for i, size in enumerate(lengths):
            if not size:
                continue
            distance += size
            (x0, z0), (x1, z1) = points[i : i + 2]
            x, z = round((x0 + x1) / 2), round((z0 + z1) / 2)
            if not left <= x < right or not top <= z < bottom:
                continue
            d = distance - size / 2
            clearance = min(d, length - d, x - left, right - x, z - top, bottom - z)
            score = (not service, clearance, edge[4])
            if name not in best or score > best[name][0]:
                yaw = round(10 * math.degrees(math.atan2(x1 - x0, z0 - z1))) % 3600
                best[name] = score, [name, city.id, x, z, yaw]
    return [row for _, row in best.values()]


def index(members, load):
    """Read a single graph at a time. Equal names may be in different towns."""
    result = []
    for key, item in members.items():
        graph = json.loads(gzip.decompress(load(key, item["graph"])))
        result.extend(positions(item, graph))
        del graph
    return sorted(result)
