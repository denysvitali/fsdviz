# /// script
# requires-python = ">=3.11"
# dependencies = ["osmium==4.4.0"]
# ///
"""Audit motorway corridors against a pinned extract. See docs/maps.md."""
import argparse
import hashlib
import math
import sys
import tomllib
from collections import Counter, defaultdict
from pathlib import Path


def network(path):
    import osmium

    classes = ("motorway", "trunk", "motorway_link", "trunk_link")
    highways = osmium.filter.TagFilter(*(("highway", c) for c in classes))
    ways = {w.id: (dict(w.tags), [n.ref for n in w.nodes])
            for w in osmium.FileProcessor(path, osmium.osm.WAY).with_filter(highways)}
    # Only retain coordinates on these ways, even for a country-wide extract.
    ids = {n for _, line in ways.values() for n in line}
    nodes = {n.id: (n.location.lat, n.location.lon, dict(n.tags))
             for n in osmium.FileProcessor(path, osmium.osm.NODE) if n.id in ids}
    return ways, nodes


def references(value):
    # A named variant stays distinct. "A 10" and "A10" are the same road.
    return {"".join(s.upper().split()) for s in value.split(";") if s.strip()}


def memberships(relations, refs, country):
    local, foreign = defaultdict(set), defaultdict(set)
    for route in relations:
        match = references(route.tags.get("ref", "")) & refs
        if not match or route.tags.get("type") != "route" or route.tags.get("route") != "road":
            continue
        # A country extract includes ways across the border. A route
        # may have a national prefix (CH:motorway) or none (motorway).
        prefix, colon, _ = route.tags.get("network", "").partition(":")
        abroad = colon and len(prefix) == 2 and prefix.isalpha() and prefix.upper() != country
        index = foreign if abroad else local
        for member in route.members:
            if member.type == "w":
                index[member.ref].update(match)
    return local, foreign


def mainlines(ways, refs, local, foreign):
    direct, unnumbered = {}, set()
    at, direction = defaultdict(set), {}
    for i, (tags, line) in ways.items():
        numbers = references(tags.get("ref", ""))
        match = (refs & numbers) - foreign.get(i, set()) | local.get(i, set())
        if match:
            direct[i] = match
        if tags["highway"] != "motorway":
            continue
        for node in line:
            at[node].add(i)
        oneway = tags.get("oneway", "yes")
        if oneway in ("yes", "1", "true", "-1"):
            direction[i] = (line[-1], line[0]) if oneway == "-1" else (line[0], line[-1])
            if not numbers and not match and i not in foreign:
                unnumbered.add(i)

    # An unnumbered motorway may continue a route on the far side of
    # an exit. Require a unique continuation of the same route at both
    # ends. Do not guess through forks, loops or a reversal.
    def beyond(i, end):
        seen = set()
        while i in unnumbered:
            node = direction[i][end]
            if i in seen or len(at[node]) != 2:
                return set()
            seen.add(i)
            (i,) = at[node] - {i}
            if i not in direction or direction[i][1 - end] != node:
                return set()
        return direct.get(i, set())

    gaps = {i: match for i in unnumbered if (match := beyond(i, 0) & beyond(i, 1))}
    return direct | gaps


def project(node):
    lat, lon = node[:2]
    return (lon + 180) / 360 * 16384, (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) * 8192


def crossed(a, b):
    # Split at every grid line. Testing the midpoint of each interval also
    # catches a short diagonal through a corner with both nodes outside.
    cuts = {0., 1.}
    for u, v in zip(a, b):
        for k in range(math.floor(min(u, v)) + 1, math.ceil(max(u, v))):
            cuts.add((k - u) / (v - u))
    cuts = sorted(cuts)
    for s, t in zip(cuts, cuts[1:]):
        yield tuple(math.floor(u + (v - u) * (s + t) / 2) for u, v in zip(a, b))


def corridor(ways, nodes, refs, local, foreign):
    links = defaultdict(list)
    matched = mainlines(ways, refs, local, foreign)
    keep = set(matched)
    found = Counter(ref for group in matched.values() for ref in group)
    for i, (tags, line) in ways.items():
        if tags["highway"].endswith("_link"):
            for n in line:
                links[n].append(i)
    if refs.difference(found):
        raise ValueError(f"missing refs {sorted(refs.difference(found))}")
    # Follow unnumbered ramps to the end of the interchange.
    todo = list(keep)
    while todo:
        for n in ways[todo.pop()][1]:
            for i in links.pop(n, ()):
                if i not in keep:
                    todo.append(i)
                    keep.add(i)
    counts, tiles, booths = Counter(), set(), set()
    for i in keep:
        tags, line = ways[i]
        for n in line:
            if nodes[n][2].get("barrier") == "toll_booth":
                booths.add(n)
        for a, b in zip(line, line[1:]):
            tiles.update(crossed(project(nodes[a]), project(nodes[b])))
        counts[tags["highway"]] += 1
        for k in ("bridge", "tunnel"):
            if tags.get(k, "no") != "no":
                counts[k] += 1
    print(f"{dict(sorted(found.items()))}, including shared refs. With ramps: "
          f"{dict(sorted(counts.items()))}, {len(booths)} booth nodes, {len(tiles)} units", file=sys.stderr)
    return tiles


def columns(tiles):
    runs = []
    for x, y in sorted(tiles):
        if runs and runs[-1][0] == x and runs[-1][2] + 1 == y:
            runs[-1][2] = y
        else:
            runs.append([x, y, y])
    return runs


if __name__ == "__main__":
    import osmium

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("region", type=Path)
    parser.add_argument("pbf", type=Path)
    parser.add_argument("refs", nargs="+")
    parser.add_argument("--emit", action="store_true", help="print TOML columns instead of checking them")
    args = parser.parse_args()
    region = tomllib.loads(args.region.read_text())
    refs = references(";".join(args.refs))
    if not refs:
        parser.error("at least one route number is required")
    with args.pbf.open("rb") as source:
        if hashlib.file_digest(source, "md5").hexdigest() != region["osm"]["md5"]:
            sys.exit("Extract differs from the region's pinned source")
    routes = osmium.FileProcessor(args.pbf, osmium.osm.RELATION).with_filter(osmium.filter.TagFilter(("route", "road")))
    local, foreign = memberships(routes, refs, region["country"])
    expected = columns(corridor(*network(args.pbf), refs, local, foreign))
    if args.emit:
        print("columns = [")
        for i in range(0, len(expected), 5):
            print("  " + ", ".join(map(str, expected[i:i+5])) + ",")
        print("]")
    elif expected != region["columns"]:
        sys.exit("Corridor changed. Review the new columns with --emit")
