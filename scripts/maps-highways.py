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

import osmium


def network(path):
    classes = ("motorway", "trunk", "motorway_link", "trunk_link")
    highways = osmium.filter.TagFilter(*(("highway", c) for c in classes))
    ways = {w.id: (dict(w.tags), [n.ref for n in w.nodes])
            for w in osmium.FileProcessor(path, osmium.osm.WAY).with_filter(highways)}
    # Only retain coordinates on these ways, even for a country-wide extract.
    ids = {n for _, line in ways.values() for n in line}
    nodes = {n.id: (n.location.lat, n.location.lon, dict(n.tags))
             for n in osmium.FileProcessor(path, osmium.osm.NODE) if n.id in ids}
    return ways, nodes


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


def corridor(ways, nodes, refs):
    links = defaultdict(list)
    keep = set()
    found = Counter()
    for i, (tags, line) in ways.items():
        if tags["highway"].endswith("_link"):
            for n in line:
                links[n].append(i)
        match = refs.intersection(s.strip() for s in tags.get("ref", "").split(";"))
        if match:
            found.update(match)
            keep.add(i)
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("region", type=Path)
    parser.add_argument("pbf", type=Path)
    parser.add_argument("refs", nargs="+")
    parser.add_argument("--emit", action="store_true", help="print TOML columns instead of checking them")
    args = parser.parse_args()
    region = tomllib.loads(args.region.read_text())
    with args.pbf.open("rb") as source:
        if hashlib.file_digest(source, "md5").hexdigest() != region["osm"]["md5"]:
            sys.exit("Extract differs from the region's pinned source")
    expected = columns(corridor(*network(args.pbf), set(args.refs)))
    if args.emit:
        print("columns = [")
        for i in range(0, len(expected), 5):
            print("  " + ", ".join(map(str, expected[i:i+5])) + ",")
        print("]")
    elif expected != region["columns"]:
        sys.exit("Corridor changed. Review the new columns with --emit")
