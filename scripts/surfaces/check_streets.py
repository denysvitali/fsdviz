"""Validate published street packs without downloading or rebuilding their sources."""

import argparse
import gzip
import hashlib
import json
import re
import struct
from collections import defaultdict
from dataclasses import fields
from io import BytesIO
from pathlib import Path

import numpy as np
import shapely as geo
import skyline
import street_search
import zstandard
from city import TILE, City
from google.protobuf.message import DecodeError
from live import COURTS, EXTENT, Z, tiles
from mapbox_vector_tile.Mapbox import vector_tile_pb2
from PIL import Image


def catalog(directory):
    data = json.loads((directory / "index.json").read_bytes())
    cities = data.get("cities") if isinstance(data, dict) else None
    if not isinstance(cities, dict) or not cities or data.get("version") != 1:
        raise ValueError(f"Invalid street catalog in {directory}")
    for slug, city in cities.items():
        if (
            not isinstance(city, dict)
            or not re.fullmatch(r"[a-z][a-z0-9-]*", slug)
            or city.get("id") != slug
        ):
            raise ValueError(f"Invalid city identifier {slug!r}")
    return cities


def check_coverage(cities):
    """The native renderer indexes one regional source per z14 tile."""
    owners = {}
    for slug, city in cities.items():
        for ride in city.get("rides", []):
            if ride["to"] not in cities:
                raise ValueError(f"Unpublished ride destination in {slug}")
        for x, y, _ in city["live"]:
            if any(type(n) is not int or not 0 <= n < Z for n in (x, y)):
                raise ValueError(f"Invalid z14 tile {x},{y} in {slug}")
            if (x, y) in owners:
                raise ValueError(
                    f"Overlapping z14 tile {x},{y}: {owners[x, y]} and {slug}"
                )
            owners[x, y] = slug


def check_search(cities, directory):
    """Older releases can omit search. Reject stale or misplaced indexes."""
    groups = street_search.groups(cities)
    for key, city in cities.items():
        if "search" not in city:
            continue
        if key not in groups:
            raise ValueError(f"Unexpected street search in {key}")
        data = asset(directory / key, city["search"])
        expected = street_search.index(
            groups[key], lambda slug, digest: asset(directory / slug, digest)
        )
        if json.loads(gzip.decompress(data)) != expected:
            raise ValueError(f"Inconsistent street search in {key}")


def asset(directory, digest, ext="bin"):
    if not isinstance(digest, str) or not re.fullmatch(r"[a-f0-9]{20}", digest):
        raise ValueError(f"Invalid asset digest {digest!r}")
    path = directory / f"{digest}.{ext}"
    # Match the car and browser tile budget before reading a local mirror.
    if ext == "zst" and path.stat().st_size > 4 << 20:
        raise ValueError(f"Oversized regional tile {digest}.{ext}")
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest()[:20] != digest:
        raise ValueError(f"Corrupt {digest}.{ext}")
    return data


def check_live(city, load):
    """Cover the same square in z14 tiles, with frames the car can decode."""
    if set(city) == {"id", "live"}:
        # A compact mirror carries only its explicit z14 inventory. A full
        # source still has to cover the compiler's complete ownership area.
        region = None
        expected = {(x, y) for x, y, _ in city["live"]}
        if not expected:
            raise ValueError(f"Empty vector region {city['id']}")
    else:
        region = City(**{f.name: city[f.name] for f in fields(City) if f.name in city})
        expected = {(x, y) for x, y, _ in tiles(region)}
    decoder = zstandard.ZstdDecompressor()
    for x, y, digest in city["live"]:
        if (x, y) not in expected:
            raise ValueError(f"Unexpected regional tile {x},{y}")
        expected.remove((x, y))
        data = load(digest, "zst")
        if len(data) < 9 or data[4] not in (0x24, 0x64, 0xA4):
            raise ValueError(f"Invalid regional frame {x},{y}")
        try:
            size = zstandard.frame_content_size(data)
            if not 0 < size <= 8 << 20:
                raise ValueError(f"Invalid regional payload {x},{y}")
            payload = decoder.decompress(data, allow_extra_data=False)
            layers = vector_tile_pb2.tile.FromString(payload).layers
            coverage = [layer for layer in layers if layer.name == "coverage"]
            if (
                len(payload) != size
                or len(coverage) != 1
                or coverage[0].extent != EXTENT
                or not 1 <= len(coverage[0].features) <= 64
                or any(f.type != 3 or not f.geometry for f in coverage[0].features)
            ):
                raise ValueError(f"Missing regional coverage {x},{y}")
            if any(layer.name == "car" and layer.features for layer in layers):
                raise ValueError(f"Simulated cars in live tile {x},{y}")
            for layer in layers:
                if layer.name.startswith("court_") and (
                    layer.name not in COURTS or any(f.type != 3 for f in layer.features)
                ):
                    raise ValueError(f"Invalid court surface in live tile {x},{y}")
        except (zstandard.ZstdError, DecodeError) as exc:
            raise ValueError(f"Corrupt regional tile {x},{y}") from exc
    if expected:
        raise ValueError(f"Missing regional tiles {sorted(expected)}")
    return region


def check_vectors(city, directory):
    """Validate only the immutable compressed files read by the car."""
    check_live(city, lambda digest, ext: asset(directory, digest, ext))
    return sorted({(digest, "zst") for _, _, digest in city["live"]})


def check_graph(data, side, radius=None, core=None):
    # Connectivity ignores travel restrictions. One-way streets may end at
    # the coverage boundary. Every endpoint must still identify a single site.
    segments = []
    nodes = {}
    neighbors = defaultdict(set)
    seam = geo.box(*(np.asarray(core) * 100)).boundary if core is not None else None
    continuing = set()
    for edge in data["edges"]:
        a, b, one_way, name, width, xyz = edge[:6]
        if one_way not in (0, 1) or width <= 0 or not 0 <= name < len(data["names"]):
            raise ValueError(f"Bad edge {a} to {b}")
        if len(xyz) < 6 or len(xyz) % 3:
            raise ValueError(f"Truncated edge {a} to {b}")
        for node, point in ((a, xyz[:3]), (b, xyz[-3:])):
            if nodes.setdefault(node, point) != point:
                raise ValueError(f"Inconsistent junction {node}")
        points = np.asarray(xyz).reshape(-1, 3)
        if seam is not None and geo.dwithin(seam, geo.LineString(points[:, ::2]), 1):
            continuing.add(a)
        segments.append(np.stack([points[:-1], points[1:]], axis=1))
        neighbors[a].add(b)
        neighbors[b].add(a)
    if not nodes:
        raise ValueError("Missing road graph")
    # A road on the far side of a lake can reconnect in the adjoining
    # compiler square. Only one network may be wholly inside this one.
    interior = 0
    while neighbors:
        pending = [next(iter(neighbors))]
        touches = False
        while pending:
            node = pending.pop()
            x, _, z = nodes[node]
            if radius is not None and max(abs(x), abs(z)) >= radius * 100 - 1:
                touches = True
            if node in continuing:
                touches = True
            pending.extend(neighbors.pop(node, ()))
        if not touches:
            interior += 1
        if interior > 1:
            raise ValueError("Disconnected interior road network")
    # Test both deck heights where an actual route crosses a seam. An asphalt
    # edge can run along the seam for many metres without crossing it.
    segments = np.concatenate(segments)
    samples = [segments.reshape(-1, 3)]
    for axis in (0, 2):
        a, b = segments[:, :, axis].T
        crossing = (a // side) != (b // side)
        start, end = a[crossing], b[crossing]
        cut = np.maximum(start, end) // side * side
        t = ((cut - start) / (end - start))[:, None]
        samples.append(segments[crossing, 0] * (1 - t) + segments[crossing, 1] * t)
    return np.unique(np.rint(np.concatenate(samples)), axis=0)


def decode(data, origin, capture=None):
    """Mirror the browser layout, keeping all positions in integer centimetres."""
    size = struct.unpack_from("<I", data)[0]
    header = json.loads(data[4 : 4 + size])
    offset = 4 + size
    ground = np.frombuffer(data, "<i2", 33 * 33, offset).astype(int).reshape(33, 33)
    offset += 2 * ground.size
    base = header["y"] * 100
    surfaces = {}

    def read(*shape):
        nonlocal offset
        size = int(np.prod(shape))
        raw = np.frombuffer(data, np.uint8, 2 * size, offset)
        offset += raw.nbytes
        low, high = raw.reshape(2, size)
        words = low | (high.astype(np.uint16) << 8)
        delta = (words >> 1) ^ -(words & 1)
        return delta.reshape(shape).cumsum(axis=-1, dtype=np.int16)

    for key, count, unique, stride in header["meshes"]:
        if key.startswith("court_") and key not in COURTS:
            raise ValueError(f"Unknown court material {key}")
        if stride != (5 if key.startswith("wall_") or key == "roof_sampled" else 3):
            raise ValueError(f"Invalid {key} vertex stride")
        vertex = read(stride, unique)
        index = read(count).view(np.uint16)
        if not count or count % 3 or index.max() >= unique:
            raise ValueError(f"Invalid {key} triangle indices")
        if capture is not None:
            capture(key, vertex, index, base)
        if key in ("asphalt", "white", "yellow", "red"):
            xyz = vertex[:3].T * [2, 1, 2] + [origin[0], base, origin[1]]
            surfaces[key] = xyz[index].reshape(-1, 3, 3)
    if offset != len(data):
        raise ValueError("Unexpected tile length")
    return ground + base, surfaces, header["props"]


def support(roads, index, xz, expected=None):
    """Look up the road plane beneath each graph or paint sample."""
    (sites, ids), distance = index.query_nearest(geo.points(xz), return_distance=True)
    if len(ids) < len(xz) or (distance > 3).any():
        raise ValueError("Missing road surface")
    tri = roads[ids]
    delta = tri[:, 1:] - tri[:, :1]
    gradient = np.linalg.solve(delta[:, :, ::2], delta[:, :, 1:2])
    height = tri[:, 0, 1] + ((xz[sites, None, :] - tri[:, :1, ::2]) @ gradient).ravel()
    # At a bridge a single position can have two real road planes. Compare
    # each graph sample and its paint with the corresponding deck.
    if len(ids) > len(xz):
        score = height if expected is None else abs(height - expected[sites])
        order = np.lexsort((score, sites))
        first = order[np.r_[True, np.diff(sites[order]) != 0]]
        if len(first) != len(xz):
            raise ValueError("Missing road surface")
        height, distance = height[first], distance[first]
    # Skip extrapolation just outside thin border triangles after quantization.
    height[distance > 0] = np.nan
    return height


def check(city, directory):
    """Validate one release and return exactly the objects its clients read."""
    assets = set()

    def load(digest, ext="bin"):
        data = asset(directory, digest, ext)
        assets.add((digest, ext))
        return data

    if city["tile"] != TILE:
        raise ValueError(f"Expected {TILE} metre tiles")
    if not (
        city["name"].strip()
        and re.fullmatch("[A-Z]{2}", city["country"])
        and -180 < city["lon"] < 180
        and city["km"] >= 0
        and city["horizon"] >= city["radius"]
    ):
        raise ValueError(f"Invalid metadata for {city['id']}")
    region = check_live(city, load)
    if "search" in city:
        load(city["search"])
    if "skyline" in city:
        skyline.check(gzip.decompress(load(city["skyline"])), city["radius"])
    for item in city.get("rides", []):
        route = json.loads(gzip.decompress(load(item["file"])))
        if (
            item["name"] != route["destination"]
            or item["start"] != route["start"]
            or item["km"] != route["km"]
            or not 0 < route["km"]
            or len(route["start"]) != 3
            or len(route["arrival"]) != 2
            or not np.isfinite(route["start"] + route["arrival"]).all()
        ):
            raise ValueError("Inconsistent ride metadata")
        for lat, lon, way, flip in route["turns"]:
            if not (
                -85 < lat < 85
                and -180 <= lon <= 180
                and type(way) is int
                and way > 0
                and type(flip) is bool
            ):
                raise ValueError("Invalid ride instruction")
    graph = json.loads(gzip.decompress(load(city["graph"])))
    if len(gzip.decompress(load(city["elevation"]))) != 385 * 385 * 2:
        raise ValueError("Bad horizon size")
    for key in ("photo", "shade", "surface"):
        if key == "surface" and key not in city:
            continue
        with Image.open(BytesIO(load(city[key], "webp")), formats=["WEBP"]) as image:
            if key == "surface" and image.size != (city["radius"] // 2,) * 2:
                raise ValueError("Misaligned regional surface texture")
            image.load()
    n = city["radius"] // city["tile"]
    side = city["tile"] * 100
    samples = check_graph(
        graph, side, region.radius if region.core else None, region.core_bounds()
    )
    sites = geo.STRtree(geo.points(samples[:, ::2]))
    elevation = np.full(len(samples), np.nan)
    groups = defaultdict(list)
    for cell, (digest, start, size) in graph["tiles"].items():
        i, j = map(int, cell.split(","))
        groups[i // 4, j // 4].append((start, size, digest, i, j))
    roads = {}
    pending = {}
    seams = 0
    trees = []

    for ranges in groups.values():
        digest = ranges[0][2]
        data = load(digest)
        end = 0
        for start, size, key, i, j in sorted(ranges):
            if (i, j) in roads or not (-n <= i < n and -n <= j < n):
                raise ValueError(f"Unexpected cell {i},{j}")
            if start != end or size <= 0 or key != digest:
                raise ValueError(f"Gap or overlap in {digest}")
            end = start + size
            origin = np.array([i, j]) * side + side // 2
            ground, layers, props = decode(gzip.decompress(data[start:end]), origin)
            trees.extend((x, z) for kind, x, _, z, *_ in props if kind == "tree")
            road = layers.get("asphalt", np.empty((0, 3, 3), int))
            # Quantizing sub-centimetre slivers can collapse them to a line.
            road = roads[i, j] = road[geo.area(geo.polygons(road[:, :, ::2])) > 0]
            index = geo.STRtree(geo.polygons(road[:, :, ::2]))
            bounds = geo.box(i * side, j * side, (i + 1) * side, (j + 1) * side)
            ids = sites.query(bounds)
            y = support(road, index, samples[ids, ::2], samples[ids, 1])
            seams += np.isfinite(elevation[ids]).sum()
            if (abs(elevation[ids] - y) > 3).any():
                raise ValueError(f"Road step across tile {i},{j}")
            elevation[ids] = y
            for name in ("white", "yellow", "red"):
                if name not in layers:
                    continue
                paint = layers[name].mean(axis=1)
                y = support(road, index, paint[:, ::2], paint[:, 1] - 2.1)
                if (abs(paint[:, 1] - y - 2.1) > 3).any():
                    raise ValueError(f"Undraped paint at {i},{j}")
            for axis in range(2):
                for d in (0, 1):
                    cut = (i, j)[axis] + d
                    if abs(cut) == n:
                        continue
                    face = axis, cut, (j, i)[axis]
                    levels = (ground.T if axis == 0 else ground)[-d]
                    if face in pending:
                        if not np.array_equal(pending.pop(face), levels):
                            raise ValueError(f"Terrain crack at {face}")
                    else:
                        pending[face] = levels
        if end != len(data):
            raise ValueError(f"Bad final range in {digest}")
    if len(roads) != (2 * n) ** 2 or pending:
        raise ValueError("Missing cells")
    if not np.isfinite(elevation).all():
        raise ValueError("Road graph extends beyond the compiled surface")
    # Include adjacent cells when testing a trunk within one metre of a seam.
    points = geo.points(np.asarray(trees).reshape(-1, 2))
    index = geo.STRtree(points)
    for (i, j), road in roads.items():
        if not len(road):
            continue
        bounds = geo.box(
            i * side - 100, j * side - 100, (i + 1) * side + 100, (j + 1) * side + 100
        )
        nearby = points[index.query(bounds)]
        asphalt = geo.STRtree(geo.polygons(road[:, :, ::2]))
        if asphalt.query(nearby, predicate="dwithin", distance=100).size:
            raise ValueError(f"Tree within 1 m of asphalt at {i},{j}")
    print(
        f"{city['id']} · {len(graph['edges'])} connected edges · {len(roads)} tiles · "
        f"{len(samples)} route samples · {seams} seams · {len(trees)} trees"
    )
    return sorted(assets)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("cities", nargs="*")
    args = parser.parse_args()
    cities = catalog(args.directory)
    check_coverage(cities)
    check_search(cities, args.directory)
    for city in args.cities or cities:
        if city not in cities:
            parser.error(f"Unknown city {city}")
        try:
            if set(cities[city]) == {"id", "live"}:
                check_vectors(cities[city], args.directory / city)
            else:
                check(cities[city], args.directory / city)
        except ValueError as exc:
            raise ValueError(f"{city}: {exc}") from exc


if __name__ == "__main__":
    main()
