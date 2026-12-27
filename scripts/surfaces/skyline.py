"""Compile a distant building mesh from already published street cells.

python scripts/surfaces/skyline.py /path/to/staging [city ...]

Wall strips carry complete footprints in their owner's frame, including on
cell seams. Using those directly also covers the apron outside the z14 core.
"""

import argparse
import gzip
import json
import struct
from pathlib import Path

import numpy as np
import shapely as geo
from city import TILE

MAGIC = b"SKY1"
# Four bits of facade class and RGB444 roof tint in a single vertex word.
STYLES = (
    "civic",
    "hotel",
    "office",
    "palace",
    "cream",
    "flat",
    "masonry",
    "marble",
    "glass",
)
ROOFS = {"roof": 0x964, "roof_slate": 0x556, "roof_metal": 0x999, "roof_green": 0x675}


def outlines(vertices, index, style):
    """Find first triangles of upright wall quads, skipping open gable strips."""
    faces = vertices[:3].T[index.reshape(-1, 3)]
    a, b, c = faces.transpose(1, 2, 0)
    mask = (a[0] == c[0]) & (a[2] == c[2]) & (a[1] == b[1]) & (a[1] < c[1])
    faces = faces[mask]
    if not len(faces):
        return
    # A ring ends where the next painted edge does not continue this one.
    cuts = (
        np.flatnonzero(
            (faces[:-1, 1] != faces[1:, 0]).any(axis=1)
            | (faces[:-1, 2, 1] != faces[1:, 2, 1])
        )
        + 1
    )
    starts, ends = np.r_[0, cuts], np.r_[cuts, len(faces)]
    keep = (ends - starts >= 3) & (faces[starts, 0] == faces[ends - 1, 1]).all(axis=1)
    if not keep.any():
        return
    edges = faces[np.repeat(keep, ends - starts), 0, ::2]
    counts = (ends - starts)[keep]
    rings = geo.linearrings(edges, indices=np.repeat(np.arange(len(counts)), counts))
    # The compiler writes a clockwise shell followed by its courtyards.
    exterior = ~geo.is_ccw(rings)
    if not exterior.any():
        return
    groups = exterior.cumsum() - 1
    shapes = geo.polygons(rings[groups >= 0], indices=groups[groups >= 0])
    elevations = faces[starts[keep][exterior]][:, [0, 2], 1].astype(int)
    # Ignore very small fixtures but retain slender towers.
    keep = geo.is_valid(shapes) & (
        ((geo.area(shapes) >= 120_000) & (np.ptp(elevations, axis=1) >= 300))
        | (np.ptp(elevations, axis=1) > 1100)
    )
    if keep.any():
        return shapes[keep], elevations[keep], np.full(keep.sum(), style)


def cell(data):
    """Simplify contours in 2 cm plan units. Heights are in centimetres."""
    from check_streets import decode

    walls, roofs = [], []

    def capture(key, vertex, index, base):
        if key.startswith("wall_") and key[5:] in STYLES:
            part = outlines(vertex, index, STYLES.index(key[5:]))
            if part:
                part[1][:] += base
                walls.append(part)
        elif key in ROOFS or key == "roof_sampled":
            xyz = vertex[:3].T.astype(int)
            xyz[:, 1] += base
            if key == "roof_sampled":
                rg = vertex[3].astype(int) + 32768
                tint = ((rg >> 12) << 8) | (rg & 0xF0) | (vertex[4] >> 10)
            else:
                tint = np.full(len(xyz), ROOFS[key])
            roofs.append(np.column_stack([xyz, tint]))

    decode(data, (0, 0), capture)
    if not walls:
        return np.empty((4, 0), "<i2"), np.empty(0, "<u2")
    shapes, levels, style = (
        np.concatenate(parts) for parts in zip(*walls, strict=True)
    )
    floor, eave = levels.T
    peak = eave.copy()
    tint = np.full(len(shapes), ROOFS["roof"])
    if roofs:
        tiles = np.concatenate(roofs)
        points = geo.points(tiles[:, [0, 2]])
        i, j = geo.STRtree(points).query(shapes, predicate="covers")
        # A shared eave may also belong to a taller neighbour. Match tint at
        # the closest height and take ridges strictly inside the footprint.
        order = np.argsort(abs(tiles[j, 1] - eave[i]), kind="stable")
        ids, first = np.unique(i[order], return_index=True)
        tint[ids] = tiles[j[order[first]], 3]
        inner = geo.contains(shapes[i], points[j]) & (tiles[j, 1] <= eave[i] + 4300)
        np.maximum.at(peak, i[inner], tiles[j[inner], 1])
    shapes = geo.simplify(shapes, 46)
    return mesh(shapes, floor, eave, peak, (style << 12) | tint)


def mesh(shapes, floor, eave, peak, colour):
    """Share the same rim between roofs and walls, including inner rings."""
    rings, owner = geo.get_rings(shapes, return_index=True)
    xy, ids = geo.get_coordinates(rings, return_index=True)
    start = np.flatnonzero(np.r_[True, ids[1:] != ids[:-1]])
    i = np.flatnonzero(ids[1:] == ids[:-1])
    poly = owner[ids[i]]
    # Keep a summit for compact pitched roofs and domes. For complex
    # outlines use a triangulated cap below the ridge, preserving holes.
    fan = (peak > eave + 100) & (
        geo.area(shapes) > 0.99 * geo.area(geo.convex_hull(shapes))
    )
    top = np.where(fan, eave, eave + 0.6 * (peak - eave))
    points = np.empty((len(xy), 4))
    points[:, ::2] = xy
    points[:, 3] = colour[owner[ids]]
    points[:, 1] = top[owner[ids]]
    rim = points[i]
    feet = rim.copy()
    feet[:, 1] = floor[poly] - 200
    # The closing vertex of each ring is a duplicate of its first.
    a = np.arange(len(i))
    b = a + 1
    b[np.r_[ids[i][1:] != ids[i][:-1], True]] = start - np.arange(len(start))
    sides = np.column_stack([a, b, a + len(i), b, b + len(i), a + len(i)])
    vertices = [rim, feet]
    triangles = [sides.reshape(-1)]
    if fan.any():
        mid = geo.get_coordinates(geo.centroid(shapes[fan]))
        vertices.append(np.column_stack([mid[:, 0], peak[fan], mid[:, 1], colour[fan]]))
        use = fan[poly]
        center = 2 * len(i) + fan.cumsum()[poly[use]] - 1
        triangles.append(np.column_stack([a[use], b[use], center]).ravel())
    if not fan.all():
        caps, rows = geo.get_parts(
            geo.constrained_delaunay_triangles(shapes[~fan]), return_index=True
        )
        coords = geo.get_coordinates(caps).reshape(-1, 4, 2)[:, :3]

        # Constrained triangulation uses only existing corners. Include the
        # polygon id in lookup so adjacent roofs never share an elevation.
        def keys(xz, building):
            x, z = xz.T.astype(np.int64)
            return (building << 32) | ((x & 65535) << 16) | (z & 65535)

        lookup = keys(xy[i], poly)
        order = lookup.argsort()
        targets = keys(coords.reshape(-1, 2), np.repeat(np.flatnonzero(~fan)[rows], 3))
        triangles.append(order[np.searchsorted(lookup[order], targets)])
    packed = np.concatenate(vertices)
    # A quarter metre projects to less than a pixel at the detail boundary.
    packed[:, :3] = np.rint(packed[:, :3] / [12.5, 25, 12.5])
    if len(packed) > 65535 or abs(packed[:, :3]).max() > 32767:
        raise ValueError("Skyline cell exceeds local coordinate or index range")
    return packed.T.astype("<i2"), np.concatenate(triangles).astype("<u2")


def build(directory, tiles, radius):
    from check_streets import asset
    from streets import deltas

    side = 2 * radius // TILE
    counts = np.zeros((side * side, 2), dtype="<u4")
    bodies = [b""] * len(counts)
    previous = None
    for key, (digest, offset, length) in tiles.items():
        if digest != previous:
            pack = asset(directory, digest)
            previous = digest
        x, z = map(int, key.split(","))
        row = (z + side // 2) * side + x + side // 2
        vertex, indices = cell(gzip.decompress(pack[offset : offset + length]))
        counts[row] = vertex.shape[1], len(indices)
        bodies[row] = deltas(vertex) + deltas(indices)
    head = struct.pack("<4sIII", MAGIC, side, *counts.sum(axis=0))
    return head + counts.tobytes() + b"".join(bodies)


def check(data, radius):
    if len(data) < 16:
        raise ValueError("Missing skyline header")
    magic, side, vertices, indices = struct.unpack_from("<4sIII", data)
    if magic != MAGIC or side * TILE != 2 * radius or len(data) < 16 + 8 * side**2:
        raise ValueError("Invalid skyline grid")
    table = np.frombuffer(data, dtype="<u4", offset=16, count=2 * side**2).reshape(
        -1, 2
    )
    pos = 16 + table.nbytes
    if (
        tuple(table.sum(axis=0)) != (vertices, indices)
        or len(data) != pos + 8 * vertices + 2 * indices
    ):
        raise ValueError("Invalid skyline length")
    for count, size in table.astype(int):
        if count > 65535 or size % 3 or bool(count) != bool(size):
            raise ValueError("Invalid skyline mesh")
        if size:
            pos += 8 * count
            low, high = np.frombuffer(
                data, dtype="u1", count=2 * size, offset=pos
            ).reshape(2, -1)
            word = low | (high.astype(np.uint16) << 8)
            idx = ((word >> 1) ^ -(word & 1)).cumsum(dtype=np.uint16)
            if idx.max() >= count:
                raise ValueError("Invalid skyline triangle")
            pos += 2 * size


def main():
    from check_streets import asset, catalog
    from streets import compact, compressed, publish

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("cities", nargs="*")
    args = parser.parse_args()
    cities = catalog(args.directory)
    index = args.directory / "index.json"
    for name in args.cities or cities:
        city = cities[name]
        path = args.directory / name
        graph = json.loads(gzip.decompress(asset(path, city["graph"])))
        data = build(path, graph["tiles"], city["radius"])
        check(data, city["radius"])
        encoded = compressed(data)
        city["skyline"] = publish(path, encoded)
        print(
            name,
            struct.unpack_from("<I", data, 12)[0] // 3,
            "triangles,",
            len(encoded) // 1024,
            "KiB",
            flush=True,
        )
    pending = index.with_suffix(".skyline.tmp")
    pending.write_bytes(compact({"version": 1, "cities": cities}) + b"\n")
    pending.replace(index)


if __name__ == "__main__":
    main()
