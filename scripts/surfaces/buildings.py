"""Pack the triangulated LoD2 solids in swisstopo CityGML sheets for the explorer."""

import argparse
from collections import defaultdict
import gzip
import hashlib
import json
from pathlib import Path
import re
import struct
import zipfile

from pyproj import Transformer

# Each z16 square is ~425 m at this latitude. Keep buildings crossing a
# boundary intact. The browser also requests the neighbouring squares.
PROJECT = Transformer.from_crs(2056, 3857, always_xy=True)
WORLD = 40075016.68557849
TILES = 65536
RING = re.compile(rb"<gml:posList>([^<]+)</gml:posList>")


def solids(stream):
    current = None
    for line in stream:
        if b"<bldg:lod2Solid>" in line:
            current = []
        elif b"</bldg:lod2Solid>" in line:
            if current:
                yield current
            current = None
        elif current is not None and b"<gml:posList>" in line:
            values = RING.search(line).group(1).split()
            if len(values) != 12 or values[:3] != values[-3:]:
                raise ValueError("Expected closed triangles in swissBUILDINGS3D 3.0")
            current.extend(tuple(map(float, values[i : i + 3])) for i in (0, 3, 6))


def project(e, n):
    x, y = PROJECT.transform(e, n)
    return (0.5 + x / WORLD) * TILES, (0.5 - y / WORLD) * TILES


def build(files, output, boxes):
    bounds = []
    for west, south, east, north in boxes:
        x, y = Transformer.from_crs(4326, 3857, always_xy=True).transform(
            [west, east], [north, south]
        )
        bounds.append(
            [int((0.5 + v / WORLD) * TILES) for v in [x[0], -y[0], x[1], -y[1]]]
        )
    tiles = defaultdict(bytearray)
    count = 0
    for path in sorted(files):
        with (
            zipfile.ZipFile(path) as archive,
            archive.open(
                next(n for n in archive.namelist() if n.endswith(".gml"))
            ) as stream,
        ):
            for points in solids(stream):
                x, y = map(int, project(*points[0][:2]))
                if not any(a <= x <= c and b <= y <= d for a, b, c, d in bounds):
                    continue
                # Store z in 5 cm and x,y in MapLibre's 8192 units per tile.
                tile = tiles[f"{x}-{y}"]
                vertices = {}
                for point in points:
                    if point not in vertices:
                        u, v = project(*point[:2])
                        vertices[point] = struct.pack(
                            "<hhH",
                            round((u - x) * 8192),
                            round((v - y) * 8192),
                            round(point[2] * 20),
                        )
                tile.extend(
                    struct.pack("<If", len(points), min(p[2] for p in vertices))
                )
                tile.extend(b"".join(vertices[p] for p in points))
                count += 1
        print(path, count, flush=True)
    output.mkdir(exist_ok=True, parents=True)
    catalog = {}
    for key, raw in sorted(tiles.items()):
        packed = gzip.compress(raw, compresslevel=6, mtime=0)
        name = hashlib.sha256(packed).hexdigest()[:16]
        (output / f"{name}.bin").write_bytes(packed)
        catalog[key] = name
    (output / "index.json").write_text(json.dumps(catalog, sort_keys=True) + "\n")
    print(count, "solids in", len(tiles), "tiles")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sheets", nargs="+", type=Path)
    parser.add_argument("--bbox", type=float, nargs=4, action="append", required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    build(args.sheets, args.out, args.bbox)
