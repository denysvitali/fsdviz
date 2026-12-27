"""Plan a regional street build on globally aligned 2 × 2 z14 blocks.

Use the resulting JSON with --config FILE @group in network_extract.py and
streets.py. A footprint selects whole blocks. Adjacent compiler squares
overlap for camera motion, while each live tile has exactly one owner.
"""

import argparse
import json
import math
import re
import tempfile
from pathlib import Path

import numpy as np
import shapely as geo
from city import RADIUS, TILE, Z14, City


def area(bbox, footprint):
    shape = None
    if bbox is not None:
        w, s, e, n = bbox
        if not (-180 <= w < e <= 180 and -84 <= s < n <= 84):
            raise ValueError("Expected west south east north in WGS84")
        shape = geo.box(w, s, e, n)
    if footprint is not None:
        geometry = geo.from_geojson(footprint.read_bytes())
        parts = geo.get_parts(geometry)
        if not all(
            isinstance(p, (geo.Polygon, geo.MultiPolygon)) and p.is_valid for p in parts
        ):
            raise ValueError("Expected valid GeoJSON polygons in WGS84")
        mask = geo.union_all(parts)
        if not geo.box(-180, -84, 180, 84).covers(mask):
            raise ValueError("Footprint outside WGS84 Mercator coverage")
        shape = mask if shape is None else shape.intersection(mask)
    if shape is None or not shape.area:
        raise ValueError("Supply a nonempty --bbox or --footprint")
    return shape


def lon(x):
    return x * 360 / Z14 - 180


def lat(y):
    return math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / Z14))))


def shards(group, name, country, shape):
    if not re.fullmatch("[A-Z]{2}", country) or not name.strip():
        raise ValueError("Specify a two-letter country code and a nonempty name")
    w, s, e, n = shape.bounds

    def row(latitude):
        return (1 - math.asinh(math.tan(math.radians(latitude))) / math.pi) * Z14 / 2

    # Scan one row at a time. Intersect in WGS84 to preserve exact polygon
    # edges, including holes and shared boundaries with zero area.
    start = 2 * math.floor((w + 180) * Z14 / 720)
    end = 2 * math.ceil((e + 180) * Z14 / 720)
    xs = np.arange(start, end, 2)
    geo.prepare(shape)
    for y in range(2 * math.floor(row(n) / 2), 2 * math.ceil(row(s) / 2), 2):
        boxes = geo.box(lon(xs), lat(y + 2), lon(xs + 2), lat(y))
        selected = geo.covers(shape, boxes)
        border = ~selected & geo.intersects(shape, boxes)
        selected[border] = geo.relate_pattern(shape, boxes[border], "2********")
        latitude = lat(y + 1)
        side = 2 * math.pi * RADIUS * math.cos(math.radians(latitude)) / Z14
        radius = math.ceil(side / TILE + 1) * TILE
        for x in xs[selected].tolist():
            yield City(
                f"{group}-{x}-{y}",
                name,
                country,
                latitude,
                lon(x + 1),
                radius,
                core=[x, y, x + 2, y + 2],
                group=group,
            )


def write(path, places):
    path.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        pending = Path(tmp) / path.name
        count = 0
        with pending.open("w", encoding="utf8") as stream:
            for place in places:
                stream.write(",\n" if count else "[\n")
                json.dump(place.metadata(), stream, ensure_ascii=False)
                count += 1
            stream.write("\n]\n")
        if not count:
            raise ValueError("No blocks selected")
        pending.replace(path)
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--group", required=True)
    parser.add_argument("--country", required=True)
    parser.add_argument("--name", help="Display label for this region")
    parser.add_argument(
        "--bbox", type=float, nargs=4, metavar=("WEST", "SOUTH", "EAST", "NORTH")
    )
    parser.add_argument("--footprint", type=Path, help="WGS84 GeoJSON polygon(s)")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    name = args.name or args.group.replace("-", " ").title()
    try:
        shape = area(args.bbox, args.footprint)
        count = write(args.out, shards(args.group, name, args.country, shape))
    except (ValueError, OSError, geo.errors.GEOSException) as error:
        parser.error(str(error))
    print(
        f"{count} shards, {count * 4} live tiles. Use --config {args.out} @{args.group}"
    )


if __name__ == "__main__":
    main()
