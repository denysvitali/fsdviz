"""Stage municipal tree inventories as lon,lat,height CSV files for canopy.py."""

import argparse
import csv
import io
import json
from itertools import accumulate
from pathlib import Path

import lombardy
import requests
from city import select


def export(url, source, **params):
    if source:
        return source.read_bytes()
    response = requests.get(url, params=params, timeout=(15, 90))
    response.raise_for_status()
    return response.content


def paris(city, source):
    """Ville de Paris, DEVE, Arbres. Coordinates in this export are latitude first."""
    west, south, east, north = city.bounds(50)
    data = export(
        "https://opendata.paris.fr/api/explore/v2.1/catalog/datasets/les-arbres/exports/csv",
        source,
        select="idbase,geo_point_2d,hauteurenm",
        where=f"in_bbox(geo_point_2d, {south:.7f}, {west:.7f}, {north:.7f}, {east:.7f})",
    )
    for row in csv.DictReader(io.StringIO(data.decode("utf-8-sig")), delimiter=";"):
        if row["geo_point_2d"]:
            lat, lon = map(float, row["geo_point_2d"].split(","))
            yield lon, lat, float(row["hauteurenm"] or 0)


def vienna(_city, source):
    """City of Vienna via Vienna Living Map. V3 heights are estimated metres."""
    data = json.loads(export("https://viennalivingmap.com/data/trees.json", source))
    if data.get("v") != 3 or any(len(data[k]) != data["n"] for k in ("x", "y", "h")):
        raise ValueError("Unsupported Vienna tree export")
    # Accumulate the entire delta stream before applying a spatial filter.
    for x, y, h in zip(
        accumulate(data["x"]), accumulate(data["y"]), data["h"], strict=True
    ):
        yield x / 100000, y / 100000, float(h or 0)


def como(city, source):
    """Regione Lombardia DBGT class 060403, individually surveyed trees."""
    for feature in lombardy.features(city, lombardy.VEGETATION, 43, "OBJECTID", source):
        point = feature["geometry"]
        if point and point["type"] == "Point":
            lon, lat = point["coordinates"][:2]
            yield lon, lat, 0


SOURCES = {"paris": paris, "vienna": vienna, "como": como}


def stage(city, folder, source=None):
    """Clip to the compiler apron and preserve unknown heights for later filling."""
    west, south, east, north = city.bounds(12)
    stems = {}
    for lon, lat, h in SOURCES[city.id](city, source):
        if west <= lon <= east and south <= lat <= north:
            key = round(lon, 7), round(lat, 7)
            stems[key] = max(stems.get(key, 0), h if 0 < h <= 60 else 0)
    if not stems:
        raise ValueError(f"No matching trees in {city.id}")
    folder.mkdir(exist_ok=True, parents=True)
    path = folder / f"{city.id}.csv"
    temp = path.with_suffix(".csv.tmp")
    with temp.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("lon", "lat", "height"))
        for (x, y), h in sorted(stems.items()):
            writer.writerow((x, y, f"{h:g}" if h else ""))
    temp.replace(path)
    print(
        f"{city.id}: {len(stems)} tree sites, {sum(bool(h) for h in stems.values())} heights"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("city", choices=SOURCES)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--source", type=Path, help="Saved raw municipal export")
    args = parser.parse_args()
    stage(select([args.city])[0], args.out, args.source)
