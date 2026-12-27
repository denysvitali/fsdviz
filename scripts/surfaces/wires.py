"""Stage public transport contact wires and supports for offline compilation.

    python scripts/surfaces/wires.py --out "$CACHE/survey" @zurich

The optional --source directory holds the original fahrleitungen_*.geojson
WFS layers. Only the CLI accesses the city service. The normalised sidecar
contains WGS84 positions and heights in metres above the local road.
"""

import argparse
import json
from itertools import pairwise
from pathlib import Path

import numpy as np
import requests
import shapely as geo
from city import select
from network import carriageway
from pyproj import Transformer
from road_survey import write
from scipy.spatial import cKDTree
from traction import Wire

VBZ = "https://www.ogd.stadt-zuerich.ch/wfs/geoportal/VBZ_Infrastruktur_OGD"
CREDIT = "Stadt Zürich, Verkehrsbetriebe Zürich, VBZ-Infrastruktur OGD (CC0)"


def layer(name, source, session):
    name = "fahrleitungen_" + name
    if source is not None:
        data = json.loads((source / f"{name}.geojson").read_bytes())
    else:
        response = session.get(
            VBZ,
            params={
                "SERVICE": "WFS",
                "VERSION": "1.1.0",
                "REQUEST": "GetFeature",
                "TYPENAME": name,
                "SRSNAME": "EPSG:4326",
                "OUTPUTFORMAT": "application/vnd.geo+json",
            },
            timeout=120,
        )
        response.raise_for_status()
        data = response.json()
    for f in sorted(data["features"], key=lambda feature: feature["id"]):
        if f["geometry"]:
            for part in f["geometry"]["coordinates"]:
                yield part, f["properties"]


def vbz(source, session):
    """Use surveyed suspension heights to put both networks on the road datum."""
    grid = Transformer.from_crs(4326, 2056, always_xy=True)
    anchors = []
    for pt, tags in layer("fahrdrahtaufhaen", source, session):
        h = tags.get("hoehesok") or 0
        road = (tags.get("hoehemuem") or 0) - h
        if 4 <= h <= 7 and 350 <= road <= 900:
            anchors.append([*grid.transform(*pt), h, road])
    if not anchors:
        raise ValueError("No usable VBZ suspension heights")
    xy = np.asarray(anchors)
    index = cKDTree(xy[:, :2])
    for kind, start, end in [
        ("fahrdraht", None, None),
        ("tragwerk_linie", "hoeheanfang", "hoeheende"),
        ("ausleger", "ankerhoehe", "auslegerhoehe"),
    ]:
        for path, tags in layer(kind, source, session):
            if len(path) < 2:
                continue
            ends = np.array([path[0], path[-1]])
            dist, ids = index.query(np.column_stack(grid.transform(*ends.T)))
            if kind == "fahrdraht":
                # A surveyed contact line can lack a surveyed hanger.
                # Keep its exact path with the same fallback as OSM trams.
                a, b = np.where(dist < 2, xy[ids, 2], 5.5)
            else:
                a, b = np.array([tags.get(start) or 0, tags.get(end) or 0]) - xy[ids, 3]
                if max(dist) > 35 or not (4 <= a <= 16 and 4 <= b <= 16):
                    continue
            yield (
                geo.LineString(path),
                {
                    "contact": kind == "fahrdraht",
                    "height": round(float(a), 2),
                    "end": round(float(b), 2),
                },
            )
    for pt, tags in layer("mast", source, session):
        height = (tags.get("hoehemastok") or 0) - (tags.get("hoehemastuk") or 0)
        if 4 <= height <= 18:
            yield geo.Point(pt), {"height": round(height, 2)}


def stage(cities, folder, source=None):
    if not cities or any((c.group or c.id) != "zurich" for c in cities):
        raise ValueError("VBZ covers the Zurich group")
    areas = geo.STRtree([geo.box(*city.bounds(3)) for city in cities])
    records = [[] for _ in cities]
    with requests.Session() as session:
        for shape, props in vbz(source, session):
            for i in areas.query(shape, predicate="intersects"):
                records[i].append(
                    {
                        "type": "Feature",
                        "geometry": geo.geometry.mapping(shape),
                        "properties": props,
                    }
                )
    for city, features in zip(cities, records, strict=True):
        path = write(folder, f"{city.id}.wires", CREDIT, features)
        print(path, len(features), flush=True)


def trolley_pairs(edges, lines):
    """Two contact wires above each explicitly wired direction of travel."""
    for edge, line in zip(edges, lines, strict=True):
        if not any(edge.trolley) or edge.bridge or edge.junction == "roundabout":
            continue
        near, far = carriageway(edge)
        width = (far - near) / edge.lanes
        if not 2.2 <= width <= 4.4 or line.length < 4:
            continue
        for side, wired in enumerate(edge.trolley):
            # On broad roads with turn bays the path of the trolley may
            # differ considerably from the kerb lane. Require a bus lane.
            if not wired or (edge.lanes > 2 and not edge.bus[side]):
                continue
            center = far - width / 2 if side else near + width / 2
            if side and edge.oneway and edge.bus[0] and not edge.bus[1]:
                center = near + width / 2
            for delta in (-0.28, 0.28):
                for path in geo.get_parts(geo.offset_curve(line, center + delta)):
                    if path.length > 0.1:
                        yield path


class Overlay:
    def __init__(self, wires, masts, trolley):
        self.wires = wires
        self.lines = geo.STRtree([w.line for w in wires])
        self.contacts = geo.STRtree([w.line for w in wires if w.contact])
        self.masts = geo.STRtree([p for p, _ in masts])
        self.heights = [h for _, h in masts]
        self.trolley = geo.STRtree(trolley)

    def missing(self, line):
        """Suppress OSM estimates along surveyed runs, not at crossings."""
        ids = self.contacts.query(line, predicate="dwithin", distance=3)
        if not len(ids):
            return line
        nearby = self.contacts.geometries[ids]
        # Compare each contact with the nearby tangent, also on curves.
        xy = geo.get_coordinates(nearby).reshape(-1, 2, 2)
        station = geo.line_locate_point(line, geo.centroid(nearby))
        probes = np.clip(station[:, None] + [-1, 1], 0, line.length)
        along = geo.get_coordinates(geo.line_interpolate_point(line, probes))
        a = xy[:, 1] - xy[:, 0]
        b = along[1::2] - along[::2]
        norm = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1)
        parallel = nearby[np.abs((a * b).sum(axis=1)) > 0.8 * norm]
        if not len(parallel):
            return line
        return line.difference(geo.union_all(geo.buffer(parallel, 3, quad_segs=2)))

    def spans(self, zone):
        for i in sorted(self.lines.query(zone)):
            segment = self.wires[i].clip(zone)
            if segment is not None:
                yield segment

    def poles(self, zone, paved, scenery):
        lo, top, hi, bottom = zone.bounds
        for i in sorted(self.masts.query(zone)):
            p = self.masts.geometries[i]
            if not (lo <= p.x < hi and top <= p.y < bottom):
                continue
            # A measured mast can fall on a widened model carriageway.
            if paved.distance(p) < 0.36 or scenery.has_lamp(p.coords[0], distance=0.55):
                continue
            if any(
                len(index.query(p, predicate="dwithin", distance=0.2))
                for index in (scenery.water, scenery.solids)
            ):
                continue
            yield p, self.heights[i]


def read(city, folder, edges, lines):
    """Use optional local surveys. Never make a network request at build time."""
    runs, poles = [], []
    path = folder / f"{city.id}.wires.geojson" if folder else None
    if path and path.exists():
        for feature in json.loads(path.read_bytes())["features"]:
            shape = feature["geometry"]
            tags = feature["properties"]
            h = tags["height"]
            if shape["type"] == "Point":
                if 4 <= h <= 18:
                    poles.append((geo.Point(city.project(*shape["coordinates"])), h))
                continue
            is_contact = tags["contact"]
            high = 7 if is_contact else 16
            if not (4 <= h <= high and 4 <= tags["end"] <= high):
                continue
            xy = np.column_stack(city.project(*np.asarray(shape["coordinates"]).T))
            length = np.linalg.norm(np.diff(xy, axis=0), axis=1)
            distance = np.r_[0, length.cumsum()]
            if not 0.1 <= distance[-1] <= 90:
                continue
            y = h + (tags["end"] - h) * distance / distance[-1]
            for i, (a, b) in enumerate(pairwise(xy)):
                if length[i] > 0.1:
                    runs.append(
                        Wire(geo.LineString([a, b]), y[i], y[i + 1], is_contact)
                    )
    return Overlay(runs, poles, list(trolley_pairs(edges, lines)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--source", type=Path)
    parser.add_argument("cities", nargs="+")
    args = parser.parse_args()
    stage(select(args.cities), args.out, args.source)


if __name__ == "__main__":
    main()
