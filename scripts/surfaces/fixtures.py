"""Fit mapped OpenStreetMap amenities to a surveyed street, offline."""

from dataclasses import dataclass, field

import build
import numpy as np
import osmium
import shapely as geo


@dataclass
class Features:
    stops: list = field(default_factory=list)
    trees: list = field(default_factory=list)
    furniture: list = field(default_factory=list)
    parks: list = field(default_factory=list)
    piers: list = field(default_factory=list)


def read(path, route, local):
    result = Features()
    scale, _, _, _, dx, dz = local
    scope = route.buffer(46)
    geo.prepare(scope)

    def position(location):
        x, y = build.TO_MERCATOR.transform(location.lon, location.lat)
        return np.array([x * scale + dx, -y * scale + dz])

    for feature in osmium.FileProcessor(path).with_locations():
        tags = feature.tags
        if feature.is_node():
            if not tags:
                continue
            point = position(feature.location)
            if not geo.contains_xy(scope, *point):
                continue
            if tags.get("natural") == "tree":
                result.trees.append(point)
            if tags.get("highway") == "bus_stop":
                result.stops.append((point, tags.get("shelter") == "yes"))
            kind = {
                "bench": "bench",
                "waste_basket": "bin",
                "bicycle_parking": "rack",
                "drinking_water": "tap",
            }.get(tags.get("amenity"))
            if kind:
                result.furniture.append((kind, point, 1))
        elif feature.is_way():
            pier = tags.get("man_made") == "pier"
            park = tags.get("leisure") == "park"
            building = tags.get("building")
            fountain = tags.get("amenity") == "fountain"
            if not (park or pier or fountain or building in ("kiosk", "roof")):
                continue
            if any(not n.location.valid() for n in feature.nodes):
                continue
            xy = np.array([position(n.location) for n in feature.nodes])
            if not len(xy) or not geo.contains_xy(scope, *xy.mean(axis=0)):
                continue
            if pier and len(xy) == 2:
                result.piers.append(xy)
            if not feature.is_closed() or len(xy) < 4:
                continue
            area = geo.Polygon(xy)
            if park:
                result.parks.append(area.buffer(0))
            if fountain:
                result.furniture.append(
                    (
                        "fountain",
                        np.array(area.centroid.coords[0]),
                        np.sqrt(area.area / np.pi),
                    )
                )
            if building in ("kiosk", "roof"):
                result.furniture.append(
                    ("pierhouse", np.array(area.centroid.coords[0]), 1)
                )
    return result


def place(survey, props, p, n, edges, level, lake, asphalt, stems):
    """Drop conflicting objects. Never put a misregistered bus stop in a lane."""
    blocked = asphalt.buffer(0.08).union(lake)
    trees = geo.MultiPoint(np.array(stems)[:, :2])
    occupied = []
    geo.prepare(blocked)

    def add(kind, spot, angle, size=1, altitude=None):
        if altitude is None:
            altitude = level(np.array([spot]))[0] + 0.145
        x, z = spot
        props.append(
            [
                kind,
                round(x, 3),
                round(altitude, 3),
                round(z, 3),
                round(angle, 5),
                round(size, 3),
            ]
        )

    def plane(xy):
        i = np.argmin(np.sum((p - xy) ** 2, axis=1))
        return i, np.arctan2(-n[i, 1], n[i, 0])

    for a, b in survey.piers:
        dx, dz = b - a
        add("pontoon", (a + b) * 0.5, np.arctan2(dx, dz), np.linalg.norm(b - a), -0.48)
    for location, shelter in survey.stops:
        i, angle = plane(location)
        side = np.sign(n[i] @ (location - p[i]))
        if abs(n[i] @ (location - p[i])) > 14:
            continue
        if side < 0:
            angle += np.pi
        direction = n[i] * side
        along = direction[::-1] * [1, -1]
        edge = p[i] + n[i] * edges[i, int(side > 0)]
        for shift in [0, 1, -1, 2, -2, 3, -3, 4, -4]:
            center = edge + along * shift + direction * (2.45 if shelter else 0.9)
            half = 2.7 if shelter else 0.2
            rect = geo.LineString(
                [center + along * half, center - along * half]
            ).buffer(1 if shelter else 0.24)
            if rect.intersects(blocked) or trees.distance(rect) < 0.25:
                continue
            add("shelter" if shelter else "stop", center, angle)
            occupied.append(rect)
            break

    for kind, location, size in survey.furniture:
        i, angle = plane(location)
        if kind == "pierhouse":
            for a, b in survey.piers:
                if np.linalg.norm(location - a) < 10:
                    angle = np.arctan2(*(b - a))
                    break
            add(kind, location, angle, 1.24 if location[0] < 190 else 0.85)
            continue
        if kind == "bench" and n[i] @ (location - p[i]) > 8:
            angle += np.pi
        if kind == "fountain":
            add(kind, location, angle, size)
            continue
        radius = {"bench": 0.72, "rack": 1.2}.get(kind, 0.28)
        point = geo.Point(location)
        if (
            geo.contains_xy(blocked, *location)
            or trees.distance(point) < radius + 0.32
            or any(obj.distance(point) < radius for obj in occupied)
        ):
            continue
        add(kind, location, angle)
