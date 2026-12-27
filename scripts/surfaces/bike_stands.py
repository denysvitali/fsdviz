"""Fit rows of five U-shaped stands inside mapped bicycle parking areas."""

import numpy as np
import shapely as geo


def rows(points, capacity):
    shape = geo.Polygon(points)
    if not shape.is_valid or not 3 <= shape.area <= 150:
        return
    rectangle = shape.minimum_rotated_rectangle
    if shape.area < 0.84 * rectangle.area:
        return
    axes = np.diff(geo.get_coordinates(rectangle)[:3], axis=0)
    lengths = np.linalg.norm(axes, axis=1)
    length, depth = max(lengths), min(lengths)
    if length < 2.8 or not 1.1 <= depth <= 4.5:
        return
    count = max(1, int(length // 3.2))
    if capacity and capacity.isdecimal():
        count = min(count, (min(int(capacity), 100) + 4) // 10)
    direction = axes[lengths.argmax()] / length
    mid = geo.get_coordinates(rectangle.centroid)[0]
    for i in range(count):
        center = mid + ((i + 0.5) / count - 0.5) * length * direction
        row = geo.LineString([center - 1.3 * direction, center + 1.3 * direction])
        if shape.covers(row.buffer(0.5, cap_style="flat")):
            yield row


def emit(scene, bounds, tile, roads, level, prop):
    x0, z0, x1, z1 = bounds
    for i in sorted(scene.stands.query(tile)):
        row = scene.stands.geometries[i]
        x, z = row.centroid.coords[0]
        if not (x0 <= x < x1 and z0 <= z < z1):
            continue
        # A midpoint clearance circle rejects valid narrow pavements.
        # Check the full oriented footprint including the ends instead.
        if roads.is_empty or row.distance(roads) < 0.62:
            continue
        if any(
            len(index.query(row, predicate="dwithin", distance=0.62))
            for index in (scene.water, scene.solids)
        ):
            continue
        if any(
            scene.objects[j][1] == "rack"
            for j in scene.points.query(row, predicate="dwithin", distance=1.5)
        ):
            continue
        distance = row.centroid.distance(roads)
        if not scene.walk_surface(geo.points([[x, z]]), np.array([distance]))[0]:
            continue
        dx, dz = np.diff(geo.get_coordinates(row), axis=0)[0]
        prop("rack", x, level(np.array([[x, z]]))[0] + 0.13, z, np.arctan2(dx, dz), 1)
