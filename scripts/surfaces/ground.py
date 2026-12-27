"""Read land cover and cut it into triangles small enough to follow the terrain."""

from collections import defaultdict

import build
import numpy as np
import shapely as geo
from shapely.affinity import affine_transform

COVER = {
    "specchio_acqua": "lake",
    "giardino": "grass",
    "campo_prato_pascolo": "grass",
    "altro_humus": "grass",
    "bosco_fitto": "grass",
    "altro_bosco": "grass",
    "spartitraffico": "island",
}


def parcels(key, cache, frame, extent):
    """Use the same WFS windows as the z14 road pack, before MVT simplification."""
    result = defaultdict(list)
    for _, features in build.ticino([key], cache, COVER):
        for kind, feature in features:
            g = affine_transform(feature, frame)
            if not g.intersects(extent):
                continue
            if not g.is_valid:
                g = geo.make_valid(g)
            result[kind].extend(build.polygons(g.intersection(extent)))
    return {
        kind: geo.union_all(parts, grid_size=0.01).simplify(0.08)
        for kind, parts in result.items()
    }


def triangles(shape, extent, step=16):
    """Cut first to bound the span of every terrain triangle, even on large plazas."""
    # Split the whole survey into strips before cutting the individual tiles.
    # Intersecting every cell with the entire city is quadratic in coverage.
    x0, z0, x1, z1 = extent.bounds
    x, z = np.arange(x0, x1, step), np.arange(z0, z1, step)
    strips = geo.intersection(geo.box(x, z0, x + step, z1), shape)
    rows = geo.box(x0, z, x1, z + step)
    sections = geo.intersection(strips[:, None], rows).ravel()
    pieces = geo.get_parts(geo.constrained_delaunay_triangles(sections))
    return geo.get_coordinates(pieces).reshape(-1, 4, 2)[:, :3]
