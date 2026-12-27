"""Cut height-matched terrain, paving and exposed quay walls from land cover."""

from collections import defaultdict

import build
import numpy as np
import shapely as geo
from scipy import ndimage
from scipy.spatial import cKDTree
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


class Elevation:
    """Match the driving surface exactly at the kerb and blend into the LiDAR DTM."""

    def __init__(self, grid, start, scale, origin, route, heights):
        self.cells = ndimage.gaussian_filter(grid[::4, ::4], 1.3) - origin
        self.start = start
        self.scale = scale / 4
        self.near = cKDTree(route)
        self.heights = heights

    def __call__(self, xy):
        xy = np.asarray(xy)
        ij = (xy - self.start) * self.scale
        natural = ndimage.map_coordinates(
            self.cells, ij[..., ::-1].T, order=1, mode="nearest"
        )
        dist, i = self.near.query(xy)
        a = np.clip((dist - 14) / 26, 0, 1)
        return self.heights[i] + (natural - self.heights[i]) * a * a * (3 - 2 * a)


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


def mesh(meshes, material, points, height, repeat):
    verts = np.column_stack((points[:, 0], height, points[:, 1], points / repeat))
    meshes.setdefault(material, []).append(verts.astype("<f4").tobytes())


def sides(meshes, kind, lines, level, top, bottom):
    """Fill all exposed vertical faces, including the islands in the lake."""
    points, indices = geo.get_coordinates(geo.segmentize(lines, 3.0), return_index=True)
    if len(points) < 2:
        return
    y = level(points)
    start = np.where(indices[1:] == indices[:-1])[0]
    pairs = np.stack([start, start + 1], axis=-1)
    order = pairs[:, [0, 1, 0, 1, 1, 0]].ravel()
    rise = np.tile([top, top, bottom, top, bottom, bottom], len(pairs))
    mesh(meshes, kind, points[order], y[order] + rise, 3)


def publish(meshes, extent, lake, grass, asphalt, extensions, level):
    """All layers share boundaries. No floating pavement above the water or road."""
    land = extent.difference(lake)
    grass = grass.intersection(land).difference(asphalt)
    paving = land.difference(asphalt).difference(grass)
    for name, polygon, offset, repeat in [
        ("paving", paving, 0.145, 3),
        ("grass", grass, 0.145, 5),
        ("asphalt", extensions, 0, 7),
    ]:
        points = triangles(polygon, extent).reshape(-1, 2)
        mesh(meshes, name, points, level(points) + offset, repeat)
    sides(meshes, "stone", geo.get_parts(lake.boundary), level, 0.145, -4)
    kerb = extensions.boundary.intersection(asphalt.boundary)
    sides(meshes, "stone", geo.get_parts(kerb), level, 0.145, -0.1)
