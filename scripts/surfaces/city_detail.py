"""Insert a high resolution local street survey into the regional road mesh.

The camera path is not a navigable route here. It defines the coverage of
the survey. The graph, draping, terrain and tile boundaries stay regional.
"""

import gzip
import json
from collections import defaultdict

import numpy as np
import shapely as geo
from city import TILE
from scipy.spatial import cKDTree

# These hang from wires, float or stand on a lower quay the region lacks.
ELSEWHERE = {"boat", "guard", "mooring", "pendant", "ship"}
DOCKS = ("pontoon", "gangway", "landing")


def read(city, directory):
    if directory is None:
        return None
    info = json.loads((directory / "street.json").read_bytes())
    u, v, world, datum = info["frame"]
    offset = (
        np.array(
            [
                (u - 0.5) * 2 * np.pi - np.deg2rad(city.lon),
                (v - 0.5) * 2 * np.pi + city.origin,
            ]
        )
        * city.scale
    )
    scale = city.scale * 2 * np.pi / world
    route = np.array(info["route"])
    path = route[:, [0, 2]] * scale + offset
    if not geo.LineString(path).intersects(
        geo.box(*([-city.radius] * 2 + [city.radius] * 2))
    ):
        return None

    # Recover surveyed surfaces before clipping. Leaves follow the triangles.
    data = np.frombuffer(
        gzip.decompress((directory / "street.bin").read_bytes()),
        "<f4",
        5 * sum(info["meshes"].values()),
    ).reshape(-1, 5)
    shapes = {}
    start = 0
    for key, count in info["meshes"].items():
        if key in ("asphalt", "white", "yellow", "timber"):
            xy = data[start : start + count, ::2][:, :2].astype(float) * scale + offset
            triangles = geo.polygons(xy.reshape(-1, 3, 2))
            shapes[key] = recover(triangles, key == "asphalt")
        start += count

    def world_site(x, z):
        return offset + np.array([x, z]) * scale

    props = []
    for kind, x, _, z, angle, *size in info["props"]:
        if kind == "pole":
            # Street lamps carry their own arm here instead of a wire.
            kind, size = "lamp", ()
        if kind not in ELSEWHERE:
            props.append((kind, world_site(x, z), angle, size[0] if size else 1))
    for x, _, z, height, *_ in info["trees"]:
        props.append(("tree", world_site(x, z), 0, height))
    props += docks(shapes["timber"])

    return Detail(path, route[:, 1] + datum, shapes, props)


def docks(decks):
    """Jetties as models with planks: broad landings and narrow gangways."""

    def wider(shape, width):
        return shape.buffer(-width / 2).buffer(width / 2, join_style="mitre")

    broad = wider(decks, 2.1)
    narrow = wider(decks.difference(broad.buffer(0.1)), 0.7)
    for kind, shape in (("landing", broad), ("gangway", narrow)):
        for part in geo.get_parts(shape):
            corners = geo.get_coordinates(part.minimum_rotated_rectangle)
            sides = np.diff(corners[:3], axis=0)
            length, width = sorted(np.hypot(*sides.T), reverse=True)
            # The boardwalk is part of the promenade.
            if 2.4 < length < 30 and part.area > 0.4 * length * width:
                along = max(sides, key=np.linalg.norm)
                middle = corners[:4].mean(axis=0)
                yield kind, middle, np.arctan2(*along), length


def recover(triangles, asphalt):
    shape = geo.union_all(triangles[geo.area(triangles) > 1e-6], grid_size=0.002)
    if asphalt:
        # Float32 triangles use different subdivisions at neighbouring
        # scan strips. A millimetre-wide slit would extrude two full kerbs
        # across the road. Close sub-pixel gaps *before* simplifying. Never
        # close holes in lettering or bridge the gap between two paint lines.
        shape = shape.buffer(0.015, quad_segs=2).buffer(-0.015, quad_segs=2)
    return shape.simplify(0.008)


class Detail:
    def __init__(self, path, heights, shapes, props):
        self.path = path
        self.heights = heights
        center = geo.LineString(path)
        self.area = center.buffer(11, quad_segs=4, cap_style="flat")
        self.street = shapes["asphalt"].intersection(self.area)
        self.walk = center.buffer(23, quad_segs=4, cap_style="flat")
        geo.prepare(self.walk)
        # The quay curves away from the road and back again. Keep entire
        # surveyed railing runs, including the gaps at landing stages.
        self.rails = geo.STRtree([geo.Point(p) for k, p, *_ in props if k == "rail"])
        self.paint = {k: shapes[k].intersection(self.area) for k in ("white", "yellow")}
        self.props = defaultdict(list)
        for key, point, angle, size in props:
            if key in ("rail", "hall", *DOCKS) or geo.contains_xy(self.walk, *point):
                self.props[tuple(np.floor(point / TILE).astype(int))].append(
                    (key, point, angle, size)
                )

    def replaces(self, key, x, z):
        if key == "balcony":
            return False
        if geo.contains_xy(self.walk, x, z):
            return True
        return key == "rail" and bool(
            self.rails.query(geo.Point(x, z), predicate="dwithin", distance=2.5).size
        )

    def fit(self, roads):
        ids = roads.index.query(self.area, predicate="intersects")
        if not len(ids):
            raise ValueError("The detailed survey does not overlap any roads")
        clipped = geo.difference(roads.asphalt[ids], self.area)
        # Keep connections to side streets which pass outside the surveyed
        # asphalt. Avoid a hole if the new graph has an additional side road.
        joins = geo.intersection(roads.lines[ids], self.area)
        extra = geo.union_all(geo.buffer(joins, 1.35, quad_segs=3)).difference(
            self.street
        )
        clipped[0] = geo.union_all([clipped[0], self.street, extra], grid_size=0.002)
        roads.asphalt[ids] = clipped
        roads.verge[ids[0]] = roads.verge[ids[0]].union(
            self.street.buffer(2, quad_segs=2)
        )
        roads.index = geo.STRtree(roads.asphalt)
        terrain = roads.terrain
        lo = (
            np.floor((self.path.min(axis=0) + terrain.radius - 30) / terrain.step)
            .astype(int)
            .clip(0, len(terrain.grid))
        )
        hi = (
            np.ceil((self.path.max(axis=0) + terrain.radius + 30) / terrain.step)
            .astype(int)
            .clip(0, len(terrain.grid))
        )
        j, i = np.mgrid[lo[1] : hi[1], lo[0] : hi[0]]
        points = np.stack([i, j], axis=-1) * terrain.step - terrain.radius
        dist, k = cKDTree(self.path).query(points)
        w = np.clip((25 - dist) / 17, 0, 1)
        terrain.grid[j, i] += w * (self.heights[k] - terrain.datum - terrain.grid[j, i])

    def replace(self, tile, layers):
        if not self.area.intersects(tile):
            return
        for key, paint in self.paint.items():
            layers[key] = (
                layers[key].difference(self.area).union(paint.intersection(tile))
            )

    def emit(self, i, j, level, paved, scenery, prop):
        for key, point, angle, size in self.props.get((i, j), ()):
            p = geo.Point(point)
            gap = p.distance(paved)
            if key not in ("drain", "pontoon") and gap < (
                1.01 if key == "tree" else 0.15
            ):
                continue
            if (
                key == "tree"
                and scenery.solids.query(p, predicate="dwithin", distance=0.65).size
            ):
                continue
            y = level(point[None, :])[0]
            if key == "drain":
                y += 0.02
            elif key in DOCKS:
                # Float on the local lake datum. The nearest road or coarse
                # bank can be metres above the water surface.
                k = scenery.water.nearest(p)
                if k is None or p.distance(scenery.water.geometries[k]) > 2:
                    continue
                y = scenery.surface(k, point[None, :], level)[0] + (
                    1.0 if key == "pontoon" else 0.62
                )
            else:
                # Surveyed promenades can run several metres past the kerb.
                # Height from road distance alone buries grates and benches.
                walk = scenery.walk_surface([p], np.array([gap]))[0]
                y += 0.13 if walk else -0.05
            prop(key, point[0], y, point[1], angle, size)
