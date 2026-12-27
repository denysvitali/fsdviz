"""Project the same measured streets into the car renderer's z14 tile grid.

The car already has geometry, road-slope and lighting passes. Supply small
vector inputs for them, keeping paint polygons intact until after the car
can mask them with its own lane observations. No simulated traffic.
"""

from collections import defaultdict
from math import pi

import mapbox_vector_tile as mvt
import numpy as np
import shapely as geo
import zstandard

# About 13 mm in central Europe, well below the width of a painted line.
EXTENT = 1 << 17
Z = 1 << 14
COURTS = ("court_green", "court_red", "court_white")
PAINT = ("white", "yellow", "red")
COVER = ("park", "grass", "wood", "paving")
FITTINGS = ("post", "bench", "rail", "rack")


def tiles(city):
    """Cover the owned core or entire compiler square, X east, Y south."""
    side = city.scale * 2 * pi / Z
    at = Z * np.array([pi + np.deg2rad(city.lon), pi - city.origin]) / (2 * pi)
    if city.core is not None:
        lo, hi = city.core[:2], city.core[2:]
    else:
        lo = np.floor(at - city.radius / side).astype(int)
        hi = np.ceil(at + city.radius / side).astype(int)
    for y in range(lo[1], hi[1]):
        for x in range(lo[0], hi[0]):
            west, north = ([x, y] - at) * side
            yield int(x), int(y), (west, north, west + side, north + side)


def building(block):
    tags = {
        "height": round(float(block.height + block.pitch), 1),
        "num_floors": int(block.floors),
        "roof_shape": block.roof,
        "roof_color": block.colour
        or {
            "roof": "#9c634b",
            "roof_slate": "#514f55",
            "roof_green": "#697b54",
            "roof_metal": "#96969a",
        }[block.material],
    }
    if block.bottom:
        tags["min_height"] = round(float(block.bottom), 1)
    if block.pitch:
        tags["roof_height"] = round(float(block.pitch), 1)
    if block.across:
        tags["roof_orientation"] = "across"
    if block.style == "glass":
        tags["class"] = "office"
        tags["facade_material"] = "glass"
    elif block.residential:
        tags["class"] = "apartments" if block.floors > 3 else "house"
    elif block.shop:
        tags["class"] = "retail"
    elif block.style == "office":
        tags["class"] = "office"
    return tags


def polygons(shape):
    for part in geo.get_parts(shape):
        if part.geom_type == "Polygon" and part.area > 0.001:
            yield part
        elif part.geom_type in ("GeometryCollection", "MultiPolygon"):
            yield from polygons(part)


def encode(layers, bounds):
    data = mvt.encode(
        [{"name": k, "features": v} for k, v in layers.items() if v],
        default_options={
            "quantize_bounds": bounds,
            "extents": EXTENT,
            "y_coord_down": True,
            "on_invalid_geometry": mvt.encoder.on_invalid_geometry_make_valid,
        },
    )
    return zstandard.ZstdCompressor(level=9, write_checksum=True).compress(data)


class Live:
    def __init__(self, city, roads, scenery):
        self.city = city
        self.roads = roads
        self.scenery = scenery
        self.shapes = defaultdict(list)
        self.points = []
        self.info = []
        self.fittings = []
        self.wires = []
        for point, zebra, island, signals, yellow in roads.crossings:
            self.points.append(geo.Point(point))
            self.info.append(
                (
                    "crossing",
                    {
                        "zebra": bool(zebra),
                        "yellow": yellow,
                        "island": bool(island),
                        "signals": bool(signals),
                    },
                )
            )

    def ground(self, asphalt, pavement, safety, paint):
        # Capture precisely the outlines used to drape the GL meshes, before
        # triangulation. The live GPU generates its own kerbs and road slope.
        for key, shape in (("road", asphalt), ("walk", pavement), ("island", safety)):
            if not shape.is_empty:
                self.shapes[key].append(shape.simplify(0.085))
        for key in PAINT:
            if key in paint and not paint[key].is_empty:
                self.shapes[key].append(
                    paint[key].intersection(asphalt).simplify(0.012)
                )

    def prop(self, kind, x, z, size, angle=0):
        if kind in FITTINGS:
            # Match the explorer's centimetre positions and milliradian yaw.
            self.fittings.append(
                (
                    kind,
                    round(x * 100),
                    round(z * 100),
                    round(angle * 1000),
                    round(size * 100),
                )
            )
            return
        if kind not in ("tree", "lamp", "mast"):
            return
        tags = {}
        if kind == "tree":
            tags["height"] = round(float(size), 1)
        elif kind == "mast":
            tags["height"] = round(float(size) * 100)
            if angle:
                tags["yaw"] = round(float(angle) * 1000)
        elif self.scenery.has_lamp((x, z), distance=0.01):
            # Reserve yaw for mapped masts. Regularly spaced fallback lamps
            # still contribute to replay lighting, never to live furniture.
            tags["yaw"] = round(float(angle) * 1000)
        self.points.append(geo.Point(x, z))
        self.info.append((kind, tags))

    def local_context(self, bounds):
        """Static roadside objects and land parcels, separate from lane paint."""
        layers = defaultdict(list)
        lo_x, lo_z, hi_x, hi_z = bounds
        for kind, x, z, yaw, size in self.fittings:
            if lo_x <= x / 100 < hi_x and lo_z <= z / 100 < hi_z:
                tags = {"yaw": yaw} if kind != "post" else {}
                if kind == "rail":
                    tags["length"] = round(size * 2.1)
                layers[kind].append(
                    {"geometry": geo.Point(x / 100, z / 100), "properties": tags}
                )
        zone = geo.box(*bounds).intersection(
            geo.box(*([-self.city.radius] * 2 + [self.city.radius] * 2))
        )
        for name, index in [
            ("water", self.scenery.water),
            *((k, self.scenery.cover[k]) for k in COVER),
        ]:
            for i in sorted(index.query(zone)):
                # Clip first so adjacent tiles retain identical shore points.
                shape = index.geometries[i].intersection(zone)
                for part in polygons(shape):
                    if part.area > 0.25:
                        layers[name].append(
                            {
                                "geometry": part.simplify(
                                    0.06 if name == "water" else 0.2
                                ),
                                "properties": {},
                            }
                        )
        return layers

    def packs(self):
        city, roads, scenery = self.city, self.roads, self.scenery
        extent = geo.box(-city.radius, -city.radius, city.radius, city.radius)
        trees = {k: geo.STRtree(shapes) for k, shapes in self.shapes.items()}
        for name in COURTS:
            if name in scenery.cover:
                trees[name] = scenery.cover[name]
        points = geo.STRtree(self.points)
        lines = geo.STRtree(roads.lines)
        wires = geo.STRtree([w.line for w in self.wires])
        for x, y, bounds in tiles(city):
            layers = defaultdict(list)
            window = geo.box(*bounds)
            zone = extent.intersection(window)

            def add(layer, shape, properties=None, layers=layers):
                layers[layer].append(
                    {"geometry": shape, "properties": properties or {}}
                )

            add("coverage", zone)
            for i in sorted(wires.query(zone)):
                wire = self.wires[i].clip(zone)
                if wire is not None:
                    add(
                        "wire",
                        wire.line,
                        {
                            "height": round(wire.start * 100),
                            "end": round(wire.end * 100),
                            "contact": wire.contact,
                        },
                    )
            for track, line in roads.traction.clipped(zone):
                tags = {"gauge": round(track.gauge * 1000)}
                if track.bridge:
                    tags["bridge"] = True
                add("tram", line, tags)
            for k in sorted(points.query(zone)):
                p = self.points[k]
                name, tags = self.info[k]
                if bounds[0] <= p.x < bounds[2] and bounds[1] <= p.y < bounds[3]:
                    add(name, p, tags)
            for k in sorted(lines.query(zone)):
                e = roads.edges[k]
                line = roads.lines[k].intersection(zone)
                if line.length > 0.1:
                    add(
                        "street",
                        line,
                        {
                            "class": e.highway,
                            "width": round(float(e.width), 2),
                            "oneway": bool(e.oneway),
                            "structure": bool(e.bridge or e.layer),
                            "roundabout": e.junction == "roundabout",
                        },
                    )
            for k in sorted(scenery.solids.query(zone, predicate="intersects")):
                block = scenery.blocks[k]
                # Split the footprint at real rendering-tile edges, not at
                # the 256 m boundaries of the explorer's meshes.
                tags = building(block)
                for polygon in polygons(block.shape.intersection(window)):
                    if block.supports:
                        under = round(
                            max(
                                block.bottom
                                + (block.height - block.bottom) / block.floors,
                                3.9,
                            ),
                            1,
                        )
                        for pier in block.supports:
                            for part in polygons(pier.intersection(window)):
                                add(
                                    "building",
                                    part,
                                    {
                                        "height": under,
                                        "num_floors": 1,
                                        "roof_shape": "flat",
                                    },
                                )
                        tags["min_height"] = under
                    add("building", polygon, tags)
            for key, tree in trees.items():
                for i in sorted(tree.query(zone)):
                    # Keep the graphics decoder simple. Holes in lettering
                    # become a few solid faces. Ground retains parcel holes.
                    for part in polygons(tree.geometries[i].intersection(zone)):
                        if key in PAINT and part.interiors:
                            for triangle in geo.get_parts(
                                geo.constrained_delaunay_triangles(part)
                            ):
                                add(key, triangle)
                        else:
                            add(key, part)
            layers.update(self.local_context(bounds))
            yield x, y, encode(layers, bounds)
