"""Separate elevated road decks from the lower streets they cross."""

import numpy as np
import shapely as geo


def water_spans(roads, scenery):
    """Fill the measured outline between carriageways over water.

    Only an explicit bridge track gets a running surface on the slab.
    Leave bridges over streets to the two-level mesh builder below.
    """
    slabs, beds, parapets = [], [], []
    for shape in scenery.spans.geometries:
        water = scenery.water
        ids = water.query(shape, predicate="intersects")
        if not len(ids):
            continue
        channel = geo.union_all(water.geometries[ids])
        wet = shape.intersection(channel)
        if wet.area < 10:
            continue
        candidates = roads.index.query(shape, predicate="intersects")
        if any(i in roads.decks for i in candidates):
            continue
        axes = [
            roads.lines[i].intersection(wet)
            for i in candidates
            if roads.edges[i].bridge
        ]
        way = max(
            (part for axis in axes for part in geo.get_parts(axis)),
            key=lambda part: part.length,
            default=None,
        )
        if way is None or way.length < 4:
            continue
        xy = geo.get_coordinates(way)
        axis = xy[-1] - xy[0]
        axis /= max(np.linalg.norm(axis), 0.01)
        slabs.append(shape)
        for track, line in roads.traction.clipped(shape):
            if track.bridge:
                beds.append(line.buffer(1.72, cap_style="flat").intersection(shape))
        # Use the long, wet edges only. Closing the ring would put
        # railings across the road and both sidewalk entrances.
        for side in geo.get_parts(shape.exterior.intersection(channel)):
            coords = geo.get_coordinates(side)
            for a, b in zip(coords, coords[1:]):
                if abs((b - a) @ axis) > 0.75 * np.linalg.norm(b - a):
                    parapets.append(geo.LineString([a, b]))
    scenery.barriers["parapet"] = geo.STRtree(parapets)
    return geo.STRtree(slabs), beds


class Deck:
    def __init__(self, line, edge, terrain, lower):
        self.line = line
        self.terrain = terrain
        self.heads = geo.get_coordinates(line)[[0, -1]]
        self.elevations = terrain.level(self.heads)
        self.paint = {"white": [], "yellow": []}
        half = edge.width / 2
        width = half + (1.6 if any(edge.sidewalk) else 0.26)
        self.asphalt = line.buffer(half, cap_style="flat", quad_segs=4)
        self.slab = line.buffer(width, cap_style="flat", quad_segs=4)
        # A ground road's round end cap must not raise a kerb across a
        # bridge entrance. Keep this cut short of the first lower road.
        self.entrances = self.slab.intersection(
            geo.union_all(geo.buffer(geo.points(self.heads), min(12, width + 3)))
        )
        self.sides = geo.union_all(
            [geo.offset_curve(line, d, quad_segs=4) for d in (-width, width)]
        )
        self.under = geo.get_coordinates(
            geo.segmentize(geo.intersection(lower, self.slab), 2)
        )

    def level(self, xy):
        # Use distance along the original way. Taking a fraction of the
        # vertex count would introduce a kink at each denser section.
        length = self.line.length
        d = geo.line_locate_point(self.line, geo.points(xy))
        height = np.interp(d, [0, length], self.elevations)
        # Match crossfall at the two abutments, tapering to a level section.
        blend = min(20, length / 3)
        near = np.minimum(d, length - d) < blend
        if near.any():
            s = d[near]
            ends = (s > length / 2).astype(int)
            axis = geo.get_coordinates(geo.line_interpolate_point(self.line, s))
            crossfall = (
                self.terrain.level(self.heads[ends] + xy[near] - axis)
                - self.elevations[ends]
            )
            height[near] += crossfall * (1 - np.minimum(s, length - s) / blend)
            # The visible ground mesh sits 32 cm below the terrain grid.
            # Allow the slab to bury part of the bank instead of copying
            # a sharp bank crest onto the road.
            height[near] = np.maximum(height[near], self.terrain.level(xy[near]) - 0.22)
        return height


def elevated(edges, lines, terrain, tracks):
    """Require both a mapped underpass and independent height separation.

    A terrain raster can only store one elevation at an XY. Leave short
    spans, ambiguous ground levels and tram systems on the shared fit.
    """
    decks = {}
    if terrain is None:
        return decks
    index = geo.STRtree(lines)
    for i, e in enumerate(edges):
        if not e.bridge or e.layer < 1 or e.crossings or e.signals or e.tables:
            continue
        span = e.bridge_span if e.bridge_span is not None else lines[i]
        if span.length < 30 or max(map(abs, span.bounds)) > terrain.radius:
            continue
        lower = [
            lines[j]
            for j in index.query(span, predicate="crosses")
            if not edges[j].bridge and edges[j].layer < e.layer
        ]
        if not lower:
            continue
        heads = terrain.level(geo.get_coordinates(span)[[0, -1]])
        if abs(heads[1] - heads[0]) > span.length * 0.12:
            continue
        crossings = geo.get_coordinates(geo.intersection(lower, span))
        d = geo.line_locate_point(span, geo.points(crossings))
        gap = np.interp(d, [0, span.length], heads) - terrain.level(crossings)
        # A second street very near a bridgehead cannot be resolved in
        # a smoothed 4 m DEM. Keep such short approaches on one surface.
        if min(gap) < 2 or max(gap) < 5 or np.minimum(d, span.length - d).min() < 15:
            continue
        # A straight grade must clear the whole valley. Trams and their
        # overhead wires still share a single surface with the base road.
        points = geo.get_coordinates(geo.segmentize(span, 5))
        d = geo.line_locate_point(span, geo.points(points))
        if (terrain.level(points) > np.interp(d, [0, span.length], heads) + 0.4).any():
            continue
        if len(tracks.query(span, predicate="dwithin", distance=e.width / 2)):
            continue
        decks[i] = Deck(span, e, terrain, lower)
    # Keep parallel carriageways together. Leaving one on the terrain
    # creates a ridge underneath the raised half of a motorway.
    for i, deck in list(decks.items()):
        search = deck.line.buffer(edges[i].width + 7)
        if any(
            j not in decks
            and edges[j].bridge
            and edges[j].layer == edges[i].layer
            and search.intersection(lines[j]).length > deck.line.length / 3
            for j in index.query(search)
        ):
            del decks[i]
    return decks


def clearance(terrain, decks):
    """Ease ground under a mapped span when the DEM includes part of its deck."""
    if not decks:
        return
    cuts = np.zeros_like(terrain.grid)
    for deck in decks.values():
        points = deck.under
        # The street camera is 2.35 m high. Leave extra room for the slab
        # and the width of the lanes either side of the lower centreline.
        missing = 4.8 - (deck.level(points) - terrain.level(points))
        for p, depth in zip(points, missing):
            if depth <= 0:
                continue
            # Taper the correction along the approach. Overlapping spans
            # (e.g. two motorway carriageways) share the same cutting.
            size = 24
            u, v = np.rint((p + terrain.radius) / terrain.step).astype(int)
            n = size // terrain.step
            rows, cols = cuts.shape
            area = np.s_[
                max(0, v - n) : min(rows, v + n + 1),
                max(0, u - n) : min(cols, u + n + 1),
            ]
            z, x = np.mgrid[area]
            d = np.hypot(
                x * terrain.step - terrain.radius - p[0],
                z * terrain.step - terrain.radius - p[1],
            )
            ramp = np.maximum(0, 1 - (d / size) ** 2) ** 2
            cuts[area] = np.maximum(cuts[area], ramp * min(3, depth))
    terrain.grid -= cuts
