"""Bake lane and kerb geometry for arbitrary tiles of a connected street graph."""

from collections import Counter, defaultdict

import numpy as np
import shapely as geo
from crossings import (
    TABLE_END,
    approaches,
    choker,
    crosswalk,
    hatched_refuge,
    raised_surface,
    refuge,
    stripe,
    table_marks,
    transverse_lines,
    turn_arrows,
)
from markings import stroke
from network import carriageway, signal_posts
from scipy import ndimage
from traction import Traction


def frame(line, station):
    xy = geo.get_coordinates(
        geo.line_interpolate_point(
            line,
            np.clip(np.asarray(station) + np.array([-1.8, 0, 1.8]), 0, line.length),
        )
    )
    tangent = xy[2] - xy[0]
    tangent /= max(np.linalg.norm(tangent), 0.0001)
    return xy[1], tangent, tangent[::-1] * [-1, 1]


def markings(edge, line, degree, country):
    start = edge.width * 0.56 if degree[edge.a] > 2 else 0
    end = line.length - (edge.width * 0.56 if degree[edge.b] > 2 else 0)
    a, b = carriageway(edge)
    for k in range(2):
        if edge.parking[k] and not edge.separate_bays:
            at = -edge.width / 2 + 2 if k == 0 else edge.width / 2 - 2
            yield "white", stripe(line, at, start, end, (0.65, 1.35), 0.1)
        if edge.cycle[k]:
            yield (
                ("yellow" if country == "CH" else "white"),
                stripe(
                    line,
                    a if k == 0 else b,
                    start,
                    end,
                    None if edge.cycle_solid[k] else (1, 1),
                    0.13,
                ),
            )
    if (
        edge.divider == "none"
        or edge.junction == "roundabout"
        or (b - a) / edge.lanes < 2
    ):
        return
    for i in range(1, edge.lanes):
        offset = a + (b - a) * i / edge.lanes
        opposite = not edge.oneway and i == (
            edge.lanes - (edge.forward or edge.lanes // 2)
        )
        bus = (i == 1 and edge.bus[0]) or (i == edge.lanes - 1 and edge.bus[1])
        if not bus and edge.divider == "bus":
            continue
        if country == "FR" and bus and any(edge.shared_bus):
            yield "white", stripe(line, offset, start, end, (3, 1.33), 0.25)
            continue
        solid = bus or (opposite and edge.divider == "solid")
        if bus and country in ("CH", "IT", "SI"):
            yield "yellow", stripe(line, offset, start, end, None, 0.16)
        else:
            yield (
                "white",
                stripe(line, offset, start, end, None if solid else (3, 6), 0.14),
            )


def material(mesh, name, xy, altitude):
    mesh(name, np.column_stack([xy[:, 0], altitude, xy[:, 1], xy / 7]))


def surface(mesh, name, polygon, level, rise):
    if polygon.is_empty:
        return np.empty((0, 3, 2)), np.empty((0, 3))
    parts = geo.get_parts(
        geo.constrained_delaunay_triangles(geo.segmentize(polygon, 6))
    )
    tri = geo.get_coordinates(parts).reshape(-1, 4, 2)[:, :3]
    xy = tri.reshape(-1, 2)
    altitude = level(xy) + rise
    material(mesh, name, xy, altitude)
    return tri, altitude.reshape(-1, 3)


def areas(shape):
    """Clipping a footpath can also leave isolated, zero-width linework.
    A mixed collection has no boundary and the lines are not kerbs.
    """
    return shape.buffer(0) if isinstance(shape, geo.GeometryCollection) else shape


def kerb(mesh, lines, level):
    if lines is None:
        return
    pts, which = geo.get_coordinates(
        geo.segmentize(geo.get_parts(lines), 6), return_index=True
    )
    if len(pts) < 2:
        return
    start = np.where(which[:-1] == which[1:])[0]
    i = start[:, None] + np.array([0, 1, 0, 1, 1, 0])
    y = level(pts)[i] + np.array([-0.22, -0.22, 0.13, -0.22, 0.13, 0.13])
    material(mesh, "stone", pts[i.ravel()], y.ravel())


def drape(mesh, layers, tri, y):
    """Intersect only nearby paint / asphalt pairs, then drape barycentrically."""
    shapes = geo.polygons(tri)
    index = geo.STRtree(shapes)
    for name, shape in layers.items():
        patches = geo.get_parts(shape)
        i, j = index.query(patches, predicate="intersects")
        if not len(i):
            continue
        pieces = geo.intersection(patches[i], shapes[j])
        parts, source = geo.get_parts(
            geo.constrained_delaunay_triangles(pieces), return_index=True
        )
        if not len(parts):
            continue
        xy = geo.get_coordinates(parts).reshape(-1, 4, 2)[:, :3]
        t = tri[j[source]]
        v = y[j[source]]
        gradient = np.linalg.solve(
            t[:, 1:] - t[:, :1], (v[:, 1:] - v[:, :1])[:, :, None]
        )
        height = v[:, :1] + ((xy - t[:, :1]) @ gradient)[:, :, 0]
        material(mesh, name, xy.reshape(-1, 2), height.ravel() + 0.021)


def bus_lanes(edges, lines, asphalt, paint, white):
    """Separate oneway OSM ways sometimes describe one continuous paved road.

    Only bridge a small measured gap where a single dedicated bus lane runs
    alongside its namesake, at the same level. A side street meeting the bus
    lane, or a pair of ordinary carriageways with a median, stays separate.
    """
    index = geo.STRtree(lines)
    paired = defaultdict(list)
    for i, bus in enumerate(edges):
        if not (bus.oneway and bus.lanes == 1 and any(bus.bus) and bus.name):
            continue
        for j in index.query(lines[i], predicate="dwithin", distance=16):
            other = edges[j]
            if (
                not other.oneway
                or other.name != bus.name
                or other.layer != bus.layer
                or (other.lanes == 1 and any(other.bus))
            ):
                continue
            samples = geo.get_coordinates(geo.segmentize(lines[i], 2.5))
            points = geo.points(samples)
            along = geo.line_locate_point(lines[j], points)
            near = geo.get_coordinates(geo.line_interpolate_point(lines[j], along))
            delta = near - samples
            dist = np.linalg.norm(delta, axis=1)
            gap = dist - (other.width + bus.width) / 2
            # Parameter changes approximately one metre per metre where parallel.
            run = np.abs(np.diff(along)) / np.maximum(
                np.linalg.norm(np.diff(samples, axis=0), axis=1), 0.01
            )
            valid = (gap <= 1.85) & (gap >= -1.05)
            k = np.flatnonzero(valid[1:] & valid[:-1] & (run > 0.77) & (run < 1.24))
            if not len(k):
                continue
            ribbons = geo.polygons(
                np.stack([samples[k], samples[k + 1], near[k + 1], near[k]], axis=1)
            )
            asphalt[i] = geo.union_all([asphalt[i], geo.union_all(ribbons)])
            middle = (
                samples
                + (delta / dist.clip(0.01)[:, None]) * ((bus.width + gap) / 2)[:, None]
            )
            for shift, width, target in [(0, 0.18, paint), (0.21, 0.12, white)]:
                if target is None:
                    continue
                axis = middle + shift * delta / dist.clip(0.01)[:, None]
                target.extend(
                    geo.buffer(
                        geo.linestrings(np.stack([axis[k], axis[k + 1]], axis=1)),
                        width * 0.5,
                        quad_segs=2,
                    )
                )
            paired[i].append(j)
            paired[j].append(i)
    return paired


def span(i, point, normal, edges, lines, paired):
    half = edges[i].width / 2
    a, b = -half, half
    bay = edges[i].bay
    if bay is not None:
        cut = bay.intersection(geo.LineString([point - normal * 12, point + normal * 12]))
        if not cut.is_empty:
            offsets = (geo.get_coordinates(cut) - point) @ normal
            a, b = min(a, offsets.min()), max(b, offsets.max())
    for j in paired.get(i, []):
        projection = geo.shortest_line(geo.Point(point), lines[j])
        vec = geo.get_coordinates(projection)[-1] - point
        offset = np.dot(vec, normal)
        radius = edges[j].width * 0.5
        if (
            np.linalg.norm(vec - normal * offset) < 1
            and abs(offset) - half - radius < 1.85
        ):
            a = min(a, offset - radius)
            b = max(b, offset + radius)
    return point + (a + b) * 0.5 * normal, (b - a) * 0.5


def lanes(edge):
    """Signed offsets from the centreline for forward and reverse travel."""
    left, right = carriageway(edge)
    if right - left < 2:
        return 0, 0
    width = (right - left) / edge.lanes
    if edge.lanes == 1 or width < 2:
        center = round((left + right) * 50)
        return center, -center
    if edge.oneway:
        i = max(
            0,
            min(
                edge.lanes - 1, (edge.lanes + int(edge.bus[0]) - int(edge.bus[1])) // 2
            ),
        )
        if len(edge.turn_lanes) == edge.lanes:
            through = [j for j, tags in enumerate(edge.turn_lanes) if "through" in tags]
            if through:
                i = min(through, key=lambda j: abs(i - j))
        center = round((left + width * (i + 0.5)) * 100)
        return center, -center
    forward = edge.forward or edge.lanes // 2
    x = right - width * (0.5 + int(edge.bus[1] and forward > 1))
    back = left + width * (0.5 + int(edge.bus[0] and edge.lanes - forward > 1))
    return round(x * 100), round(-back * 100)


class Roads:
    def __init__(self, city, edges, terrain, tracks=(), survey=None, detail=None):
        self.edges = edges
        self.detail = detail
        self.survey = survey
        self.terrain = terrain
        lines = np.array([geo.LineString(e.points) for e in edges])
        self.lengths = geo.length(lines)
        half = np.array([e.width / 2 for e in edges])
        self.asphalt = geo.buffer(lines, half, quad_segs=4, join_style="round")
        walks = np.array([1.92 if any(e.sidewalk) else 0.23 for e in edges])
        self.verge = geo.buffer(lines, half + walks, quad_segs=4)
        for i, edge in enumerate(edges):
            if edge.bay is not None:
                self.asphalt[i] = self.asphalt[i].union(edge.bay.buffer(0.015))
                self.verge[i] = self.verge[i].union(edge.bay.buffer(walks[i]))
        degree = Counter(v for edge in edges for v in (edge.a, edge.b))
        self.lines = lines
        self.paint = {"white": [], "yellow": [], "gap": [], "refuge": []}
        self.traction = Traction(tracks, self.paint)
        paired = bus_lanes(
            edges,
            lines,
            self.asphalt,
            self.paint["yellow" if city.country in ("CH", "IT", "SI") else "white"],
            self.paint["white"] if city.country == "IT" else None,
        )
        self.props = []
        self.island_signs = []
        signals = set()
        self.crossings = []
        crossings = set()
        self.raised = []
        for i, (edge, line) in enumerate(zip(edges, lines)):
            for color, items in markings(edge, line, degree, city.country):
                self.paint[color].extend(items)
            self.paint["white"].extend(turn_arrows(edge, line))
            raised = set()
            for table in edge.tables:
                s = line.project(geo.Point(table))
                point, direction, n = frame(line, s)
                if (
                    city.country == "SI"
                    and table in edge.crossings
                    and table not in edge.islands
                    and table not in edge.chokers
                    and i not in paired
                    and min(s, line.length - s) > TABLE_END + 0.5
                ):
                    raised.add(tuple(table))
                    self.raised.append((point, direction, edge.width / 2))
                    self.paint.setdefault("table", []).extend(
                        table_marks(
                            edge, s, point, direction, n, city.country, raised=True
                        )
                    )
                    # Interrupt longitudinal paint before both toe lines.
                    delta = direction * (TABLE_END + 0.5)
                    self.paint["gap"].append(
                        stroke([point - delta, point + delta], edge.width + 0.2)
                    )
                    continue
                self.paint["yellow" if city.country == "SI" else "white"].extend(
                    table_marks(edge, s, point, direction, n, city.country)
                )
            for point, kind in zip(edge.crossings, edge.crossing_types):
                marker = tuple(point)
                if marker in crossings:
                    continue
                crossings.add(marker)
                station = line.project(geo.Point(point))
                point, direction, n = frame(line, station)
                point, half_span = span(i, point, n, edges, lines, paired)
                # When both of a pair of ways carry crossing nodes, paint once.
                if i in paired:
                    key = (round(point[0]), round(point[1]))
                    if key in crossings:
                        continue
                    crossings.add(key)
                island = (
                    not edge.oneway and marker in edge.islands and half_span >= 3.45
                )
                if marker in edge.chokers:
                    cuts, half_span = choker(edge, point, direction, n)
                    self.asphalt[i] = self.asphalt[i].difference(cuts)
                if island:
                    wipe, lines_in = hatched_refuge(city.country, edge, line, station)
                    self.paint["gap"].extend(wipe)
                    self.paint.setdefault("cross", []).extend(lines_in)
                    for sign in [-1, 1]:
                        at = point - direction * 4.05 * sign
                        self.island_signs.append(
                            (at, np.arctan2(-direction[0] * sign, -direction[1] * sign))
                        )
                    self.paint["refuge"].append(refuge(point, direction, n))
                    self.paint["gap"].append(
                        stroke([point - direction * 5, point + direction * 5], 1.55)
                    )
                self.paint["white"].extend(
                    approaches(city.country, edge, line, station)
                )
                if any(edge.parking) and half_span - sum(edge.parking) > 1.8:
                    point = point + n * (int(edge.parking[0]) - int(edge.parking[1]))
                    half_span -= sum(edge.parking)
                bars = (
                    survey.crosswalk(point, direction, n, half_span)
                    if survey and not island
                    else None
                )
                zebra = bars is not None or not transverse_lines(city.country, kind)
                if bars is not None:
                    self.paint["gap"].append(
                        geo.union_all(bars).convex_hull.buffer(0.35)
                    )
                else:
                    bars = crosswalk(
                        city.country,
                        half_span,
                        kind,
                        point,
                        direction,
                        n,
                        island,
                        raised=marker in raised,
                    )
                if (
                    (
                        city.country in ("DE", "CH", "AT")
                        or marker in raised
                        or (city.country == "IT" and min(station, line.length - station) > 8)
                    )
                    and kind in {"zebra", "uncontrolled", "marked"}
                    and marker not in edge.signals
                ):
                    for side in (1, -1):
                        xy = (
                            point
                            + n * side * (half_span + 0.64)
                            - direction * side * 2.4
                        )
                        self.props.append(
                            (
                                "crossing",
                                xy,
                                np.arctan2(-n[1], n[0]) + (np.pi if side < 0 else 0),
                            )
                        )
                self.paint["gap"].append(
                    stroke(
                        [point - n * (half_span + 0.1), point + n * (half_span + 0.1)],
                        4.8,
                    )
                )
                self.crossings.append((point, zebra, island, marker in edge.signals))
                self.paint.setdefault("cross", []).extend(bars)
                # Signal nodes often occur on both sides of the same zebra.
                # Stop bars span the approach lanes only, clear of the stripes.
                if city.country in ("CH", "AT", "DE", "SI") and any(
                    np.linalg.norm(point - q) < 6 for q in edge.signals
                ):
                    left, right = carriageway(edge)
                    middle = (
                        left
                        + (right - left)
                        * (edge.lanes - (edge.forward or edge.lanes // 2))
                        / edge.lanes
                    )
                    for sign in [1] if edge.oneway else [1, -1]:
                        a, b = (
                            (left, right)
                            if edge.oneway
                            else ((middle, right) if sign == 1 else (left, middle))
                        )
                        if (
                            b - a < 2
                            or (station if sign > 0 else line.length - station) < 4
                        ):
                            continue
                        base = point - direction * sign * 3.55
                        self.paint["white"].append(
                            stroke([base + n * (a + 0.09), base + n * (b - 0.09)], 0.42)
                        )
            for point, facing in signal_posts(edge):
                key = (tuple(point), facing)
                if key in signals:
                    continue
                signals.add(key)
                spot, _, n = frame(line, line.project(geo.Point(point)))
                # Prefer kerb-mounted signals on narrow city streets. Several
                # OSM traffic lights may refer to a single crossing.
                short = edge.width < 10 or city.country in ("CH", "FR")
                for sign in (
                    [1, -1] if short and edge.oneway and edge.lanes >= 2 else [facing]
                ):
                    self.props.append(
                        (
                            "light" if short else "signal",
                            spot + n * sign * (edge.width / 2 + 0.78),
                            np.arctan2(-n[1], n[0]) + (np.pi if facing < 0 else 0),
                        )
                    )
            if (
                edge.highway in ("service", "motorway", "trunk", "living_street")
                or edge.bridge
            ):
                continue
            for station in np.arange(13, line.length - 8, 32):
                spot, _, n = frame(line, station)
                self.props.append(
                    (
                        "lamp",
                        spot + n * (edge.width / 2 + 0.75),
                        np.arctan2(-n[1], n[0]),
                    )
                )
        self.index = geo.STRtree(self.asphalt)
        self.cross_color = "yellow" if city.country == "CH" else "white"
        self.paints = {name: geo.STRtree(items) for name, items in self.paint.items()}
        self.refuges = geo.STRtree([geo.Point(p) for p, _ in self.island_signs])
        self.prop_index = geo.STRtree([geo.Point(p) for _, p, _ in self.props])
        self._grades()
        if detail:
            detail.fit(self)

    def _grades(self):
        """Blend out sharp crossfall and span the river between bridgeheads."""
        terrain = self.terrain
        weights = np.zeros_like(terrain.grid)
        grades = np.zeros_like(weights)
        # Road samples on a common grid let different incoming streets share
        # an elevation without flattening whole blocks on steep hills.
        for bridge in [False, True]:
            selected = [i for i, e in enumerate(self.edges) if e.bridge == bridge]
            if not selected:
                continue
            line = geo.segmentize(self.lines[selected], 2.5)
            points, ids = geo.get_coordinates(line, return_index=True)
            h = terrain.level(points)
            if bridge:
                _, offset, count = np.unique(ids, return_index=True, return_counts=True)
                f = (np.arange(len(ids)) - offset[ids]) / (count[ids] - 1)
                h = (1 - f) * h[offset[ids]] + f * h[offset[ids] + count[ids] - 1]
            u, v = np.rint((points + terrain.radius) / terrain.step).astype(int).T
            weight = 5 if bridge else 1
            np.add.at(weights, (v, u), weight)
            np.add.at(grades, (v, u), weight * h)
        k = ndimage.gaussian_filter(weights, 1.55)
        y = ndimage.gaussian_filter(grades, 1.55) / np.maximum(k, 0.001)
        terrain.grid += np.minimum(k * 8, 1) * (y - terrain.grid)

    def emit(self, bounds, mesh, prop, has_lamp=None, walks=None, live=None):
        tile = geo.box(*bounds)
        outer = tile.buffer(25, join_style="mitre")
        ids = self.index.query(outer)
        if not len(ids):
            return geo.Polygon()
        paved = areas(geo.union_all(self.asphalt[ids], grid_size=0.00001))
        # Buffer joins at forks sometimes leave a tiny enclosed sliver. A
        # raised pavement there would create a bollard in the driving lane.
        holes = [
            geo.Polygon(ring)
            for poly in geo.get_parts(paved)
            for ring in poly.interiors
            if ring.length < 8 and geo.Polygon(ring).area < 0.5
        ]
        if holes:
            paved = geo.union_all([paved, *holes])
        wider = geo.union_all(self.verge[ids], grid_size=0.00001)
        if walks:
            paths = walks(outer)
            if self.survey:
                paths = geo.union_all(
                    [paths, self.survey.walks(outer)], grid_size=0.001
                )
            if not paths.is_empty:
                # Avoid a trench between a separately mapped sidewalk and
                # the road verge. Keep wider planted strips and medians.
                seam = wider.buffer(1.65, quad_segs=2).intersection(
                    paths.buffer(1.65, quad_segs=2)
                )
                wider = geo.union_all([wider, paths, seam], grid_size=0.00001)
        # Make all polygons share the very same clipped boundary at a tile edge.
        wider = areas(wider)
        asphalt = areas(paved.intersection(tile))
        pavement = areas(wider.difference(paved).intersection(tile))
        level = self.terrain.level
        tables = [t for t in self.raised if geo.contains_xy(outer, *t[0])]
        deck, height = raised_surface(asphalt, level, tables)
        tri, y = surface(mesh, "asphalt", deck, height, 0)
        surface(mesh, "paving", pavement, level, 0.13)
        kerb(mesh, paved.boundary.intersection(tile), level)
        kerb(mesh, wider.boundary.intersection(tile), level)
        if len(tri):
            layers = {}
            for key, index in self.paints.items():
                selected = index.query(tile)
                layers[key] = geo.union_all(index.geometries[selected], grid_size=0.002)
            gap = layers.pop("gap")
            safety = layers.pop("refuge").intersection(asphalt)
            if self.survey:
                # Measured medians can cross the edge of a road buffer.
                # Keep the navigable centre clear on undivided roads.
                islands = self.survey.islands(tile)
                if not islands.is_empty:
                    keep = geo.union_all(geo.buffer(self.lines[ids], 1.24, quad_segs=3))
                    measured = islands.intersection(asphalt).difference(keep)
                    safety = geo.union_all([safety, measured], grid_size=0.001)
            safety = areas(safety)
            if not safety.is_empty:
                surface(mesh, "paving", safety, level, 0.13)
                kerb(mesh, safety.boundary, level)
            for name in ("white", "yellow"):
                layers[name] = layers[name].difference(gap)
            layers[self.cross_color] = layers[self.cross_color].union(
                layers.pop("cross", geo.Polygon())
            )
            if "table" in layers:
                layers["yellow"] = layers["yellow"].union(layers.pop("table"))
            if self.detail:
                self.detail.replace(tile, layers)
            layers["white"] = layers["white"].difference(layers["yellow"])
            if "steel" in layers:
                for color in ("white", "yellow"):
                    layers[color] = layers[color].difference(layers["groove"])
                layers["groove"] = layers["groove"].difference(layers["steel"])
            if not safety.is_empty:
                for color in ("white", "yellow"):
                    layers[color] = layers[color].difference(safety)
            if live:
                live.ground(asphalt, pavement, safety, layers)
            drape(mesh, layers, tri, y)
        for i in self.refuges.query(tile):
            point, angle = self.island_signs[i]
            prop(
                "keep_right",
                point[0],
                level(point[None, :])[0] + 0.13,
                point[1],
                angle,
                1.0,
            )
        occupied = paved.buffer(0.3)
        for idx in self.prop_index.query(tile):
            kind, point, angle = self.props[idx]
            if kind == "lamp" and has_lamp and has_lamp(point):
                continue
            if kind in ("light", "signal"):
                close = self.prop_index.query(
                    self.prop_index.geometries[idx], predicate="dwithin", distance=7
                )
                if any(
                    j < idx
                    and self.props[j][0] in ("light", "signal")
                    and not geo.contains_xy(occupied, *self.props[j][1])
                    for j in close
                ):
                    continue
            if not geo.contains_xy(occupied, *point):
                prop(
                    kind,
                    point[0],
                    level(point[None, :])[0] + 0.13,
                    point[1],
                    angle,
                    1.0,
                )
        return paved
