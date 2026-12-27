"""Bake lane and kerb geometry for arbitrary tiles of a connected street graph."""

from collections import Counter, defaultdict

import approach_arrows
import bridge_decks
import cycle_paint
import numpy as np
import parking_marks
import road_grades
import shapely as geo
from crossings import (
    REFUGE,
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
from markings import stencil, stroke
from network import carriageway, signal_posts
from scipy import ndimage
from shapely.affinity import affine_transform
from traction import Traction

# Protect the route through untagged junction islands. An explicitly mapped
# refuge can instead match this corridor or the divider on a multilane road.
AXIS_CLEARANCE = 1.24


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


def upstream_signal(edge, axis, direction, normal, sign):
    """A mapped directional stop point beyond the usual search window."""
    candidates = []
    for point, facing in zip(edge.signals, edge.signal_directions, strict=True):
        if facing != sign or abs((axis - point) @ normal) > 1.5:
            continue
        offset = sign * ((axis - point) @ direction)
        if offset > 1:
            candidates.append(offset)
    nearest = min(candidates, default=0)
    return nearest if 5.8 <= nearest <= 10.5 else None


def stop_paint(edge, line):
    """Slovenian 5333-3, for a platform on a dedicated public transport lane."""
    left, right = carriageway(edge)
    width = (right - left) / edge.lanes
    if not 2.65 <= width <= 4.2 or edge.bridge or edge.junction == "roundabout":
        return
    blocked = [line.project(geo.Point(p)) for p in (*edge.crossings, *edge.signals)]
    for platform in edge.platforms:
        station = line.project(geo.Point(platform))
        at, _, normal = frame(line, station)
        offset = (platform - at) @ normal
        side = int(offset > 0)
        sign = 1 if side else -1
        kerb = right if side else left
        if (
            not edge.bus[side]
            or edge.shared_bus[side]
            or edge.parking[side]
            or edge.cycle[side]
            or (not side and edge.oneway)
            or not 0.1 <= sign * (offset - kerb) <= 3
        ):
            continue
        # Leave space upstream for the stopped vehicle. Never cross a
        # junction, another stop or a raised pedestrian crossing.
        center = station - sign * 6
        if min(center, line.length - center) < 12 or any(
            abs(d - center) < 16 for d in blocked
        ):
            continue
        point, tangent, normal = frame(line, center)
        point += normal * (kerb - sign * width / 2)
        u, v = tangent * sign, normal * sign
        transform = [u[0], v[0], u[1], v[1], *point]
        marks = [affine_transform(s, transform) for s in stencil("BUS", -2, 0, 0.5)]
        if not line.buffer(edge.width / 2 - 0.1).covers(geo.union_all(marks)):
            continue
        yield from marks
        yield from stripe(line, kerb - 0.16 * sign, center - 9, center + 9, None, 0.15)
        blocked.append(center)


def markings(edge, line, degree, country):
    start = edge.width * 0.56 if degree[edge.a] > 2 else 0
    end = line.length - (edge.width * 0.56 if degree[edge.b] > 2 else 0)
    a, b = carriageway(edge)
    if country == "SI" and edge.platforms:
        yield "yellow", stop_paint(edge, line)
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


def kerb(mesh, lines, level, low=-0.22, high=0.13):
    if lines is None:
        return
    pts, which = geo.get_coordinates(
        geo.segmentize(geo.get_parts(lines), 6), return_index=True
    )
    if len(pts) < 2:
        return
    start = np.where(which[:-1] == which[1:])[0]
    i = start[:, None] + np.array([0, 1, 0, 1, 1, 0])
    y = level(pts)[i] + np.array([low, low, high, low, high, high])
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


def overpass(mesh, tile, deck):
    asphalt = areas(deck.asphalt.intersection(tile))
    tri, y = surface(mesh, "asphalt", asphalt, deck.level, 0)
    if len(tri):
        layers = {name: geo.union_all(items) for name, items in deck.paint.items()}
        drape(mesh, layers, tri, y)
    slab = areas(deck.slab.intersection(tile))
    if not slab.is_empty:
        surface(mesh, "gutter", slab, deck.level, -0.65)
        surface(mesh, "paving", slab.difference(asphalt), deck.level, 0.13)
        kerb(mesh, deck.sides.intersection(tile), deck.level, -0.65, 0.93)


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
        cut = bay.intersection(
            geo.LineString([point - normal * 12, point + normal * 12])
        )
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


def margin(spot, normal, half, asphalt):
    """Distance to the actual kerb where a surveyed crossing changes width."""
    if asphalt is not None:
        ray = geo.LineString([spot, spot + normal * (half + 3.3)])
        ends = asphalt.boundary.intersection(ray)
        if not ends.is_empty:
            return ends.distance(geo.Point(spot))
    return half


def crossing_island(survey, edge, point, direction, normal, half):
    """Match surveyed tips on either side of a level pedestrian passage."""
    candidates = []
    if survey and survey.islets and survey.max_change is None:
        left, right = carriageway(edge)
        forward = edge.forward or edge.lanes // 2
        divider = right - (right - left) * forward / edge.lanes
        axis = geo.LineString([point - direction * 7, point + direction * 7])
        zone = axis.buffer(half, cap_style="flat")
        for cap in geo.get_parts(survey.islands(zone)):
            if cap.area < 0.2:
                continue
            xy = geo.get_coordinates(cap) - point
            along, across = xy @ direction, xy @ normal
            side = 1 if along.mean() > 0 else -1
            # Reject passing medians, wide junction islands and traffic
            # separators beside parking or cycle lanes at the kerb.
            if not 1.4 <= (along * side).min() <= 5.6:
                continue
            a, b = across.min(), across.max()
            if not 0.65 <= b - a <= 3.5 or max(-a, b) > half - 2:
                continue
            center = (a + b) / 2
            if min(abs(center), abs(center - divider)) > AXIS_CLEARANCE:
                continue
            circle = geo.maximum_inscribed_circle(cap, tolerance=0.04)
            if circle.length > 0.22:
                candidates.append((center, side, a, b, cap, np.array(circle.coords[0])))
    if candidates:
        # A single measured tip may border an open junction. Do not
        # invent a second one on the far side of the crossing.
        candidates.sort(key=lambda c: abs(c[0] - divider))
        tips = {}
        for center, side, a, b, cap, post in candidates:
            if abs(center - candidates[0][0]) < 0.65:
                tips.setdefault(side, (a, b, cap, post))
        limits = min(t[0] for t in tips.values()), max(t[1] for t in tips.values())
        return (
            limits,
            geo.union_all([t[2] for t in tips.values()]),
            [(side, t[3]) for side, t in tips.items()],
        )
    return (
        (-REFUGE, REFUGE),
        refuge(point, direction, normal),
        [(side, point + side * direction * 4.05) for side in (1, -1)],
    )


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
    def __init__(
        self,
        city,
        edges,
        terrain,
        tracks=(),
        survey=None,
        detail=None,
        aerial=None,
        countries=None,
        grades=None,
        cycleways=(),
    ):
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
        self.decks = bridge_decks.elevated(edges, lines, terrain, self.traction.lines)
        self.spans, self.beds = geo.STRtree([]), geo.STRtree([])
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
        repeated = approach_arrows.continuations(edges, lines) if aerial else {}
        cycles = (
            cycle_paint.continuations(edges, lines)
            if aerial
            and survey
            and ("CH" in countries.names if countries else city.country == "CH")
            else {}
        )
        self.parking_rows = {}
        self.raised = []
        for i, (edge, line) in enumerate(zip(edges, lines)):
            country = (
                countries.at(line.interpolate(0.5, normalized=True).coords[0])
                if countries and countries.areas
                else city.country
            )
            paint = self.decks[i].paint if i in self.decks else self.paint
            for color, items in markings(edge, line, degree, country):
                paint[color].extend(items)
            paint["white"].extend(turn_arrows(edge, line))
            if i in self.decks:
                continue
            if aerial and getattr(edge, "corridor", None) is not None:
                marks, spaces = parking_marks.measured(aerial, line, edge.bay)
                if spaces:
                    self.paint["white"].extend(marks)
                    self.parking_rows[edge.bay] = spaces
            raised = set()
            adjusted = False
            for table in edge.tables:
                s = line.project(geo.Point(table))
                point, direction, n = frame(line, s)
                if (
                    country == "SI"
                    and table in edge.crossings
                    and table not in edge.islands
                    and table not in edge.chokers
                    and i not in paired
                    and min(s, line.length - s) > TABLE_END + 0.5
                ):
                    raised.add(tuple(table))
                    self.raised.append((point, direction, edge.width / 2))
                    self.paint.setdefault("table", []).extend(
                        table_marks(edge, s, point, direction, n, country, raised=True)
                    )
                    # Interrupt longitudinal paint before both toe lines.
                    delta = direction * (TABLE_END + 0.5)
                    self.paint["gap"].append(
                        stroke([point - delta, point + delta], edge.width + 0.2)
                    )
                    continue
                self.paint["yellow" if country == "SI" else "white"].extend(
                    table_marks(edge, s, point, direction, n, country)
                )
            for point, kind in zip(edge.crossings, edge.crossing_types):
                marker = tuple(point)
                country = countries.at(marker) if countries else city.country
                cross = (
                    "cross"
                    if (country == "CH") == (city.country == "CH")
                    else "foreign_cross"
                )
                if marker in crossings:
                    continue
                crossings.add(marker)
                station = line.project(geo.Point(point))
                axis, direction, n = frame(line, station)
                point, half_span = span(i, axis, n, edges, lines, paired)
                # When both of a pair of ways carry crossing nodes, paint once.
                if i in paired:
                    key = (round(point[0]), round(point[1]))
                    if key in crossings:
                        continue
                    crossings.add(key)
                island = (
                    not edge.oneway and marker in edge.islands and half_span >= 3.45
                )
                split = None
                if marker in edge.chokers:
                    cuts, half_span = choker(edge, point, direction, n)
                    self.asphalt[i] = self.asphalt[i].difference(cuts)
                if island:
                    wipe, lines_in = hatched_refuge(
                        country, edge, line, station, aerial
                    )
                    self.paint["gap"].extend(wipe)
                    self.paint.setdefault(cross, []).extend(lines_in)
                    split, tips, posts = crossing_island(
                        survey, edge, point, direction, n, half_span
                    )
                    for side, at in posts:
                        self.island_signs.append(
                            (at, np.arctan2(direction[0] * side, direction[1] * side))
                        )
                    self.paint["refuge"].append(tips)
                    center = point + n * (sum(split) / 2)
                    self.paint["gap"].append(
                        stroke(
                            [center - direction * 5, center + direction * 5],
                            split[1] - split[0] + 0.1,
                        )
                    )
                self.paint["white"].extend(approaches(country, edge, line, station))
                if any(edge.parking) and half_span - sum(edge.parking) > 1.8:
                    shift = int(edge.parking[0]) - int(edge.parking[1])
                    point = point + n * shift
                    if split:
                        split = split[0] - shift, split[1] - shift
                    half_span -= sum(edge.parking)
                local = None
                if (
                    survey
                    and i not in paired
                    and marker not in edge.islands
                    and marker not in edge.chokers
                    and marker not in edge.tables
                    and min(station, line.length - station) >= 6
                    and not (detail and geo.contains_xy(detail.area, *point))
                ):
                    local = survey.kerbs(edge, axis, direction, n)
                    if local:
                        left, right = local
                        point = axis + n * ((left + right) / 2)
                        half_span = (right - left) / 2
                bars = (
                    survey.crosswalk(point, direction, n, half_span)
                    if survey and not island
                    else None
                )
                zebra = bars is not None or not transverse_lines(country, kind)
                measured = None
                if (
                    aerial
                    and zebra
                    and not island
                    and marker not in raised
                    and not (detail and geo.contains_xy(detail.area, *point))
                ):
                    measured = aerial.crossing(point, direction, n, half_span, country)
                    if measured:
                        detected = list(measured.bars(point, direction, n))
                        if marker in edge.chokers:
                            # Bright kerbs can look like two more bars in
                            # aerials. Retain only complete stripes on asphalt.
                            detected = [
                                bar for bar in detected if self.asphalt[i].covers(bar)
                            ]
                        if len(detected) >= 3:
                            bars = detected
                            point = point + measured.distance * direction
                            axis = axis + measured.distance * direction
                        else:
                            measured = None
                crossing_road = None
                if local or (
                    measured
                    and i not in paired
                    and not any(edge.parking)
                    and marker not in edge.chokers
                ):
                    self.widen(
                        i, axis, direction, n, half_span, measured, walks[i], local
                    )
                    if local and measured and country == "CH":
                        extra = survey.approaches(edge, line, station, local, measured)
                        if extra is not None and not (
                            detail and detail.area.intersects(extra)
                        ):
                            self.asphalt[i] = self.asphalt[i].union(extra)
                            self.verge[i] = self.verge[i].union(
                                extra.buffer(walks[i], quad_segs=4)
                            )
                        for extra, yellow, white in cycle_paint.shoulders(
                            aerial,
                            survey,
                            edge,
                            line,
                            station + measured.distance,
                            cycles.get(i),
                        ):
                            if detail and detail.area.intersects(extra):
                                continue
                            self.asphalt[i] = self.asphalt[i].union(extra)
                            self.verge[i] = self.verge[i].union(
                                extra.buffer(walks[i], quad_segs=4)
                            )
                            self.paint["yellow"].extend(yellow)
                            self.paint["white"].extend(white)
                    crossing_road = self.asphalt[i]
                    adjusted = True
                if bars is not None:
                    footprint = geo.union_all(bars).convex_hull
                    self.paint["gap"].append(footprint.buffer(0.35))
                    if measured and measured.red:
                        self.paint.setdefault("red", []).append(
                            footprint.buffer(0.32, join_style="mitre")
                        )
                    if measured and country == "CH" and i not in paired:
                        self.solid_lines(
                            aerial, edge, line, station + measured.distance
                        )
                else:
                    bars = crosswalk(
                        country,
                        half_span,
                        kind,
                        point,
                        direction,
                        n,
                        island,
                        raised=marker in raised,
                        split=split,
                    )
                if (
                    (
                        country in ("DE", "CH", "AT")
                        or marker in raised
                        or (country == "IT" and min(station, line.length - station) > 8)
                    )
                    and kind in {"zebra", "uncontrolled", "marked"}
                    and marker not in edge.signals
                ):
                    for side in (1, -1):
                        base = point - direction * side * 2.4
                        distance = margin(
                            base,
                            n * side,
                            half_span,
                            crossing_road,
                        )
                        xy = base + n * side * (distance + 0.64)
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
                self.crossings.append(
                    (point, zebra, island, marker in edge.signals, country == "CH")
                )
                self.paint.setdefault(cross, []).extend(bars)
                # Signal nodes often occur on both sides of the same zebra.
                # Stop bars span the approach lanes only, clear of the stripes.
                if country in ("CH", "AT", "DE", "SI") and any(
                    np.linalg.norm(point - q) < 6 for q in edge.signals
                ):
                    left, right = carriageway(edge)
                    middle = (
                        left
                        + (right - left)
                        * (edge.lanes - (edge.forward or edge.lanes // 2))
                        / edge.lanes
                    )
                    # A local flare widens the outer traffic lanes. Leave
                    # dividers and any cycle lanes on their original paths.
                    if local:
                        if not edge.cycle[0]:
                            left = local[0]
                        if not edge.cycle[1]:
                            right = local[1]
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
                        setback = 3.55
                        if measured:
                            signal = upstream_signal(edge, axis, direction, n, sign)
                            fit = aerial.stop(
                                axis, direction, n, a, b, sign, measured, signal
                            )
                            if fit and abs(fit.midpoint) + 0.5 < (
                                station if sign > 0 else line.length - station
                            ):
                                self.paint["white"].append(
                                    fit.bar(axis, direction, n, a, b)
                                )
                                if signal is not None:
                                    self.paint["gap"].append(
                                        fit.clearance(axis, direction, n, a, b)
                                    )
                                if i in repeated:
                                    row = approach_arrows.measured(
                                        aerial,
                                        edge,
                                        line,
                                        repeated[i],
                                        axis + direction * fit.midpoint,
                                        direction,
                                        n,
                                    )
                                    if row:
                                        self.paint["white"].extend(row)
                                        del repeated[i]
                                continue
                            setback = max(
                                setback,
                                0.5 * measured.length
                                + 0.8
                                + abs(measured.skew) * half_span,
                            )
                        base = axis - direction * sign * setback
                        self.paint["white"].append(
                            stroke([base + n * (a + 0.09), base + n * (b - 0.09)], 0.42)
                        )
            adjusted_road = self.asphalt[i] if adjusted else None
            for point, facing in signal_posts(edge):
                key = (tuple(point), facing)
                if key in signals:
                    continue
                signals.add(key)
                spot, _, n = frame(line, line.project(geo.Point(point)))
                # Prefer kerb-mounted signals on narrow city streets. Several
                # OSM traffic lights may refer to a single crossing.
                country = countries.at(point) if countries else city.country
                short = edge.width < 10 or country in ("CH", "FR")
                for sign in (
                    [1, -1] if short and edge.oneway and edge.lanes >= 2 else [facing]
                ):
                    distance = margin(spot, n * sign, edge.width / 2, adjusted_road)
                    self.props.append(
                        (
                            "light" if short else "signal",
                            spot + n * sign * (distance + 0.78),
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
                distance = margin(spot, n, edge.width / 2, adjusted_road)
                self.props.append(
                    (
                        "lamp",
                        spot + n * (distance + 0.75),
                        np.arctan2(-n[1], n[0]),
                    )
                )
        if survey:
            survey.repair_junctions(edges, self.asphalt, self.verge)
        self.index = geo.STRtree(self.asphalt)
        self.cycleways = []
        for line, location in cycleways:
            if location in crossings:
                continue
            crossings.add(location)
            point = geo.Point(location)
            if not len(self.index.query(point, predicate="dwithin", distance=16)):
                continue
            if detail and detail.area.intersects(point):
                continue
            country = countries.at(location) if countries else city.country
            found = cycle_paint.path_crossing(
                aerial, survey, line, *frame(line, line.project(point)), country
            )
            if found:
                path, bars = found
                self.cycleways.append(path)
                self.paint["yellow" if country == "CH" else "white"].extend(bars)
        self.cross_color = "yellow" if city.country == "CH" else "white"
        self.paints = {name: geo.STRtree(items) for name, items in self.paint.items()}
        self.refuges = geo.STRtree([geo.Point(p) for p, _ in self.island_signs])
        self.prop_index = geo.STRtree([geo.Point(p) for _, p, _ in self.props])
        self._grades(grades)
        if detail:
            detail.fit(self)

    def solid_lines(self, aerial, edge, line, station):
        """Fill only supported lengths of a mapped broken line. Retain the
        same lane offsets on the bend and let the crossing gap cut the end.
        """
        if edge.junction == "roundabout":
            return
        a, b = carriageway(edge)
        candidates = [
            (x, "yellow", 0.13)
            for side, x in enumerate((a, b))
            if edge.cycle[side] and not edge.cycle_solid[side]
        ]
        if edge.lanes == 2 and not edge.oneway and edge.divider == "dashed":
            candidates.append(((a + b) / 2, "white", 0.14))
        for offset, ink, width in candidates:
            lengths = {
                sign: aerial.solid(line, station, sign, offset, ink == "yellow")
                for sign in (-1, 1)
            }
            for sign, run in lengths.items():
                if not run and ink == "white" and lengths[-sign] >= 20:
                    run = aerial.solid(
                        line, station, sign, offset, False, obscured=True
                    )
                if run:
                    start, end = sorted([station, station + sign * run])
                    self.paint[ink].extend(
                        stripe(line, offset, start, end, None, width)
                    )

    def add_background(self, paths, scenery):
        """Append ground only. Never add lanes, street names or route edges.

        A driveway can terminate at a garage door or be mapped partway into
        the building. Clip these footprints to the existing solids instead
        of cutting buildings or water to fit an estimated access width.
        """
        self.spans, beds = bridge_decks.water_spans(self, scenery)
        self.beds = geo.STRtree(
            beds + self.cycleways + self.traction.survey_beds(self.survey)
        )
        if not paths:
            return
        lines, widths = zip(*paths)
        footprints = geo.buffer(
            lines, np.asarray(widths) / 2, quad_segs=3, cap_style="flat"
        )
        for tree in (scenery.solids, scenery.water):
            ids, obstacles = tree.query(footprints, predicate="intersects")
            for i, j in zip(ids, obstacles):
                footprints[i] = footprints[i].difference(tree.geometries[j])
        footprints = footprints[geo.area(footprints) > 0.2]
        self.asphalt = np.concatenate((self.asphalt, footprints))
        self.verge = np.concatenate((self.verge, footprints))
        self.index = geo.STRtree(self.asphalt)

    def _grades(self, survey=None):
        """Blend out sharp crossfall and span the river between bridgeheads."""
        terrain = self.terrain
        weights = np.zeros_like(terrain.grid)
        grades = np.zeros_like(weights)
        # Road samples on a common grid let different incoming streets share
        # an elevation without flattening whole blocks on steep hills.
        for bridge in [False, True]:
            selected = [
                i
                for i, e in enumerate(self.edges)
                if e.bridge == bridge and i not in self.decks
            ]
            if not selected:
                continue
            paths = self.lines[selected]
            if bridge:
                # A clipped endpoint can be over a valley. Fit the same full
                # span as the neighbour wherever both heads are in the DEM
                # apron. A curving span can enter this scene more than once.
                spans = set()
                for j, index in enumerate(selected):
                    span = self.edges[index].bridge_span
                    if span is None or max(map(abs, span.bounds)) > terrain.radius:
                        continue
                    paths[j] = None if span in spans else span
                    spans.add(span)
                paths = paths[~geo.is_missing(paths)]
            line = geo.segmentize(paths, 2.5)
            points, ids = geo.get_coordinates(line, return_index=True)
            h = terrain.level(points)
            if bridge:
                _, offset, count = np.unique(ids, return_index=True, return_counts=True)
                f = (np.arange(len(ids)) - offset[ids]) / (count[ids] - 1)
                h = (1 - f) * h[offset[ids]] + f * h[offset[ids] + count[ids] - 1]
            u, v = np.rint((points + terrain.radius) / terrain.step).astype(int).T
            weight = 5 if bridge else 1
            if not bridge and survey is not None and len(survey):
                structures = self.lines[[e.bridge for e in self.edges]]
                h, weight = road_grades.fit(
                    terrain, survey, points, ids, h, self.edges, selected, structures
                )
            np.add.at(weights, (v, u), weight)
            np.add.at(grades, (v, u), weight * h)
        k = ndimage.gaussian_filter(weights, 1.55)
        y = ndimage.gaussian_filter(grades, 1.55) / np.maximum(k, 0.001)
        terrain.grid += np.minimum(k * 8, 1) * (y - terrain.grid)
        bridge_decks.clearance(terrain, self.decks)

    def widen(self, i, at, direction, normal, span, measured, walk, local=None):
        """Blend surveyed kerbs and any wider visible bars into a through road."""
        half = self.edges[i].width / 2
        left, right = local or (-span, span)
        length = 2.6
        if measured:
            first = (left + right) / 2 + measured.across
            outer = first + (measured.count - 1) * measured.spacing
            extra = 0.43 + abs(measured.slope) * measured.length * 0.5
            left = min(left, first - extra)
            right = max(right, outer + extra)
            length = measured.length / 2 + abs(measured.skew) * span + 0.6
        if max(abs(left + half), abs(right - half)) <= 0.04:
            return
        for sign, limit in [(-1, left), (1, right)]:
            if sign * limit < half - 0.04:
                # Only a surveyed kerb may take away pavement. Taper the
                # cut outside the crossing to avoid a step at either end.
                outer = sign * (half + 1.6)
                cut = [
                    (-length - 5, outer),
                    (-length, limit),
                    (length, limit),
                    (length + 5, outer),
                ]
                shape = geo.Polygon([at + y * direction + x * normal for y, x in cut])
                self.asphalt[i] = self.asphalt[i].difference(shape)
        corners = [
            (-length - 5, -half + 0.28),
            (-length, left),
            (length, left),
            (length + 5, -half + 0.28),
            (length + 5, half - 0.28),
            (length, right),
            (-length, right),
            (-length - 5, half - 0.28),
        ]
        flare = geo.Polygon([at + y * direction + x * normal for y, x in corners])
        # Avoid creating spurs where the crossing is at a short segment
        # or bend. Another road may continue around the corner.
        flare = flare.intersection(self.asphalt[i].buffer(1.25, quad_segs=4))
        self.asphalt[i] = self.asphalt[i].union(flare)
        self.verge[i] = self.verge[i].union(flare.buffer(walk, quad_segs=4))

    def emit(self, bounds, mesh, prop, has_lamp=None, walks=None, live=None):
        tile = geo.box(*bounds)
        outer = tile.buffer(25, join_style="mitre")
        ids = self.index.query(outer)
        if not len(ids):
            return geo.Polygon()
        decks = [self.decks[i] for i in ids if i in self.decks]
        if decks:
            # The live car renderer needs ground outlines and paint. It
            # already gets the elevated way separately as a structure.
            for deck in decks:
                overpass(mesh, tile, deck)
            ids = np.array([i for i in ids if i not in self.decks], dtype=int)
            if not len(ids):
                return geo.Polygon()
        asphalt = self.asphalt[ids]
        beds = self.beds.query(outer)
        if len(beds):
            asphalt = np.concatenate((asphalt, self.beds.geometries[beds]))
        paved = areas(geo.union_all(asphalt, grid_size=0.00001))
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
        spans = self.spans.query(outer)
        if len(spans):
            wider = geo.union_all(
                [wider, *self.spans.geometries[spans]], grid_size=0.00001
            )
        # Make all polygons share the very same clipped boundary at a tile edge.
        wider = areas(wider)
        asphalt = areas(paved.intersection(tile))
        pavement = areas(wider.difference(paved).intersection(tile))
        inner = paved.boundary.intersection(tile)
        outside = wider.boundary.intersection(tile).difference(paved)
        if decks:
            ends = geo.union_all([d.entrances for d in decks])
            pavement = pavement.difference(ends)
            inner = inner.difference(ends)
            outside = outside.difference(ends)
        level = self.terrain.level
        tables = [t for t in self.raised if geo.contains_xy(outer, *t[0])]
        deck, height = raised_surface(asphalt, level, tables)
        tri, y = surface(mesh, "asphalt", deck, height, 0)
        surface(mesh, "paving", pavement, level, 0.13)
        kerb(mesh, inner, level)
        # A fitted bay or detailed survey can extend beyond the original
        # verge. Only build the outer wall where a sidewalk still exists.
        kerb(mesh, outside, level)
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
                    routed = self.lines[ids[ids < len(self.lines)]]
                    keep = geo.union_all(
                        geo.buffer(routed, AXIS_CLEARANCE, quad_segs=3)
                    )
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
            if "foreign_cross" in layers:
                other = "white" if self.cross_color == "yellow" else "yellow"
                layers[other] = layers[other].union(layers.pop("foreign_cross"))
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
            if "red" in layers and not layers["red"].is_empty:
                # All inks share the same draped height. Keep the bars,
                # medians and rail grooves out of the coloured background.
                occupied = geo.union_all(
                    [safety, *(s for k, s in layers.items() if k != "red")]
                )
                layers["red"] = layers["red"].difference(occupied)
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
