"""Bake pedestrian markings in the local road frame."""

import numpy as np
import shapely as geo
from markings import stroke
from network import carriageway
from ortho_paint import STEP
from scipy.ndimage import map_coordinates
from scipy.signal import find_peaks

ZEBRA = {"zebra", "zebra:paired", "ladder", "marked", "yes"}
REFUGE = 0.725  # half-width in metres
TABLE_TOP = 3.0  # half-length of the raised crossing in metres
TABLE_END = TABLE_TOP + 2.0


def raised_surface(asphalt, level, tables):
    """Split the asphalt at each ramp crease before triangulating and draping."""
    pieces = []
    for point, direction, half in tables:
        delta = direction * TABLE_END
        footprint = stroke([point - delta, point + delta], 2 * half + 1)
        inside = asphalt.intersection(footprint)
        if inside.area == 0:
            continue
        delta = direction * TABLE_TOP
        deck = stroke([point - delta, point + delta], 2 * half + 1)
        pieces.extend([inside.intersection(deck), inside.difference(deck)])
        asphalt = asphalt.difference(footprint)

    if not pieces:
        return asphalt, level

    def raised(xz):
        height = np.zeros(len(xz))
        for point, direction, half in tables:
            along = abs((xz - point) @ direction)
            across = abs((xz - point) @ (direction[::-1] * [-1, 1]))
            ramp = (TABLE_END - along) / (TABLE_END - TABLE_TOP)
            # Return to the base grade if the polygon extends into a junction.
            factor = np.clip(np.minimum(ramp, (half + 0.5 - across) * 2), 0, 1)
            np.maximum(height, 0.10 * factor, out=height)
        return level(xz) + height

    # A tile can cut the incline without touching the plateau. GEOS 3.14
    # crashes in segmentize on a collection containing an empty polygon.
    faces = [part for part in [asphalt, *pieces] if part.area > 0]
    return geo.GeometryCollection(faces), raised


def choker(edge, point, direction, normal):
    """Sidewalk build-outs at a mapped narrow crossing on an otherwise wide street."""
    half = edge.width / 2
    if edge.lanes > 2 or any(edge.parking) or any(edge.cycle):
        return geo.MultiPolygon(), half
    narrow = max(half - 1.65, edge.lanes * 1.5)
    if half - narrow < 0.2:
        return geo.MultiPolygon(), half
    # Keep the crossing itself straight and taper at both ends.
    outer = half + 0.5
    boundary = [
        (-4.25, outer),
        (-2.9, narrow + 0.2),
        (-2.3, narrow),
        (2.3, narrow),
        (2.9, narrow + 0.2),
        (4.25, outer),
    ]
    sides = [
        geo.Polygon([point + x * direction + sign * y * normal for x, y in boundary])
        for sign in (-1, 1)
    ]
    return geo.MultiPolygon(sides), narrow


def refuge(at, direction, normal):
    """Round the outer tips and leave the middle level for wheelchairs."""
    ends = []
    for sign in (-1, 1):
        a, b = at + direction * sign * 2.25, at + direction * sign * 4.25
        ends.append(
            stroke([a, b], 2 * REFUGE).union(geo.Point(b).buffer(REFUGE, quad_segs=4))
        )
    return geo.MultiPolygon(ends)


def transverse_lines(country, crossing):
    # Signal-controlled crossings in Germany usually have two dashed
    # transverse lines. Explicit stripes take precedence. "lines:paired"
    # denotes transverse lines, not the bars of a zebra crossing.
    return crossing in ("lines", "lines:paired", "dashes", "dashed") or (
        country == "DE" and crossing not in ZEBRA
    )


def crosswalk(
    country,
    width,
    crossing,
    at,
    direction,
    normal,
    island=False,
    raised=False,
    split=None,
):
    """Generate paint within the half-width of a tagged crossing."""
    dashed = transverse_lines(country, crossing)
    left, right = split or (-REFUGE, REFUGE)
    sides = [(-width, left), (right, width)] if island else [(-width, width)]
    for first, last in sides:
        if last - first < 0.65:
            continue
        if dashed:
            for distance in (-1.8, 1.8):
                for offset in np.arange(first + 0.12, last - 0.5, 1):
                    a = at + direction * distance + normal * offset
                    yield stroke([a, a + 0.5 * normal], 0.15)
        else:
            count = max(1, int(np.floor(last - first + 0.1)))
            for offset in np.arange(count) - (count - 1) * 0.5:
                c = at + normal * ((first + last) * 0.5 + offset)
                if raised:
                    for sign in (-1, 1):
                        axis = direction * sign
                        yield stroke(
                            [c + 0.4 * axis, c + (TABLE_TOP - 0.1) * axis], 0.5
                        )
                else:
                    yield stroke([c - 2 * direction, c + 2 * direction], 0.5)


def approaches(country, edge, line, station):
    """Short lengths of continuous lane line on faster Swiss approaches."""
    if (
        country != "CH"
        or edge.speed < 40
        or edge.lanes < 2
        or edge.divider != "dashed"
        or edge.junction == "roundabout"
    ):
        return []
    left, right = carriageway(edge)
    lane = (right - left) / edge.lanes
    if lane < 2:
        return []
    start, stop = max(station - 15, 0), min(station + 15, line.length)
    if edge.oneway:
        if not any(
            0 <= station - line.project(geo.Point(p)) <= 8 for p in edge.signals
        ):
            return []
        indices = range(1, edge.lanes)
        stop = station
    else:
        indices = [edge.lanes - (edge.forward or edge.lanes // 2)]
    strokes = []
    for i in indices:
        if (i == 1 and edge.bus[0]) or (i == edge.lanes - 1 and edge.bus[1]):
            continue
        strokes.extend(stripe(line, left + lane * i, start, stop, None, 0.14))
    return strokes


def _taper(rgb):
    """Fit a pair of converging white borders, then the oblique strokes inside."""
    grey = rgb.min(axis=2).astype(float)
    col = grey.shape[1] // 2
    # The 10 cm crop starts 2.5 m before the mapped base of the taper.
    rows = np.arange(25, 78)
    base = (np.roll(grey, -5, 1) + np.roll(grey, 5, 1)) / 2
    ridge = np.clip((grey - 1.035 * base - 1) / (0.18 * base + 5), 0, 1)
    borders = []
    for sign in (-1, 1):
        starts = sign * np.arange(3, 18)
        slopes = sign * np.arange(-0.34, 0.04, 0.01)
        x = starts[:, None, None] + slopes[:, None] * (rows - 25)
        scores = ridge[rows, col + np.rint(x).astype(int)].mean(axis=2)
        i, j = np.unravel_index(scores.argmax(), scores.shape)
        if scores[i, j] < 0.40:
            return
        borders.append((starts[i] * STEP, slopes[j]))
    (left, dl), (right, dr) = borders
    length = (right - left) / max(0.01, dl - dr)
    end = left + length * dl
    if not (1.3 <= right - left <= 2.8 and 5.5 <= length <= 11 and abs(end) < 0.7):
        return
    # A triangle may be unfilled. Require several regular, bright diagonals
    # separated by dark gaps before adding any internal stripes.
    base = (np.roll(grey, -5, 0) + np.roll(grey, 5, 0)) / 2
    bright = np.clip((grey - base - 2) / (6 + 0.24 * base), 0, 1)
    x, y = np.meshgrid(np.arange(-7, 8), np.arange(21, 105))
    offsets, slope, best = [], 0, 0
    for skew in np.arange(0.75, 2, 0.125):
        runs = map_coordinates(bright, (y + x * skew, col + x), order=1)
        support = runs.mean(axis=1)
        peaks = find_peaks(support, height=0.28, prominence=0.12, distance=7)[0]
        if len(peaks) < 3 or np.ptp(np.diff(peaks)) > 3:
            continue
        if support[peaks].sum() > best:
            best = support[peaks].sum()
            offsets = (peaks + 21 - 25) * STEP
            slope = skew
    return left, right, length, end, offsets, slope


def hatched_refuge(country, edge, line, station, aerial=None):
    """Taper the broken centre line around a mapped German refuge island.

    Keep the zebra and the island itself clear per R-FGÜ §3.3. Only apply
    hatching where at least three oblique strokes fit before another crossing.
    """
    wipe, paint = [], []
    if country != "DE" or edge.oneway or edge.lanes != 2:
        return wipe, paint
    point = geo.get_coordinates(line.interpolate(station))[0]
    if not any(np.linalg.norm(point - p) < 0.1 for p in edge.islands):
        return wipe, paint
    left, right = carriageway(edge)
    if right - left < 5.6:
        return wipe, paint
    center = (left + right) * 0.5
    markers = [line.project(geo.Point(p)) for p in edge.crossings + edge.signals]
    for side in [-1, 1]:
        length = station if side < 0 else line.length - station
        if length < 16 or any(0.1 < (d - station) * side < 18 for d in markers):
            continue
        # A straight taper on a sharp bend can reach a cycle lane.
        samples = geo.get_coordinates(
            geo.line_interpolate_point(
                line, station + side * np.array([1.0, 4.0, 9.0, 14.0, 15.0])
            )
        )
        if np.linalg.norm(samples[-1] - samples[0]) < 13.92:
            continue
        direction = (samples[-1] - samples[0]) / np.linalg.norm(
            samples[-1] - samples[0]
        )
        normal = direction[::-1] * [-1, 1]
        a = samples[1]
        b = samples[3] + normal * center * side
        first = a - normal * (REFUGE + 0.09)
        last = a + normal * (REFUGE + 0.09)
        offsets, skew = (2.0, 5.0, 8.0), 1.8
        if aerial:
            middle = (a + b) / 2
            rgb = aerial.patch(middle, direction, normal, 2)
            if np.count_nonzero(rgb) > 0.95 * rgb.size:
                taper = _taper(rgb)
                if taper is None:
                    # Do not reinstate a guessed dashed divider across a
                    # clearly visible stretch of bare asphalt at the island.
                    grey = rgb[29:125].min(axis=2).astype(float)
                    flank = np.maximum(np.roll(grey, 4, 1), np.roll(grey, -4, 1))
                    c = grey.shape[1] // 2
                    ridge = (grey > 1.13 * flank + 2)[:, c - 8 : c + 9]
                    if (
                        edge.divider == "dashed"
                        and np.median(grey) > 65
                        and not ridge.any()
                    ):
                        wipe.append(stroke([a, b], 2))
                    continue
                lo, hi, depth, end, offsets, skew = taper
                a = middle - direction * 5
                first, last = a + normal * lo, a + normal * hi
                b = a + direction * depth + normal * end
        area = geo.Polygon([first, b, last])
        wipe.append(stroke([a, b + direction * 0.1], 2.0))
        paint.append(stroke([first, b, last], 0.14))
        for offset in offsets:
            p = a + direction * offset
            slope = (normal + direction * skew) * 2
            bar = stroke([p - slope, p + slope], 0.31).intersection(area)
            if bar.area > 0.015:
                paint.append(bar)
    return wipe, paint


def table_marks(edge, station, point, direction, normal, country, raised=False):
    """Approach triangles for a mapped raised table, outside the stripe field."""
    if country not in ("FR", "SI"):
        return []
    left, right = carriageway(edge)
    if raised:
        # Mark both ramp faces across the full platform, including one-way roads.
        count = max(1, round((right - left) / 1.2))
        pitch = (right - left) / count
        side = normal * (0.42 * pitch)
        marks = []
        for i in range(count):
            at = point + normal * (left + pitch * (i + 0.5))
            for sign in (-1, 1):
                axis = direction * sign
                base = at + axis * (TABLE_END - 0.1)
                tip = at + axis * (TABLE_TOP + 0.1)
                marks.append(geo.Polygon([base - side, base + side, tip]))
        return marks
    line_length = geo.LineString(edge.points).length
    lane = (right - left) / edge.lanes
    pitch = 0.70 if country == "FR" else 1.0
    count = int(lane / pitch)
    result = []
    for i in range(edge.lanes):
        forward = edge.oneway or i >= edge.lanes - (edge.forward or edge.lanes // 2)
        for sign in (
            (1, -1) if edge.lanes == 1 and not edge.oneway else (1 if forward else -1,)
        ):
            if (station if sign > 0 else line_length - station) < 4.1:
                continue
            axis = direction * sign
            at = point + normal * (left + lane * (i + 0.5))
            for offset in (np.arange(count) - (count - 1) / 2) * pitch:
                p = at + normal * offset - axis * 4
                result.append(
                    geo.Polygon(
                        [
                            p - pitch * 0.49 * normal,
                            p + pitch * 0.49 * normal,
                            p + axis * 1.45,
                        ]
                    )
                )
    return result


def turn_arrows(edge, line):
    """Paint one row for explicitly tagged through, left and right lanes."""
    if not (edge.turn_lanes or edge.reverse_turns) or line.length < 15:
        return []
    left, right = carriageway(edge)
    lane = (right - left) / edge.lanes
    if lane < 2.1:
        return []
    result = []
    for sign, columns in ((1, edge.turn_lanes), (-1, edge.reverse_turns)):
        if not columns or len(columns) > edge.lanes:
            continue
        # Stay before any final crossing or stop point rather than cutting
        # an arrow in half. Reverse tags run from the opposite kerb.
        run = line if sign == 1 else line.reverse()
        markers = [
            run.project(geo.Point(p))
            for p in edge.crossings + edge.signals + edge.tables
        ]
        last = min((t for t in markers if run.length - t < 16), default=run.length)
        station = last - 9
        if station < 5 or any(abs(t - station) < 7 for t in markers):
            continue
        a, at, b = geo.get_coordinates(
            geo.line_interpolate_point(run, station + np.array([-3, 0, 3]))
        )
        if np.linalg.norm(b - a) < 5.9:
            continue
        direction = (b - a) / np.linalg.norm(b - a)
        normal = direction[::-1] * [-1, 1]
        for j, text in enumerate(columns):
            i = edge.lanes - len(columns) + j if sign > 0 else len(columns) - 1 - j
            if (i == 0 and edge.bus[0]) or (i == edge.lanes - 1 and edge.bus[1]):
                continue
            center = at + normal * sign * (left + lane * (i + 0.5))
            result.extend(arrow(text, center, direction, normal))
    return result


def arrow(text, center, direction, normal):
    """One lane arrow at a tagged or measured site."""
    result = []
    choices = set(text.split(";"))
    if "through" in choices:
        result.append(stroke([center - 2.65 * direction, center + direction], 0.19))
        tip = center + 2.75 * direction
        base = center + 0.78 * direction
        result.append(geo.Polygon([tip, base + 0.43 * normal, base - 0.43 * normal]))
    for kind, side in (("left", -1), ("right", 1)):
        if kind not in choices:
            continue
        across = normal * side
        elbow = center + 0.24 * across + 0.36 * direction
        result.append(
            stroke(
                [center - 2.65 * direction, center - 0.62 * direction, elbow],
                0.19,
            )
        )
        result.append(
            geo.Polygon(
                [
                    elbow + 0.7 * across + 1.25 * direction,
                    elbow - 0.31 * across + 0.56 * direction,
                    elbow + 0.29 * across - 0.48 * direction,
                ]
            )
        )
    return result


def stripe(line, offset, start, end, dash, width):
    if end <= start + 0.1:
        return []
    # Offset in the direction of travel. Keep phase along bends by
    # interpolating the ends of each dash on the original centreline.
    runs = np.arange(start, end, sum(dash)) if dash else np.array([start])
    stops = np.minimum(runs + dash[0], end) if dash else np.array([end])
    if dash:
        d = np.stack([runs, (runs + stops) * 0.5, stops], axis=1)
    else:
        d = np.linspace(start, end, max(2, int((end - start) / 2) + 1))[None, :]
    samples = np.stack([d - 0.36, d, d + 0.36], axis=-1).clip(0, line.length)
    p = geo.get_coordinates(geo.line_interpolate_point(line, samples)).reshape(
        *samples.shape, 2
    )
    tangent = p[:, :, 2] - p[:, :, 0]
    tangent /= np.maximum(np.linalg.norm(tangent, axis=-1, keepdims=True), 0.001)
    xy = p[:, :, 1] + offset * tangent[:, :, ::-1] * [-1, 1]
    return geo.buffer(
        geo.linestrings(xy), width * 0.5, cap_style="flat", join_style="mitre"
    )
