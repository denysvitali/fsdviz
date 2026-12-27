"""Recover short Swiss cycle lanes and hatched shoulders at crossings.

A single long OSM way can have a short painted cycle lane across a side
street. Require repeated yellow dashes, a parallel white boundary and
surveyed asphalt independently. Keep the graph and driving lanes unchanged.
"""

from collections import defaultdict

import numpy as np
import shapely as geo
from markings import stroke
from ortho_paint import STEP
from road_survey import transverse
from scipy import ndimage
from scipy.signal import find_peaks, peak_widths

OFFSETS = np.arange(-68, 69) * STEP


def path_crossing(aerial, survey, line, point, direction, normal, country):
    """Verify a separate path's own zebra against imagery and cadastral edges."""
    if not aerial or not survey or not survey.roads:
        return None
    pattern = aerial.crossing(point, direction, normal, 2.0, country)
    if pattern is None or abs(pattern.distance) > 1.8 or pattern.count > 5:
        return None
    # Trace only the paved strip connected to this point. Parallel
    # carriageways on the far side of an island have their own crossings.
    corridor = line.intersection(geo.Point(point).buffer(55)).buffer(2.1, quad_segs=4)
    for part in geo.get_parts(survey.asphalt(corridor)):
        if not geo.contains_xy(part, *point):
            continue
        stripes = []
        for bar in pattern.bars(point, direction, normal):
            visible = bar.intersection(part)
            if visible.area < 0.5 * bar.area:
                break
            stripes.append(visible)
        else:
            return part, stripes
    return None


def ridge(data):
    """A paint-width feature should stand out from both flanks."""
    narrow = ndimage.uniform_filter1d(data, 2, axis=1)
    wide = ndimage.uniform_filter1d(data, 5, axis=1)
    return narrow - np.maximum(np.roll(wide, 4, axis=1), np.roll(wide, -4, axis=1))


def match(rgb):
    """Return longitudinal and lateral positions of a corroborated dash run."""
    r, g, b = rgb.astype(np.float32).transpose(2, 0, 1)
    light = (r + g + b) / 3
    chroma = np.minimum(r, g) - b - 0.35 * abs(r - g)
    brightness = ridge(light)
    colour = ridge(chroma)

    def smooth(values):
        return ndimage.uniform_filter1d(values, 4, axis=0)

    mask = (
        (smooth(colour + 0.2 * brightness) > 7)
        & (smooth(chroma) > 12)
        & (smooth(light) > 41)
        & (abs(OFFSETS) > 2.35)
        & (abs(OFFSETS) < 4.4)
    )
    # Reject continuous lines and broad patches before searching for a kerb.
    mask = ndimage.binary_closing(mask, np.ones((3, 1)))
    labels, _ = ndimage.label(mask, np.ones((3, 3)))
    white = smooth(brightness - np.maximum(colour, 0))
    runs = []
    for ident, (u, v) in enumerate(ndimage.find_objects(labels), 1):
        if not (5 <= u.stop - u.start <= 17 and 1 <= v.stop - v.start <= 6):
            continue
        points = np.argwhere(labels[u, v] == ident)
        row, column = points.mean(axis=0) + [u.start, v.start]
        lateral = (column - len(OFFSETS) // 2) * STEP
        outward = np.sign(lateral) * (OFFSETS - lateral)
        window = white[max(0, round(row) - 9) : round(row) + 10]
        peak = window.mean(axis=0) * ((outward > 1.2) & (outward < 1.95))
        if peak.max() < 7:
            continue
        outer = OFFSETS[peak.argmax()]
        if (window[:, abs(OFFSETS - outer) <= 0.18].max(axis=1) > 6).mean() < 0.55:
            continue
        at = row * STEP
        run = []
        for previous in runs:
            s, x, y = previous[-1]
            if (
                1.55 < at - s < 2.45
                and abs(lateral - x) < 0.3
                and abs((outer - lateral) - (y - x)) < 0.24
                and len(previous) > len(run)
            ):
                run = previous
        if not run:
            runs.append(run)
        run.append((at, lateral, outer))

    found = max(runs, key=len, default=[])
    if len(found) >= 5:
        # Even-sized smoothing windows shift both axes half a pixel.
        return np.array(found).T - STEP / 2
    return None


def hatching(rgb, half):
    """Recover a white guide and repeated oblique bars, looking outwards."""
    if len(rgb) < 155:
        return None
    # The guide is a thin, continuous white ridge near the through lanes.
    light = rgb.min(axis=2).astype(np.float32)
    narrow = ndimage.uniform_filter1d(light, 2, axis=1)
    signal = ndimage.uniform_filter1d(ridge(light) / (narrow + 15), 5, axis=0)
    support = ndimage.maximum_filter1d(np.clip((signal - 0.015) / 0.1, 0, 1), 3, axis=1)
    guide = ndimage.uniform_filter1d(support, 155, axis=0, mode="constant")
    offset = np.arange(light.shape[1]) * STEP
    strength = guide.max(axis=0) + np.clip(signal, 0, 0.5).mean(axis=0)
    j = np.argmax(strength * (abs(offset - half) <= 0.55))
    if guide[:, j].max() < 0.70 or not 25 <= j <= 45:
        return None

    # Sample along diagonal rays from that guide. Intensity relative to
    # the flanking gaps keeps a bar visible under a cast shadow.
    bar = ndimage.uniform_filter1d(light, 2, axis=0)
    base = ndimage.uniform_filter1d(light, 7, axis=0)
    side = (np.roll(base, -10, axis=0) + np.roll(base, 10, axis=0)) / 2
    contrast = np.clip((bar - side) / (bar + 25), -0.07, 0.2)
    contrast[:10] = contrast[-10:] = 0
    across = np.arange(2, 13)

    def sample(rows, slope):
        y = rows[:, None] - slope * across
        x = np.broadcast_to(j + across, y.shape)
        return ndimage.map_coordinates(contrast, (y, x), order=1).mean(axis=1)

    best, quality = None, 0
    for slope in np.arange(1.2, 2.3, 0.2):
        profile = ndimage.uniform_filter1d(sample(np.arange(len(bar)), slope), 4)
        peaks = find_peaks(profile, height=0.045, distance=22, prominence=0.045)[0]
        # Split at missed bars instead of inventing an unobserved continuation.
        split = np.flatnonzero(abs(np.diff(peaks) - 31) > 6) + 1
        for group in np.split(peaks, split):
            if len(group) < 5 or guide[group, j].mean() < 0.52:
                continue
            aligned = profile[group].mean()
            # A perpendicular stripe, broad reflection or parked vehicle
            # should score poorly once the observation angle is reversed.
            middle = group - slope * across.mean()
            reverse = sample(middle - slope * across.mean(), -slope).mean()
            flat = sample(middle, 0).mean()
            if aligned < max(0.085, reverse + 0.06, flat + 0.032):
                continue
            score = (aligned - reverse) * len(group)
            if score > quality:
                widths = peak_widths(profile, group)[0] * STEP / np.hypot(1, slope)
                width = np.clip(np.median(widths), 0.25, 0.6)
                best = (j - 0.5) * STEP, group * STEP, slope, width
                quality = score
    return best


def hatch_paint(survey, line, station, sign, side, travel, pattern):
    """Confine diagonal paint to the surveyed taper outside the guide."""
    offset, positions, slope, width = pattern
    positions = positions + travel[0]
    start = max(travel[0], positions[0] - 3)
    end = min(travel[-1], positions[-1] + 7)
    d = np.linspace(start, end, int(end - start) + 2)
    _, p, n = transverse(line, station + sign * d)
    guide = p + n * (side * offset)
    outside = guide + n * (side * 1.65)
    area = geo.Polygon(np.vstack([guide, outside[::-1]]))
    if not area.is_valid:
        return
    paved = survey.asphalt(area)
    axis = stroke(guide)
    if paved.area < 0.6 * len(d) or paved.area > 1.55 * len(d):
        return
    _, p, n = transverse(line, station + sign * positions)
    a = p + n * (side * offset)
    _, p, n = transverse(line, station + sign * (positions - 1.65 * slope))
    b = p + n * (side * (offset + 1.65))
    bars = [
        stroke([v, w], width).intersection(paved) for v, w in zip(a, b, strict=True)
    ]
    bars = [bar for bar in bars if bar.area > width * 0.8]
    if len(bars) >= 5:
        # Existing surveyed approaches supply the shoulder. The renderer
        # finally clips all paint, including this guide, to that asphalt.
        yield geo.Polygon(), [], [axis, *bars]


def eligible(edge):
    return not (
        edge.lanes != 2
        or edge.oneway
        or edge.junction
        or any(edge.cycle + edge.bus + edge.parking)
        or edge.fixed_width
        or edge.bridge
        or edge.layer
    )


def markers(edge):
    return (*edge.crossings, *edge.chokers, *edge.tables, *edge.islands)


def continuations(edges, lines):
    """Look across a side street only along a single nearly straight OSM way."""
    starts, ends = defaultdict(list), defaultdict(list)
    for i, edge in enumerate(edges):
        if edge.way and eligible(edge):
            starts[edge.way, edge.a].append(i)
            ends[edge.way, edge.b].append(i)

    def straight(left, right):
        a, b = lines[left], lines[right]
        if (
            left == right
            or min(a.length, b.length) < 4
            or abs(edges[left].width - edges[right].width) > 0.6
        ):
            return False
        return a.interpolate(-4).distance(b.interpolate(4)) > 7.7

    result = {}
    for i, edge in enumerate(edges):
        if not (edge.crossings and edge.way and eligible(edge)):
            continue
        before, after = ends[edge.way, edge.a], starts[edge.way, edge.b]
        previous = before[0] if len(before) == 1 and straight(before[0], i) else None
        following = after[0] if len(after) == 1 and straight(i, after[0]) else None
        if previous is None and following is None:
            continue
        ids = [j for j in (previous, i, following) if j is not None]
        points = [edges[ids[0]].points[0]]
        obstacles = []
        for j in ids:
            points.extend(edges[j].points[1:])
            obstacles.extend(markers(edges[j]))
        result[i] = (
            geo.LineString(points),
            lines[previous].length if previous is not None else 0,
            obstacles,
        )
    return result


def shoulders(aerial, survey, edge, line, station, continuation=None):
    """Yield tapered pavement and paint only inside the cadastral road."""
    if not eligible(edge):
        return
    line, shift, events = continuation or (line, 0, markers(edge))
    station += shift
    obstacles = [line.project(geo.Point(p)) - station for p in events]
    for sign, room in ((-1, station), (1, line.length - station)):
        for delta in obstacles:
            if delta * sign > 3:
                room = min(room, delta * sign / 2)
        if room < 18:
            continue
        travel = np.arange(4, min(room - 1.6, 50), STEP)
        _, p, n = transverse(line, station + sign * travel)
        basis = np.vstack([p, p + n])
        metric = np.transpose(aerial.project.transform(*aerial.city.inverse(*basis.T)))
        a, b = np.split(metric, 2)
        pixels = a[:, None] + (b - a)[:, None] * OFFSETS[None, :, None]
        rgb = aerial.pixels(pixels)
        found = match(rgb)
        for side in (-1, 1):
            if found is not None and side * found[1][0] > 0:
                continue
            pattern = hatching(rgb[:, len(OFFSETS) // 2 :: side], edge.width / 2)
            if pattern:
                yield from hatch_paint(
                    survey, line, station, sign, side, travel, pattern
                )
        if found is None:
            continue
        d, x, y = found
        d += travel[0]
        outer = np.sign(y[0])
        half = edge.width / 2
        if max(abs(y)) > half + 3:
            continue
        # Follow the curve between observations. End before the next crossing
        # and fade into the existing shoulder where supporting imagery ends.
        start, end = d[0] - 0.5, d[-1] + 0.5
        distances = np.r_[start, d, end]
        _, centers, normals = transverse(line, station + sign * distances)
        paint = centers + np.interp(distances, d, y)[:, None] * normals
        ends = np.array([max(2, start - 9), min(end + 9, room - 1.5)])
        _, at, normal = transverse(line, station + sign * ends)
        rim = at + outer * (half - 0.15) * normal
        region = geo.Polygon(
            np.vstack(
                [
                    rim[0],
                    paint + outer * normals * 0.28,
                    rim[1],
                    at[1],
                    centers[::-1],
                    at[0],
                ]
            )
        )
        if not region.is_valid:
            continue
        added = survey.asphalt(region)
        yellow = []
        for p, n, offset in zip(centers[1:-1], normals[1:-1], x, strict=True):
            tangent = n[::-1] * [1, -1]
            center = p + offset * n
            yellow.append(stroke([center - tangent * 0.5, center + tangent * 0.5]))
        white = stroke(paint)
        edge_paint = added.intersection(white)
        if added.covers(geo.union_all(yellow)) and edge_paint.area > 0.85 * white.area:
            yield added, yellow, [edge_paint]
