"""Register diagonal parking stripes inside independently mapped street bays."""

import numpy as np
import shapely as geo
from markings import stroke
from network import footprint
from ortho_paint import DISTANCE, STEP
from scipy.ndimage import map_coordinates, maximum_filter1d
from scipy.signal import find_peaks


def match(rgb, lo, hi, inner, outer, slope):
    """Require a long white edge and at least four regular white separators."""
    grey = rgb.min(axis=2).astype(float)
    x = (np.arange(grey.shape[1]) - grey.shape[1] // 2) * STEP

    def ridges(axis):
        sides = np.maximum(np.roll(grey, -4, axis), np.roll(grey, 4, axis))
        return np.clip((grey - 1.05 * sides - 1) / (8 + 0.13 * sides), 0, 1)

    support = ridges(0)[:, (lo < x) & (x < hi)].mean(axis=1)
    rails = DISTANCE[find_peaks(support, height=0.38, distance=5)[0]]
    edge = rails[abs(rails - inner) < 0.35]
    if len(edge) != 1:
        return
    # A second line may delineate the door zone. Never infer one.
    rails = rails[(rails == edge[0]) | (abs(rails - edge[0] + 1) < 0.25)]
    across = ridges(1)
    rows = np.flatnonzero((DISTANCE > inner + 0.12) & (DISTANCE < outer - 0.25))
    best, score = None, 0
    for skew in slope + np.arange(-0.14, 0.15, 0.02):
        pos = np.arange(len(x)) + skew * (DISTANCE[rows, None] - inner) / STEP
        grid = np.broadcast_to(rows[:, None], pos.shape)
        strength = map_coordinates(across, (grid, pos), order=1).mean(axis=0)
        peaks = find_peaks(strength, height=0.28, distance=22, prominence=0.18)[0]
        peaks = peaks[(x[peaks] > lo - 0.4) & (x[peaks] < hi + 0.4)]
        if len(peaks) < 4 or strength[peaks].mean() < 0.44:
            continue
        widths = np.diff(x[peaks]) / np.hypot(1, skew)
        if widths.min() < 2.2 or widths.max() > 3.25 or np.ptp(widths) > 0.35:
            continue
        if strength[peaks].sum() > score:
            best = rails, x[peaks], skew
            score = strength[peaks].sum()
    if best is None:
        return
    rails, xs, skew = best
    starts = np.full(len(xs), edge[0])
    if len(rails) == 2:
        # A separator may continue through the buffer. Verify each link
        # away from both bright rails, allowing a single cell of drift.
        rows = np.flatnonzero(
            (DISTANCE > rails[0] + 0.19) & (DISTANCE < rails[1] - 0.19)
        )
        pos = (xs + skew * (DISTANCE[rows, None] - inner)) / STEP + len(x) // 2
        grid = np.broadcast_to(rows[:, None], pos.shape)
        links = map_coordinates(maximum_filter1d(across, 3, 1), (grid, pos), order=1)
        starts[links.mean(axis=0) > 0.60] = rails[0]
    return rails, xs, skew, starts


def measured(aerial, line, bay):
    """Use the same observed separators for paint and illustrative car poses."""
    p = geo.get_coordinates(bay.exterior)
    stations = geo.line_locate_point(line, geo.points(p))
    start, end = stations.min(), stations.max()
    a, at, b = geo.get_coordinates(
        geo.line_interpolate_point(line, [start, (start + end) / 2, end])
    )
    d = (b - a) / np.linalg.norm(b - a)
    n = d[::-1] * [-1, 1]
    n *= np.sign((p - at).mean(axis=0) @ n)
    u, v = (p - at) @ d, (p - at) @ n
    inner, outer = v.min(), v.max()
    ends = abs(np.diff(v)) > 0.7 * np.ptp(v)
    if ends.sum() != 2 or not 4.2 < outer - inner < 6.5:
        return [], []
    slopes = np.diff(u)[ends] / np.diff(v)[ends]
    if np.ptp(slopes) > 0.25:
        return [], []
    slope = slopes.mean()
    intercepts = u - slope * (v - inner)
    lo, hi = intercepts.min(), intercepts.max()
    rgb = aerial.patch(at, n, d, (end - start) / 2 + 2)
    found = match(rgb, lo, hi, inner, outer, slope)
    if found is None:
        return [], []
    rails, xs, skew, starts = found
    axis = n + skew * d
    origin = at + inner * n
    facing = axis / np.linalg.norm(axis)

    # Follow a slightly oblique outer kerb, independent of the paint slope.
    def span(x):
        start = origin + x * d
        cut = geo.LineString([start - axis, start + (outer - inner) * axis])
        return cut.intersection(bay)

    spaces = []
    for x in (xs[:-1] + xs[1:]) / 2:
        cut = span(x)
        if cut.length < 4.5 or cut.geom_type != "LineString":
            continue
        point = np.asarray(cut.centroid.coords[0])
        if bay.covers(footprint(point, facing, 2.25, 0.91)):
            spaces.append((point, facing))
    if len(spaces) < 3:
        return [], []
    marks = [stroke([at + y * n + x * d for x in (lo, hi)]) for y in rails]
    for x, y in zip(xs, starts, strict=True):
        cut = span(x)
        if cut.length < 4.5 or cut.geom_type != "LineString":
            continue
        start = origin + x * d + (y - inner) * axis
        marks.append(stroke([start, cut.interpolate(-0.12).coords[0]]))
    return marks, spaces
