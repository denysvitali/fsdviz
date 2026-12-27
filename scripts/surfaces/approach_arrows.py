"""Confirm repeated turn arrows upstream of a signal in public orthophotos."""

from collections import defaultdict

import numpy as np
import shapely as geo
from crossings import arrow
from markings import stroke
from network import carriageway
from ortho_paint import DISTANCE, STEP
from scipy.signal import find_peaks


def continuations(edges, lines):
    """Only propagate tags over one unambiguous, straight OSM way split."""
    starts = defaultdict(list)
    for i, edge in enumerate(edges):
        starts[edge.a, edge.name].append(i)
    result = {}
    for i, edge in enumerate(edges):
        candidates = starts.get((edge.b, edge.name), ())
        if (
            len(candidates) != 1
            or not (edge.name and edge.oneway and edge.signals)
            or edge.turn_lanes
            or edge.reverse_turns
            or not 2 <= edge.lanes <= 5
        ):
            continue
        j = candidates[0]
        other = edges[j]
        tags = other.turn_lanes
        if (
            not other.oneway
            or edge.lanes != other.lanes
            or edge.layer != other.layer
            or any(e.junction or any(e.bus) or any(e.parking) for e in (edge, other))
            or len(tags) != edge.lanes
            or "through" not in tags
            or not set(tags) <= {"left", "through", "right"}
            or max(abs(np.subtract(carriageway(edge), carriageway(other)))) > 0.4
        ):
            continue
        a, b = lines[i], lines[j]
        if (
            min(a.length, b.length) > 8
            and a.interpolate(-8).distance(b.interpolate(8)) > 15.88
        ):
            result[i] = tags
    return result


def match(rgb, centers, tags):
    """Match narrow white shafts with dark gaps at both ends and a flared tip."""
    grey = rgb.min(axis=2).astype(float)
    # The aerial sampler uses 10 cm cells. Search for a common tail row
    # 7–11 metres upstream from the stop bar, six metres past crop centre.
    tails = np.flatnonzero((DISTANCE >= -5) & (DISTANCE <= -1))
    x = (np.arange(grey.shape[1]) - grey.shape[1] // 2) * STEP

    def fraction(mask, a, b):
        sums = np.pad(mask.cumsum(axis=0), ((1, 0), (0, 0)))
        return (sums[tails + b] - sums[tails + a]) / (b - a)

    def sides(d, combine):
        return combine(np.roll(grey, d, 1), np.roll(grey, -d, 1))

    ridge = (grey > 1.17 * sides(4, np.maximum) + 2) & (grey > 23)
    quiet = np.maximum(fraction(ridge, -8, -1), fraction(ridge, 62, 68))
    stem = fraction(ridge, 1, 28) - quiet
    # A through head flares on both sides. A bent arrow has a white
    # arm on the tagged side and bare asphalt on the opposite side.
    wings = sides(3, np.minimum) > 1.15 * sides(7, np.maximum) + 1.5
    heads = {"through": fraction(wings, 32, 45)}
    for tag, side in [("left", -1), ("right", 1)]:
        arm = np.roll(grey, -4 * side, 1)
        background = np.maximum(np.roll(grey, 5 * side, 1), np.roll(grey, -8 * side, 1))
        heads[tag] = fraction(arm > 1.15 * background + 1.5, 31, 49)
    hits = [[] for _ in tails]
    for center, tag in zip(centers, tags, strict=True):
        cols = np.flatnonzero(abs(x - center) <= 0.8)
        if not len(cols) or cols[0] < 8 or cols[-1] >= len(x) - 8:
            continue
        for i, col in enumerate(cols[stem[:, cols].argmax(axis=1)]):
            if stem[i, col] < 0.74 or heads[tag][i, col] < 0.48:
                continue
            hits[i].append((tag, col, stem[i, col]))
    k = max(range(len(hits)), key=lambda i: sum(h[2] for h in hits[i]))
    if len(hits[k]) < 2 or not any(tag == "through" for tag, _, _ in hits[k]):
        return []
    return [(tag, col, tails[k]) for tag, col, _ in hits[k]]


def split_heads(rgb, row):
    """Recover open arrowheads only if two lanes resolve all three strokes."""
    grey = rgb.min(axis=2).astype(float)
    sizes = []
    for tag, col, tail in row:
        if tag != "through":
            continue
        patch = grey[tail:, col - 7 : col + 8]
        profile = patch[34:40].mean(axis=0)
        peaks = find_peaks(
            profile, distance=2, prominence=max(5, profile.mean() * 0.08)
        )[0]
        if len(peaks) != 3 or abs(peaks[1] - 7) > 1:
            continue
        if np.ptp(np.diff(peaks)) > 1 or not 5 <= peaks[2] - peaks[0] <= 8:
            continue
        # The three legs should merge into a single bright tip with clean
        # asphalt beyond it. Estimate arrow length separately from width.
        tip = patch[47:65]
        light = tip[:, 6:9].max(axis=1)
        sides = np.maximum(tip[:, 1], tip[:, -2])
        rows = np.flatnonzero(light > 1.15 * sides + 2)
        if len(rows) >= 9 and rows[-1] < 16:
            sizes.append((peaks[2] - peaks[0], rows[-1] + 47))
    if len(sizes) >= 2 and np.ptp(sizes, axis=0).max() <= 2:
        return np.median(sizes, axis=0) * STEP


def open_arrow(tag, tail, direction, normal, size):
    width, length = size
    base = tail + 3.4 * direction
    tip = tail + length * direction
    if tag == "through":
        shaft = [tail, tip]
        wings = [base - width * 0.5 * normal, tip, base + width * 0.5 * normal]
    else:
        side = width * normal * (1 if tag == "right" else -1)
        tip += 0.7 * side
        shaft = [tail, base, tip]
        wings = [base + 0.7 * side, tip, tip - 1.15 * side - 1.1 * direction]
    # A mitred join at this acute angle would overshoot the measured tip.
    return [
        stroke(shaft, 0.18),
        geo.LineString(wings).buffer(0.085, cap_style="flat", join_style="bevel"),
    ]


def measured(aerial, edge, line, tags, stop, direction, normal):
    """Use the independently detected stop bar as the row's reference."""
    at = line.project(geo.Point(stop))
    left, right = carriageway(edge)
    width = (right - left) / edge.lanes
    if at < 14 or line.length - at > 18 or not 2.6 <= width <= 4:
        return []
    if any(
        1 < at - line.project(geo.Point(p)) < 14
        for p in edge.crossings + edge.signals + edge.tables
    ):
        return []
    start = np.asarray(line.interpolate(at - 12).coords[0])
    if abs((stop - start) @ normal) > 0.45:
        return []
    centers = left + width * (np.arange(edge.lanes) + 0.5)
    rgb = aerial.patch(stop - 6 * direction, direction, normal, edge.width / 2)
    row = match(rgb, centers, tags)
    size = split_heads(rgb, row) if row else None
    result = []
    for tag, col, start in row:
        x = (col - rgb.shape[1] // 2) * STEP
        tail = stop + x * normal + (DISTANCE[start] - 6) * direction
        if size is None:
            result.extend(arrow(tag, tail + 2.9 * direction, direction, normal))
        else:
            result.extend(open_arrow(tag, tail, direction, normal, size))
    return result
