"""Register tagged zebra crossings against public aerial surveys.

Sample small crops along the mapped road. Look for a repeated, approximately
one-metre painted pattern that persists along the road. Ignore ambiguous
patches (cars, roofs, trees and most shadows) and leave the mapped layout
alone. No imagery is needed by the street viewer.
"""

from contextlib import contextmanager
from dataclasses import dataclass, replace
from functools import lru_cache

import numpy as np
import rasterio
import shapely as geo
from markings import stroke
from pyproj import Transformer
from pyproj.enums import TransformDirection
from rasterio.windows import Window
from scipy import ndimage

STEP = 0.10
DISTANCE = np.arange(-75, 76) * STEP
PITCH = np.arange(0.9, 1.171, 0.015)
SLOPE = np.arange(-0.24, 0.241, 0.03)


@dataclass(frozen=True)
class Pattern:
    distance: float  # displacement from the mapped node, along the road
    across: float  # lateral offset of the first bar at the crossing centre
    count: int
    spacing: float
    slope: float  # lateral drift of each bar per metre along the road
    skew: float  # longitudinal shift of the crossing across the road
    length: float
    red: bool = False

    def bars(self, at, direction, normal):
        for i in range(self.count):
            x = self.across + i * self.spacing
            y = self.distance + self.skew * x
            center = (
                at + normal * (x + self.slope * (y - self.distance)) + direction * y
            )
            dy = (direction + self.slope * normal) * (self.length / 2)
            yield stroke([center - dy, center + dy], 0.5)


@lru_cache(maxsize=32)
def kernel(radius):
    x = np.arange(-radius, radius + 1) * STEP
    return np.exp(-2j * np.pi * x[:, None] / PITCH).astype(np.complex64)


@lru_cache(maxsize=1)
def align():
    return np.exp(
        2j * np.pi * DISTANCE[:, None, None] * SLOPE[None, :, None] / PITCH
    ).astype(np.complex64)


def evidence(rgb, yellow):
    r, g, b = np.moveaxis(rgb.astype(np.float32), -1, 0)
    if yellow:
        # Use chroma relative to local intensity so that stripes remain
        # detectable under a tree canopy without accepting green foliage.
        diff = np.minimum(r, g) - b
        return (
            np.clip(
                (diff - 4 - g * 0.043 + 7.5 * np.clip((78 - r) / 40, 0, 1))
                / (6 + g * 0.105),
                0,
                1,
            )
            * np.clip((r - 0.81 * g + 1) / (2 + 0.08 * g), 0, 1)
            * np.clip((r - 21) / 25, 0, 1)
        )
    light = (r + g + b) / 3
    base = ndimage.uniform_filter1d(light, 17, axis=1)
    # On an overcast day a stripe in deep shade may read 45 against
    # asphalt at 32. Require a consistent fractional contrast in that case.
    return np.clip((light - 21) / 16, 0, 1) * np.clip(
        (light - base - 0.034 * base - 0.5) / (0.148 * base + 1), 0, 1
    )


def match(rgb, half, yellow):
    """Find a coherent train of bars, then re-fit individual bar endpoints."""
    mask = evidence(rgb, yellow)
    if mask.max() < 0.25 or mask.sum() < 80:
        return None
    radius = (mask.shape[1] - 1) // 2
    # The phase changes linearly along oblique bars. Estimate it over
    # three metres before measuring the outer bars or the crossing depth.
    harmonics = mask @ kernel(radius)
    spectrum = ndimage.uniform_filter1d(harmonics[:, None, :] * align(), 31, axis=0)
    energy = abs(spectrum)
    window = (abs(DISTANCE) <= 3.1)[:, None, None]
    weight = 1 - abs(DISTANCE)[:, None, None] / 24
    row, a, b = np.unravel_index(np.argmax(energy * window * weight), spectrum.shape)
    if energy[row, a, b] < (3.4 if yellow else 4.3):
        return None
    pitch = PITCH[b]
    slope = SLOPE[a]
    phase = -np.angle(spectrum[row, a, b]) * pitch / (2 * np.pi)
    x = phase + pitch * np.arange(-21, 22)
    x = x[np.abs(x + DISTANCE[row] * slope) < half + 0.43]
    if len(x) < 3:
        return None
    # Sample paint and both adjacent gaps, separately per bar. The gaps
    # distinguish a crossing from e.g. a uniform white van or a tiled roof.
    pos = x[None, :] + DISTANCE[:, None] * slope
    t = np.broadcast_to(np.arange(len(mask))[:, None], pos.shape)
    smooth = ndimage.uniform_filter1d(mask, 3, axis=1)

    def sample(dx):
        return ndimage.map_coordinates(smooth, (t, (pos + dx) / STEP + radius), order=1)

    contrast = sample(0) - (sample(-pitch / 2) + sample(pitch / 2)) * 0.5
    support = ndimage.uniform_filter1d(contrast, 29, axis=0)
    strength = support[row - 6 : row + 7].max(axis=0)
    # A covered middle bar is plausible. An isolated peak outside the
    # repeated pattern is more likely another painted symbol.
    observed = np.flatnonzero(strength > (0.17 if yellow else 0.24))
    if len(observed) < 3 or strength[observed].mean() < (0.26 if yellow else 0.33):
        return None
    runs = np.split(observed, np.where(np.diff(observed) > 2)[0] + 1)
    idx = max(runs, key=lambda run: strength[run].sum())
    first, last = idx[0], idx[-1]
    count = last - first + 1
    if count < max(3, int(half * 1.2)) or len(idx) < count * 0.72:
        return None
    # Regress endpoints on individually visible stripes. For faint or
    # partly occluded ones keep the nominal depth and centre.
    fitted = []
    smoothed = ndimage.uniform_filter1d(contrast, 5, axis=0)
    for j in idx:
        on = smoothed[:, j] > max(0.14, strength[j] * 0.44)
        on &= abs(DISTANCE - DISTANCE[row]) < 3.45
        on = ndimage.binary_closing(on, structure=np.ones(6))
        visible = np.flatnonzero(on)
        if len(visible) < 18:
            continue
        lo, hi = DISTANCE[visible[0]], DISTANCE[visible[-1]]
        if 2.55 < hi - lo < 6:
            fitted.append((x[j], (hi + lo) / 2, hi - lo + STEP))
    distance, skew, length = DISTANCE[row], 0.0, 4.0
    if len(fitted) >= 3:
        offsets, centers, lengths = np.array(fitted).T
        slope_y, mid = np.polyfit(offsets, centers, 1)
        if (
            abs(slope_y) <= 0.36
            and np.median(abs(centers - mid - slope_y * offsets)) < 0.28
        ):
            skew, distance = slope_y, mid
        else:
            distance = np.median(centers)
        length = np.clip(np.median(lengths), 3.4, 5.9)
    across = x[first] + slope * distance
    far = across + (count - 1) * pitch
    if abs(distance) > 3 or max(abs(across), abs(far)) > half + 0.28:
        return None
    if abs((across + far) * 0.5) > max(0.86, half * 0.22):
        return None
    return Pattern(distance, across, int(count), pitch, slope, skew, length)


def red_backing(rgb, pattern):
    """Compare the gaps between bars with asphalt at both ends of each gap.

    Shade can leave even red paint with a blue cast. Require a consistent
    increase in red relative to *both* other channels across the crossing.
    """
    if pattern.count < 5:
        return False
    x = pattern.across + (np.arange(pattern.count - 1) + 0.5) * pattern.spacing
    half = pattern.length / 2
    outside = half + np.linspace(0.75, 1.85, 9)
    offsets = np.stack([-outside, np.linspace(0.4 - half, half - 0.4, 9), outside])
    y = offsets[:, :, None] + pattern.skew * x
    u = (x + pattern.slope * y) / STEP + (rgb.shape[1] - 1) / 2
    v = (pattern.distance + y - DISTANCE[0]) / STEP
    if v.min() < 0 or v.max() >= len(rgb):
        return False
    r, g, b = [
        np.median(ndimage.map_coordinates(c, (v, u), order=1), axis=1)
        for c in np.moveaxis(rgb.astype(np.float32), -1, 0)
    ]

    def redder(channel):
        before, middle, after = (r - channel) / np.maximum(channel, 55)
        return middle > np.maximum(before, after) + 0.04

    valid = (g.min(axis=0) > 20) & redder(g) & redder(b)
    return valid.mean() >= 0.7


def italian_crossing(rgb, half):
    pattern = match(rgb, half, False)
    candidate = pattern
    if candidate is None and 25 < np.median(rgb[35:-35]) < 105:
        # Test low-contrast bars again under a shadow. Never accept this
        # weaker detection without independent colour evidence in the gaps.
        bright = np.clip((rgb.astype(np.float32) - 60) * 3 + 50, 0, 255)
        candidate = match(bright, half, False)
    if candidate and red_backing(rgb, candidate):
        return replace(candidate, red=True)
    return pattern


@dataclass(frozen=True)
class Stop:
    midpoint: float
    slope: float
    thickness: float

    def bar(self, axis, direction, normal, left, right):
        center = (left + right) / 2

        def site(x):
            along = self.midpoint + (x - center) * self.slope
            return axis + normal * x + direction * along

        return stroke([site(left + 0.09), site(right - 0.09)], self.thickness)

    def clearance(self, axis, direction, normal, left, right):
        """Interrupt dividers between the far edge of the stop bar and the zebra."""
        center = (left + right) / 2
        inset = (self.thickness / 2 + 0.01) * np.hypot(1, self.slope)

        def end(x):
            y = self.midpoint + (x - center) * self.slope
            return axis + normal * x + direction * (y - np.copysign(inset, y))

        a, b = left + 0.16, right - 0.16
        return geo.Polygon([end(a), end(b), axis + normal * b, axis + normal * a])


def stop_line(rgb, left, right, sign, crossing, signal=None):
    """Find a solid transverse white line upstream of a measured zebra.

    Search only the lanes facing the signal. Test how far a bright ridge
    extends across them, then fit measured edges to the supported columns.
    An isolated arrow, a divider and the gaps in a zebra all fail this test.
    """
    width = right - left
    if width < 2 or width > 19:
        return None
    x = (np.arange(rgb.shape[1]) - rgb.shape[1] // 2) * STEP
    chosen = np.flatnonzero((x > left + 0.16) & (x < right - 0.16))
    if len(chosen) * STEP < width - 0.55:
        return None
    x = x[chosen]
    u = x - (left + right) / 2
    r, g, b = np.moveaxis(rgb[:, chosen].astype(np.float32), -1, 0)
    # Whiteness relative to the dimmer channel, for road paint in shade.
    grey = np.minimum(np.minimum(r, g), b)
    base = ndimage.uniform_filter1d(grey, 21, axis=0)
    score = np.clip((grey - base - base * 0.067 - 1.5) / (6 + base * 0.15), 0, 1)
    score *= np.clip((b + 10 - np.minimum(r, g) * 0.78) / 12, 0, 1)
    # A building shadow is a step, not a line. Both sides of a stop line
    # have to return to darker, valid asphalt pixels.
    before, after = grey[:-14], grey[14:]
    shoulder = np.maximum(before, after)
    score[7:-7] *= (np.minimum(before, after) > 9) * np.clip(
        (grey[7:-7] - shoulder - 0.035 * shoulder - 1) / (3 + 0.09 * shoulder), 0, 1
    )
    # A row near the middle of a bar should be bright over nearly the
    # whole carriageway. The zebra might run obliquely across the street.
    # At a set-back signal a cycle crossing can separate the stop bar
    # from the zebra. Translate the search window only when the map
    # explicitly gives a stop position on this approach. Require the
    # same continuous paint evidence as for an adjacent stop bar.
    shift = 0 if signal is None else -sign * (signal - 4.5)
    y = DISTANCE[:, None] + shift
    gap = -sign * (y - crossing.skew * x)
    score[(gap < crossing.length / 2 + 0.18) | (gap > 6.65 + abs(shift))] = 0
    if score.sum() < len(u) * 1.25:
        return None
    scores = ndimage.uniform_filter1d(score, 3, axis=0)
    slopes = np.arange(-0.25, 0.251, 0.025)
    rows = np.rint(75 + (slopes[:, None] * u) / STEP).astype(int)
    trial = -sign * np.arange(24, 62)
    lines = scores[
        (rows[:, None, :] + trial[None, :, None]).clip(0, 150), np.arange(len(u))
    ]
    quality = lines.mean(axis=-1)
    i, j = np.unravel_index(quality.argmax(), quality.shape)
    if quality[i, j] < 0.59:
        return None
    ref = (trial[j] + rows[i] - 75) * STEP
    ridge = (np.abs(DISTANCE[:, None] - ref) <= 0.55) & (score > 0.4)
    first = DISTANCE[np.argmax(ridge, axis=0)]
    last = DISTANCE[-1 - np.argmax(ridge[::-1], axis=0)]
    thick = last - first + STEP
    middle = (first + last) / 2
    keep = (
        (thick > 0.18)
        & (thick <= 0.93)
        & (ridge.sum(axis=0) * STEP > 0.78 * thick)
        & (abs(middle - ref) < 0.34)
    )
    if keep.mean() < 0.7 or np.ptp(u[keep]) < width * 0.65:
        return None
    slope, midpoint = np.polyfit(u[keep], middle[keep], 1)
    thickness = float(np.median(thick[keep]))
    error = np.median(abs(middle[keep] - midpoint - slope * u[keep]))
    midpoint += shift
    edge = -sign * (midpoint + slope * u - crossing.skew * x) - thickness / 2
    if (
        error > 0.095
        or abs(slope) > 0.25
        or edge.min() < crossing.length / 2 + 0.21
        or np.median(abs(thick[keep] - thickness)) > 0.15
        or (signal is not None and abs(midpoint + sign * signal) > 1.5)
    ):
        return None
    return Stop(float(midpoint), float(slope), thickness)


def continuous(rgb, yellow):
    """Length of a supported solid stripe starting beside a zebra.

    Row spacing is 20 cm. A narrow ridge must have contrast on both sides,
    be close to the mapped lane line and continue through the first six
    metres. This rejects short warning dashes as well as ordinary dividers.
    """
    if len(rgb) < 30:
        return 0
    data = rgb.astype(np.float32)
    r, g, b = np.moveaxis(data, -1, 0)
    if yellow:
        value = evidence(data, True)
    else:
        value = np.minimum(np.minimum(r, g), b)
    core = value[:, 5:-5]
    wing = np.maximum(value[:, :-10], value[:, 10:])
    if yellow:
        score = np.minimum(core, (core - wing) * 1.6)
    else:
        score = (core - wing - 0.05 * wing) / (4 + 0.14 * wing)
        score[(wing < 12) | (core < 32)] = 0
    score = ndimage.uniform_filter1d(np.clip(score, 0, 1), 3, axis=0)
    ridge = np.argmax(score, axis=1)
    observed = score.max(axis=1) > (0.34 if yellow else 0.48)
    if not observed.any():
        return 0
    median = ndimage.median_filter(ridge, size=11, mode="nearest")
    aligned = observed & (abs(ridge - median) <= 3)
    fraction = ndimage.uniform_filter1d(aligned.astype(float), 9, mode="nearest")
    # Ignore a possible initial occlusion at the stop line. Never span a
    # regular dash gap or extrapolate through a vehicle or a junction.
    gaps = np.flatnonzero((fraction < 0.48) & (np.arange(len(ridge)) >= 6))
    end = int(gaps[0]) if gaps.size else len(ridge)
    if end < 30 or aligned[:end].mean() < 0.8:
        return 0
    return (end - 1) * 0.2


def obscured_line(rgb):
    """Check for the far end of a solid divider hidden by a car or shadow.

    Only called opposite a long, verified solid approach. Require an actual
    obstruction in the first seven metres, then at least ten uninterrupted
    metres of paint. A clear patch of asphalt is evidence of a real break.
    """
    if len(rgb) < 86:
        return 0
    # Allow up to 1.5 m of lateral drift beyond the crossing. In the near
    # section a vehicle will give a much broader contrast than a paint line.
    light = rgb[:35, 8:-8].min(axis=2).astype(float)
    low, high = np.percentile(light, (20, 80), axis=1)
    if np.count_nonzero((high - low) > 45) < 18:
        return 0
    beyond = continuous(rgb[35:], False)
    return 7 + beyond if beyond >= 10 else 0


class Aerial:
    def __init__(self, city, folder):
        self.city = city
        self.folder = folder
        self.datasets = {}
        self.extra = []
        self.detected = 0
        self.checked = 0
        self.uncovered = 0
        self.stops = 0
        self.solids = 0
        with rasterio.open(next(folder.glob("*.tif"))) as ds:
            self.project = Transformer.from_crs(4326, ds.crs, always_xy=True)
            self.crs = ds.crs

    def close(self):
        for source in self.extra:
            source.close()
        for ds in self.datasets.values():
            if ds is not None:
                ds.close()
        self.datasets.clear()

    def sheet(self, i, j):
        key = (i, j)
        if key not in self.datasets:
            if len(self.datasets) >= 8:
                old = self.datasets.pop(next(iter(self.datasets)))
                if old is not None:
                    old.close()
            path = self.folder / f"{i}-{j}.tif"
            ds = rasterio.open(path) if path.is_file() else None
            if ds is not None and (
                ds.crs != self.crs or ds.count < 3 or ds.res[0] > 0.25
            ):
                ds.close()
                raise ValueError(f"Incompatible orthophoto {path}")
            self.datasets[key] = ds
        return self.datasets[key]

    def patch(self, point, direction, normal, half):
        radius = int(np.ceil((half + 1.25) / STEP))
        # A local affine frame over a patch of some twenty metres preserves
        # the rotation of the source grid and sub-pixel registration.
        basis = np.array([point, point + direction, point + normal])
        xy = np.transpose(self.project.transform(*self.city.inverse(*basis.T)))
        along, across = xy[1:] - xy[0]
        offsets = np.arange(-radius, radius + 1) * STEP
        pixels = (
            xy[0] + DISTANCE[:, None, None] * along + offsets[None, :, None] * across
        )
        return self.pixels(pixels)

    def solid(self, line, station, sign, offset, yellow, obscured=False):
        # Sample the real bend instead of extending the tangent at a zebra.
        end = station if sign < 0 else line.length - station
        distance = np.arange(3.4, min(45, end - 0.5), 0.2)
        if len(distance) < 30:
            return 0
        s = station + distance * sign
        pair = geo.line_interpolate_point(line, s[:, None] + np.array([-0.5, 0.5]))
        xy = geo.get_coordinates(pair).reshape(-1, 2, 2)
        tangent = xy[:, 1] - xy[:, 0]
        normal = tangent[:, ::-1] * [-1, 1]
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1.0e-5)
        center = xy.mean(axis=1) + offset * normal
        basis = np.vstack([center, center + normal])
        metric = np.transpose(self.project.transform(*self.city.inverse(*basis.T)))
        a, b = np.split(metric, 2)
        radius = 20 if obscured else 12
        samples = (
            a[:, None]
            + np.arange(-radius, radius + 1)[None, :, None] * STEP * (b - a)[:, None]
        )
        rgb = self.pixels(samples)
        length = obscured_line(rgb) if obscured else continuous(rgb, yellow)
        if not length:
            return 0
        self.solids += 1
        return length + distance[0]

    def pixels(self, pixels):
        rgb = self._sample(pixels)
        for source in self.extra:
            missing = ~rgb.any(axis=2)
            if not missing.any():
                break
            # Keep the patch in its original orientation, even across a
            # national border between different projected survey grids.
            # Reuse the exact transformations used for each grid. A direct
            # LV95 -> RDN2008 conversion can omit the Swiss datum shift.
            lon, lat = self.project.transform(
                *pixels[missing].T, direction=TransformDirection.INVERSE
            )
            u, v = source.project.transform(lon, lat)
            projected = np.stack([u, v], axis=-1).reshape(-1, 1, 2)
            rgb[missing] = source._sample(projected)[:, 0]
        return rgb

    def _sample(self, pixels):
        rgb = np.zeros((*pixels.shape[:2], 3), np.uint8)
        lo = np.floor(pixels.min(axis=(0, 1)) / 1000).astype(int)
        hi = np.floor(pixels.max(axis=(0, 1)) / 1000).astype(int)
        for i in range(lo[0], hi[0] + 1):
            for j in range(lo[1], hi[1] + 1):
                ds = self.sheet(i, j)
                if ds is None:
                    continue
                u, v = ~ds.transform @ tuple(np.moveaxis(pixels, -1, 0))
                keep = (u >= 0) & (v >= 0) & (u < ds.width) & (v < ds.height)
                if not keep.any():
                    continue
                x0, y0 = np.maximum(0, np.floor([u.min(), v.min()]).astype(int) - 1)
                x1, y1 = np.minimum(
                    [ds.width, ds.height], np.ceil([u.max(), v.max()]).astype(int) + 1
                )
                data = ds.read((1, 2, 3), window=Window(x0, y0, x1 - x0, y1 - y0))
                coords = (v[keep] - y0 - 0.5, u[keep] - x0 - 0.5)
                for b, band in enumerate(data):
                    rgb[:, :, b][keep] = ndimage.map_coordinates(
                        band, coords, order=1, mode="nearest"
                    )
        return rgb

    def stop(self, at, direction, normal, left, right, sign, crossing, signal=None):
        half = max(abs(left), abs(right))
        if not 1.6 < half < 16:
            return None
        if signal is not None:
            at = at - sign * (signal - 4.5) * direction
        rgb = self.patch(at, direction, normal, half)
        result = stop_line(rgb, left, right, sign, crossing, signal)
        if result:
            self.stops += 1
        return result

    def crossing(self, at, direction, normal, half, country=None):
        if not 1.7 <= half <= 15:
            return None
        self.checked += 1
        rgb = self.patch(at, direction, normal, half)
        if not rgb.any():
            self.uncovered += 1
            return None
        # Allow small offsets of the centreline relative to a survey.
        # The original road envelope still clips every final polygon.
        country = country or self.city.country
        result = (
            italian_crossing(rgb, half + 0.48)
            if country == "IT"
            else match(rgb, half + 0.48, country == "CH")
        )
        if result:
            self.detected += 1
        return result


def open_survey(city, directory):
    if not directory:
        return None
    folder = directory / city.id
    # The primary survey (e.g. 10 cm SWISSIMAGE) wins where it has data.
    # Each supplementary national grid lives in its own subdirectory.
    aerial = None
    for grid in [folder, *sorted(folder.glob("*/"))]:
        if not any(grid.glob("*.tif")):
            continue
        layer = Aerial(city, grid)
        if aerial is None:
            aerial = layer
        else:
            aerial.extra.append(layer)
    return aerial


@contextmanager
def survey(city, directory):
    with rasterio.Env(GDAL_CACHEMAX=48 * 1024 * 1024):
        aerial = open_survey(city, directory)
        try:
            yield aerial
        finally:
            if aerial:
                aerial.close()
