"""Sample the local orthophoto, detect Swiss zebra crossings and drape road paint.

Coordinates in this module are metres along a route and metres to its right.
Width changes at parking bays and junctions must never steer a lane line.
"""

import io
import json
from dataclasses import dataclass

import numpy as np
import shapely as geo
from PIL import Image
from pmtiles.reader import MmapSource, Reader
from scipy import ndimage
from scipy.signal import find_peaks

OFFSETS = np.arange(-65, 66) / 10


def sample_road(folder, d, center, normal, origin, metres):
    """Resample the published z19, 512 px tiles in a 10 cm road-aligned grid."""
    rows = np.arange(d[0], d[-1], 0.1)

    def interpolate(points):
        return np.column_stack([np.interp(rows, d, a) for a in points.T])[:, None, :]

    xy = interpolate(center) + interpolate(normal) * OFFSETS[None, :, None]
    pixels = (xy / metres + origin) * 4 - 0.5
    # Interpolate across source tile boundaries, including the outside pixel.
    west, north = np.floor(pixels.min(axis=(0, 1)) / 512).astype(int)
    east, south = np.floor((pixels.max(axis=(0, 1)) + 1) / 512).astype(int)
    image = np.empty(((south - north + 1) * 512, (east - west + 1) * 512, 3), np.uint8)
    index = json.loads((folder / "index.json").read_text())
    for dy, dx in np.ndindex(south - north + 1, east - west + 1):
        x, y = int(west + dx), int(north + dy)
        archive = index[f"{x // 8}-{y // 8}"]
        with (folder / (archive + ".pmtiles")).open("rb") as stream:
            tile = Reader(MmapSource(stream)).get(19, x, y)
            if not tile:
                raise ValueError(f"Missing orthophoto 19/{x}/{y}")
            with Image.open(io.BytesIO(tile)) as src:
                image[dy * 512 : (dy + 1) * 512, dx * 512 : (dx + 1) * 512] = (
                    src.convert("RGB")
                )
    coords = np.moveaxis(pixels - np.array([west, north]) * 512, -1, 0)[::-1]
    return np.stack(
        [
            ndimage.map_coordinates(c, coords, order=1)
            for c in np.moveaxis(image, -1, 0)
        ],
        axis=-1,
    )


@dataclass(frozen=True)
class Crossing:
    station: float
    first: float
    pitch: float
    count: int
    skew: float


def crossings(rgb, start, edges):
    """Find repeated 45–55 cm yellow bars, including partially occluded crossings."""
    red, green, blue = np.moveaxis(rgb.astype(float), -1, 0)
    yellow = np.clip(((red + green) * 0.5 - blue - 13) / 26, 0, 1) * np.clip(
        (red - 95) / 45, 0, 1
    )
    # Look for a metre-scale transverse rhythm sustained over most of 4 m.
    periods = np.linspace(0.93, 1.15, 18)
    spectrum = yellow @ np.exp(2j * np.pi * OFFSETS[:, None] / periods)
    energy = ndimage.uniform_filter1d(abs(spectrum).max(axis=1), 36)
    candidates, _ = find_peaks(energy, distance=90, height=10)
    found = []
    for i in candidates:
        if i < 30 or i + 30 >= len(rgb):
            continue
        patch = yellow[i - 30 : i + 31]
        bars, _ = find_peaks(patch[17:-17].mean(axis=0), height=0.38, distance=8)
        if len(bars) < 5:
            continue
        # Refit the spacing and phase to the visible bars, then bridge shadows.
        offsets = OFFSETS[bars]
        indices = np.rint((offsets - offsets[0]) / np.median(np.diff(offsets)))
        pitch, first = np.polyfit(indices, offsets, 1)
        if not 0.92 < pitch < 1.16:
            continue
        centers = [
            np.average(
                np.arange(-30, 31) / 10,
                weights=patch[:, max(0, j - 2) : j + 3].mean(axis=1),
            )
            for j in bars
        ]
        skew = np.clip(np.polyfit(offsets, centers, 1)[0], -0.1, 0.1)
        station = start + i / 10
        lo, hi = edges[round(i / 10)]
        count = int(indices[-1]) + 1
        # A dark canopy may hide the last bar. Never extend over visible asphalt.
        end = first + count * pitch
        if end < hi - 0.42 and rgb[i, np.argmin(abs(OFFSETS - end))].mean() < 80:
            count += 1
        if first < lo + 0.2 or first + (count - 1) * pitch > hi - 0.2:
            continue
        found.append(Crossing(station, first, pitch, count, skew))
    return found


def stroke(points, width=0.13):
    return geo.LineString(points).buffer(
        width / 2, cap_style="flat", join_style="mitre"
    )


# Condensed paint stencils in a 4 by 8 cell grid. Separate strokes keep
# the counters open even at the shallow angle of the street camera.
LETTERS = {
    "B": ["00 08 38 47 45 34 04", "34 43 41 30 00"],
    "U": ["08 01 10 30 41 48"],
    "S": ["47 38 18 07 05 14 34 43 41 30 10 01"],
    "C": ["47 38 18 07 01 10 30 41"],
    "I": ["20 28"],
    "T": ["08 48", "28 20"],
    "Y": ["08 24 48", "24 20"],
}


def stencil(text, base, x, scale=0.17):
    """Paint text from a baseline along the road, with x positive to the right."""
    for i, letter in enumerate(text):
        offset = x + 0.51 * (i - (len(text) - 1) / 2)
        for path in LETTERS[letter]:
            yield stroke(
                [
                    (base + scale * int(b), offset + 0.085 * (int(a) - 2))
                    for a, b in path.split()
                ],
                0.105,
            )


def drape(meshes, d, p, n, edges, ground, paint, zebras):
    """Clip paint to asphalt, cut out crossings and tessellate on the grade grid."""
    left, right = edges.T
    road = geo.Polygon(
        np.vstack(
            [np.column_stack((d, left + 0.2)), np.column_stack((d, right - 0.2))[::-1]]
        )
    )
    slots, bars = [], []
    for cross in zebras:

        def point(along, offset, cross=cross):
            return cross.station + along + cross.skew * offset, offset

        slots.append(
            geo.Polygon(
                [point(a, b) for a, b in [(-2.2, -8), (-2.2, 8), (2.2, 8), (2.2, -8)]]
            )
        )
        for offset in cross.first + np.arange(cross.count) * cross.pitch:
            bars.append(stroke([point(-2, offset), point(2, offset)], 0.5))
    outside = road.difference(geo.union_all(slots))
    slices = geo.box(d[:-1], -8, d[1:], 8)
    # End the hatching at the bus lane and trim conflicting stop bars.
    yellow = (
        geo.union_all(paint["yellow"])
        .intersection(outside)
        .union(geo.union_all(bars).intersection(road))
    )
    white = geo.union_all(paint["white"]).intersection(outside).difference(yellow)
    for color, shape in (("white", white), ("yellow", yellow)):
        # Slice before triangulating so no triangle can bridge a turn or change of slope.
        pieces = geo.get_parts(geo.intersection(slices, shape, grid_size=0.001))
        faces = geo.get_parts(geo.constrained_delaunay_triangles(pieces))
        triangles = geo.get_coordinates(faces).reshape(-1, 4, 2)[:, :3]
        t, w = triangles.reshape(-1, 2).T
        x, z = [np.interp(t, d, c) + w * np.interp(t, d, u) for c, u in zip(p.T, n.T)]
        y = ground.level(t - d[0], w) + 0.012
        vertices = np.column_stack([x, y, z, w, t - d[0]])
        meshes[color] = [vertices.astype("<f4").tobytes()]


def clip(vertices, shape):
    """The part of a surface inside a shape, with its slopes and textures.

    `vertices` are rows of x, y, z, u, v, three to a triangle. Cutting the
    facets themselves keeps paint on the road and leaves no gaps at a border.
    """
    facets = np.asarray(vertices, float).reshape(-1, 3, 5)
    plan = facets[:, :, [0, 2]]
    outlines = geo.polygons(plan)
    geo.prepare(shape)
    usable = geo.area(outlines) > 1e-7
    whole = usable & geo.contains(shape, outlines)
    cut = np.flatnonzero(usable & ~whole & geo.intersects(shape, outlines))
    pieces = geo.intersection(outlines[cut], shape)
    parts, owner = geo.get_parts(
        geo.constrained_delaunay_triangles(pieces), return_index=True
    )
    if not len(parts):
        return facets[whole].reshape(-1, 5)
    spots = geo.get_coordinates(parts).reshape(-1, 4, 2)[:, :3]
    source = cut[owner]
    corner = plan[source, :1]
    values = facets[source][:, :, [1, 3, 4]]
    slope = np.linalg.solve(plan[source, 1:] - corner, values[:, 1:] - values[:, :1])
    y, u, v = np.moveaxis(values[:, :1] + (spots - corner) @ slope, -1, 0)
    fresh = np.stack([spots[:, :, 0], y, spots[:, :, 1], u, v], axis=-1)
    return np.concatenate([facets[whole], fresh]).reshape(-1, 5)
