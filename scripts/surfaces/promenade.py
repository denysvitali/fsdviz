"""Recover rows of small trees missed by a canopy height peak filter.

Clipped crowns beside a lake or river can be lower than four metres. Keep
only regularly spaced green crowns on surveyed sidewalks, each supported by
a vegetation height measurement. The normal road and building checks still
apply when the compiler places the trunks.
"""

import numpy as np
import shapely as geo
from ortho_paint import survey
from road_survey import transverse
from scipy import ndimage
from scipy.spatial import cKDTree

STEP = 0.2
OFFSETS = np.arange(-28, 29) * STEP


def crowns(rgb, height):
    """Find distinct crowns in a short strip aligned to a mapped sidewalk."""
    red, green, blue = rgb.transpose(2, 0, 1)
    leaf = (green > 1.07 * red) & (green > 1.11 * blue) & (green > 30)
    strength = leaf * np.clip((height - 1.35) / 1.85, 0, 1)
    score = ndimage.gaussian_filter(strength, 0.77 / STEP)
    peaks = (score >= 0.35) & (score == ndimage.maximum_filter(score, size=19))
    peaks[:, :4] = peaks[:, -4:] = False
    peaks[:4] = peaks[-4:] = False
    labels, _ = ndimage.label(peaks)
    hits = [
        ((u.start + u.stop - 1) // 2, (v.start + v.stop - 1) // 2)
        for u, v in ndimage.find_objects(labels)
        if u.stop - u.start <= 6 and v.stop - v.start <= 6
    ]
    if len(hits) < 3:
        return
    # A measured centre must belong to a run of three at a similar spacing.
    # Never fill an occluded gap simply by extrapolating the spacing.
    sites = np.array(hits) * STEP
    ds, dx = (sites[None, :] - sites[:, None]).transpose(2, 0, 1)
    near = (ds >= 4) & (ds <= 9) & (abs(dx) <= 1.2)
    row = np.zeros(len(sites), bool)
    for i, j in np.argwhere(near):
        after = (
            near[j] & (abs(ds[j] - ds[i, j]) <= 1.3) & (abs(dx[j] - dx[i, j]) <= 1.1)
        )
        if after.any():
            row[i] = row[j] = True
            row |= after
    top = ndimage.maximum_filter(height, size=11)
    for i, j in np.array(hits)[row]:
        if 2.7 <= top[i, j] <= 9:
            yield i, j, top[i, j], score[i, j]


def along(line, aerial, pixels):
    """Read bounded, overlapping windows so long shores use constant memory."""
    for start in range(0, int(line.length) + 1, 72):
        d = np.arange(max(start - 19, 1.6), min(start + 91, line.length - 1.6), STEP)
        if len(d) < 60:
            continue
        _, points, normal = transverse(line, d)
        sample = points[:, None] + normal[:, None] * OFFSETS[None, :, None]
        height = ndimage.map_coordinates(
            pixels,
            sample.transpose(2, 0, 1)[::-1] + len(pixels) / 2 - 0.5,
            order=1,
            cval=-1,
        )
        if not np.any((height >= 2.7) & (height <= 9)):
            continue
        basis = np.vstack([points, points + normal])
        metric = np.transpose(aerial.project.transform(*aerial.city.inverse(*basis.T)))
        a, b = np.split(metric, 2)
        rgb = aerial.pixels(a[:, None] + (b - a)[:, None] * OFFSETS[None, :, None])
        for i, j, h, quality in crowns(rgb, height):
            if start <= d[i] < start + 72:
                yield *sample[i, j], h, quality


def fill(city, photos, pixels, points, walks, water, sidewalks):
    """Keep surveyed water buffers and prefer independently mapped trunks."""
    bank = geo.STRtree(water)
    found = []
    with survey(city, photos) as aerial:
        if not aerial:
            return
        for line, _ in walks:
            if line.length >= 18 and len(
                bank.query(line, predicate="dwithin", distance=12)
            ):
                found.extend(along(line, aerial, pixels))
    if not found:
        return
    candidates = np.array(found)
    sites = geo.points(candidates[:, :2])
    keep = np.zeros(len(sites), bool)
    keep[sidewalks.query(sites, predicate="within")[0]] = True
    distance = geo.distance(sites, bank.geometries[bank.nearest(sites)])
    keep &= (distance >= 1.1) & (distance <= 12)
    index = cKDTree(candidates[:, :2])
    trees = np.array([p for p, kind, *_ in points if kind == "tree"])
    if len(trees):
        # Near-water stereo peaks can fall beyond the bank. Such points are
        # discarded later and must not suppress a better supported trunk.
        near = index.sparse_distance_matrix(
            cKDTree(trees), 2.8, output_type="coo_matrix"
        )
        valid = np.ones(near.nnz, bool)
        existing = geo.points(trees[near.col])
        valid[bank.query(existing, predicate="dwithin", distance=1.04)[0]] = False
        keep[near.row[valid]] = False
    for i in np.argsort(-candidates[:, 3]):
        if not keep[i]:
            continue
        x, z, h, _ = candidates[i]
        points.append(((x, z), "tree", int(i), f"{h:.2f}"))
        keep[index.query_ball_point([x, z], 2.8)] = False
