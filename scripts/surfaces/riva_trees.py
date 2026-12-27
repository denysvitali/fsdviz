"""Find trees in the laser scan and the aerial photo and hang leaves on them.

The scan was flown in February 2020. Evergreens return strong, dense echoes
then and bare branches weak ones, so the two separate without a photo. The
aerial photo shows the summer of 2024: which trees still stand, the colour of
their leaves and the outline of the clipped rows beside the lake.
"""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field

import numpy as np
import riva_photo as photo
import riva_scan as scan
import shapely as geo
from scipy import ndimage
from scipy.spatial import cKDTree

BROADLEAF, EVERGREEN, PINE, CONIFER, PALM = range(5)
# Metres along the route where clipped trees line the promenade.
ROWS = 98, 729
# Linear leaf colours where the photo shows something else, such as a shadow.
LEAVES = np.array(
    [
        [0.075, 0.125, 0.030],
        [0.045, 0.080, 0.028],
        [0.052, 0.088, 0.034],
        [0.036, 0.062, 0.036],
        [0.060, 0.095, 0.028],
    ]
)


@dataclass
class Tree:
    x: float
    z: float
    height: float
    base: float  # Lowest foliage above the ground.
    radius: float
    kind: int
    crown: np.ndarray  # Points relative to the trunk: x, z, height.
    scanned: bool = True  # Bare branches in winter instead of leaves.
    colour: tuple = (0, 0, 0)  # sRGB bytes of a sunlit leaf.
    clumps: np.ndarray = field(default_factory=lambda: np.empty((0, 4)))


def segment(points, trunks):
    """Split returns into crowns, starting with the `trunks` already mapped."""
    size = (scan.CELLS, scan.CELLS)
    canopy = np.zeros(size, np.float32)
    np.maximum.at(canopy, scan.cells(points), points[:, 2])
    mask = ndimage.binary_opening(ndimage.binary_closing(canopy > 0))
    mask |= ndimage.uniform_filter((canopy > 0).astype(np.float32), 3) > 0.5
    depth = ndimage.distance_transform_edt(mask) / 2
    weight = ndimage.gaussian_filter(mask.astype(np.float32), 2)
    height = ndimage.gaussian_filter(
        np.where(canopy > 0, canopy, ndimage.maximum_filter(canopy, 3)) * mask, 2
    ) / np.maximum(weight, 0.2)
    # The middle of a crown is far from its edge and usually its highest part.
    # Clipped crowns are flat, so neither works alone.
    score = np.minimum(ndimage.gaussian_filter(depth, 1), 7) + 0.3 * height
    reach = np.clip(0.21 * height + 1.15, 1.7, 6.5)
    peaks = np.argwhere((score == ndimage.maximum_filter(score, 5)) & mask)
    peaks = peaks[np.argsort(-score[tuple(peaks.T)], kind="stable")]
    spread = reach[tuple(peaks.T)]
    # Crowns of a tight row merge into one canopy. Its mapped trunks split it.
    rows = scan.cells(trunks)
    covered = mask[rows]
    trunks, girth = trunks[covered], reach[rows][covered]
    alive = np.ones(len(peaks), bool)
    if len(trunks):
        gap, owner = cKDTree(trunks).query(peaks[:, ::-1] / 2 + scan.CORNER + 0.25)
        alive = gap > 1.1 * girth[owner]
    near = cKDTree(peaks)
    for i in range(len(peaks)):
        if not alive[i]:
            continue
        for j in near.query_ball_point(peaks[i], 26):
            if j > i and alive[j]:
                gap = np.linalg.norm(peaks[i] - peaks[j]) / 2
                alive[j] = gap > (spread[i] + spread[j]) / 2
    centres = np.vstack([trunks, peaks[alive][:, ::-1] / 2 + scan.CORNER + 0.25])
    radii = np.append(girth, spread[alive])

    def crowns(points):
        gaps, ids = cKDTree(centres).query(
            points[:, :2], k=min(6, len(centres)), distance_upper_bound=16
        )
        share = gaps / np.append(radii, 1)[ids]
        best = share.argmin(axis=1)[:, None]
        owner = np.take_along_axis(ids, best, 1)[:, 0]
        owner[np.take_along_axis(share, best, 1)[:, 0] > 1.45] = len(centres)
        order = np.argsort(owner, kind="stable")
        starts = np.searchsorted(owner[order], np.arange(len(centres) + 1))
        return [points[order[a:b]] for a, b in zip(starts, starts[1:])]

    # Let the crowns settle around their returns and grow to their real size.
    for _ in range(5):
        for i, group in enumerate(crowns(points[::5])):
            if len(group) < 4:
                continue
            if i >= len(trunks):
                centres[i] = (centres[i] + group[:, :2].mean(axis=0)) / 2
            away = np.linalg.norm(group[:, :2] - centres[i], axis=1)
            radii[i] = np.clip(np.percentile(away, 94), 0.8, radii[i] * 1.25)
    return crowns(points)


def describe(group):
    """Trunk, size and kind of one crown, or nothing for a wall or an awning."""
    if len(group) < 8:
        return None
    top, base = np.percentile(group[:, 2], [99, 7])
    # Lean on the upper crown. Branches near the ground reach out to the light.
    centre = np.median(group[group[:, 2] > (top + base) / 2, :2], axis=0)
    around = group[:, :2] - centre
    radius = np.percentile(np.linalg.norm(around, axis=1), 93)
    shine = np.median(group[:, 4])
    density = len(group) / (np.pi * max(radius, 0.8) ** 2)
    spread = np.sqrt(np.linalg.eigvalsh(np.cov(around.T)))
    if density < 3.5 or spread[0] < 0.3 * spread[1] or shine > 95 or top < 2.4:
        return None
    if shine < 33:
        kind = BROADLEAF
    elif radius < 1.7 and top < 11:
        kind = PALM
    elif top > 10 and base > 0.52 * top:
        kind = PINE
    elif top > 15:
        kind = CONIFER
    else:
        kind = EVERGREEN
    return centre, top, base, radius, kind


def shell(crown, centre, tree):
    """Points on the outside of a crown, also where bare twigs were missed."""
    n = 160
    up = 1 - 2 * (np.arange(n) + 0.5) / n
    turn = np.arange(n) * np.pi * (3 - np.sqrt(5))
    flat = np.sqrt(1 - up**2)
    rays = np.column_stack([flat * np.cos(turn), flat * np.sin(turn), up])
    half = np.array([tree.radius, tree.radius, max(0.8, (tree.height - tree.base) / 2)])
    usual = 0.9 / np.linalg.norm(rays / half, axis=1)
    out = crown - centre
    far = np.linalg.norm(out, axis=1)
    order = far.argsort()
    out, far = out[order], far[order]
    # The outermost returns around each ray. einsum keeps every worker to one
    # core, unlike a matrix product.
    near = np.einsum("ij,kj->ik", rays, out) > 0.87 * far
    seen = near.cumsum(axis=1)
    total = seen[:, -1]
    last = (seen >= 0.85 * total[:, None]).argmax(axis=1)
    reach = np.clip(far[last], 0.7 * usual, 1.15 * usual)
    return centre + rays * np.where(total > 3, reach, usual)[:, None]


def clumps(tree):
    """Leaf clumps as x, z, height and width, relative to the trunk.

    They are ordered so that any prefix still covers the whole crown evenly.
    """
    crown = tree.crown[tree.crown[:, 2] > 0.8 * tree.base]
    # One point in every 30 cm is plenty for leaves over a metre wide.
    first = np.unique(np.floor(crown / 0.3).astype(int), axis=0, return_index=True)[1]
    crown = crown[np.sort(first)]
    gap = cKDTree(crown).query(crown, k=min(5, len(crown)))[0][:, -1]
    crown = crown[gap < 1.3]
    if len(crown) < 4:
        return np.empty((0, 4))
    size = np.clip(0.55 + 0.34 * tree.radius, 1, 3.1)
    if tree.kind == PALM:
        # Fans on stalks around the top of the trunk.
        turn = np.arange(26) * np.pi * (3 - np.sqrt(5))
        rise = np.linspace(-0.65, 0.95, 26)
        flat = np.sqrt(1 - rise**2)
        fans = np.column_stack([flat * np.cos(turn), flat * np.sin(turn), rise])
        fans = fans * 0.62 * tree.radius + [0, 0, tree.height - 0.75 * tree.radius]
        return np.column_stack([fans, np.full(26, 1.15 * tree.radius)])
    centre = np.median(crown, axis=0)
    centre[2] = (tree.height + tree.base) / 2
    if tree.scanned and tree.kind in (BROADLEAF, EVERGREEN):
        crown = np.vstack([crown, shell(crown, centre, tree)])
    # Leaves reach beyond the middle of their clump. Branches that were bare
    # carry new shoots by summer.
    out = crown - centre
    shoots = 0.45 if tree.scanned and tree.kind == BROADLEAF else 0
    crown = crown - out / np.maximum(np.linalg.norm(out, axis=1), 0.5)[:, None] * (
        0.32 * size - shoots
    )
    # Leaves deep inside the crown stay hidden.
    corner = np.floor(crown.min(axis=0)) - 2
    voxel = (crown - corner).astype(int)
    solid = np.zeros(voxel.max(axis=0) + 3, bool)
    solid[tuple(voxel.T)] = True
    solid = ndimage.binary_fill_holes(ndimage.binary_closing(solid, iterations=1))
    depth = ndimage.distance_transform_edt(solid)
    crown = crown[depth[tuple(voxel.T)] <= max(1.5, 0.8 * size)]
    # Start at the top, then keep adding the spot farthest from all others.
    pick = [int(crown[:, 2].argmax())]
    gap = np.linalg.norm(crown - crown[pick[0]], axis=1)
    while len(pick) < 260 and gap.max() > 0.46 * size:
        pick.append(int(gap.argmax()))
        gap = np.minimum(gap, np.linalg.norm(crown - crown[pick[-1]], axis=1))
    size = max(size, 2 * gap.max())
    return np.column_stack([crown[pick], np.full(len(pick), size)])


def disc(tree, share):
    """Evenly spread x, z over the middle of a crown."""
    n = np.arange(300) + 0.5
    away = share * tree.radius * np.sqrt(n / len(n))
    turn = n * np.pi * (3 - np.sqrt(5))
    return np.column_stack([tree.x + away * np.cos(turn), tree.z + away * np.sin(turn)])


def colour(tree, sheets):
    """Linear colour of the sunlit leaves in the aerial photo."""
    usual = LEAVES[tree.kind]
    rgb = (photo.at(sheets, disc(tree, 0.75)) / 255) ** 2.2
    green = rgb[(rgb[:, 1] > 1.04 * rgb[:, 0]) & (rgb[:, 1] > 1.15 * rgb[:, 2])]
    if len(green) < 0.3 * len(rgb):
        return usual
    # The sunny side shows the colour, the rest is mostly shadow.
    found = np.median(green[green[:, 1] >= np.percentile(green[:, 1], 45)], axis=0)
    # Haze and exposure shift the photo, so keep it near the usual range.
    found *= np.clip(found[1], 0.7 * usual[1], 1.45 * usual[1]) / found[1]
    return np.clip(0.7 * found + 0.3 * usual, 0.4 * usual, 2 * usual)


def felled(tree, sheets):
    """Whether the photo shows no leaves where the scan found a tree."""
    colours = photo.at(sheets, disc(tree, 0.75))
    return not np.isnan(colours).any() and photo.leafy(colours).mean() < 0.08


def clipped(ground, sheets, plants, known):
    """Trees of the promenade, from the outline of their leaves in the photo.

    They were cut back, felled and replanted since the scan, which still gives
    their height. Where crowns touch, the `known` trunks tell them apart.
    """
    step = 0.2
    t, w = np.meshgrid(np.arange(*ROWS, step), np.arange(-1, 20, step), indexing="ij")
    spots = ground.locate(t, w)
    colours = photo.at(sheets, spots)
    # Shallow water is as green as leaves, but smooth.
    light = colours @ [0.3, 0.6, 0.1]
    rough = ndimage.uniform_filter(light**2, 5) - ndimage.uniform_filter(light, 5) ** 2
    beyond = w - ground.along(ground.edge, t)
    leaves = photo.leafy(colours) & (w > ground.along(ground.right, t) - 2)
    leaves &= (beyond < -0.3) | ((beyond < 2.5) & (rough > 100))
    leaves = ndimage.binary_opening(
        ndimage.binary_closing(leaves, iterations=2), iterations=2
    )
    leaves = ndimage.binary_fill_holes(leaves)
    parts, count = ndimage.label(leaves)
    depth = ndimage.distance_transform_edt(leaves) * step
    trunks = np.column_stack(ground.find(known))
    lookup = cKDTree(plants[:, :2])
    for part in range(1, count + 1):
        cells = np.argwhere(parts == part)
        inside = depth[tuple(cells.T)]
        if inside.max() < 0.6:
            continue
        flat = np.array([ROWS[0], -1]) + cells * step
        # Start in the middle of the crown, or at the trunks in a larger group.
        centres = flat[[inside.argmax()]]
        if len(cells) * step**2 > 24:
            gap = cKDTree(flat).query(trunks)[0]
            centres = np.vstack([trunks[gap < step], centres])
        keep = [0]
        for i in range(1, len(centres)):
            if np.linalg.norm(centres[keep] - centres[i], axis=1).min() > 2.6:
                keep.append(i)
        centres = centres[keep]
        while True:
            gap = cKDTree(centres).query(flat[inside > 0.6])[0]
            if gap.max() < 3.4:
                break
            centres = np.vstack([centres, flat[inside > 0.6][gap.argmax()]])
        # Let the crowns share the group evenly.
        for _ in range(4):
            owner = cKDTree(centres).query(flat)[1]
            size = np.maximum(np.bincount(owner, minlength=len(centres)), 1)
            centres = np.column_stack(
                [np.bincount(owner, flat[:, k], len(centres)) / size for k in (0, 1)]
            )
        owner = cKDTree(centres).query(flat)[1]
        for i, centre in enumerate(centres):
            own = cells[owner == i]
            if len(own) * step**2 < 2:
                continue
            # Round the crown off towards its outline.
            low = own.min(axis=0) - 1
            shape = np.zeros(own.max(axis=0) - low + 2, bool)
            shape[tuple((own - low).T)] = True
            inner = ndimage.distance_transform_edt(shape)
            own = own[::3]
            rim = 1 - inner[tuple((own - low).T)] / inner.max()
            middle = ground.locate(*centre)
            around = spots[tuple(own.T)] - middle
            radius = float(np.percentile(np.linalg.norm(around, axis=1), 93))
            above = lookup.query_ball_point(middle, max(1.2, 0.8 * radius))
            top = np.percentile(plants[above, 2], 95) if len(above) > 8 else 5.4
            top = float(np.clip(top + 0.3, 2.6 + 1.5 * radius, 3.4 + 1.6 * radius))
            base = 2.35 + 0.1 * radius
            middle_height, half = (
                (top + base) / 2,
                np.sqrt(1 - rim**2) * (top - base) / 2,
            )
            crown = [
                np.column_stack([around, middle_height + side * half])
                for side in (-1, 1)
            ]
            belt = around[rim > 0.75]
            crown.append(np.column_stack([belt, np.full(len(belt), middle_height)]))
            yield Tree(
                *middle.round(2),
                *(round(v, 2) for v in (top, base, radius)),
                BROADLEAF,
                np.vstack(crown),
                scanned=False,
            )


def inventory(survey, sheets, trunks, forbidden, ground):
    """Trees with trunks clear of the `forbidden` road and lake, highest first."""
    plants = survey.only(scan.PLANT)
    walls = ndimage.binary_dilation(survey.roofs, iterations=3)
    plants = plants[
        (plants[:, 2] > 1.9) & (plants[:, 2] < 34) & ~walls[scan.cells(plants)]
    ]
    trees = []
    for group in segment(plants, trunks):
        found = describe(group)
        if found is None:
            continue
        centre, *shape, kind = found
        x, z, top, base, radius = (round(float(v), 2) for v in (*centre, *shape))
        crown = group[:, :3] - [x, z, 0]
        trees.append(Tree(x, z, top, base, radius, kind, crown))
    t, w = ground.find([[tree.x, tree.z] for tree in trees])
    row = (t > ROWS[0]) & (t < ROWS[1]) & (w > 0)
    row &= w < ground.along(ground.edge, t) + 2.5
    row &= [tree.kind == BROADLEAF and tree.height < 9 for tree in trees]
    known = np.array([[tree.x, tree.z] for tree, lined in zip(trees, row) if lined])
    trees = [
        tree
        for tree, lined in zip(trees, row)
        if not lined and not felled(tree, sheets)
    ]
    trees += clipped(ground, sheets, plants, known)

    geo.prepare(forbidden)
    edge = forbidden.boundary
    clear = []
    for tree in trees:
        spot = geo.Point(tree.x, tree.z)
        if forbidden.contains(spot):
            # The crown hangs over the road or the lake. Its trunk stands on the
            # pavement beside it.
            nearest = edge.interpolate(edge.project(spot))
            gap = nearest.distance(spot)
            if gap > max(1.2, 0.6 * tree.radius):
                continue
            # Step off the line, so that rounding cannot move it back.
            away = geo.get_coordinates(nearest)[0] - [tree.x, tree.z]
            away *= 1 + 0.05 / gap
            tree.x, tree.z = (round(float(v), 2) for v in away + [tree.x, tree.z])
            tree.crown = tree.crown - [*away, 0]
        clear.append(tree)
    clear.sort(key=lambda t: -t.height)
    with ProcessPoolExecutor(4) as pool:
        foliage = list(pool.map(clumps, clear, chunksize=20))
    for tree, tree.clumps in zip(clear, foliage):
        x, z, height, size = tree.clumps.T
        # Traffic keeps the space above the road free.
        low = height - 0.4 * size < 4.3
        tree.clumps = tree.clumps[
            ~(low & geo.contains_xy(forbidden, x + tree.x, z + tree.z))
        ]
        shade = colour(tree, sheets) ** (1 / 2.2) * 255
        tree.colour = tuple(int(v) for v in shade.round())
    return [t for t in clear if len(t.clumps) > 3]
