"""The ground beside the street: height, edge at the lake, colour and shade.

Everything here uses the frame of the route: metres along it, counted from its
start, and metres to its right. The lake is on the right.
"""

import numpy as np
import riva_photo as photo
import riva_scan as scan
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.spatial import cKDTree

KERB, DROPPED = 0.145, 0.02
WATER = -1.48
TOWN = 54  # Metres of detailed ground on the left of the road.
REACH = 60  # Metres of measured ground on either side.
# The atlases: 19 cm per pixel of shade, from 66 m left to 30 m right.
WIDTH, HEIGHT, PIXEL, FAR = 4096, 512, 0.1875, -66


def fill(grid):
    """Copy the nearest measured value into the gaps."""
    nearest = ndimage.distance_transform_edt(
        np.isnan(grid), return_distances=False, return_indices=True
    )
    return grid[tuple(nearest)]


def settle(values, spike=9, blur=1.5):
    """Bridge gaps, then drop piers and steps shorter than half of `spike`."""
    good = np.flatnonzero(np.isfinite(values))
    values = np.interp(np.arange(len(values)), good, values[good])
    return ndimage.gaussian_filter1d(ndimage.median_filter(values, spike), blur)


class Ground:
    def __init__(self, survey, centres, normals, edges, mouths):
        self.terrain = ndimage.gaussian_filter(survey.terrain, 5)
        self.centres, self.normals = centres, normals
        self.left, self.right = edges.T
        # The kerb on the left drops where a side street opens.
        self.kerb = np.full(edges.shape, KERB)
        self.kerb[ndimage.binary_dilation(mouths), 0] = DROPPED
        self.kerb = ndimage.gaussian_filter1d(self.kerb, 0.6, axis=0)
        self.lookup = cKDTree(centres)
        count = len(centres)
        points = survey.only(scan.GROUND)
        near = self.lookup.query(points[:, :2], distance_upper_bound=REACH)[0] < REACH
        t, w = self.find(points[near, :2])
        y = points[near, 3]
        row = np.rint(t).astype(int).clip(0, count - 1)
        self.sides = np.empty((count, 2))
        self.shape_quay(row, w, y)
        # Heights of the paved ground at every metre. The lower quay is flat.
        upper = (w < self.edge[row]) & ((w < self.left[row]) | (w > self.right[row]))
        cell = row[upper] * (2 * REACH + 1) + np.rint(w[upper]).astype(int) + REACH
        used = np.unique(cell)
        grid = np.full(count * (2 * REACH + 1), np.nan)
        grid[used] = ndimage.median(y[upper], cell, used)
        grid = ndimage.median_filter(fill(grid.reshape(count, -1)), (7, 3))
        # The hill behind the houses must not climb through their fronts.
        for j in range(REACH - 1, -1, -1):
            grid[:, j] = np.minimum(grid[:, j], grid[:, j + 1] + 0.12)
        self.grid = ndimage.gaussian_filter(grid, (2.5, 0.8))

    def find(self, points):
        """Station and offset of local x, z."""
        points = np.asarray(points, float).reshape(-1, 2)
        i = self.lookup.query(points)[1]
        away = points - self.centres[i]
        normal = self.normals[i]
        along = away[:, 0] * normal[:, 1] - away[:, 1] * normal[:, 0]
        return i + along, np.sum(away * normal, axis=1)

    def locate(self, t, w):
        """Local x, z of a station and offset."""
        t, w = np.broadcast_arrays(np.asarray(t, float), w)
        rows = np.arange(len(self.centres))
        return np.stack(
            [
                np.interp(t, rows, c) + w * np.interp(t, rows, n)
                for c, n in zip(self.centres.T, self.normals.T)
            ],
            axis=-1,
        )

    def along(self, values, t):
        return np.interp(t, np.arange(len(values)), values)

    def shape_quay(self, row, w, y):
        """Find the kerb heights, the edge of the promenade and the water."""
        count = len(self.centres)
        shape = np.full((count, 6), np.nan)
        order = np.argsort(row, kind="stable")
        row, w, y = row[order], w[order], y[order]

        def reach(offsets):
            """Last offset before the first wide gap."""
            offsets = np.sort(offsets)
            gaps = np.flatnonzero(np.diff(offsets) > 1.6)
            return offsets[gaps[0] if len(gaps) else -1]

        for j in range(count):
            a, b = np.searchsorted(row, [j - 1, j + 2])
            s, h = w[a:b], y[a:b]
            for side, inside in enumerate(
                [
                    (s > self.left[j]) & (s < self.left[j] + 1.3),
                    (s > self.right[j] - 1.3) & (s < self.right[j]),
                ]
            ):
                if inside.sum() > 2:
                    shape[j, side] = np.median(h[inside])
            beside = s > self.right[j] + 0.3
            s, h = s[beside], h[beside]
            near = s < self.right[j] + 3
            if near.sum() < 3:
                continue
            paved = np.median(h[near])
            edge = reach(s[h > paved - 0.35])
            # Stairs to an underpass lead below the lake, but are no water.
            shore = reach(s[(h > WATER + 0.15) | (h < WATER - 0.3)])
            rim = h[abs(s - edge + 0.8) < 0.8]
            foot = h[(s > edge + 0.4) & (s < edge + 1.6) & (h > WATER)]
            shape[j, 2:4] = edge, max(edge, shore)
            shape[j, 4] = np.median(rim)
            if len(foot) > 1 and shore > edge + 1:
                shape[j, 5] = np.median(foot)
        shape[:, 5] = np.fmin(shape[:, 5], shape[:, 4])
        self.sides = np.column_stack([settle(shape[:, k], 9, 5) for k in (0, 1)])
        self.edge, self.shore = (settle(shape[:, k], 13) for k in (2, 3))
        self.rim = settle(shape[:, 4], 13, 3)
        lower = self.shore - self.edge > 1.2
        foot = np.where(lower, shape[:, 5], np.nan)
        self.foot = np.minimum(settle(foot, 13, 2), self.rim)
        self.shore = np.where(lower, self.shore, self.edge)

    def level(self, t, w):
        """Height of the surface. The pavement stands a kerb above the road."""
        t, w = np.broadcast_arrays(np.asarray(t, float), w)
        left, right = self.along(self.left, t), self.along(self.right, t)
        low, high = (self.along(side, t) for side in self.sides.T)
        road = low + (high - low) * np.clip((w - left) / (right - left), 0, 1)
        kerb = np.where(w < left, *(self.along(side, t) for side in self.kerb.T))
        spots = [np.atleast_1d(t), np.atleast_1d(np.clip(w, -REACH, REACH) + REACH)]
        measured = ndimage.map_coordinates(self.grid, spots, order=1, mode="nearest")
        measured = measured.reshape(t.shape)
        beside = np.maximum(left - w, w - right)
        blend = np.clip(beside / 1.5, 0, 1)
        return np.where(
            beside <= 0, road, (road + kerb) * (1 - blend) + measured * blend
        )

    def path(self, offsets):
        """x, y, z a metre apart along the route."""
        t = np.arange(len(self.centres))
        spots = self.locate(t, offsets)
        rows = np.column_stack([spots[:, 0], self.level(t, offsets), spots[:, 1]])
        return rows.round(3).tolist()

    def at(self, points):
        """Height at local x, z. The hills start where the street's ground ends."""
        points = np.asarray(points, float).reshape(-1, 2)
        t, w = self.find(points)
        row = np.clip(t, 0, len(self.centres) - 1)
        side = np.clip(w, self.along(self.left, row) - TOWN, self.along(self.edge, row))
        away = np.clip(np.hypot(t - row, w - side) / 30, 0, 1)
        away *= away * (3 - 2 * away)
        cells = (points - scan.CORNER)[:, ::-1].T * 2 - 0.5
        hills = ndimage.map_coordinates(self.terrain, cells, order=1, mode="nearest")
        return self.level(row, side) * (1 - away) + hills * away


def pixels(t, w):
    return np.asarray(t) / PIXEL, (np.asarray(w) - FAR) / PIXEL


def blur(image, metres):
    return ndimage.gaussian_filter(image, metres / PIXEL)


def spread(seen, good, sizes):
    """Fill the gaps from good pixels nearby, looking farther with every size."""
    filled, trust = np.zeros_like(seen), np.zeros(good.shape)
    for size in sizes:
        near = ndimage.gaussian_filter(good * 1.0, size)
        weight = np.clip(near * 2.2, 0, 1) * (1 - trust)
        for c in range(3):
            tone = ndimage.gaussian_filter(seen[:, :, c] * good, size)
            filled[:, :, c] += weight * tone / np.maximum(near, 1e-9)
        trust += weight
    return filled / np.maximum(trust, 1e-6)[:, :, None]


def colours(sheets, ground, trees, covered):
    """Colour of the road and the paving in the aerial photo, without what
    stands on them.

    `covered` marks buildings in the atlas. Clear ground from further away
    fills in below crowns, shadows, cars and tents.
    """
    # Tones need only half the resolution of the shade.
    rows, cols = HEIGHT // 2, WIDTH // 2
    t, w = np.meshgrid(
        (np.arange(cols) + 0.5) * 2 * PIXEL, FAR + (np.arange(rows) + 0.5) * 2 * PIXEL
    )
    seen = np.nan_to_num(photo.at(sheets, ground.locate(t, w)) / 255) ** 2.2
    light = seen @ [0.3, 0.6, 0.1]
    red, green, blue = np.moveaxis(seen, 2, 0)
    crowns = Image.new("L", (cols, rows))
    pen = ImageDraw.Draw(crowns)
    for tree in trees:
        x, y = (float(v[0]) / 2 for v in pixels(*ground.find([[tree.x, tree.z]])))
        r = (1.25 * tree.radius + 0.7) / PIXEL / 2
        pen.ellipse((x - r, y - r, x + r, y + r), fill=255)
    lawn = (green > 1.15 * red) & (green > 1.4 * blue) & (light > 0.07)
    lawn = ndimage.binary_opening(lawn & (np.asarray(crowns) == 0), iterations=5)
    lawns, _ = ndimage.label(lawn)
    lawn = np.append(False, np.bincount(lawns.ravel())[1:] > 400)[lawns]
    # Shade is dark, tents are white, and awnings, boats and paint are vivid.
    vivid = seen.max(axis=2) > 1.75 * np.maximum(seen.min(axis=2), 0.01)
    bad = ((light < 0.15) | (light > 0.88) | vivid) & ~lawn
    bad = ndimage.binary_dilation(ndimage.binary_opening(bad), iterations=3)
    bad |= covered[::2, ::2] | (np.asarray(crowns) > 0)
    bad |= w > ground.along(ground.shore, t) - 0.6
    # Metres from the nearer kerb, positive on the road.
    inside = np.minimum(
        w - ground.along(ground.left, t), ground.along(ground.right, t) - w
    )
    zones = {"road": inside > 0.5, "paving": inside < -0.4}
    # Isotropic on the paving. Along the road, to keep the tracks of the wheels.
    sizes = {
        "road": [(0.6, 1.5), (0.8, 8), (1.2, 30), (4, 120)],
        "paving": [m / PIXEL / 2 for m in (0.45, 1.8, 6, 20)],
    }
    filled = {}
    for name, zone in zones.items():
        good = zone & ~bad
        # Drop what differs from the ground around it, such as cars and people.
        for _ in range(4):
            near = ndimage.gaussian_filter(good * 1.0, 20) + 1e-6
            usual = ndimage.gaussian_filter(light * good, 20) / near
            odd = np.log((light + 1e-3) / (usual + 1e-3))
            paint = odd > (0.18 if name == "road" else 0.28)
            good &= ~(paint | (odd < -0.28)) | (lawn & zone)
        filled[name] = spread(seen, ndimage.binary_erosion(good), sizes[name])
    tones = np.where(inside[:, :, None] > -0.15, filled["road"], filled["paving"])
    # The photo shows ground in full sun and through haze. Bring it to its
    # reflectance: about 0.1 for asphalt and grass and 0.3 for pale stone.
    green = tones[:, :, 1] / np.maximum(tones[:, :, 0], 0.01)
    grass = np.clip((green - 1.25) / 0.3, 0, 1)[:, :, None]
    return tones**1.6 * 0.6 * (1 - grass) + tones * 0.5 * grass


def aggregate(file, size=512, seam=48):
    """The stones in a photo of asphalt, as a seamless grey tile of 3.5 m.

    Stains and cracks would repeat along the road. Level the stains and cover
    the cracks with sound parts of the same photo.
    """

    def blur(values, sigma):
        return ndimage.gaussian_filter(values * 1.0, sigma, mode="wrap")

    light = np.asarray(Image.open(file).convert("L"), float)
    grain = light - blur(light, 24)
    # A crack is dark for longer than a gap between two stones.
    cracks = blur(blur(grain, 3) < -7, 7) > 0.05
    rng = np.random.default_rng(5)
    while cracks.any():
        moves = rng.integers(0, len(light), (200, 2))
        left = [cracks & np.roll(cracks, move, (0, 1)) for move in moves]
        best = min(range(len(moves)), key=lambda i: left[i].sum())
        cover = np.clip(blur(cracks, 2) * 2, 0, 1)
        grain += cover * (np.roll(grain, moves[best], (0, 1)) - grain)
        cracks = left[best]
    # Fade the far edges of a crop into the near ones.
    tile = grain[: size + seam, : size + seam]
    ramp = np.linspace(0, 1, seam)
    for _ in range(2):
        near, far = tile[:seam], tile[size:]
        tile = np.vstack(
            [
                near * np.sqrt(ramp)[:, None] + far * np.sqrt(1 - ramp)[:, None],
                tile[seam:size],
            ]
        ).T
    return np.clip(tile, -55, 80) + light.mean()


def shade(ground, solids, lines, spots, crowns):
    """Sky light on the ground, from what stands around each spot."""
    layers = [Image.new("L", (WIDTH, HEIGHT)) for _ in range(2)]
    obstacles, crown = map(ImageDraw.Draw, layers)
    for polygon in solids:
        obstacles.polygon(list(zip(*pixels(*ground.find(polygon)))), fill=255)
    for t, w in lines:
        obstacles.line(list(zip(*pixels(t, w))), fill=185, width=2)
    for x, z, r in spots:
        u, v = pixels(*(float(a[0]) for a in ground.find([[x, z]])))
        r /= PIXEL
        obstacles.ellipse((u - r, v - r, u + r, v + r), fill=230)
    for x, z, r in crowns:
        u, v = pixels(*(float(a[0]) for a in ground.find([[x, z]])))
        r /= PIXEL
        crown.ellipse((u - r, v - r, u + r, v + r), fill=155)
    solid, leaves = (np.asarray(layer) / 255 for layer in layers)
    light = (
        1 - 0.49 * blur(solid, 0.22) - 0.44 * blur(solid, 1) - 0.45 * blur(solid, 5.4)
    )
    return np.clip(light - 0.35 * blur(leaves, 1.4), 0.14, 1), solid > 0.9
