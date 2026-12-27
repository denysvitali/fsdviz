"""Bake the bark and the atlas of leaf clumps for the trees in the street view.

Four broadleaf clumps are cut from the crown of the plane tree texture. Pine
needles, a cedar spray and a palm fan are drawn here. Every tile averages the
same mid grey in linear light, so the colour of a tree tints it.
"""

import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

TILE = 256
FINE = 4  # Supersampling of the drawn tiles.
GREY = 0.22
# Leafy parts of the crown, away from the thick limbs.
CLUMPS = [(985, 425), (640, 300), (1035, 640), (330, 330)]


def cut(tree, centre, size=380):
    """Trim a square of foliage along its leaves instead of along a hard edge."""
    x, y = centre
    box = (x - size // 2, y - size // 2, x + size // 2, y + size // 2)
    tile = tree.crop(box).resize((TILE, TILE), Image.Resampling.LANCZOS)
    pixels = np.asarray(tile).astype(float)
    light = ndimage.gaussian_filter(pixels[:, :, :3] @ [0.3, 0.6, 0.1], 1)
    # Split the photo into leaves: each grows from its brightest spot to the
    # surrounding shadow.
    seeds = light == ndimage.maximum_filter(light, 7)
    markers, count = ndimage.label(seeds)
    leaves = ndimage.watershed_ift((255 - light).astype(np.uint8), markers)
    ids = np.arange(1, count + 1)
    rows, cols = np.array(ndimage.center_of_mass(seeds, leaves, ids)).T / TILE - 0.5
    angle = np.arctan2(rows, cols)
    reach = 0.42 + 0.03 * np.sin(5 * angle + x) + 0.025 * np.sin(9 * angle + y)
    glow = ndimage.mean(light, leaves, ids)
    away = np.hypot(rows, cols) / reach
    # Dark leaves belong to the depth of the crown. Near the rim the sky shows.
    keep = (away < 1) & (glow > 18 + 62 * np.clip(away, 0, 1) ** 2)
    mask = np.append(False, keep)[leaves] & (pixels[:, :, 3] > 90)
    mask[[*range(4), *range(-4, 0)]] = mask[:, [*range(4), *range(-4, 0)]] = False
    parts, _ = ndimage.label(mask)
    mask = parts == np.bincount(parts[parts > 0]).argmax()
    mask = ndimage.binary_fill_holes(mask) & (light > 9)
    pixels[:, :, 3] = (
        np.clip(ndimage.gaussian_filter(mask * 1.0, 0.7) * 2 - 0.5, 0, 1) * 255
    )
    # The scene lights the leaves, so take out the broad shading of the photo.
    solid = ndimage.gaussian_filter(mask * 1.0, 22)
    shade = ndimage.gaussian_filter(light * mask, 22) / np.maximum(solid, 0.02)
    pixels[:, :, :3] *= (np.maximum(shade, 30) ** -0.75)[:, :, None]
    return pixels


def canvas():
    image = Image.new("RGBA", (TILE * FINE, TILE * FINE))
    return image, ImageDraw.Draw(image)


def shrink(image):
    return np.asarray(image.resize((TILE, TILE), Image.Resampling.LANCZOS)).astype(
        float
    )


def paint(rng, light, base):
    shift = np.array(base) * light * rng.normal(1, 0.06, 3)
    return (*(int(v) for v in np.clip(shift, 0, 255)), 255)


def pine(rng):
    """Bundles of long needles at the ends of short twigs."""
    image, pen = canvas()
    size = TILE * FINE
    angles = (np.arange(13) + rng.uniform(-0.3, 0.3, 13)) * 2 * np.pi * 0.382
    away = 0.31 * np.sqrt((np.arange(13) + 0.6) / 13)
    tufts = np.column_stack([np.cos(angles), np.sin(angles)]) * away[:, None] + 0.5
    for u, v in tufts:
        pen.line((size / 2, size / 2, u * size, v * size), (92, 72, 52, 255), 9)
    for k in rng.permutation(len(tufts)):
        x, y = tufts[k] * size
        light = rng.uniform(0.6, 1.15)
        out = np.arctan2(y - size / 2, x - size / 2)
        for _ in range(95):
            a = out + rng.normal(0, 1.0)
            reach = size * rng.uniform(0.1, 0.17)
            tip = (x + np.cos(a) * reach, y + np.sin(a) * reach)
            pen.line((x, y, *tip), paint(rng, light, (86, 122, 58)), 5)
    return shrink(image)


def cedar(rng):
    """A flat spray whose side twigs carry short rosettes."""
    image, pen = canvas()
    size = TILE * FINE
    spots = []
    for along in np.linspace(0.1, 0.9, 19):
        lean = rng.uniform(0.3, 0.9)
        for sign in (-1, 1):
            reach = 0.34 * np.sin(np.pi * along) ** 0.6 * rng.uniform(0.7, 1.15)
            start = np.array([along, 0.5]) * size
            stop = start + np.array([lean * 0.5, sign]) * reach * size
            pen.line((*start, *stop), (84, 72, 58, 255), 7)
            steps = max(3, int(reach * 34))
            for k in range(steps):
                spots.append(start + (stop - start) * (k + rng.random()) / steps)
    pen.line((0.06 * size, size / 2, 0.94 * size, size / 2), (84, 72, 58, 255), 12)
    for k in rng.permutation(len(spots)):
        x, y = spots[k] + rng.normal(0, 11, 2)
        light = rng.uniform(0.65, 1.2)
        for a in rng.uniform(0, 2 * np.pi, 17):
            reach = size * rng.uniform(0.024, 0.04)
            tip = (x + np.cos(a) * reach, y + np.sin(a) * reach)
            pen.line((x, y, *tip), paint(rng, light, (84, 112, 84)), 6)
    return shrink(image)


def palm(rng):
    """The stiff fan of a windmill palm. Its stalk leaves the tile at the bottom."""
    image, pen = canvas()
    size = TILE * FINE
    hub = np.array([0.5, 0.66]) * size
    pen.line((*hub, size / 2, size), (112, 122, 62, 255), 16)
    blades = np.linspace(-2.05, 2.05, 37)
    for k in rng.permutation(len(blades)):
        a = blades[k] - np.pi / 2
        reach = size * (0.6 - 0.05 * abs(blades[k])) * rng.uniform(0.92, 1.02)
        along = np.array([np.cos(a), np.sin(a)])
        across = np.array([-along[1], along[0]]) * size * 0.017
        middle, tip = hub + along * reach * 0.6, hub + along * reach
        light = rng.uniform(0.75, 1.15)
        points = [hub, middle + across, tip, middle - across]
        pen.polygon([tuple(p) for p in points], paint(rng, light, (92, 124, 58)))
        rib = hub + along * reach * 0.93
        pen.line((*hub, *rib), paint(rng, light * 1.25, (92, 124, 58)), 3)
    return shrink(image)


def bark(rng, height=256, width=128):
    """Fissured bark that repeats without a seam, brighter on its plates."""

    def noise(tall, wide):
        rows, cols = np.fft.fftfreq(height)[:, None], np.fft.fftfreq(width)
        keep = np.exp(-20 * ((rows * tall) ** 2 + (cols * wide) ** 2))
        waves = np.fft.fft2(rng.normal(size=(height, width))) * keep
        values = np.fft.ifft2(waves).real
        return values / values.std()

    plates = np.clip(abs(noise(26, 7) + 0.35 * noise(7, 4)) * 1.5, 0, 1)
    light = 0.3 + 0.75 * plates + 0.11 * noise(2, 1.2) + 0.12 * noise(40, 30)
    return light.clip(0.08) / light.mean() * GREY


def finish(tile):
    """Normalise the colour and spread it into the clear parts for mip levels."""
    solid = tile[:, :, 3] > 128
    colour = (tile[:, :, :3] / tile[:, :, :3].max()) ** 2.2
    colour *= GREY / colour[solid].mean(axis=0)
    nearest = ndimage.distance_transform_edt(
        ~solid, return_distances=False, return_indices=True
    )
    tile[:, :, :3] = np.clip(colour[tuple(nearest)], 0, 1) ** (1 / 2.2) * 255
    return tile


def bake(tree, folder):
    rng = np.random.default_rng(5)
    source = Image.open(tree).convert("RGBA")
    tiles = [cut(source, c) for c in CLUMPS]
    tiles += [pine(rng), pine(rng), cedar(rng), palm(rng)]
    rows = [np.hstack([finish(t) for t in tiles[i : i + 4]]) for i in (0, 4)]
    atlas = Image.fromarray(np.vstack(rows).round().astype(np.uint8))
    out = folder / "leaves.webp"
    atlas.save(out, quality=82, alpha_quality=90, method=6, exact=True)
    trunk = np.clip(bark(rng), 0, 1) ** (1 / 2.2) * 255
    Image.fromarray(trunk.round().astype(np.uint8)).save(
        folder / "bark.webp", quality=80, method=6
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    folder = Path("assets/landscape")
    parser.add_argument("--tree", type=Path, default=folder / "plane-tree.webp")
    parser.add_argument("--folder", type=Path, default=folder)
    bake(**vars(parser.parse_args()))
