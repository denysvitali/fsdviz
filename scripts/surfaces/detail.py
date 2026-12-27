"""Register SWISSIMAGE to surveyed building roofs, then bake streamable material tiles."""

import argparse
import gzip
import hashlib
import io
import json
import struct
from pathlib import Path

import numpy as np
import rasterio
from PIL import Image, ImageDraw
from rasterio.transform import from_bounds
from rasterio.warp import Resampling, reproject
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.signal import fftconvolve

WORLD = 40075016.68557849
SIDE = 4096
# Pad beyond a tile edge for whole buildings that span multiple tiles.
PAD = 1 / 8
SCALE = SIDE / (1 + 2 * PAD)


def aerial(inputs, x, y):
    tile = WORLD / 65536
    w = (x - 32768 - PAD) * tile
    n = (32768 - y + PAD) * tile
    transform = from_bounds(
        w, n - (1 + 2 * PAD) * tile, w + (1 + 2 * PAD) * tile, n, SIDE, SIDE
    )
    photo = np.zeros((3, SIDE, SIDE), dtype=np.uint8)
    for path in inputs:
        with rasterio.open(path) as src:
            reproject(
                rasterio.band(src, [1, 2, 3]),
                photo,
                dst_transform=transform,
                dst_crs="EPSG:3857",
                init_dest_nodata=False,
                resampling=Resampling.bilinear,
            )
    return photo.transpose(1, 2, 0)


def outlines(file):
    raw = gzip.decompress(file.read_bytes())
    offset = 0
    while offset < len(raw):
        count, floor = struct.unpack_from("<If", raw, offset)
        offset += 8
        xyz = (
            np.frombuffer(raw, dtype="<i2", offset=offset, count=count * 3)
            .reshape(-1, 3, 3)
            .astype(float)
        )
        offset += count * 6
        pix = (xyz[:, :, :2] / 8192 + PAD) * SCALE
        # Walls project to lines. Remove floors at the base of the solid.
        edge1, edge2 = (pix[:, k] - pix[:, 0] for k in (1, 2))
        area = abs(edge1[:, 0] * edge2[:, 1] - edge1[:, 1] * edge2[:, 0])
        keep = (area > 1) & (xyz[:, :, 2].max(axis=1) > 20 * (floor + 0.5))
        if keep.any():
            yield pix[keep], xyz[keep, :, 2].mean(axis=1) / 20


def register(image, polygons):
    # Match each silhouette to gradients within 6 m. Bias against large
    # displacements, particularly on small roofs and textureless surfaces.
    dest = np.zeros_like(image)
    total = 0
    shifts = []
    for polygon in polygons:
        r = 46
        x, y = np.maximum(0, polygon.min(axis=(0, 1)).astype(int) - r - 6)
        a, b = np.minimum(SIDE, polygon.max(axis=(0, 1)).astype(int) + r + 6)
        if a <= x or b <= y:
            continue
        patch = image[y:b, x:a]
        mask = Image.new("L", (a - x, b - y))
        draw = ImageDraw.Draw(mask)
        for tri in polygon:
            draw.polygon(
                (tri - [x, y]).round().astype(int).reshape(-1).tolist(), fill=255
            )
        inside = np.asarray(mask) > 0
        boundary = distance_transform_edt(inside)
        edge = ((boundary > 0) & (boundary < 2)).astype(np.float32)
        if edge.sum() < 10:
            continue
        grey = patch.mean(axis=2, dtype=np.float32)
        gradient = np.hypot(*np.gradient(gaussian_filter(grey, 1.25)))
        score = (
            fftconvolve(np.minimum(gradient, 28), edge[::-1, ::-1], mode="same")
            / edge.sum()
        )
        j, i = np.array(score.shape) // 2
        radius = min(i, j, r)
        view = score[j - radius : j + radius, i - radius : i + radius]
        u, v = np.mgrid[-radius:radius, -radius:radius]
        dy, dx = np.unravel_index(
            np.argmax(view - 0.0017 * (u * u + v * v)), view.shape
        ) - np.array([radius, radius])
        shifts.append([dx, dy])
        # Extrapolate the edge colour by a few pixels to protect lower mip levels.
        region = dest[y:b, x:a]
        outside, nearest = distance_transform_edt(~inside, return_indices=True)
        select = inside | ((outside <= 5) & (region.max(axis=2) == 0))
        sy, sx = nearest[:, select]
        region[select] = patch[
            (sy + dy).clip(0, b - y - 1), (sx + dx).clip(0, a - x - 1)
        ]
        total += int(inside.sum())
    print(
        len(shifts),
        "roofs",
        total,
        "texels, median pixel shift",
        np.median(shifts, axis=0),
        flush=True,
    )
    return dest


def build(inputs, folder, output, keys):
    output.mkdir(exist_ok=True, parents=True)
    index = json.loads((folder / "index.json").read_text())
    details = {}
    for key in keys:
        x, y = map(int, key.split("-"))
        print(key, flush=True)
        image = aerial(inputs, x, y)
        texture = register(
            image, (roof for roof, _ in outlines(folder / (index[key] + ".bin")))
        )
        # A small thumbnail of the imagery preserves average colour at distance.
        empty = texture.max(axis=2) == 0
        base = Image.fromarray(image).resize((256, 256)).resize((SIDE, SIDE))
        texture[empty] = np.asarray(base)[empty]
        path = output / (key + ".webp")
        Image.fromarray(texture).save(path, quality=88, method=4)
        name = hashlib.sha256(path.read_bytes()).hexdigest()[:16]
        path.replace(output / (name + ".webp"))
        details[index[key]] = name
    (output / "index.json").write_text(json.dumps(details, sort_keys=True) + "\n")


def levels(output):
    metadata = {}
    for key, name in json.loads((output / "index.json").read_text()).items():
        with Image.open(output / (name + ".webp")) as src:
            payload = io.BytesIO()
            src.resize((1024, 1024), Image.Resampling.LANCZOS).save(
                payload, format="WEBP", quality=84
            )
        low = hashlib.sha256(payload.getvalue()).hexdigest()[:16]
        (output / (low + ".webp")).write_bytes(payload.getvalue())
        metadata[key] = [low, name]
    (output / "index.json").write_text(json.dumps(metadata, sort_keys=True) + "\n")


def shadows(folder, output, keys):
    """Store the sun's shadow height in metres at each XY, including neighbouring blocks."""
    index = json.loads((folder / "index.json").read_text())
    metadata = json.loads((output / "index.json").read_text())
    for key in keys:
        x, y = map(int, key.split("-"))
        triangles = []
        for i in range(-1, 2):
            for j in range(-1, 2):
                name = index.get(f"{x + i}-{y + j}")
                if not name:
                    continue
                for roof, heights in outlines(folder / (name + ".bin")):
                    xy = (roof + np.array([i, j]) * SCALE) / 4
                    if xy.min() > 1024 or xy.max() < 0:
                        continue
                    for points, h in zip(xy, heights):
                        if (points.min(axis=0) > 1024).any() or (
                            points.max(axis=0) < 0
                        ).any():
                            continue
                        triangles.append((round(h), points))
        raster = Image.new("I", (1024, 1024))
        draw = ImageDraw.Draw(raster)
        for height, points in sorted(triangles, key=lambda t: t[0]):
            draw.polygon(points.flatten().tolist(), fill=height)
        surface = np.asarray(raster)
        # Direct sunlight from the south-west. A single lookup suffices per wall fragment.
        step = (
            WORLD
            / 65536
            * np.cos(np.arctan(np.sinh(np.pi * (1 - 2 * (y + 0.5) / 65536))))
            / (SCALE / 4)
        )
        shadow = np.zeros_like(surface)
        for row in range(1, 96):
            col = round(row * 0.80645)
            area = shadow[:-row, col:]
            np.maximum(
                area, surface[row:, :-col] - round(row * step * 1.0484), out=area
            )
        # Split integer elevation into two channels to keep linear filtering continuous.
        packed = np.stack(
            (shadow // 256, shadow % 256, np.zeros_like(shadow)), axis=2
        ).astype(np.uint8)
        payload = io.BytesIO()
        Image.fromarray(packed).save(payload, format="WEBP", lossless=True)
        digest = hashlib.sha256(payload.getvalue()).hexdigest()[:16]
        (output / (digest + ".webp")).write_bytes(payload.getvalue())
        metadata[index[key]] = metadata[index[key]][:2] + [digest]
    (output / "index.json").write_text(json.dumps(metadata, sort_keys=True) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", nargs="+", type=Path)
    parser.add_argument("--buildings", default=Path("public/buildings"), type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--tiles", nargs="+", required=True)
    args = parser.parse_args()
    build(args.inputs, args.buildings, args.out, args.tiles)
    levels(args.out)
    shadows(args.buildings, args.out, args.tiles)
