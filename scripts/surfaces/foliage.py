"""Fit volumetric leaf clusters to the laser returns near each accepted trunk."""

import argparse
import gzip
import hashlib
import json
import struct
from pathlib import Path

import laspy
import numpy as np
import rasterio
import shapely as geo
from riva import COS, OX, OZ, TO_WORLD, K, survey
from scipy.spatial import cKDTree


def build(lasers, photos, sites, road, out):
    rng = np.random.default_rng(418)
    lookup = cKDTree(sites[:, :2])
    groups = [[] for _ in sites]
    geo.prepare(road)
    for path in lasers:
        colours = None
        for tif in photos:
            if path.stem.replace("_", "-") in tif.stem:
                with rasterio.open(tif) as photo:
                    colours = photo.read(
                        out_shape=(3, 1000, 1000),
                        resampling=rasterio.enums.Resampling.average,
                    ).transpose(1, 2, 0)
                    west, north = photo.bounds.left, photo.bounds.top
        if colours is None:
            raise ValueError("Ortho missing for " + path.stem)
        with laspy.open(path) as src:
            for pts in src.chunk_iterator(500000):
                use = (np.array(pts.classification) == 3) & (
                    np.asarray(pts.x) > 2716600
                )
                if not use.any():
                    continue
                e, n = np.asarray(pts.x)[use], np.asarray(pts.y)[use]
                x, y = TO_WORLD.transform(e, n)
                xy = np.stack(
                    [x * COS + (2**25 - OX) * K, -y * COS + (2**25 - OZ) * K], axis=1
                )
                distance, idx = lookup.query(xy, distance_upper_bound=7)
                ok = distance < 7
                rgb = colours[
                    (north - n).astype(int).clip(0, 999),
                    (e - west).astype(int).clip(0, 999),
                ]
                data = np.column_stack((xy, np.asarray(pts.z)[use], rgb))[ok]
                order = np.argsort(idx[ok])
                ids, start = np.unique(idx[ok][order], return_index=True)
                for i, rows in zip(ids, np.split(data[order], start[1:])):
                    groups[i].append(rows)
    tiles = {}
    stems = {}
    total = 0
    for (x, z, h, base), parts in zip(sites, groups):
        u, v = int((OX + x / K) // 1024), int((OZ + z / K) // 1024)
        tile = tiles.setdefault(f"{u}-{v}", bytearray())
        # Keep each stem's clusters contiguous. The aerial renderer replaces
        # the middle four bytes with its own terrain altitude before drawing.
        trunks = stems.setdefault(f"{u}-{v}", bytearray())
        start = len(tile)
        for px, pz, py, height, r, g, b, radius in crown(
            parts, x, z, h, base, road, rng
        ):
            tile.extend(
                struct.pack(
                    "<hhhhBBBB",
                    round((px / K + OX - u * 1024) * 8),
                    round((pz / K + OZ - v * 1024) * 8),
                    round(20 * py),
                    round(20 * height),
                    r,
                    g,
                    b,
                    round(radius * 80),
                )
            )
        count = (len(tile) - start) // 12
        trunks.extend(
            struct.pack(
                "<ffhHf",
                (OX + x / K - u * 1024) * 8,
                (OZ + z / K - v * 1024) * 8,
                round(base * 100),
                count,
                h,
            )
        )
        total += count
    index = {}
    out.mkdir(parents=True, exist_ok=True)
    for key, raw in tiles.items():
        raw = struct.pack("<I", len(stems[key]) // 16) + stems[key] + raw
        payload = gzip.compress(raw, 6, mtime=0)
        name = hashlib.sha256(payload).hexdigest()[:16]
        (out / (name + ".bin")).write_bytes(payload)
        index[key] = name
    (out / "index.json").write_text(json.dumps(index, sort_keys=True) + "\n")
    print(total, "leaf clusters in", len(index), "tiles")


def measurements(parts, x, z, h, rng):
    if not parts:
        return
    points = np.concatenate(parts)
    # Use one sample in each canopy voxel. Reject returns belonging
    # to objects outside the crown, especially near road edges.
    dx, dz = (points[:, :2] - [x, z]).T
    near = np.hypot(dx, dz) < min(6.5, h * 0.44)
    if not near.any():
        return
    top = np.percentile(points[near, 2], 99)
    dy = points[:, 2] - top
    mask = near & (dy > -0.55 * h) & (dy < 0.75)
    if mask.sum() < 10:
        return
    voxels = np.stack((dx[mask], dz[mask], dy[mask]), axis=1)
    _, ids = np.unique(
        np.floor(voxels / max(0.86, h * 0.088)), axis=0, return_index=True
    )
    ids = rng.permutation(ids)[:100]
    selected = points[mask][ids]
    # Orthophoto shadows and bright paving must not turn a tree black or grey.
    hue = np.clip(
        selected[:, 3:] / np.maximum(24, selected[:, 4:5]),
        [0.60, 1, 0.35],
        [0.98, 1, 0.83],
    )
    brightness = np.clip(selected[:, 4], 64, 146) * (0.92 + 0.4 * dy[mask][ids] / h)
    rgb = (hue * brightness[:, None]).astype(int)
    for (px, pz, py, *_), color in zip(selected, rgb):
        yield [px, pz, py, h + py - top, *color, min(1.9, h * 0.15)]


def crown(parts, x, z, h, base, road, rng):
    clusters = list(measurements(parts, x, z, h, rng))
    if len(clusters) < 12:
        # Partial scans and saplings planted after the scan. Use a small,
        # high-pruned crown for these sites, with reproducible variation.
        for _ in range(28):
            v = rng.normal(size=3)
            dx, dz, dy = v / np.linalg.norm(v) * rng.random() ** (1 / 3)
            height = h * (0.79 + 0.16 * dy)
            value = round((91 + dy * 18) * rng.uniform(0.85, 1.19))
            clusters.append(
                [
                    x + dx * h * 0.23,
                    z + dz * h * 0.23,
                    272 + base + height,
                    height,
                    round(value * 0.81),
                    value,
                    round(value * 0.49),
                    h * 0.14,
                ]
            )
    for cluster in clusters:
        px, pz, _, height, *_, radius = cluster
        if height - radius < 4.8 and geo.contains_xy(road, px, pz):
            continue
        yield cluster


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--las", nargs="+", type=Path, required=True)
    p.add_argument("--photos", nargs="+", type=Path, required=True)
    p.add_argument("--survey", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--sites", type=Path, default=Path("public/riva/trees.json"))
    a = p.parse_args()
    build(
        a.las,
        a.photos,
        np.array(json.loads(a.sites.read_text())),
        survey(a.survey),
        a.out,
    )
