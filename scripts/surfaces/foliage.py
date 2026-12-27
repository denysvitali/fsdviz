"""Pack the trees of the laser scan into map tiles for the aerial view."""

import gzip
import hashlib
import json

import numpy as np
import riva_scan as scan

UNITS = 8  # Per local unit of 2**26 across the world: 8192 across a z16 tile.
CLUMPS = 44


def build(trees, terrain, out):
    rng = np.random.default_rng(418)
    tiles = {}
    floors = terrain[scan.cells(np.array([[t.x, t.z] for t in trees]))]
    for tree, floor in zip(trees, floors):
        x, y = scan.OX + tree.x / scan.K, scan.OZ + tree.z / scan.K
        u, v = int(x // 1024), int(y // 1024)
        stems, clusters = tiles.setdefault(f"{u}-{v}", ([], []))
        stems.append(((x - u * 1024) * UNITS, (y - v * 1024) * UNITS, 0, tree.height))
        # Fewer, larger clumps still cover the crown. They are sorted for this.
        some = tree.clumps[:CLUMPS]
        grow = (len(tree.clumps) / len(some)) ** 0.4
        rows = np.zeros(
            len(some), [("at", "<i2", 2), ("z", "<i2", 2), ("paint", "u1", 4)]
        )
        spots = (some[:, :2] + [tree.x, tree.z]) / scan.K
        rows["at"] = np.round(
            (spots + [scan.OX - u * 1024, scan.OZ - v * 1024]) * UNITS
        )
        height = some[:, 2]
        rows["z"][:, 0] = np.round(20 * (scan.LEVEL + floor + height))
        rows["z"][:, 1] = np.round(20 * height)
        # The sky lights the top of a crown and little reaches the bottom.
        light = 0.78 + 0.42 * height / tree.height + rng.uniform(-0.06, 0.06, len(some))
        paint = np.outer(light, tree.colour)
        rows["paint"][:, :3] = paint.clip(0, 255)
        rows["paint"][:, 3] = (some[:, 3] * 0.5 * grow * 80).clip(0, 160)
        clusters.append(rows.tobytes())
    index = {}
    out.mkdir(parents=True, exist_ok=True)
    for key, (stems, clusters) in tiles.items():
        head = np.uint32(len(stems)).tobytes() + np.array(stems, "<f4").tobytes()
        payload = gzip.compress(head + b"".join(clusters), 9, mtime=0)
        name = hashlib.sha256(payload).hexdigest()[:16]
        (out / f"{name}.bin").write_bytes(payload)
        index[key] = name
    (out / "index.json").write_text(json.dumps(index, sort_keys=True) + "\n")
    for file in out.glob("*.bin"):
        if file.stem not in index.values():
            file.unlink()
    print(len(trees), "trees in", len(index), "map tiles")
