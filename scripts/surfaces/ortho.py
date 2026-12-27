"""Cut 512 px SWISSIMAGE tiles for a regional, HTTP range-readable pyramid."""

import argparse
import hashlib
import io
import json
from pathlib import Path

import numpy as np
import rasterio
from detail import WORLD
from PIL import Image
from pmtiles.tile import Compression, TileType, zxy_to_tileid
from pmtiles.writer import write
from rasterio.transform import from_bounds
from rasterio.warp import Resampling, reproject


def pyramid(inputs, keys, out):
    out.mkdir(exist_ok=True, parents=True)
    packets = {}
    for key in keys:
        x, y = map(int, key.split("-"))
        print(key, flush=True)
        w = (x / 65536 - 0.5) * WORLD
        n = (0.5 - y / 65536) * WORLD
        edge = WORLD / 65536
        pixels = np.zeros((3, 4096, 4096), dtype="uint8")
        for path in inputs:
            with rasterio.open(path) as src:
                reproject(
                    rasterio.band(src, [1, 2, 3]),
                    pixels,
                    dst_crs="EPSG:3857",
                    dst_transform=from_bounds(w, n - edge, w + edge, n, 4096, 4096),
                    init_dest_nodata=False,
                    resampling=Resampling.cubic,
                )
        image = Image.fromarray(pixels.transpose(1, 2, 0))
        for z in range(16, 20):
            size = 2 ** (z - 16)
            mip = image.resize((size * 512, size * 512), Image.Resampling.LANCZOS)
            for i in range(size):
                for j in range(size):
                    tile = mip.crop((i * 512, j * 512, i * 512 + 512, j * 512 + 512))
                    if (np.asarray(tile).max(axis=2) == 0).mean() > 0.001:
                        continue
                    data = io.BytesIO()
                    tile.save(data, format="WEBP", quality=90)
                    packets[zxy_to_tileid(z, x * size + i, y * size + j)] = (
                        data.getvalue()
                    )
    path = out / "region.pmtiles"
    with write(path) as archive:
        for tile, payload in sorted(packets.items()):
            archive.write_tile(tile, payload)
        archive.finalize(
            {"tile_type": TileType.WEBP, "tile_compression": Compression.NONE},
            {"name": "SWISSIMAGE © swisstopo", "attribution": "© swisstopo"},
        )
    name = hashlib.sha256(path.read_bytes()).hexdigest()[:16]
    path.replace(out / (name + ".pmtiles"))
    (out / "index.json").write_text(
        json.dumps(dict.fromkeys(keys, name), sort_keys=True) + "\n"
    )
    print(len(packets), "tiles", name)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("inputs", nargs="+", type=Path)
    p.add_argument("--tiles", nargs="+", required=True)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    pyramid(a.inputs, a.tiles, a.out)
