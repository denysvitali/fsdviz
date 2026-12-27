"""Distant Lugano terrain. © Mapterhorn and SWISSIMAGE © swisstopo."""

import argparse
from io import BytesIO
from pathlib import Path
import numpy as np
from PIL import Image
import requests


def horizon(output, cache):
    cache.mkdir(exist_ok=True, parents=True)
    output.mkdir(exist_ok=True, parents=True)

    def tile(url):
        name = cache / url.split("/14/")[1].replace("/", "-")
        if not name.exists():
            response = requests.get(url, timeout=25)
            response.raise_for_status()
            name.write_bytes(response.content)
        return Image.open(BytesIO(name.read_bytes())).convert("RGB")

    heights = np.zeros((6 * 512, 6 * 512), np.float32)
    backdrop = Image.new("RGB", (1536, 1536))
    for i in range(6):
        for j in range(6):
            key = f"14/{8596 + i}/{5826 + j}"
            dem = np.asarray(
                tile(f"https://tiles.mapterhorn.com/{key}.webp"), dtype=np.float32
            )
            heights[j * 512 : (j + 1) * 512, i * 512 : (i + 1) * 512] = (
                256 * dem[:, :, 0] + dem[:, :, 1] + dem[:, :, 2] / 256 - 32768
            )
            image = tile(
                f"https://wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage/default/current/3857/{key}.jpeg"
            )
            backdrop.paste(image, (i * 256, j * 256))
    # Quarter metre steps, one height per 26 m.
    h = np.asarray(
        Image.fromarray(heights).resize((385, 385), Image.Resampling.BILINEAR)
    )
    (output / "relief.bin").write_bytes(np.rint(h * 4).astype("<i2").tobytes())
    backdrop.save(output / "relief.webp", quality=82)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    horizon(args.out, args.cache)
