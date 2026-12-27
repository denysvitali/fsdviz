"""Cached Mapterhorn Terrarium elevations and true colour regional context."""

from io import BytesIO

import numpy as np
import requests
from PIL import Image
from requests.adapters import HTTPAdapter, Retry
from scipy import ndimage


class Terrain:
    def __init__(self, city, cache):
        self.city = city
        self.cache = cache
        self.session = requests.Session()
        self.session.headers["User-Agent"] = (
            "fsdviz street compiler (github.com/denysvitali/fsdviz)"
        )
        self.session.mount(
            "https://",
            HTTPAdapter(
                max_retries=Retry(
                    total=4,
                    backoff_factor=1,
                    status_forcelist=(429, 500, 502, 503, 504),
                )
            ),
        )
        self.radius = city.radius + 640
        self.step = 4
        count = 2 * self.radius // self.step + 1
        self.grid = self.sample(self.radius, count, 14)
        if (
            not np.isfinite(self.grid).all()
            or self.grid.min() < -500
            or self.grid.max() > 9000
        ):
            raise ValueError("Invalid terrain")
        self.datum = round(self.grid[count // 2, count // 2].item())
        self.grid = ndimage.gaussian_filter(self.grid - self.datum, 2.2)

    def tile(self, z, x, y, photo):
        key = f"{'imagery/' if photo else ''}{z}/{x}/{y}.webp"
        path = self.cache / key
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            r = self.session.get(f"https://tiles.mapterhorn.com/{key}", timeout=45)
            if r.status_code == 404 and z > 12:
                return None
            r.raise_for_status()
            data = r.content
            with Image.open(BytesIO(data)) as image:
                image.load()
                if image.size != (512, 512):
                    raise ValueError("Expected a 512x512 tile")
            path.write_bytes(data)
        with Image.open(path) as image:
            rgb = np.asarray(image.convert("RGB"))
        if photo:
            return rgb
        a, b, c = rgb.transpose(2, 0, 1).astype(np.float32)
        return 256 * a + b + c / 256 - 32768

    def sample(self, radius, count, zoom, photo=False):
        x = np.linspace(-radius, radius, count)
        units = 2**zoom / (2 * np.pi)
        u = units * (np.pi + np.deg2rad(self.city.lon) + x / self.city.scale)
        v = units * (np.pi - self.city.origin + x / self.city.scale)
        pad = 0.5 / 512
        lo = np.floor([u[0] - pad, v[0] - pad]).astype(int)
        hi = np.floor([u[-1] + pad, v[-1] + pad]).astype(int)
        w, h = (hi - lo + 1) * 512
        # Guard the per-shard memory budget when a country extract is used.
        if w * h > 8192**2:
            raise ValueError("Split the source into smaller regions")
        grid = np.empty(
            (h, w, 3) if photo else (h, w), np.uint8 if photo else np.float32
        )
        missing = False
        for row, col in np.ndindex(h // 512, w // 512):
            tile = self.tile(zoom, lo[0] + col, lo[1] + row, photo)
            if tile is None:
                missing = True
                continue
            grid[row * 512 : (row + 1) * 512, col * 512 : (col + 1) * 512] = tile
        if missing:
            return self.sample(radius, count, zoom - 1, photo)
        indices = np.meshgrid(
            (v - lo[1]) * 512 - 0.5, (u - lo[0]) * 512 - 0.5, indexing="ij"
        )
        if photo:
            return np.stack(
                [
                    ndimage.map_coordinates(ch, indices, order=1)
                    for ch in grid.transpose(2, 0, 1)
                ],
                axis=-1,
            )
        return ndimage.map_coordinates(grid, indices, order=1)

    def level(self, xy):
        coords = (np.asarray(xy)[:, ::-1].T + self.radius) / self.step
        return ndimage.map_coordinates(
            self.grid, coords, order=1, mode="nearest"
        ).astype(float)

    def horizon(self):
        radius = max(6800, self.city.radius * 2)
        h = self.sample(radius, 385, 12) - self.datum
        rgb = self.sample(radius, 1024, 12, True)
        buf = BytesIO()
        Image.fromarray(rgb).save(buf, "WEBP", quality=84)
        return radius, np.rint(h * 4).astype("<i2").tobytes(), buf.getvalue()
