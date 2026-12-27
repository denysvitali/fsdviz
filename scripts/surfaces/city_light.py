"""Bake low-frequency ground light in the same east/south frame as the city."""

from io import BytesIO
from math import cos, floor, sin

import numpy as np
import rasterio
from PIL import Image, ImageChops, ImageDraw, ImageFilter
from rasterio.features import rasterize

# Match the viewer's sun. Height above ground maps to northwest displacement.
DX, DZ = 66 / 68, 31 / 68


def cast(heights, step):
    """Trace parallel rays westward, keeping one column of remaining height."""
    n = len(heights)
    remaining = np.zeros(n, dtype=np.float32)
    shadow = np.zeros_like(heights)
    for x in reversed(range(n)):
        if round((x + 1) * DZ / DX) > round(x * DZ / DX):
            remaining[:-1] = remaining[1:]
            remaining[-1] = 0
        remaining -= step / DX
        np.maximum(remaining, heights[:, x], out=remaining)
        shadow[:, x] = (remaining > 0) * 53
    return Image.fromarray(shadow)


class Light:
    """One shared map avoids visible seams between independently streamed cells."""

    def __init__(self, city, scenery):
        self.radius = city.radius
        self.side = min(4096, 2 * city.radius)
        self.step = 2 * city.radius / self.side
        self.blocks = scenery.blocks
        self.contacts = Image.new("L", (self.side, self.side))
        self.crowns = Image.new("L", self.contacts.size)
        self.pen = ImageDraw.Draw(self.contacts)
        self.leaves = ImageDraw.Draw(self.crowns)

    def prop(self, key, x, y, z, angle, size=1):
        """Use only placed objects, after all road and building clearances."""
        if key == "balcony":
            return
        u, v = (x + self.radius) / self.step, (z + self.radius) / self.step
        if key == "car":
            dx, dz = 1.65 * sin(angle) / self.step, 1.65 * cos(angle) / self.step
            self.pen.line(
                (u - dx, v - dz, u + dx, v + dz),
                fill=220,
                width=max(1, round(2 / self.step)),
            )
            return
        self.pen.point((floor(u), floor(v)), fill=215 if key == "tree" else 135)
        if key == "tree":
            height = size / self.step
            # Elevated crowns project a little wider along the sun direction.
            cx = u - 0.65 * height * DX
            cz = v - 0.65 * height * DZ
            a, b = 0.38 * height, 0.31 * height
            self.leaves.ellipse((cx - a, cz - b, cx + a, cz + b), fill=46)

    def ground(self):
        # Include outlying buildings that can shade streets at the boundary.
        pad = round(128 / self.step)
        d = self.radius + pad * self.step
        n = self.side + 2 * pad
        heights = np.zeros((n, n), dtype="uint8")
        if self.blocks:
            with rasterio.Env(GDAL_CACHEMAX=32 * 1024 * 1024):
                rasterize(
                    (
                        (b.shape, min(255, round(b.height)))
                        for b in sorted(self.blocks, key=lambda b: b.height)
                    ),
                    out=heights,
                    transform=rasterio.Affine(self.step, 0, -d, 0, self.step, -d),
                )
        crop = (pad, pad, n - pad, n - pad)
        walls = Image.fromarray(heights)
        direct = ImageChops.lighter(cast(heights, self.step).crop(crop), self.crowns)
        # The viewer contributes sharp shadows nearby. Keep the projected
        # component soft, with a separate contact and ambient term at all ranges.
        light = ImageChops.invert(direct.filter(ImageFilter.GaussianBlur(1.35)))
        for radius, strength, height in ((0.75, 98, 3), (3, 82, 9), (10, 68, 24)):
            lut = [min(strength, round(h * strength / height)) for h in range(256)]
            mask = walls.point(lut)
            shade = mask.filter(ImageFilter.GaussianBlur(radius / self.step))
            light = ImageChops.subtract(light, shade.crop(crop))
        for radius, strength in ((0.65, 0.88), (2.25, 0.75)):
            shade = self.contacts.filter(ImageFilter.GaussianBlur(radius))
            lut = [round(c * strength) for c in range(256)]
            light = ImageChops.subtract(light, shade.point(lut))
        return light.point(lambda value: max(45, value))

    def webp(self):
        buf = BytesIO()
        self.ground().save(buf, "WEBP", quality=86)
        return buf.getvalue()
