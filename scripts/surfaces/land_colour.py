"""Low-frequency ground tint and roof colours in the scene's metric frame."""

from io import BytesIO

import numpy as np
import rasterio
import shapely as geo
from city import RADIUS
from PIL import Image
from rasterio.transform import from_bounds
from rasterio.warp import Resampling, reproject
from scipy import ndimage

# A two-metre grid is enough for the colour beneath the local geometry.
# Resample each source sheet before warping. Never stitch full-resolution RGB.
STEP = 2


def surface(terrain, folder):
    city = terrain.city
    size = 2 * city.radius // STEP
    rgb = terrain.sample(city.radius - STEP / 2, size, 14, True)
    photos = folder and folder / city.id
    if not photos or not photos.exists():
        return rgb
    x, y = RADIUS * np.radians(city.lon), RADIUS * city.origin
    radius = city.radius * RADIUS / city.scale
    target = from_bounds(x - radius, y - radius, x + radius, y + radius, size, size)
    image = np.ascontiguousarray(rgb.transpose(2, 0, 1))
    with rasterio.Env(GDAL_CACHEMAX=24 * 1024 * 1024):
        # Low-priority secondary grids first. Reproject each sheet in its
        # own CRS and keep prior imagery wherever the primary has no data.
        for path in [
            *sorted(photos.glob("*/*.tif"), reverse=True),
            *sorted(photos.glob("*.tif")),
        ]:
            with rasterio.open(path) as source:
                side = 1000 // STEP
                data = source.read(
                    (1, 2, 3), out_shape=(3, side, side), resampling=Resampling.average
                )
                reproject(
                    data,
                    image,
                    src_crs=source.crs,
                    src_transform=from_bounds(*source.bounds, side, side),
                    dst_crs="EPSG:3857",
                    dst_transform=target,
                    init_dest_nodata=False,
                    src_nodata=0,
                    resampling=Resampling.bilinear,
                    warp_mem_limit=16,
                )
    return image.transpose(1, 2, 0)


def roofs(blocks, rgb):
    """Sample multiple interior points. Reject trees and high contrast sites."""
    if not blocks:
        return
    shapes = np.asarray([b.shape for b in blocks])
    centres = geo.get_coordinates(geo.point_on_surface(shapes))
    dx, dz = np.meshgrid(np.arange(-2, 3), np.arange(-2, 3))
    offsets = np.stack([dx.ravel(), dz.ravel()], axis=1) * STEP
    # Batches keep memory proportional to a street block, even downtown.
    for lo in range(0, len(blocks), 1024):
        part = slice(lo, lo + 1024)
        xy = centres[part, None] + offsets
        cols, rows = np.floor(xy / STEP + len(rgb) / 2).astype(int).transpose(2, 0, 1)
        inside = geo.contains_xy(shapes[part, None], xy[:, :, 0], xy[:, :, 1])
        keep = (
            inside & (cols >= 0) & (rows >= 0) & (cols < len(rgb)) & (rows < len(rgb))
        )
        swatches = rgb[rows.clip(0, len(rgb) - 1), cols.clip(0, len(rgb) - 1)].astype(
            float
        )
        for j in np.flatnonzero(keep.sum(axis=1) >= 5):
            block = blocks[lo + j]
            if (
                block.colour
                or block.material == "roof_green"
                or block.roof in ("onion", "dome")
            ):
                continue
            samples = swatches[j, keep[j]]
            r, g, b = samples.T
            samples = samples[
                (g < r * 1.08 + 5) & (r + g + b > 145) & (r + g + b < 680)
            ]
            if len(samples) < 5:
                continue
            color = np.median(samples, axis=0)
            if np.median(np.max(abs(samples - color), axis=1)) > 28:
                continue
            # Keep roof pigment while limiting baked cast shadow and glare.
            color *= np.clip(color.mean(), 81, 182) / color.mean()
            block.colour = (
                "#" + np.clip(np.rint(color), 28, 222).astype("u1").tobytes().hex()
            )


def webp(rgb):
    # Remove the detailed imprints of traffic and other transient objects.
    low = ndimage.gaussian_filter(rgb, (0.82, 0.82, 0))
    buf = BytesIO()
    image = Image.fromarray(low).resize(
        (len(rgb) // 2, len(rgb) // 2), Image.Resampling.BOX
    )
    image.save(buf, "WEBP", quality=79)
    return buf.getvalue()
