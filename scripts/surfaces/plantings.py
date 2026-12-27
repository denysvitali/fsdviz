"""Find small roadside crowns in current Swiss orthophotos that predate the row survey."""

import numpy as np
import rasterio
import shapely as geo
from rasterio.warp import Resampling, reproject
from scipy import ndimage
from scipy.spatial import cKDTree


def crowns(photos, bounds, frame, route):
    """Return local maxima of leaf cover in a 20 cm orthographic plan."""
    x0, z0, x1, z1 = bounds
    scale, _, _, _, dx, dz = frame
    width, height = round((x1 - x0) * 5), round((z1 - z0) * 5)
    image = np.zeros((3, height, width), np.uint8)
    transform = rasterio.transform.from_origin(
        (x0 - dx) / scale, (dz - z0) / scale, 0.2 / scale, 0.2 / scale
    )
    for path in sorted(photos):
        with rasterio.open(path) as src:
            reproject(
                rasterio.band(src, [1, 2, 3]),
                image,
                dst_crs="EPSG:3857",
                dst_transform=transform,
                init_dest_nodata=False,
                resampling=Resampling.average,
            )
    red, green, blue = image.astype(np.int16)
    foliage = ((green - red > 5) & (green - blue > 7) & (green > 38)).astype(np.float32)
    blurred = ndimage.gaussian_filter(foliage, 3.3)
    peaks = (blurred > 0.48) & (blurred == ndimage.maximum_filter(blurred, size=17))
    # A flat lawn yields plateaus. A small tree has a localised peak.
    density = ndimage.uniform_filter(foliage, 30)
    v, u = np.where(peaks & (blurred - density > 0.24))
    xy = np.stack((x0 + (u + 0.5) / 5, z0 + (v + 0.5) / 5), axis=-1)
    dist = cKDTree(route).query(xy)[0]
    for i in np.argsort(-blurred[v, u]):
        if dist[i] < 32:
            yield [*xy[i], np.clip(3.7 + 4 * density[v[i], u[i]], 4.2, 6.0)]


def stems(measured, inferred, dry, forbidden):
    """Prefer a laser peak. Never shift a rejected trunk onto the road."""
    geo.prepare(dry)
    geo.prepare(forbidden)
    keep = []
    for observed, candidates in [
        (True, sorted(measured, key=lambda t: -t[2])),
        (False, inferred),
    ]:
        before = len(keep)
        for x, z, h in candidates:
            if (
                h > 33
                or not geo.contains_xy(dry, x, z)
                or geo.contains_xy(forbidden, x, z)
            ):
                continue
            if any(
                (x - a) ** 2 + (z - b) ** 2
                < (max(3, h * 0.37) if observed else max(3.2, height * 0.4)) ** 2
                for a, b, height in keep
            ):
                continue
            keep.append([round(float(x), 2), round(float(z), 2), round(float(h), 2)])
        print(
            len(keep) - before,
            "LiDAR" if observed else "SWISSIMAGE",
            "trunk candidates accepted",
        )
    return keep
