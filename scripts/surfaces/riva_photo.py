"""Read SWISSIMAGE sheets and sample them in the street's local frame."""

import numpy as np
import rasterio
import riva_scan as scan


def read(files):
    """Sheets at 20 cm per pixel, each with its LV95 corner and step."""
    sheets = []
    for file in files:
        with rasterio.open(file) as photo:
            shape = (3, photo.height // 2, photo.width // 2)
            data = photo.read(
                [1, 2, 3], out_shape=shape, resampling=rasterio.enums.Resampling.average
            ).transpose(1, 2, 0)
            corner = photo.bounds.left, photo.bounds.top, 2 * photo.res[0]
            sheets.append((corner, data))
    return sheets


def at(sheets, spots):
    """sRGB bytes at local x, z. NaN outside the sheets."""
    east, north = scan.lv95(np.asarray(spots).reshape(-1, 2)).T
    colour = np.full((len(east), 3), np.nan, np.float32)
    for (west, top, step), data in sheets:
        u, v = (east - west) / step, (top - north) / step
        ok = (u >= 0) & (v >= 0) & (u < data.shape[1]) & (v < data.shape[0])
        colour[ok] = data[v[ok].astype(int), u[ok].astype(int)]
    return colour.reshape(*np.shape(spots)[:-1], 3)


def leafy(colour):
    """Leaves keep their hue in the shade, unlike paving."""
    red, green, blue = np.moveaxis(colour, -1, 0)
    return (green > 1.03 * red) & (green > 1.12 * blue)
