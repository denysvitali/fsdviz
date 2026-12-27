"""Read the classified swissSURFACE3D laser scan into the street's local frame."""

from dataclasses import dataclass

import laspy
import numpy as np
from pyproj import Transformer
from scipy import ndimage

# Local east/south in metres. Origin at z14 (8599,5828) plus (1280,3032)/4096.
COS = np.cos(np.deg2rad(46))
K = 40075016.68557849 * COS / 2**26
OX, OZ = 8599 * 4096 + 1280, 5828 * 4096 + 3032
TO_WORLD = Transformer.from_crs(2056, 3857, always_xy=True)
# Heights are metres above this level. The lake lies 1.5 m below it.
LEVEL = 272

LOOSE, GROUND, PLANT, ROOF, WATER, BRIDGE = 1, 2, 3, 6, 9, 17
# Half-metre rasters start here and cover 1200 m each way.
CORNER, CELLS = np.array([-450, -650]), 2400


def local(east, north):
    x, y = TO_WORLD.transform(east, north)
    return np.column_stack([x * COS + (2**25 - OX) * K, -y * COS + (2**25 - OZ) * K])


def lv95(points):
    """LV95 east and north of local x, z."""
    x, z = np.asarray(points, float).T
    return np.column_stack(
        TO_WORLD.transform(
            (x / K + OX - 2**25) * K / COS,
            -(z / K + OZ - 2**25) * K / COS,
            direction="INVERSE",
        )
    )


def cells(points):
    """Raster row and column of each x, z."""
    u, v = np.floor((points[:, :2] - CORNER) * 2).astype(int).T
    return v, u


@dataclass
class Scan:
    """Returns as x, z, height above the ground, height above LEVEL, intensity."""

    points: np.ndarray
    kinds: np.ndarray
    terrain: np.ndarray
    roofs: np.ndarray

    def only(self, *kinds):
        return self.points[np.isin(self.kinds, kinds)]


def read(files):
    parts, kinds = [], []
    for file in files:
        with laspy.open(file) as reader:
            for chunk in reader.chunk_iterator(1_000_000):
                kind = np.asarray(chunk.classification)
                east = np.asarray(chunk.x)
                use = (east > 2716600) & (kind != 0)
                if not use.any():
                    continue
                xz = local(east[use], np.asarray(chunk.y)[use])
                inside = np.all((xz >= CORNER) & (xz < CORNER + CELLS / 2), axis=1)
                height = np.asarray(chunk.z)[use] - LEVEL
                shine = np.asarray(chunk.intensity)[use]
                row = np.column_stack([xz, height, height, shine])[inside]
                parts.append(row.astype(np.float32))
                kinds.append(kind[use][inside])
    points, kinds = np.concatenate(parts), np.concatenate(kinds)

    ground = np.full((CELLS, CELLS), -np.inf, np.float32)
    earth = points[kinds == GROUND]
    np.maximum.at(ground, cells(earth), earth[:, 3])
    nearest = ndimage.distance_transform_edt(
        np.isinf(ground), return_distances=False, return_indices=True
    )
    terrain = ndimage.median_filter(ground[tuple(nearest)], size=3)
    points[:, 2] -= terrain[cells(points)]

    count = np.zeros((CELLS, CELLS), np.int32)
    np.add.at(count, cells(points[kinds == ROOF]), 1)
    # Drop stray returns, then fill the gaps between scan lines.
    roofs = ndimage.binary_closing(ndimage.binary_opening(count >= 2), iterations=2)
    return Scan(points, kinds, terrain, roofs)
