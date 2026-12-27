"""Align architectural bays with actual wall planes in swissBUILDINGS3D."""

import csv
import io
import zipfile
from dataclasses import dataclass

import shapely as geo


@dataclass(frozen=True)
class Building:
    floors: int = 0
    year: int = 0
    use: int = 0


class Register:
    """Spatially join public Federal Statistical Office GWR points to solids."""

    def __init__(self, path, project, local, extent):
        scale, _, _, _, dx, dz = local
        x0, z0, x1, z1 = extent.bounds
        west, south, east, north = project.transform_bounds(
            (x0 - dx) / scale,
            (dz - z1) / scale,
            (x1 - dx) / scale,
            (dz - z0) / scale,
            direction="INVERSE",
        )
        locations = []
        self.entries = []
        with (
            zipfile.ZipFile(path) as archive,
            archive.open("gebaeude_batiment_edificio.csv") as source,
        ):
            reader = csv.DictReader(
                io.TextIOWrapper(source, encoding="utf-8-sig"), delimiter="\t"
            )
            for record in reader:
                if record["GSTAT"] != "1004":
                    continue
                e = float(record["GKODE"] or 0)
                n = float(record["GKODN"] or 0)
                if not (west <= e <= east and south <= n <= north):
                    continue
                x, y = project.transform(e, n)
                locations.append([x * scale + dx, -y * scale + dz])
                # 8011..8014 cover the four oldest published construction
                # periods. An epoch is only used to choose a material palette.
                year = int(record["GBAUJ"] or 0)
                period = int(record["GBAUP"] or 0)
                if not year and period:
                    year = {8011: 1918, 8012: 1945, 8013: 1960, 8014: 1970}.get(
                        period, 1980
                    )
                self.entries.append(
                    Building(int(record["GASTW"] or 0), year, int(record["GKLAS"] or 0))
                )
        if not locations:
            raise ValueError("No GWR building records inside the survey")
        self.index = geo.STRtree(geo.points(locations))

    def match(self, triangles):
        xy = triangles[:, :, :2]
        lo, hi = xy.min(axis=(0, 1)), xy.max(axis=(0, 1))
        ids = self.index.query(geo.box(*lo, *hi))
        if not len(ids):
            return Building()
        # A bounding box alone also contains courtyards and neighbouring
        # properties. Require the point to fall under an actual roof triangle.
        projected = geo.polygons(xy)
        eligible = projected[geo.area(projected) > 1e-4]
        points = self.index.geometries[ids]
        inside = geo.intersects(points[:, None], eligible).any(axis=1)
        if not inside.any():
            return Building()
        near = geo.distance(points[inside], geo.Point((lo + hi) / 2)).argmin()
        return self.entries[ids[inside][near]]


def finish(entry, center, seed):
    x, z = center
    # Three local architectural exceptions identified by their footprints in
    # front of Piazza Luini and the Palazzo Civico. The GWR records the date
    # of the redeveloped Palace, whose street elevation was retained.
    if -155 < x < -90 and 125 < z < 207 and entry.use == 1261:
        return "marble"
    if entry.use == 1272:
        return "masonry"
    if -85 < x < -30 and 124 < z < 170:
        return "palace"
    if (98 < x < 150 and -300 < z < -256) or entry.use == 1262:
        return "civic"
    if entry.year >= 1950:
        return "office" if entry.year <= 1990 else "flat"
    if entry.use == 1211:
        return "hotel"
    return ["cream", "civic", "palace", "hotel", "flat"][seed % 5]
