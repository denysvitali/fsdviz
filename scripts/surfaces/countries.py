"""Country rules in a border region, independent of a scene's centre."""

import argparse
import hashlib
import json
import re
from pathlib import Path

import numpy as np
import requests
import shapely as geo
from pyproj import Transformer


class Countries:
    def __init__(self, city, folder):
        self.default = city.country
        self.areas = []
        path = folder and Path(folder) / "countries.geojson"
        if path and path.is_file():
            box = geo.box(*city.bounds(5))
            for feature in json.loads(path.read_bytes())["features"]:
                name = feature["properties"]["country"]
                shape = geo.geometry.shape(feature["geometry"])
                if (
                    not re.fullmatch("[A-Z]{2}", name)
                    or shape.geom_type not in ("Polygon", "MultiPolygon")
                    or not shape.is_valid
                ):
                    raise ValueError(f"Invalid country polygon for {name}")
                if not shape.intersects(box):
                    continue
                shape = geo.transform(
                    shape.intersection(box),
                    lambda xy: np.column_stack(city.project(*xy.T)),
                )
                geo.prepare(shape)
                self.areas.append((name, shape))
        self.names = sorted({name for name, _ in self.areas} | {city.country})

    def at(self, point):
        for name, shape in self.areas:
            if geo.contains_xy(shape, *point):
                return name
        return self.default


def lakes(source):
    """The Swiss-Italian pilot. Preserve holes, including Campione d'Italia."""
    import pyogrio

    _, _, wkbs, _ = pyogrio.raw.read(
        source,
        layer="swissBOUNDARIES3D_1_5_TLM_LANDESGEBIET",
        where="ICC = 'CH'",
        columns=["ICC"],
        force_2d=True,
    )
    (country,) = geo.from_wkb(wkbs)
    to_wgs84 = Transformer.from_crs(2056, 4326, always_xy=True)
    region = geo.box(8.895, 45.748, 9.159, 46.064)
    swiss = geo.transform(country, to_wgs84.transform, interleaved=False).intersection(
        region
    )
    return {
        "type": "FeatureCollection",
        "source": "swissBOUNDARIES3D January 2026 © swisstopo",
        "features": [
            {
                "type": "Feature",
                "properties": {"country": country},
                "geometry": geo.geometry.mapping(geo.orient_polygons(area)),
            }
            for country, area in [("CH", swiss), ("IT", region.difference(swiss))]
        ],
    }


def stage(folder, cache):
    cache.mkdir(parents=True, exist_ok=True)
    folder.mkdir(parents=True, exist_ok=True)
    archive = cache / "swissboundaries3d_2026-01.zip"
    if not archive.exists():
        url = (
            "https://data.geo.admin.ch/ch.swisstopo.swissboundaries3d/"
            "swissboundaries3d_2026-01/swissboundaries3d_2026-01_2056_5728.shp.zip"
        )
        with requests.get(url, stream=True, timeout=(15, 120)) as response:
            response.raise_for_status()
            pending = archive.with_suffix(".tmp")
            with pending.open("wb") as out:
                for chunk in response.iter_content(512 * 1024):
                    out.write(chunk)
    else:
        pending = archive
    with pending.open("rb") as f:
        if (
            hashlib.file_digest(f, "sha256").hexdigest()
            != "a467d7eec8395d746253c68095c75a2540b52064bc83a6b35cf101efb625733d"
        ):
            raise ValueError("Unexpected swissBOUNDARIES3D snapshot")
    if pending != archive:
        pending.replace(archive)
    path = folder / "countries.geojson"
    path.write_text(json.dumps(lakes(archive), separators=(",", ":")))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--cache", type=Path, required=True)
    args = parser.parse_args()
    stage(args.out, args.cache)
