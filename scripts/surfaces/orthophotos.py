"""Stage open orthophotography as cached, north-up, kilometre GeoTIFFs."""

import argparse
from dataclasses import dataclass
from datetime import date
from io import BytesIO
from math import ceil, floor
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import rasterio
import requests
from city import select
from PIL import Image
from pyproj import Transformer
from rasterio.warp import Resampling, reproject
from rasterio.windows import Window
from requests.adapters import HTTPAdapter, Retry


@dataclass(frozen=True)
class Survey:
    url: str
    layer: str
    epsg: int
    credit: str
    license: str
    pixels_per_metre: int = 5
    parts: int = 2

    def image(self, session, folder, x, y, size):
        """Only use projected, easting-first WMS layers in metric coordinates."""
        pixels = size * self.pixels_per_metre
        params = {
            "SERVICE": "WMS",
            "VERSION": "1.3.0",
            "REQUEST": "GetMap",
            "LAYERS": self.layer,
            "STYLES": "",
            "CRS": f"EPSG:{self.epsg}",
            "FORMAT": "image/png",
            "WIDTH": pixels,
            "HEIGHT": pixels,
            "BBOX": f"{x},{y},{x + size},{y + size}",
        }
        response = session.get(self.url, params=params, timeout=(15, 120))
        response.raise_for_status()
        with Image.open(BytesIO(response.content)) as image:
            if image.size != (pixels, pixels):
                raise ValueError(f"Unexpected orthophoto size at {x}, {y}")
            values = np.asarray(image.convert("RGB"))
            if np.ptp(values) == 0:
                raise ValueError(f"No orthophoto coverage at {x}, {y}")
            return values.transpose(2, 0, 1)

    def tiles(self, city):
        grid = Transformer.from_crs(4326, self.epsg, always_xy=True)
        x0, y0, x1, y1 = grid.transform_bounds(*city.bounds(60))
        for y in range(floor(y0 / 1000), ceil(y1 / 1000)):
            for x in range(floor(x0 / 1000), ceil(x1 / 1000)):
                yield x, y

    def stage(self, session, folder, x, y):
        """Write one atomic tile in sections small enough for public WMS limits."""
        path = folder / f"{x}-{y}.tif"
        key = {"source": self.url, "layer": self.layer}
        width = self.pixels_per_metre * 1000
        if path.exists():
            with rasterio.open(path) as cached:
                if (
                    key.items() <= cached.tags().items()
                    and cached.crs.to_epsg() == self.epsg
                    and cached.width == cached.height == width
                ):
                    return
        pending = path.with_suffix(".tmp")
        step = 1 / self.pixels_per_metre
        try:
            with rasterio.open(
                pending,
                "w",
                driver="GTiff",
                count=3,
                crs=f"EPSG:{self.epsg}",
                width=width,
                height=width,
                dtype="uint8",
                transform=rasterio.transform.from_origin(
                    x * 1000, (y + 1) * 1000, step, step
                ),
                tiled=True,
                compress="DEFLATE",
                predictor=2,
                zlevel=2,
                photometric="RGB",
            ) as dataset:
                metres = 1000 // self.parts
                side = width // self.parts
                for row, col in np.ndindex(self.parts, self.parts):
                    px = x * 1000 + col * metres
                    py = (y + 1) * 1000 - (row + 1) * metres
                    image = self.image(session, folder, px, py, metres)
                    window = Window(col * side, row * side, side, side)
                    dataset.write(image, window=window)
                dataset.update_tags(**key, credit=self.credit, license=self.license)
            pending.replace(path)
        finally:
            pending.unlink(missing_ok=True)
        print(path, flush=True)


class Vienna(Survey):
    """MA 41 distributes georeferenced JPEGs in its 1:5000 sheet grid."""

    @staticmethod
    def sheet(i, j):
        # Each 5 km sheet contains four 2.5 km quadrants, numbered NW to SE.
        # Sheet 35 starts at (0, 340000) in MGI / Austria GK East.
        sheet = 35 + i // 2 - 10 * (j // 2 - 68)
        quadrant = 1 + i % 2 + 2 * (1 - j % 2)
        return f"{sheet}_{quadrant}"

    def archive(self, session, folder, i, j):
        cache = folder.parent / ".sources" / folder.name
        path = cache / f"{self.sheet(i, j)}_{self.layer}.zip"
        if not path.exists():
            cache.mkdir(parents=True, exist_ok=True)
            pending = path.with_suffix(".tmp")
            try:
                url = f"{self.url}/{path.name}"
                with session.get(url, stream=True, timeout=(15, 120)) as response:
                    response.raise_for_status()
                    with pending.open("wb") as f:
                        for chunk in response.iter_content(1024 * 1024):
                            f.write(chunk)
                with ZipFile(pending) as archive:
                    for suffix in (".jpg", ".jgw"):
                        archive.getinfo(path.stem + suffix)
                pending.replace(path)
            finally:
                pending.unlink(missing_ok=True)
        return f"zip://{path.resolve()}!{path.stem}.jpg"

    def image(self, session, folder, x, y, size):
        # Read only overlapping source windows. A full 15 cm RGB sheet
        # occupies over 800 MB before warping and compression.
        step = 1 / self.pixels_per_metre
        width = size * self.pixels_per_metre
        result = np.zeros((3, width, width), np.uint8)
        transform = rasterio.transform.from_origin(x, y + size, step, step)
        local = Transformer.from_crs(self.epsg, 31256, always_xy=True)
        a, b, c, d = local.transform_bounds(x, y, x + size, y + size)
        for j in range(floor(b / 2500), ceil(d / 2500)):
            for i in range(floor(a / 2500), ceil(c / 2500)):
                with rasterio.open(self.archive(session, folder, i, j)) as src:
                    expected = np.array([i, j, i + 1, j + 1]) * 2500
                    if not np.allclose(src.bounds, expected, atol=0.1, rtol=0):
                        raise ValueError(f"Misregistered Vienna sheet {i}, {j}")
                    # Include one metre for the resampling kernel at cell edges.
                    crop = src.window(a - 1, b - 1, c + 1, d + 1)
                    crop = (
                        crop.crop(src.height, src.width).round_offsets().round_lengths()
                    )
                    reproject(
                        src.read(window=crop),
                        result,
                        src_crs="EPSG:31256",
                        src_transform=src.window_transform(crop),
                        dst_crs=f"EPSG:{self.epsg}",
                        dst_transform=transform,
                        resampling=Resampling.bilinear,
                        init_dest_nodata=False,
                        warp_mem_limit=64,
                        num_threads=1,
                    )
        if not result.any():
            raise ValueError(f"No Vienna orthophoto coverage at {x}, {y}")
        return result


SURVEYS = {
    "berlin": Survey(
        "https://gdi.berlin.de/services/wms/truedop_2026",
        "truedop_2026",
        25833,
        "Geoportal Berlin, TrueDOP20RGBI 2026",
        "https://www.govdata.de/dl-de/zero-2-0",
    ),
    "stuttgart": Survey(
        "https://owsproxy.lgl-bw.de/owsproxy/ows/WMS_LGL-BW_ATKIS_HIST_DOP_20_RGB",
        "2023-2022_DOP_20_RGB",
        25832,
        f"LGL-BW ({date.today().year}) Datenlizenz Deutschland - Namensnennung - Version 2.0, www.lgl-bw.de",
        "https://www.govdata.de/dl-de/by-2-0",
    ),
    "vienna": Vienna(
        "https://www.wien.gv.at/ma41datenviewer/downloads/geodaten/op_img",
        "op_2025",
        25833,
        "Datenquelle: Stadt Wien – data.wien.gv.at",
        "https://creativecommons.org/licenses/by/4.0/",
        parts=1,
    ),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("cities", nargs="+", choices=SURVEYS)
    args = parser.parse_args()
    with requests.Session() as session, rasterio.Env(GDAL_CACHEMAX=32 * 1024 * 1024):
        session.mount(
            "https://",
            HTTPAdapter(
                max_retries=Retry(
                    total=4,
                    backoff_factor=1,
                    status_forcelist=(429, 500, 502, 503, 504),
                )
            ),
        )
        for city in select(args.cities):
            survey = SURVEYS[city.id]
            folder = args.out / city.id
            folder.mkdir(parents=True, exist_ok=True)
            for x, y in survey.tiles(city):
                survey.stage(session, folder, x, y)


if __name__ == "__main__":
    main()
