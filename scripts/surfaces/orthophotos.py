"""Stage open orthophotography as cached, north-up, kilometre GeoTIFFs."""

import argparse
import hashlib
import json
import re
import shutil
from dataclasses import dataclass
from datetime import date
from io import BytesIO
from math import ceil, floor
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

import numpy as np
import rasterio
import requests
import shapely as geo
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
    partial: bool = False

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
        if self.partial:
            params["TRANSPARENT"] = "TRUE"
        response = session.get(self.url, params=params, timeout=(15, 120))
        response.raise_for_status()
        with Image.open(BytesIO(response.content)) as image:
            if image.size != (pixels, pixels):
                raise ValueError(f"Unexpected orthophoto size at {x}, {y}")
            values = np.asarray(image.convert("RGB"))
            if self.partial and (
                "A" in image.getbands() or "transparency" in image.info
            ):
                # A border sheet can be mostly outside this flight. Zero
                # denotes a hole, including a completely empty quadrant.
                values = values.copy()
                values[np.asarray(image.convert("RGBA").getchannel("A")) == 0] = 0
            elif np.ptp(values) == 0:
                raise ValueError(f"No orthophoto coverage at {x}, {y}")
            return values.transpose(2, 0, 1)

    def tiles(self, city, boundary=None):
        grid = Transformer.from_crs(4326, self.epsg, always_xy=True)
        x0, y0, x1, y1 = grid.transform_bounds(*city.bounds(60))
        if boundary is not None:
            boundary = geo.box(x0, y0, x1, y1).intersection(boundary)
            geo.prepare(boundary)
        for y in range(floor(y0 / 1000), ceil(y1 / 1000)):
            for x in range(floor(x0 / 1000), ceil(x1 / 1000)):
                if boundary is not None and not geo.intersects(
                    boundary,
                    geo.box(x * 1000, y * 1000, (x + 1) * 1000, (y + 1) * 1000),
                ):
                    continue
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


NATIONAL = {
    "FR": Survey(
        "https://data.geopf.fr/wms-r/wms",
        "ORTHOIMAGERY.ORTHOPHOTOS",
        2154,
        "IGN – BD ORTHO",
        "https://www.etalab.gouv.fr/licence-ouverte-open-licence/",
    ),
    "SI": Survey(
        "https://ipi.eprostor.gov.si/wms-si-gurs-dts/wms",
        "SI.GURS.ZPDZ:DOF025_3857",
        3857,
        "Geodetska uprava Republike Slovenije – DOF025",
        "https://creativecommons.org/licenses/by/4.0/",
        pixels_per_metre=4,
    ),
}


SURVEYS = {
    "lombardy": Survey(
        "https://www.cartografia.servizirl.it/arcgis5/services/BaseMap/Ortofoto2024/ImageServer/WMSServer",
        "0",
        7791,
        "Ortofoto 2024 © MASAF, AgEA / Regione Lombardia",
        "https://creativecommons.org/licenses/by/4.0/",
        partial=True,
    ),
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


def swiss_sheets(city, session):
    """Select the latest available 10 cm sheet for each kilometre of coverage."""
    url = "https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissimage-dop10/items"
    params = {"bbox": ",".join(f"{v:.8f}" for v in city.bounds(100)), "limit": 100}
    sheets = {}
    while url:
        response = session.get(url, params=params, timeout=60)
        response.raise_for_status()
        page = response.json()
        for image in page["features"]:
            stamp = image["id"]
            match = re.fullmatch(r"swissimage-dop10_(\d{4})_(\d{4}-\d{4})", stamp)
            if not match or image["properties"]["datetime"][:4] != match[1]:
                raise ValueError(f"Unexpected SWISSIMAGE sheet or year {stamp}")
            name = match[2]
            source = image["assets"].get(f"{stamp}_0.1_2056.tif")
            if source and (name not in sheets or stamp > sheets[name][0]):
                # STAC multihash prefix 12 20 indicates a 32-byte SHA-256.
                checksum = source.get("checksum:multihash", "").lower()
                if not re.fullmatch("1220[0-9a-f]{64}", checksum):
                    raise ValueError(f"Missing SWISSIMAGE checksum for {stamp}")
                sheets[name] = stamp, source["href"], checksum[4:]
        url = next(
            (link["href"] for link in page["links"] if link["rel"] == "next"), None
        )
        params = {}
    return sheets


def verified_sheet(path, name, digest, verified):
    """Verify each distinct sheet once per invocation, even with many hard links."""
    if not path.is_file():
        return False
    info = path.stat()
    key = (name, digest, info.st_dev, info.st_ino, info.st_mtime_ns, info.st_size)
    if key in verified:
        return True
    with path.open("rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != digest:
            return False
    with rasterio.open(path) as ds:
        x, y = (int(v) * 1000 for v in name.split("-"))
        if (
            not ds.crs
            or ds.crs.to_epsg() != 2056
            or ds.count < 3
            or ds.width != 10000
            or ds.height != 10000
            or not ds.transform.almost_equals(
                rasterio.transform.from_origin(x, y + 1000, 0.1, 0.1)
            )
        ):
            raise ValueError(f"Misregistered SWISSIMAGE sheet {path}")
        ds.read(1, window=Window(ds.width - 2, ds.height - 2, 2, 2))
    verified.add(key)
    return True


def link_sheet(source, target):
    """Replace a single link atomically, preserving adjacent shards and snapshots."""
    if target.is_file() and target.samefile(source):
        return
    with TemporaryDirectory(dir=target.parent) as directory:
        pending = Path(directory) / target.name
        try:
            pending.hardlink_to(source)
        except OSError:
            shutil.copyfile(source, pending)
        pending.replace(target)


def stage_swiss(city, session, folder, verified=None):
    sheets = swiss_sheets(city, session)
    if not sheets:
        print(f"No SWISSIMAGE coverage for {city.id}", flush=True)
        return
    if verified is None:
        verified = set()
    cache = folder.parent / "sheets"
    cache.mkdir(parents=True, exist_ok=True)
    folder.mkdir(exist_ok=True)
    for name, (stamp, url, digest) in sorted(sheets.items()):
        path = folder / f"{name}.tif"
        shared = cache / f"{stamp}.tif"
        if not verified_sheet(shared, name, digest, verified):
            # Adopt a valid pre-cache download. A short name alone cannot
            # distinguish different flight years or a revised STAC asset.
            if verified_sheet(path, name, digest, verified):
                link_sheet(path, shared)
                continue
            print(stamp, flush=True)
            with TemporaryDirectory(dir=cache) as directory:
                pending = Path(directory) / shared.name
                with session.get(url, stream=True, timeout=(15, 180)) as response:
                    response.raise_for_status()
                    with pending.open("wb") as output:
                        for chunk in response.iter_content(512 * 1024):
                            output.write(chunk)
                if not verified_sheet(pending, name, digest, verified):
                    raise ValueError(f"SWISSIMAGE checksum mismatch for {stamp}")
                pending.replace(shared)
        link_sheet(shared, path)


def coverage(path, country, survey):
    """Restrict optional surveys to kilometre sheets touching the country."""
    shapes = [
        geo.geometry.shape(f["geometry"])
        for f in json.loads(path.read_bytes())["features"]
        if f["properties"]["country"] == country
    ]
    if not shapes:
        raise ValueError(f"Missing country {country} in {path}")
    grid = Transformer.from_crs(4326, survey.epsg, always_xy=True)
    result = geo.transform(geo.union_all(shapes), grid.transform, interleaved=False)
    geo.prepare(result)
    return result


class Local(Survey):
    """Read a projected RGB mosaic in windows, including partial sheets."""

    def image(self, source, folder, x, y, size):
        side = size * self.pixels_per_metre
        return source.read(
            (1, 2, 3),
            window=source.window(x, y, x + size, y + size),
            out_shape=(3, side, side),
            boundless=True,
            masked=True,
            resampling=Resampling.bilinear,
        ).filled(0)


def stage_local(city, root, source, credit, license):
    if (
        not source.crs
        or not source.crs.is_projected
        or not source.crs.to_epsg()
        or source.crs.linear_units != "metre"
        or not source.transform.is_rectilinear
        or source.transform.a <= 0
        or source.transform.e >= 0
        or max(source.res) > 0.25
        or source.dtypes[:3] != ("uint8",) * 3
    ):
        raise ValueError("Expected north-up 8-bit RGB, projected metric EPSG, ≤25 cm")
    folder = root / city.id
    if folder.exists():
        raise ValueError(f"Use a fresh output folder to avoid mixing surveys in {folder}")
    rate = min(10, ceil(1 / max(source.res)))
    survey = Local(source.name, "RGB", source.crs.to_epsg(), credit, license, rate)
    tiles = list(survey.tiles(city, geo.box(*source.bounds)))
    if not tiles:
        raise ValueError(f"No local orthophoto coverage for {city.id}")
    # An interrupted import must not leave a partial survey for the compiler.
    root.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=root) as temp:
        pending = Path(temp) / city.id
        pending.mkdir()
        for x, y in tiles:
            survey.stage(source, pending, x, y)
        pending.rename(folder)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("cities", nargs="+")
    parser.add_argument("--config", type=Path)
    parser.add_argument(
        "--lombardy",
        type=Path,
        metavar="COUNTRIES",
        help="Stage Italian 2024 sheets as a second grid using countries.geojson",
    )
    parser.add_argument(
        "--source", type=Path, help="Local projected RGB GeoTIFF or VRT"
    )
    parser.add_argument("--credit")
    parser.add_argument("--license")
    args = parser.parse_args()
    targets = select(args.cities, args.config)
    if args.source and args.lombardy:
        parser.error("Choose either --source or --lombardy")
    if args.source:
        if not args.credit or not args.license:
            parser.error("--source requires --credit and --license")
        with rasterio.open(args.source) as source:
            for city in targets:
                stage_local(city, args.out, source, args.credit, args.license)
        return
    boundary = (
        coverage(args.lombardy, "IT", SURVEYS["lombardy"]) if args.lombardy else None
    )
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
        verified = set()
        for city in targets:
            folder = args.out / city.id
            # Border shards can straddle Switzerland even when their centre
            # is in another country. Use STAC for coverage near its envelope.
            west, south, east, north = city.bounds(100)
            group = city.group or city.id
            if boundary is not None:
                group = "lombardy"
                folder = folder / group
            elif group not in SURVEYS and city.country in NATIONAL:
                group = city.country
            elif city.country == "CH" or (
                west < 10.6 and east > 5.9 and south < 47.9 and north > 45.7
            ):
                stage_swiss(city, session, folder, verified)
                continue
            survey = SURVEYS.get(group) or NATIONAL.get(group)
            if not survey:
                parser.error(f"Provide local orthophotos for {city.id} with --source")
            folder.mkdir(parents=True, exist_ok=True)
            for x, y in survey.tiles(city, boundary):
                # Overlapping regions share the same projected kilometre
                # sheets. The stored CRS and layer identify reusable files.
                shared = args.out / ".sheets" / group
                shared.mkdir(parents=True, exist_ok=True)
                name = f"{x}-{y}.tif"
                if not (shared / name).exists() and (folder / name).exists():
                    link_sheet(folder / name, shared / name)
                survey.stage(session, shared, x, y)
                link_sheet(shared / name, folder / name)


if __name__ == "__main__":
    main()
