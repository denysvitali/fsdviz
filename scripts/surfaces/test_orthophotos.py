"""Offline checks against a synthetic, north-up survey in central Zurich."""

import hashlib
import tempfile
import unittest
from dataclasses import replace
from io import BytesIO
from pathlib import Path
from unittest.mock import MagicMock, Mock, patch

import numpy as np
import rasterio
from city import cities
from ortho_paint import survey as open_photos
from orthophotos import NATIONAL, SURVEYS, Survey, Vienna, main, stage_swiss
from PIL import Image
from pyproj import Transformer
from rasterio.io import MemoryFile


def quadrant(value):
    data = BytesIO()
    Image.new("RGB", (500, 500), color=(value, 3, 5)).save(data, "PNG")
    return Mock(content=data.getvalue())


def swiss_image(year, easting=2683000):
    """Sparse GeoTIFF, with the same geometry and digest format as SWISSIMAGE."""
    with MemoryFile() as source:
        with source.open(
            driver="GTiff",
            width=10000,
            height=10000,
            count=3,
            dtype="uint8",
            crs="EPSG:2056",
            tiled=True,
            sparse_ok=True,
            transform=rasterio.transform.from_origin(easting, 1248000, 0.1, 0.1),
        ) as ds:
            ds.update_tags(survey=year)
        body = source.read()
    stamp = f"swissimage-dop10_{year}_2683-1247"
    asset = {
        "checksum:multihash": "1220" + hashlib.sha256(body).hexdigest(),
        "href": f"https://example.org/{stamp}",
    }
    return {
        "id": stamp,
        "properties": {"datetime": f"{year}-01-01T00:00:00Z"},
        "assets": {f"{stamp}_0.1_2056.tif": asset},
    }, body


def stac(*features):
    response = Mock()
    response.json.return_value = {"features": features, "links": []}
    return response


def download(body):
    response = MagicMock()
    response.__enter__.return_value.iter_content.return_value = [body]
    return response


class SwissTests(unittest.TestCase):
    def test_cli_reuses_latest_sheet_across_border_and_skips_empty_coverage(self):
        first, _ = swiss_image(2020)
        last, body = swiss_image(2024)
        with (
            tempfile.TemporaryDirectory() as temp,
            patch("requests.Session") as factory,
        ):
            session = factory.return_value.__enter__.return_value
            session.get.side_effect = [
                stac(last, first),
                download(body),
                stac(last),
                stac(),
            ]
            with patch(
                "sys.argv",
                ["photos", "--out", temp, "lugano", "como", "como-8606-5842"],
            ):
                main()
            root = Path(temp)
            shared = root / "sheets" / (last["id"] + ".tif")
            self.assertEqual(shared.read_bytes(), body)
            for city in ("lugano", "como"):
                self.assertTrue(shared.samefile(root / city / "2683-1247.tif"))
            self.assertFalse((root / "como-8606-5842").exists())
            self.assertEqual(session.get.call_count, 4)

    def test_local_adoption_and_atomic_rollover(self):
        old, initial = swiss_image(2020)
        new, latest = swiss_image(2024)
        session = Mock()
        session.get.side_effect = [
            stac(old),
            stac(new),
            download(b"partial"),
            stac(new),
            download(latest),
        ]
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp) / "zurich"
            folder.mkdir()
            path = folder / "2683-1247.tif"
            path.write_bytes(initial)
            original = Path(temp) / "sheets" / (old["id"] + ".tif")
            stage_swiss(cities["zurich"], session, folder)
            self.assertTrue(original.samefile(path))
            with self.assertRaisesRegex(ValueError, "checksum mismatch"):
                stage_swiss(cities["zurich"], session, folder)
            self.assertTrue(original.samefile(path))
            stage_swiss(cities["zurich"], session, folder)
            self.assertEqual(path.read_bytes(), latest)
            self.assertEqual(original.read_bytes(), initial)

    def test_corrupt_cache_and_copy_fallback(self):
        image, body = swiss_image(2024)
        session = Mock()
        session.get.side_effect = [stac(image), download(body)]
        with (
            tempfile.TemporaryDirectory() as temp,
            patch("os.link", side_effect=OSError),
        ):
            root = Path(temp)
            shared = root / "sheets" / (image["id"] + ".tif")
            shared.parent.mkdir()
            shared.write_bytes(b"partial")
            stage_swiss(cities["zurich"], session, root / "zurich")
            path = root / "zurich/2683-1247.tif"
            self.assertFalse(shared.samefile(path))
            self.assertEqual(shared.read_bytes(), body)
            self.assertEqual(path.read_bytes(), body)

    def test_inconsistent_year_or_registration_never_installed(self):
        wrong_date, _ = swiss_image(2024)
        wrong_date["properties"]["datetime"] = "2019-01-01T00:00:00Z"
        misplaced, body = swiss_image(2024, 2684000)
        session = Mock()
        session.get.side_effect = [stac(wrong_date), stac(misplaced), download(body)]
        with tempfile.TemporaryDirectory() as temp:
            for reason in ("year", "Misregistered"):
                with self.assertRaisesRegex(ValueError, reason):
                    stage_swiss(cities["zurich"], session, Path(temp) / "zurich")
            self.assertFalse(list(Path(temp).rglob("*.tif")))


class OrthophotoTests(unittest.TestCase):
    survey = Survey("https://example.org/wms", "photo", 25832, "test", "example", 1)

    def test_partial_border_sheets_zero_transparent_pixels(self):
        survey = replace(self.survey, partial=True)
        image = Image.new("RGBA", (500, 500), (213, 198, 164, 255))
        image.paste((255, 255, 255, 0), (0, 0, 250, 500))
        data = BytesIO()
        image.save(data, "PNG")
        session = Mock()
        session.get.return_value.content = data.getvalue()
        values = survey.image(session, None, 0, 0, 500)
        self.assertFalse(values[:, :, :250].any())
        self.assertEqual(list(values[:, 200, 400]), [213, 198, 164])
        self.assertEqual(session.get.call_args.kwargs["params"]["TRANSPARENT"], "TRUE")

    def test_quadrant_sheet_alignment_and_coverage_across_seams(self):
        survey = Vienna("https://example.org", "op", 31256, "test", "example", 1)
        self.assertEqual(survey.sheet(0, 137), "35_1")
        self.assertEqual(survey.sheet(1, 136), "35_4")
        self.assertEqual(survey.sheet(2, 135), "46_1")
        with tempfile.TemporaryDirectory() as temp:

            def archive(session, folder, i, j):
                path = folder / f"{i}-{j}.tif"
                with rasterio.open(
                    path,
                    "w",
                    driver="GTiff",
                    width=50,
                    height=50,
                    count=3,
                    dtype="uint8",
                    transform=rasterio.transform.from_origin(
                        2500 * i, 2500 * (j + 1), 50, 50
                    ),
                ) as ds:
                    color = 1 + i + 2 * (137 - j)
                    ds.write(np.full((3, 50, 50), color, np.uint8))
                return path

            with patch.object(Vienna, "archive", side_effect=archive):
                result = survey.image(None, Path(temp), 2000, 342000, 1000)
            self.assertEqual(result[0, ::500, ::500].tolist(), [[1, 2], [3, 4]])
            self.assertTrue((result > 0).all())

    def test_projected_grid_and_source_change(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            survey = self.survey
            x, y = next(survey.tiles(cities["zurich"]))
            session = Mock()
            session.get.side_effect = [quadrant(i) for i in range(8)]
            survey.stage(session, folder, x, y)
            survey.stage(session, folder, x, y)
            self.assertEqual(session.get.call_count, 4)
            with rasterio.open(folder / f"{x}-{y}.tif") as tile:
                self.assertEqual(tile.bounds.left, x * 1000)
                self.assertEqual(tile.bounds.top, (y + 1) * 1000)
                self.assertEqual(tile.crs.to_epsg(), 25832)
                self.assertEqual(tile.tags()["credit"], survey.credit)
                self.assertEqual(tile.read(1)[::500, ::500].tolist(), [[0, 1], [2, 3]])
            x0, y0 = x * 1000, y * 1000
            request = session.get.call_args_list[0].kwargs["params"]
            self.assertEqual(request["BBOX"], f"{x0},{y0 + 500},{x0 + 500},{y0 + 1000}")
            replace(survey, layer="new").stage(session, folder, x, y)
            self.assertEqual(session.get.call_count, 8)

    def test_partial_replacement_does_not_damage_last_complete_survey(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            x, y = next(self.survey.tiles(cities["zurich"]))
            session = Mock()
            session.get.side_effect = [quadrant(i) for i in range(5)] + [TimeoutError]
            self.survey.stage(session, folder, x, y)
            with self.assertRaises(TimeoutError):
                replace(self.survey, layer="new").stage(session, folder, x, y)
            self.assertFalse(list(folder.glob("*.tmp")))
            with rasterio.open(folder / f"{x}-{y}.tif") as tile:
                self.assertEqual(tile.tags()["layer"], "photo")
                self.assertEqual(np.max(tile.read(1)), 3)


class RegionalTests(unittest.TestCase):
    def test_country_and_city_sources(self):
        with tempfile.TemporaryDirectory() as temp:
            for name, expected in [
                ("berlin", SURVEYS["berlin"]),
                ("stuttgart", SURVEYS["stuttgart"]),
                ("vienna", SURVEYS["vienna"]),
                ("ljubljana", NATIONAL["SI"]),
                ("paris", NATIONAL["FR"]),
            ]:
                with (
                    self.subTest(city=name),
                    patch("sys.argv", ["photos", "--out", temp, name]),
                    patch.object(Survey, "tiles", autospec=True, return_value=[]) as tiles,
                ):
                    main()
                    self.assertIs(tiles.call_args.args[0], expected)

    def test_quarter_metre_local_mosaic_to_crossing(self):
        city = cities["zurich"]
        x, y = Transformer.from_crs(4326, 2056, always_xy=True).transform(
            city.lon, city.lat
        )
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            path = folder / "local.tif"
            with rasterio.open(
                path, "w", driver="GTiff", width=80, height=80, count=3,
                crs="EPSG:2056", dtype="uint8",
                transform=rasterio.transform.from_origin(
                    round(x) - 10, round(y) + 10, 0.25, 0.25
                ),
            ) as ds:
                patch_rgb = np.full((3, 80, 80), 85, np.uint8)
                for col in range(27, 52, 4):
                    patch_rgb[:, 32:48, col : col + 2] = 210
                ds.write(patch_rgb)
            args = [
                "photos", "--out", tmp, "--source", str(path),
                "--credit", "test", "--license", "synthetic", city.id,
            ]
            with patch("sys.argv", args):
                main()
                with self.assertRaisesRegex(ValueError, "mixing surveys"):
                    main()
            with open_photos(city, folder) as detector:
                axes = (np.array([0, -1]), np.array([1, 0]), 3.5)
                for country in ("DE", "AT", "IT", "SI", "FR"):
                    with self.subTest(country=country):
                        fit = detector.crossing(np.zeros(2), *axes, country)
                        self.assertIsNotNone(fit)
                        self.assertEqual(fit.count, 7)
                self.assertIsNone(detector.crossing(np.zeros(2), *axes, "CH"))
                self.assertIsNone(detector.crossing(np.array([40, 0]), *axes, "IT"))
                self.assertEqual(detector.uncovered, 1)
