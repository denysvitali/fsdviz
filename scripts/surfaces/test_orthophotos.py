"""Offline checks against a synthetic, north-up survey in central Zurich."""

import tempfile
import unittest
from dataclasses import replace
from io import BytesIO
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import rasterio
from city import cities
from orthophotos import Survey, Vienna
from PIL import Image


def quadrant(value):
    data = BytesIO()
    Image.new("RGB", (500, 500), color=(value, 3, 5)).save(data, "PNG")
    return Mock(content=data.getvalue())


class OrthophotoTests(unittest.TestCase):
    survey = Survey("https://example.org/wms", "photo", 25832, "test", "example", 1)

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
