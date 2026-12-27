"""Offline checks for mixed survey and satellite coverage near a border."""

import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import canopy
import numpy as np
import rasterio
from city import cities


class BlendedCanopyTests(unittest.TestCase):
    city = replace(cities["zurich"], radius=256, core=None, group=None)
    r = city.radius + 12

    def test_fill_only_nodata_and_keep_sources_separate(self):
        r = self.r
        survey = np.zeros((2 * r, 2 * r), np.float32)
        survey[:, r:] = -1
        survey[r - 3 : r + 4, r - 33 : r - 26] = 12
        satellite = np.zeros_like(survey)
        for x in (-84, 8, 75):
            satellite[r - 3 : r + 4, r + x - 3 : r + x + 4] = 15
        satellite[:5, -5:] = -1
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            canopy.write(self.city, root / "raw", survey)
            with patch("canopy.meta", return_value=satellite):
                canopy.stage(root / "raw", self.city, root, fill_meta=True)
            with rasterio.open(root / "zurich.tif") as source:
                self.assertEqual(source.tags()["canopy_fill"], "CHMv2")
                np.testing.assert_array_equal(
                    source.read(1), np.where(survey < 0, satellite, survey)
                )
                np.testing.assert_array_equal(
                    source.read(2), (survey < 0) & (satellite >= 0)
                )

            def shift(peaks, trees, radius, extra):
                np.testing.assert_array_equal(peaks[:, 0], [8.5, 75.5])
                peaks[:, 0] -= 10

            points = [((-120, -100), "tree", 3, None)]
            with patch("canopy.register", side_effect=shift) as register:
                valid = canopy.combine(self.city, root, points)
                register.assert_called_once()
            np.testing.assert_array_equal(valid, (survey >= 0) | (satellite >= 0))
            # The first estimate would land back on measured open ground.
            self.assertEqual([p[0][0] for p in points], [-120, -29.5, 65.5])

    def test_complete_survey_needs_no_satellite_fetch_or_provenance_band(self):
        values = np.zeros((2 * self.r, 2 * self.r), np.float32)
        with tempfile.TemporaryDirectory() as tmp, patch("canopy.meta") as satellite:
            root = Path(tmp)
            canopy.write(self.city, root / "raw", values)
            canopy.stage(root / "raw", self.city, root, fill_meta=True)
            satellite.assert_not_called()
            with rasterio.open(root / "zurich.tif") as source:
                self.assertEqual(source.count, 1)
                np.testing.assert_array_equal(source.read(1), values)

    def test_reject_misaligned_provenance(self):
        values = np.ones((2 * self.r, 2 * self.r), np.float32)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            canopy.write(self.city, root, values, filled=values > 0)
            shifted = replace(self.city, lon=self.city.lon + 0.001)
            with self.assertRaisesRegex(ValueError, "Misregistered"):
                canopy.combine(shifted, root, [])
