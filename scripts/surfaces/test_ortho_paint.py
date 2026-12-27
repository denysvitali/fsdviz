import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import rasterio
import shapely as geo
from city import cities
from city_roads import upstream_signal
from ortho_paint import (
    DISTANCE,
    STEP,
    Aerial,
    Pattern,
    continuous,
    italian_crossing,
    match,
    obscured_line,
    stop_line,
    survey,
)
from pyproj import Transformer
from rasterio.transform import from_origin


def rows(paint, asphalt, hidden=(), angle=0.0):
    x = np.arange(-55, 56) * STEP
    s = DISTANCE[:, None]
    offset = (x - 0.1 - angle * s) / 1.05
    idx = np.rint(offset)
    on = (
        (abs(idx) <= 3)
        & (abs(offset - idx) < 0.235)
        & (abs(s - 0.8 - 0.06 * x) <= 2.05)
        & ~np.isin(idx, hidden)
    )
    return np.where(on[:, :, None], paint, asphalt).astype(np.uint8)


class AerialTests(unittest.TestCase):
    def test_two_country_grids_keep_the_primary_and_fill_only_missing_pixels(self):
        city = cities["zurich"]
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp) / city.id
            for root, epsg, colour in [(base, 2056, 140), (base / "extra", 7791, 87)]:
                root.mkdir(parents=True)
                x, y = Transformer.from_crs(4326, epsg, always_xy=True).transform(
                    city.lon, city.lat
                )
                i, j = int(x // 1000), int(y // 1000)
                with rasterio.open(
                    root / f"{i}-{j}.tif",
                    "w",
                    driver="GTiff",
                    width=5000,
                    height=5000,
                    dtype="uint8",
                    count=3,
                    crs=f"EPSG:{epsg}",
                    tiled=True,
                    sparse_ok=True,
                    transform=from_origin(i * 1000, (j + 1) * 1000, 0.2, 0.2),
                ) as ds:
                    u, v = ~ds.transform * (x, y)
                    block = np.full((3, 160, 160), colour, np.uint8)
                    if root == base:
                        block[:, :, 80:] = 0
                    ds.write(
                        block,
                        window=rasterio.windows.Window(
                            int(u) - 80, int(v) - 80, 160, 160
                        ),
                    )
            with survey(city, Path(tmp)) as detector:
                patch = detector.patch(
                    np.zeros(2), np.array([0, -1]), np.array([1, 0]), 3.5
                )
                self.assertTrue((patch[:, 1] == 140).all())
                self.assertTrue((patch[:, -2] == 87).all())
                readers = list(detector.extra[0].datasets.values())
            self.assertTrue(all(r.closed for r in readers))
            next(base.glob("*.tif")).unlink()
            with survey(city, Path(tmp)) as detector:
                patch = detector.patch(
                    np.zeros(2), np.array([0, -1]), np.array([1, 0]), 3.5
                )
                self.assertTrue((patch == 87).all())

    def test_occlusion_needs_a_broad_shadow_and_a_long_following_ridge(self):
        image = np.full((110, 41, 3), 146, np.uint8)
        image[35:, 11:13] = 216
        self.assertEqual(obscured_line(image), 0)
        image[4:33, 12:26] = 60
        self.assertAlmostEqual(obscured_line(image), 21.8)
        image[48:62] = 146
        self.assertEqual(obscured_line(image), 0)

    def test_solid_approach_ends_at_first_break(self):
        for yellow, color in [(False, [210, 212, 217]), (True, [221, 180, 29])]:
            image = np.full((100, 25, 3), 106, dtype=np.uint8)
            image[:, 12:14] = color
            image[36:50] = 106
            self.assertAlmostEqual(continuous(image, yellow), 7, delta=0.25)
            image[::10] = 106
            for k in range(5, len(image), 10):
                image[k : k + 5] = 106
            self.assertEqual(continuous(image, yellow), 0)

    def test_stop_bar_follows_signal_direction_and_skew(self):
        cross = Pattern(0, -3, 7, 1, 0, 0.06, 4)
        x = np.arange(-55, 56) * STEP
        y = DISTANCE[:, None]
        for sign in (-1, 1):
            at = -sign * 4.25 + x * 0.085
            bar = (abs(y - at) < 0.32) & (abs(x) < 3.42)
            rgb = np.where(bar[:, :, None], [216, 213, 211], [83, 85, 82])
            rgb[:, 47:51] = 55
            result = stop_line(rgb, -3.5, 3.5, sign, cross)
            self.assertIsNotNone(result)
            self.assertAlmostEqual(result.midpoint, -sign * 4.25, delta=0.05)
            self.assertAlmostEqual(result.slope, 0.085, delta=0.02)
            self.assertAlmostEqual(result.thickness, 0.64, delta=0.07)
            self.assertIsNone(stop_line(rgb, -3.5, 3.5, -sign, cross))

    def test_stop_bar_rejects_shadows_and_broken_paint(self):
        cross = Pattern(0, -3, 7, 1, 0, 0, 4)
        x = np.arange(-55, 56) * STEP
        y = DISTANCE[:, None] + 0 * x
        for bright in (y > -4, (abs(y + 4) < 0.35) & (x % 1 < 0.46)):
            rgb = np.where(bright[:, :, None], [188, 188, 191], [41, 45, 55])
            self.assertIsNone(stop_line(rgb, -3.5, 3.5, 1, cross))

    def test_setback_requires_a_matching_signal_and_continuous_paint(self):
        cross = Pattern(0, -2.5, 6, 1, 0, -0.2, 3.9)
        axis, along, normal = np.array([20, 0]), np.array([1, 0]), np.array([0, 1])
        for sign in (-1, 1):
            edge = SimpleNamespace(
                signals=[(20, 0), (20 - sign * 8.1, -0.2), (20 + sign * 7, 3)],
                signal_directions=[0, sign, -sign],
            )
            target = upstream_signal(edge, axis, along, normal, sign)
            self.assertAlmostEqual(target, 8.1)
            self.assertIsNone(upstream_signal(edge, axis, along, normal, -sign))

            def patch(at, _d, _n, _half):
                x = np.arange(-41, 42) * STEP
                y = DISTANCE[:, None] + at[0] - axis[0]
                bar = (abs(y + sign * 8.2 - x * 0.055) < 0.25) & (abs(x) < 2.96)
                return np.where(bar[:, :, None], [191, 187, 181], [82, 81, 88])

            image = SimpleNamespace(patch=patch, stops=0)
            args = (axis, along, normal, -3, 3, sign, cross)
            self.assertIsNone(Aerial.stop(image, *args))
            self.assertIsNone(Aerial.stop(image, *args, 6.5))
            stop = Aerial.stop(image, *args, target)
            self.assertAlmostEqual(stop.midpoint, -sign * 8.2, delta=0.03)
            self.assertEqual(image.stops, 1)
            gap = stop.clearance(axis, along, normal, -3, 3)
            self.assertTrue(gap.disjoint(stop.bar(axis, along, normal, -3, 3)))
            self.assertTrue(gap.contains(geo.Point(20 - sign * 6, 0)))
            self.assertFalse(gap.contains(geo.Point(20 - sign * 9, 0)))

    def test_yellow_stripes_follow_alignment_across_a_shadow(self):
        fit = match(
            rows([175, 164, 97], [116, 119, 117], hidden=(1,), angle=0.09), 3.8, True
        )
        self.assertIsNotNone(fit)
        self.assertEqual(fit.count, 7)
        self.assertAlmostEqual(fit.spacing, 1.05, delta=0.03)
        self.assertAlmostEqual(fit.distance, 0.8, delta=0.2)
        self.assertAlmostEqual(fit.slope, 0.09, delta=0.04)
        self.assertAlmostEqual(fit.length, 4.1, delta=0.35)
        bars = list(fit.bars(np.zeros(2), np.array([0, 1]), np.array([1, 0])))
        self.assertEqual(len(bars), 7)
        self.assertTrue(all(abs(b.area - 2.05) < 0.2 for b in bars))

    def test_recognizes_dark_paint_and_white_zebras(self):
        for paint, road, yellow in [
            ([43, 40, 31], [22, 21, 26], True),
            ([181, 179, 183], [95, 98, 97], False),
            ([39, 46, 62], [27, 31, 44], False),
        ]:
            with self.subTest(paint=paint):
                fit = match(rows(paint, road), 3.7, yellow)
                self.assertIsNotNone(fit)
                self.assertEqual(fit.count, 7)

    def test_red_background_requires_repeated_gaps_and_two_neutral_approaches(self):
        bright = rows([204, 202, 204], [75, 78, 80])
        self.assertFalse(italian_crossing(bright, 3.7).red)
        local = abs(DISTANCE[:, None] - 0.8) < 2.3
        gaps = local & (bright[:, :, 0] == 75)
        bright[gaps] = [126, 61, 55]
        self.assertTrue(italian_crossing(bright, 3.7).red)
        bright[DISTANCE > 3.1] = [126, 61, 55]
        self.assertFalse(italian_crossing(bright, 3.7).red)

    def test_weak_zebra_needs_independent_colour_evidence(self):
        dim = rows([79, 84, 90], [71, 74, 82])
        self.assertIsNone(italian_crossing(dim, 3.7))
        dim[abs(DISTANCE - 0.8) > 2.3] = [55, 63, 71]
        self.assertTrue(italian_crossing(dim, 3.7).red)
        dim[:, :, 0] = dim[:, :, 1]
        self.assertIsNone(italian_crossing(dim, 3.7))

    def test_rejects_featureless_or_incoherent_patches(self):
        blank = np.full((len(DISTANCE), 111, 3), 130, np.uint8)
        bright = blank.copy()
        bright[55:100, 47:73] = 245
        noise = np.random.default_rng(0).integers(
            0, 250, size=blank.shape, dtype=np.uint8
        )
        for patch in (blank, bright, noise):
            for yellow in (True, False):
                self.assertIsNone(match(patch, 3.5, yellow))
        self.assertIsNone(match(rows([230, 230, 231], [78, 77, 77]), 3.5, True))

    def test_source_seam_never_repeats_a_sheet_or_flips_north_and_south(self):
        city = cities["zurich"]
        x, y = Transformer.from_crs(4326, 2056, always_xy=True).transform(
            city.lon, city.lat
        )
        i, j = round(x / 1000), int(y // 1000)
        x, y = i * 1000, j * 1000 + 500
        at = np.array(
            city.project(
                *Transformer.from_crs(2056, 4326, always_xy=True).transform(x, y)
            )
        )
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / city.id).mkdir()
            for k in [i - 1, i]:
                with rasterio.open(
                    folder / city.id / f"{k}-{j}.tif",
                    "w",
                    driver="GTiff",
                    width=5000,
                    height=5000,
                    dtype="uint8",
                    count=3,
                    crs="EPSG:2056",
                    compress="deflate",
                    tiled=True,
                    transform=from_origin(k * 1000, (j + 1) * 1000, 0.2, 0.2),
                ) as ds:
                    a = np.zeros((3, 160, 120), np.uint8)
                    a[0] = 120 if k == i else 70
                    a[1, :80] = 200
                    ds.write(
                        a,
                        window=rasterio.windows.Window(
                            0 if k == i else 4880, 2420, 120, 160
                        ),
                    )
            with survey(city, folder) as detector:
                p = detector.patch(at, np.array([0, -1]), np.array([1, 0]), 3.5)
                readers = list(detector.datasets.values())
                self.assertEqual(len(readers), 2)
            self.assertEqual(list(p[5, 5, :2]), [70, 0])
            self.assertEqual(list(p[-5, -5, :2]), [120, 200])
            self.assertTrue(all(ds.closed for ds in readers))


if __name__ == "__main__":
    unittest.main()
