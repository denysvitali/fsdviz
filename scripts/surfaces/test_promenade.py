"""Measured vegetation and sidewalk constraints in synthetic shore scenes."""

import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import shapely as geo
from promenade import OFFSETS, STEP, crowns, fill


def canopy(x, z):
    return (np.abs(x) > 2) & (np.hypot((x + 3) % 6 - 3, z - 2) < 1.6)


def image(x, z):
    return np.where(canopy(x, z)[..., None], [71, 106, 64], [120, 122, 121]).astype(
        "u1"
    )


class PromenadeTests(unittest.TestCase):
    def test_need_both_repeated_colour_and_supported_crown_heights(self):
        x, z = np.meshgrid(np.arange(-23, 23, STEP), OFFSETS, indexing="ij")
        rgb = image(x, z)
        height = canopy(x, z) * 3.25
        locations = [round(x[i, j]) for i, j, *_ in crowns(rgb, height)]
        self.assertEqual(locations, [-18, -12, -6, 6, 12, 18])
        self.assertFalse(list(crowns(rgb, height / 2)))
        self.assertFalse(list(crowns(np.full_like(rgb, 130), height)))
        self.assertFalse(list(crowns(rgb, height * (abs(x) < 11))))

    def test_observations_across_window_seams_respect_water_and_existing_trunks(self):
        x, z = np.meshgrid(np.arange(-96, 96) + 0.5, np.arange(-96, 96) + 0.5)
        height = np.where(canopy(x, z), 3.7, 0)
        aerial = SimpleNamespace(
            project=SimpleNamespace(transform=lambda *xy: xy),
            city=SimpleNamespace(inverse=lambda *xy: xy),
            pixels=lambda p: image(p[..., 0], p[..., 1]),
        )
        walks = [(geo.LineString([(-78, 0), (78, 0)]), 2.4)]
        points = [((6.2, 2), "tree", 7100, "5")]
        bank = [geo.box(-96, 5, 96, 30), geo.box(-12.4, 2.5, -11.6, 5)]
        sidewalk = geo.STRtree([geo.box(-55, -3, 48.5, 3.5)])
        with patch("promenade.survey", return_value=nullcontext(aerial)):
            fill(None, None, height, points, walks * 2, bank, sidewalk)
        self.assertEqual(points[0], ((6.2, 2), "tree", 7100, "5"))
        sites = sorted(round(p[0]) for p, *_ in points)
        self.assertEqual(sites, [n for n in range(-54, 49, 6) if n not in (-12, 0)])


if __name__ == "__main__":
    unittest.main()
