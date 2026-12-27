import unittest
from io import BytesIO
from types import SimpleNamespace

import numpy as np
import shapely as geo
from city_buildings import building_mesh
from land_colour import roofs, webp
from live import building
from PIL import Image
from test_city_context import block


class ColourTests(unittest.TestCase):
    def test_tint_is_low_frequency_and_smaller_than_the_survey(self):
        image = np.full((24, 24, 3), [133, 121, 116], dtype=np.uint8)
        image[12, 12] = 255
        with Image.open(BytesIO(webp(image))) as result:
            self.assertEqual(result.size, (12, 12))
            self.assertLess(max(result.getpixel((6, 6))), 148)

    def test_roof_ignores_outliers_and_trees(self):
        obj = SimpleNamespace(
            shape=geo.box(-10, -10, 10, 10), colour=None, material="roof", roof="flat"
        )
        image = np.full((20, 20, 3), [53, 136, 54], dtype=np.uint8)
        roofs([obj], image)
        self.assertIsNone(obj.colour)
        image[:] = [128, 87, 76]
        image[10, 10] = [190, 190, 190]
        roofs([obj], image)
        self.assertEqual(obj.colour, "#80574c")

    def test_explicit_colour_reaches_both_formats(self):
        obj = block(
            geo.box(-6, -6, 6, 6), **{"roof:colour": "#81CA96", "roof:shape": "flat"}
        )
        roofs([obj], np.full((16, 16, 3), 110, dtype=np.uint8))
        self.assertEqual(building(obj)["roof_color"], "#81ca96")
        materials = {}
        building_mesh(obj, lambda xy: np.zeros(len(xy)), materials.__setitem__, [])
        packed = materials["roof_sampled"][:, 3:]
        self.assertTrue((packed[:, 0] * 64 + 32768 == 0x81CA).all())
        self.assertTrue((packed[:, 1] == 0x96).all())
