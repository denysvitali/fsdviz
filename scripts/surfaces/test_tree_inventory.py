import csv
import json
import tempfile
import unittest
from pathlib import Path

from city import City
from tree_inventory import stage


class InventoryTests(unittest.TestCase):
    def convert(self, key, text):
        city = City(key, "Test", "CH", 47.37, 8.54, 256)
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / "export"
            source.write_text(text)
            stage(city, Path(folder), source)
            with (Path(folder) / f"{key}.csv").open() as stream:
                return list(csv.reader(stream))

    def test_latitude_first_inventory_clip_and_dedup(self):
        table = "\ufeffgeo_point_2d;hauteurenm\n47.37,8.54;14\n47.37,8.54;0\n47.37,8.541;\n47.39,8.55;12"
        self.assertEqual(
            self.convert("paris", table),
            [["lon", "lat", "height"], ["8.54", "47.37", "14"], ["8.541", "47.37", ""]],
        )

    def test_lombardy_tree_points_leave_height_for_the_canopy_model(self):
        point = {"type": "Point", "coordinates": [8.54, 47.37]}
        data = {"features": [{"geometry": point}, {"geometry": None}]}
        self.assertEqual(
            self.convert("como", json.dumps(data))[1:], [["8.54", "47.37", ""]]
        )

    def test_accumulate_before_clipping(self):
        data = {
            "v": 3,
            "n": 3,
            "x": [850000, 4000, -3],
            "y": [4737000, 0, 5],
            "h": [10, 14, 4.2],
        }
        self.assertEqual(
            self.convert("vienna", json.dumps(data))[1:],
            [["8.53997", "47.37005", "4.2"], ["8.54", "47.37", "14"]],
        )
        with self.assertRaisesRegex(ValueError, "Unsupported"):
            self.convert("vienna", json.dumps({**data, "n": 4}))
