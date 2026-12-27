import unittest
from collections import defaultdict
from types import SimpleNamespace

import mapbox_vector_tile as mvt
import numpy as np
import shapely as geo
import zstandard
from city import City
from city_context import Context
from live import Live
from traction import Track, Traction


class TractionTests(unittest.TestCase):
    def setUp(self):
        self.paint = {}
        self.trams = Traction(
            [
                Track(geo.LineString([(-30, 0), (30, 0)]), 1.435, True),
                Track(geo.LineString([(-30, 5), (30, 5)]), 1, False),
            ],
            self.paint,
        )

    def test_gauge_is_the_gap_between_the_polished_heads(self):
        a, b, c, d = self.paint["steel"]
        self.assertAlmostEqual(a.distance(b), 1.435)
        self.assertAlmostEqual(c.distance(d), 1)
        for rail, channel in zip(
            self.paint["steel"], self.paint["groove"], strict=True
        ):
            self.assertTrue(channel.covers(rail))

    def test_only_electrified_tracks_have_wires_above_the_street(self):
        meshes = []
        self.trams.overhead(
            (-15, -10, 15, 10),
            lambda p: 2 + p[:, 0] * 0.05,
            geo.box(-20, -6, 8, 6),
            lambda key, rows: meshes.append(rows) if key == "wire" else self.fail(key),
        )
        x, y, z = np.concatenate(meshes).T
        self.assertEqual((x.min(), x.max()), (-15, 8))
        self.assertLess(max(abs(z)), 0.02)
        np.testing.assert_allclose(y - x * 0.05, 7.5, atol=0.02)

    def test_live_tiles_store_metres_as_millimetres(self):
        city = City("test", "Test", "CH", 47.3769, 8.5417, radius=256)
        roads = SimpleNamespace(lines=[], crossings=[], traction=self.trams)
        live = Live(city, roads, Context([], defaultdict(list)))
        gauges = set()
        for _, _, data in live.packs():
            tile = mvt.decode(zstandard.ZstdDecompressor().decompress(data))
            for feature in tile.get("tram", {}).get("features", []):
                self.assertEqual(feature["geometry"]["type"], "LineString")
                gauges.add(feature["properties"]["gauge"])
        self.assertEqual(gauges, {1000, 1435})
