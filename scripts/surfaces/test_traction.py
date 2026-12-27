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
from road_survey import Survey
from traction import Track, Traction, Wire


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

    def test_wires_interpolate_heights_and_own_boundary_once(self):
        wire = Wire(geo.LineString([(0, -5), (0, 15)]), 5, 8, False)
        self.assertIsNone(wire.clip(geo.box(-10, 0, 0, 10)))
        middle = wire.clip(geo.box(0, 0, 10, 10))
        self.assertEqual(list(middle.line.coords), [(0, 0), (0, 10)])
        self.assertEqual((middle.start, middle.end), (5.75, 7.25))
        self.assertFalse(middle.contact)

    def test_live_wires_follow_visible_contact_and_keep_measured_support_heights(self):
        city = City("test", "Test", "CH", 47.3769, 8.5417, radius=256)
        roads = SimpleNamespace(lines=[], crossings=[], traction=self.trams)
        live = Live(city, roads, Context([], defaultdict(list)))
        self.trams.overhead(
            (-15, -10, 15, 10),
            lambda p: np.zeros(len(p)),
            geo.box(-20, -6, 8, 6),
            lambda *_: None,
            live,
        )
        self.assertEqual(len(live.wires), 1)
        self.assertEqual(live.wires[0].line.bounds, (-15, 0, 8, 0))
        live.wires.append(Wire(geo.LineString([(1, 0), (1, 2)]), 6, 8, False))
        live.prop("mast", 1, 2, 8.3, 0.2)
        tags = defaultdict(list)
        for _, _, data in live.packs():
            tile = mvt.decode(zstandard.ZstdDecompressor().decompress(data))
            for key in ("wire", "mast"):
                for f in tile.get(key, {}).get("features", []):
                    tags[key].append(f["properties"])
        self.assertIn({"height": 550, "end": 550, "contact": True}, tags["wire"])
        self.assertIn({"height": 600, "end": 800, "contact": False}, tags["wire"])
        self.assertEqual(tags["mast"], [{"height": 830, "yaw": 200}])

    def test_recover_only_surveyed_beds_under_ground_tracks(self):
        self.assertEqual(self.trams.survey_beds(None), [])
        self.assertEqual(self.trams.survey_beds(Survey([], [], [])), [])
        survey = Survey(
            [
                geo.box(-20, -2, -0.03, 2),
                geo.box(0.03, -2, 20, 2),
                geo.box(-20, 6, 20, 10),
            ],
            [],
            [],
            walks=[geo.box(-12, -3, -9, 3)],
            islands=[geo.box(4, 0.9, 9, 2)],
            parking=[geo.box(12, -2, 17, -1)],
        )
        bed = geo.union_all(self.trams.survey_beds(survey))
        # The two surveyed parts meet, including both rail heads.
        self.assertTrue(bed.covers(geo.box(-8, -0.85, 3, 0.85)))
        self.assertFalse(bed.contains(geo.Point(-10, 0)))
        self.assertFalse(bed.contains(geo.Point(6, 1)))
        self.assertFalse(bed.contains(geo.Point(13, -1.2)))
        self.assertFalse(bed.contains(geo.Point(21, 0)))
        # The second track is on a verge beside a road.
        self.assertLess(bed.bounds[3], 2)
        over = Track(self.trams.tracks[0].line, 1.435, True, bridge=True)
        self.assertEqual(Traction([over], {}).survey_beds(survey), [])

    def test_paved_strip_supports_rails_but_dedicated_tracks_stay_separate(self):
        rail = geo.box(-25, -0.8, 25, 0.8)
        a = geo.box(-25, 0.8, 25, 4)
        b = geo.box(-25, -4, 25, -0.8)
        two_sides = Survey([a, b], [], [], rails=[rail])
        one_side = Survey([a], [], [], rails=[rail])
        self.assertEqual(self.trams.survey_beds(one_side), [])
        bed = geo.union_all(self.trams.survey_beds(two_sides))
        self.assertTrue(bed.covers(geo.box(-22, -1.4, 22, 1.4)))

    def test_turning_track_joint_has_no_seam(self):
        turns = Traction(
            [
                Track(geo.LineString([(-5, 0), (0, 0)]), 1, True),
                Track(geo.LineString([(0, 0), (5, 2)]), 1, True),
            ],
            {},
        )
        survey = Survey([geo.box(-8, -3, 8, 5)], [], [])
        bed = geo.union_all(turns.survey_beds(survey))
        self.assertTrue(bed.covers(geo.Point(0, 0).buffer(1.2)))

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
