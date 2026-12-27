import json
import tempfile
import unittest
from pathlib import Path

from build import TO_MERCATOR, bounds, encode, geo, mvt, osm_kind, publish, tiles


class SurfaceTests(unittest.TestCase):
    def test_ground_only(self):
        self.assertEqual(osm_kind({"area:highway": "primary_link"}), "road")
        self.assertEqual(osm_kind({"area:highway": "footway"}), "walk")
        for extra in [{"layer": "-1"}, {"bridge": "yes"}, {"tunnel": "yes"}]:
            self.assertIsNone(osm_kind({"area:highway": "primary", **extra}))
        self.assertIsNone(osm_kind({"highway": "residential"}))

    def test_seam_hole_and_duplicate_windows(self):
        key = next(tiles(TO_MERCATOR.transform_bounds(8.54, 47.37, 8.541, 47.371)))
        _, y, x, _ = bounds(*key)
        road = geo.box(x - 100, y + 10, x + 100, y + 30) - geo.box(x - 50, y + 15, x - 45, y + 25)
        feature = ("road", road)
        left = encode(key, [feature])
        self.assertEqual(left, encode(key, [feature, feature]))
        right = encode((key[0] + 1, key[1]), [feature])

        def rings(data):
            return mvt.decode(data)["road"]["features"][0]["geometry"]["coordinates"]

        self.assertEqual(len(rings(left)), 2)
        a = {v for u, v in rings(left)[0] if u == 32768}
        b = {v for u, v in rings(right)[0] if u == 0}
        self.assertEqual(len(a), 2)
        self.assertEqual(a, b)

    def test_publication(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)

            def build(xs):
                ids = [(x, 5759) for x in xs]
                publish([(key, [("road", geo.box(*bounds(*key)))]) for key in ids], out, set(ids))

            build([8570, 8571, 8573])
            before = (out / "index.json").read_bytes()
            self.assertEqual(list(json.loads(before).values()), [[[5759, 8570, 8571], [5759, 8573, 8573]]])
            build([8570, 8571, 8573])
            self.assertEqual(before, (out / "index.json").read_bytes())
            with self.assertRaises(ValueError):
                build([8570])
            self.assertEqual(before, (out / "index.json").read_bytes())

    def test_survey_subdivision_and_cache(self):
        from unittest.mock import Mock

        from build import swiss

        # The first response was truncated. Children without numberMatched
        # are valid when below the service limit.
        session = Mock()
        pages = [{"numberMatched": 1, "features": []}] + [{"features": []}] * 4
        session.get.side_effect = [
            Mock(content=json.dumps(p).encode(), json=Mock(return_value=p)) for p in pages
        ]
        with tempfile.TemporaryDirectory() as cache:
            for _ in range(2):
                self.assertEqual(list(swiss(session, Path(cache), (0, 0, 20, 20))), [])
        self.assertEqual(session.get.call_count, 5)

    def test_only_geometry_leaves_the_importer(self):
        from build import distribute, local

        feature = {
            "type": "Feature",
            "properties": {"surface": "walk", "name": "unused attribute"},
            "geometry": geo.geometry.mapping(geo.box(8.54, 47.37, 8.541, 47.371)),
        }
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "data.geojson"
            path.write_text(json.dumps({"type": "FeatureCollection", "features": [feature]}))
            keys = set(tiles(TO_MERCATOR.transform_bounds(8.54, 47.37, 8.541, 47.371)))
            chunks = distribute(keys, local(path))
            self.assertTrue(chunks)
            for key, features in chunks:
                layers = mvt.decode(encode(key, features))
                self.assertEqual(set(layers), {"walk"})
                self.assertEqual(layers["walk"]["features"][0]["properties"], {})
