import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import road_grades
import shapely as geo
from city import cities
from city_roads import Roads
from city_terrain import Terrain


class GradeTests(unittest.TestCase):
    def test_local_dbgt_export_excludes_bridges_and_construction(self):
        city = cities["como"]
        features = []
        for site, state in (("01", "01"), ("02", "01"), ("01", "02")):
            features.append(
                {
                    "properties": {"EL_STR_SED": site, "EL_STR_STA": state},
                    "geometry": {
                        "type": "LineString",
                        "coordinates": [
                            [*city.inverse(0, 0), 205],
                            [*city.inverse(80, 0), 210],
                        ],
                    },
                }
            )
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root)
            self.assertIsNone(road_grades.read(city, folder))
            source = folder / "export.geojson"
            source.write_text(json.dumps({"features": features}))
            road_grades.stage(city, folder, source)
            segments = road_grades.read(city, folder)
            np.testing.assert_allclose(
                segments, [[[0, 0, 205], [80, 0, 210]]], atol=1e-6
            )
            features[0]["geometry"]["coordinates"][0].pop()
            source.write_text(json.dumps({"features": features}))
            with self.assertRaisesRegex(ValueError, "Missing elevations"):
                road_grades.stage(city, folder, source)
            np.testing.assert_equal(road_grades.read(city, folder), segments)

    def test_observations_require_matching_direction_distance_and_height(self):
        points = np.column_stack((np.arange(0, 10, 2), np.zeros(5)))
        ids = np.zeros(5, dtype=int)
        for start, end in (
            ([4, -6, 204], [4, 6, 204]),
            ([0, 5, 204], [8, 5, 204]),
            ([0, 0, 0], [8, 0, 0]),
        ):
            h = road_grades.observations(
                np.array([[start, end]]), points, ids, 210 * np.ones(5)
            )
            self.assertTrue(np.isnan(h).all())
        reverse = np.array([[[8, 1, 205], [0, 1, 204]]])
        h = road_grades.observations(reverse, points, ids, 210 * np.ones(5))
        np.testing.assert_allclose(h, np.linspace(204, 205, 5))

    def test_interpolate_through_junction_but_not_coincident_other_road(self):
        points = np.array([[-8, 0], [0, 0], [0, 0], [8, 0], [0, 0], [0, 8]])
        levels, support = road_grades.profile(
            points,
            np.repeat([0, 1, 2], 2),
            np.full(6, 15),
            np.array([1, np.nan, np.nan, 3, np.nan, np.nan]),
            [11, 12, 12, 13, 14, 15],
        )
        self.assertAlmostEqual(levels[1], levels[2])
        self.assertAlmostEqual(levels[1], 2, delta=0.05)
        np.testing.assert_equal(support[4:], 0)

    def test_grade_fit_crosses_a_gap_without_climbing_back_up_the_bank(self):
        terrain = Terrain.__new__(Terrain)
        terrain.radius, terrain.step, terrain.datum = 256, 4, 200
        terrain.grid = np.full((129, 129), 32, dtype=np.float32)
        line = geo.LineString([(-100, 0), (100, 0)])
        scene = SimpleNamespace(
            terrain=terrain,
            lines=np.array([line]),
            decks={},
            edges=[SimpleNamespace(a=1, b=2, layer=0, bridge=False, highway="primary")],
        )
        survey = np.array(
            [[[-100, 0, 202], [-30, 0, 205.5]], [[30, 0, 208.5], [100, 0, 212]]]
        )
        Roads._grades(scene, survey)
        centre = terrain.grid[64, 39:90]
        self.assertLess(np.max(np.abs(np.diff(centre))) / terrain.step, 0.18)
        self.assertLess(centre[25], 10)
        self.assertAlmostEqual(centre[-1] - centre[0], 10, delta=0.8)
        self.assertEqual(terrain.grid[0, 0], 32)


if __name__ == "__main__":
    unittest.main()
