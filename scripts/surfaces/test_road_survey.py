import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import shapely as geo
from city import cities
from network import properties
from road_survey import PARIS, Survey, load, stage_lombardy, stage_paris, stage_vienna


def road(**tags):
    info, _ = properties({"highway": "secondary", **tags}, "FR")
    return SimpleNamespace(points=[(0, 0), (100, 0)], **info)


class RoadSurveyTests(unittest.TestCase):
    def test_vienna_uses_ground_under_arcades_and_includes_crossings_in_roads(self):
        from unittest.mock import patch

        from pyproj import Transformer

        city = cities["zurich"]
        x, y = Transformer.from_crs(4326, 31256, always_xy=True).transform(
            city.lon, city.lat
        )
        boxes = [geo.box(x + i * 5, y, x + i * 5 + 5, y + 7) for i in range(6)]
        fields = (np.array([21, 30, 12, 22, 33, 11]), np.array([0, 0, 23, 0, 0, 21]))
        with tempfile.TemporaryDirectory() as tmp, patch("pyogrio.raw.read") as read:
            read.return_value = ({"crs": "EPSG:31256"}, None, geo.to_wkb(boxes), fields)
            folder = Path(tmp)
            path = stage_vienna(city, folder, folder, source=folder)
            features = json.loads(path.read_bytes())["features"]
            labels = [f["properties"] for f in features]
            self.assertEqual(labels.count({"surface": "road"}), 2)
            self.assertIn({"surface": "walk"}, labels)
            self.assertIn({"surface": "island"}, labels)
            self.assertIn({"surface": "parking"}, labels)
            crossing = labels.index({"kind": "crossing"})
            self.assertEqual(
                features[crossing]["geometry"], features[crossing - 1]["geometry"]
            )

    def test_older_surveys_require_similar_widths(self):
        edge = road()
        Survey([geo.box(0, -4, 100, 4)], [], [], max_change=0.15).fit(edge)
        self.assertEqual(edge.width, 6.2)
        Survey([geo.box(0, -3.5, 100, 3.5)], [], [], max_change=0.15).fit(edge)
        self.assertEqual(edge.width, 7)

    def test_swiss_windows_filter_by_class_and_canton(self):
        from unittest.mock import Mock

        from build import swiss

        mock = Mock()
        rect = (2680000, 1245000, 2680020, 1245020)
        shape = geo.geometry.mapping(geo.box(*rect))
        page = {
            "features": [
                {"properties": {"Cantone": canton, "Genere": kind}, "geometry": shape}
                for canton, kind in [("ZH", "strada_sentiero"), ("TI", "marciapiede")]
            ]
        }
        mock.get.return_value = Mock(
            content=json.dumps(page).encode(), json=Mock(return_value=page)
        )
        with tempfile.TemporaryDirectory() as tmp:
            cache = Path(tmp)
            roads = {"strada_sentiero": "road"}
            walks = {"marciapiede": "walk"}
            self.assertEqual(
                [k for k, _ in swiss(mock, cache, rect, roads, "ZH")], ["road"]
            )
            self.assertEqual(list(swiss(mock, cache, rect, roads, "TI")), [])
            self.assertEqual(
                [k for k, _ in swiss(mock, cache, rect, walks, "TI")], ["walk"]
            )
            self.assertEqual([k for k, _ in swiss(mock, cache, rect)], ["walk"])
        calls = mock.get.call_args_list
        self.assertEqual(len(calls), 3)
        self.assertIn("strada_sentiero", calls[0].kwargs["params"]["FILTER"])
        self.assertIn("marciapiede", calls[1].kwargs["params"]["FILTER"])
        self.assertIn("BBOX", calls[2].kwargs["params"])

    def test_surveyed_clip_keeps_kerbs_and_island_holes(self):
        island = geo.box(3, 3, 5, 5)
        survey = Survey(
            [geo.box(0, 0, 10, 8).difference(island)],
            [],
            [],
            walks=[geo.box(0, 8, 10, 10)],
            islands=[island],
        )
        area = geo.box(2, 0, 8, 10)
        self.assertEqual(survey.asphalt(area).area, 44)
        self.assertEqual(survey.walks(area).area, 12)
        self.assertTrue(survey.islands(area).equals(island))
        self.assertTrue(survey.asphalt(geo.box(11, 11, 12, 12)).is_empty)

    def test_lombardy_keeps_parking_separate_and_excludes_grade_separations(self):
        def patch(prefix, zone, surface="01", level="02"):
            return {
                "type": "Feature",
                "geometry": geo.geometry.mapping(geo.box(8.54, 47.37, 8.541, 47.371)),
                "properties": {
                    prefix + "_ZON": zone,
                    prefix + "_SED": surface,
                    prefix + "_LIV": level,
                },
            }

        roads = [
            patch("AC_VEI", "0101"),
            patch("AC_VEI", "04"),
            patch("AC_VEI", "0101", surface="02"),
            patch("AC_VEI", "0101", level="01"),
        ]
        walks = [patch("AC_PED", "01"), patch("AC_PED", "03")]
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for layer, values in [(33, roads), (37, walks)]:
                (folder / f"dbgt-{layer}.geojson").write_text(
                    json.dumps({"features": values})
                )
            path = stage_lombardy(cities["zurich"], folder, folder)
            data = json.loads(path.read_text())
            self.assertEqual(
                [f["properties"]["surface"] for f in data["features"]],
                ["road", "parking", "walk", "island"],
            )

    def test_width_joins_parcels_but_not_parallel_streets(self):
        survey = Survey(
            [geo.box(0, -4, 100, 1), geo.box(0, 1, 100, 4), geo.box(0, 5, 100, 8)],
            [],
            [],
        )
        edge = road()
        survey.fit(edge)
        self.assertEqual(edge.width, 8)
        bridge = road(bridge="yes")
        survey.fit(bridge)
        self.assertEqual(bridge.width, 6.2)
        taper = Survey([geo.Polygon([(0, -3), (100, -6), (100, 6), (0, 3)])], [], [])
        edge = road()
        taper.fit(edge)
        self.assertEqual(edge.width, 6.2)

    def test_lateral_bay_needs_consistent_kerb_and_tree_row(self):
        surface = [geo.box(0, -6.2, 100, 3)]
        walks = [geo.box(0, -9, 100, -6.2)]
        rows = geo.STRtree([geo.LineString([(0, -4.4), (100, -4.4)])])

        def candidate():
            edge = road(highway="tertiary", lanes="2", maxspeed="50")
            edge.chokers = edge.islands = edge.signals = edge.tables = []
            edge.bay = None
            return edge

        survey = Survey(surface, [], [], walks)
        edge = candidate()
        survey.fit(edge, rows)
        self.assertEqual(edge.width, 6)
        self.assertTrue(surface[0].covers(edge.bay))
        self.assertTrue(edge.bay.contains(geo.Point(50, -4)))
        self.assertFalse(edge.bay.intersects(geo.box(30, -2.99, 50, 2.99)))
        points = geo.points([[50, -4.4], [50, 1]])
        survey.align_row(points, edge.bay)
        self.assertTrue(walks[0].contains(points[0]))
        self.assertGreater(points[0].distance(edge.bay), 1.1)
        self.assertEqual(points[1], geo.Point(50, 1))
        for test, mapped in [
            (survey, None),
            (Survey(surface, [], []), rows),
            (Survey(surface, [], [], walks, parking=[edge.bay]), rows),
        ]:
            edge = candidate()
            test.fit(edge, mapped)
            self.assertIsNone(edge.bay)

    def test_extra_bus_lane_is_directional_and_needs_a_survey(self):
        tags = {"cycleway:right": "share_busway", "lanes": "2"}
        pavement = [geo.box(0, -4.5, 100, 4.5)]
        right = Survey(pavement, [geo.box(0, 1.5, 100, 4.5)], [])
        edge = road(**tags)
        right.fit(edge)
        self.assertEqual((edge.width, edge.lanes, edge.forward), (9, 3, 2))
        edge = road(**tags)
        Survey(pavement, [geo.box(0, -4.5, 100, -1.5)], []).fit(edge)
        self.assertEqual(edge.lanes, 2)

    def test_crosswalk_rejects_competing_fields_and_clips_skew(self):
        point = np.array([0, 0])
        frame = point, np.array([1, 0]), np.array([0, 1]), 4
        skew = geo.affinity.rotate(geo.box(-2, -4, 2, 4), 9)
        survey = Survey([], [], [skew])
        bars = survey.crosswalk(*frame)
        self.assertEqual(len(bars), 8)
        for bar in bars:
            self.assertTrue(bar.is_valid)
            self.assertTrue(skew.buffer(0.001).covers(bar))
            self.assertTrue(geo.box(-6, -4, 6, 4).covers(bar))
        self.assertIsNone(Survey([], [], [skew, skew]).crosswalk(*frame))
        self.assertIsNone(Survey([], [], [geo.box(-4, -2, 4, 2)]).crosswalk(*frame))

    def test_local_overlay_roundtrip(self):
        city = cities["zurich"]
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            self.assertIsNone(load(city, folder))
            for name, labels in PARIS.items():
                points = [
                    [float(v) for v in city.inverse(x, z)]
                    for x, z in geo.box(0, -4, 100, 4).exterior.coords
                ]
                data = {
                    "type": "FeatureCollection",
                    "features": [
                        {
                            "type": "Feature",
                            "properties": {"lib_classe": next(iter(labels))},
                            "geometry": {"type": "Polygon", "coordinates": [points]},
                        }
                    ],
                }
                (folder / f"pvp-{name}.geojson").write_text(json.dumps(data))
            stage_paris(folder, source=folder).rename(folder / "zurich.geojson")
            survey = load(city, folder)
            self.assertEqual(len(survey.buses.geometries), 1)
            self.assertEqual(len(survey.crossings.geometries), 1)
            edge = road()
            survey.fit(edge)
            self.assertEqual(edge.width, 8)
