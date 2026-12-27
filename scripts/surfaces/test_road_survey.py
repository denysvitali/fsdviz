import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import requests
import shapely as geo
from city import cities, select
from network import properties
from road_survey import (
    PARIS,
    Survey,
    load,
    main,
    stage_lakes,
    stage_lombardy,
    stage_paris,
    stage_vienna,
    write,
)


def road(**tags):
    info, _ = properties({"highway": "secondary", **tags}, "FR")
    return SimpleNamespace(
        points=[(0, 0), (100, 0)], fixed_width=False, bay=None, **info
    )


class RoadSurveyTests(unittest.TestCase):
    def test_quays_replace_only_matching_lakes_within_survey(self):
        bank = geo.box(0, 0, 12, 10)
        survey = Survey([], [], [], lakes=[bank])
        survey.lake_extent = geo.box(-20, -20, 12, 20)
        # The old shoreline is 2m inland. The far bank in the adjacent
        # country and an unrelated pond have no replacement.
        lake, pond = geo.box(-2, 0, 30, 10), geo.box(-15, 0, -10, 8)
        merged = geo.union_all(survey.shorelines([lake, pond]))
        self.assertTrue(merged.equals(geo.union_all([pond, geo.box(0, 0, 30, 10)])))

    def test_regional_cli_resolves_both_sides_and_caches_empty_lake_windows(self):
        from unittest.mock import patch

        def borders(folder, cache):
            seam = cities["lugano"].lon
            write(
                folder,
                "countries",
                "test",
                [
                    {
                        "type": "Feature",
                        "geometry": geo.geometry.mapping(zone),
                        "properties": {"country": name},
                    }
                    for name, zone in [
                        ("CH", geo.box(8, 45, seam, 47)),
                        ("IT", geo.box(seam, 45, 10, 47)),
                    ]
                ],
            )

        def surface(city, *args):
            return [
                {
                    "type": "Feature",
                    "geometry": geo.geometry.mapping(geo.box(*city.bounds())),
                    "properties": {"surface": "road"},
                }
            ]

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch("countries.stage", side_effect=borders) as boundary,
            patch("road_survey.swiss_surfaces", side_effect=surface) as swiss,
            patch(
                "road_survey.lombardy_surfaces",
                side_effect=lambda c: [] if c.id == "lugano" else surface(c),
            ) as italy,
            patch("builtins.print"),
        ):
            folder = Path(tmp) / "out"
            args = ["@lugano", "@como", "--out", str(folder), "--cache", tmp]
            main(args)
            boundary.assert_called_once()
            self.assertTrue(
                all((folder / f"{c.id}.geojson").exists() for c in select(args[:2]))
            )
            self.assertTrue(all(call.args[2] == "TI" for call in swiss.call_args_list))
            self.assertNotIn(
                cities["como"], [call.args[0] for call in swiss.call_args_list]
            )
            self.assertEqual(len(load(cities["lugano"], folder).roads), 1)
            self.assertTrue(
                any(len(load(c, folder).roads) == 2 for c in select(args[:2]))
            )
            italy.reset_mock()
            main(args)
            italy.assert_not_called()
            boundary.assert_called_once()

    def test_failed_border_download_preserves_previous_survey(self):
        from unittest.mock import patch

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            city = cities["como"]
            path = write(folder, city.id, "previous", [])
            spans = [("CH", geo.box(-20, 0, 0, 20)), ("IT", geo.box(0, 0, 20, 20))]
            with (
                patch("countries.Countries", return_value=SimpleNamespace(areas=spans)),
                patch(
                    "road_survey.swiss_surfaces",
                    return_value=[{"properties": {"surface": "road"}}],
                ),
                patch(
                    "lombardy.features", side_effect=requests.HTTPError("Unavailable")
                ),
                self.assertRaises(requests.HTTPError),
            ):
                stage_lakes(city, folder, folder)
            self.assertEqual(json.loads(path.read_bytes())["source"], "previous")
            self.assertFalse(list(folder.glob("dbgt-*.geojson")))

    def test_vienna_uses_ground_under_arcades_and_includes_crossings_in_roads(self):
        from unittest.mock import patch

        from pyproj import Transformer

        city = cities["zurich"]
        x, y = Transformer.from_crs(4326, 31256, always_xy=True).transform(
            city.lon, city.lat
        )
        boxes = [geo.box(x + i * 5, y, x + i * 5 + 5, y + 7) for i in range(9)]
        fields = (
            np.array([21, 30, 12, 22, 33, 11, 27, 27, 28]),
            np.array([0, 0, 23, 0, 0, 21, 0, 21, 0]),
        )
        with tempfile.TemporaryDirectory() as tmp, patch("pyogrio.raw.read") as read:
            read.return_value = ({"crs": "EPSG:31256"}, None, geo.to_wkb(boxes), fields)
            folder = Path(tmp)
            path = stage_vienna(city, folder, folder, source=folder)
            features = json.loads(path.read_bytes())["features"]
            labels = [f["properties"] for f in features]
            self.assertEqual(labels.count({"surface": "road"}), 3)
            self.assertEqual(labels.count({"surface": "rail"}), 1)
            self.assertIn({"surface": "walk"}, labels)
            self.assertIn({"surface": "island"}, labels)
            self.assertIn({"surface": "parking"}, labels)
            crossing = labels.index({"kind": "crossing"})
            self.assertEqual(
                features[crossing]["geometry"], features[crossing - 1]["geometry"]
            )

    def test_tram_strips_need_adjacent_carriageway_on_both_sides(self):
        parts = [
            geo.box(0, lo, 100, hi) for lo, hi in [(-4.8, -3), (-1.5, 1.5), (3, 4.8)]
        ]
        rails = [geo.box(0, -3, 100, -1.5), geo.box(0, 1.5, 100, 3)]
        edge = road()
        Survey(parts, [], [], rails=rails).fit(edge)
        self.assertEqual(edge.width, 9.6)
        for surfaces, strips in [
            (parts, []),
            (parts[:-1], rails),
            (parts, [rails[0], geo.box(0, 1.5, 100, 2.5)]),
        ]:
            edge = road()
            Survey(surfaces, [], [], rails=strips).fit(edge)
            self.assertEqual(edge.width, 6.2)

    def test_local_kerbs_require_both_walks_and_consistent_coverage(self):
        edge = road()
        frame = edge, np.array([50, 0]), np.array([1, 0]), np.array([0, 1])
        pavement = [geo.box(0, -3.35, 100, 4.25)]
        walks = [geo.box(0, -5, 100, -3.35), geo.box(0, 4.25, 100, 6)]
        survey = Survey(pavement, [], [], walks)
        self.assertEqual(survey.kerbs(*frame), (-3.35, 4.25))
        for other in [
            Survey(pavement, [], [], walks[:1]),
            Survey(pavement, [], [], walks, max_change=0.15),
            Survey([geo.box(48, -3.35, 52, 4.25)], [], [], walks),
        ]:
            self.assertIsNone(other.kerbs(*frame))
        edge.fixed_width = True
        self.assertIsNone(survey.kerbs(*frame))

    def test_surveyed_junction_fills_between_arms_only_at_a_measured_crossing(self):
        edges = [road() for _ in range(3)]
        for i, (edge, end) in enumerate(
            zip(edges, [(-40, 0), (40, 0), (0, 40)], strict=True)
        ):
            edge.a, edge.b = 0, i + 1
            edge.points, edge.width = [(0, 0), end], 6
            edge.chokers = []
        lines = [geo.LineString(e.points) for e in edges]
        original = geo.buffer(lines, 3)
        wedge = geo.Polygon([(3, 3), (14, 3), (3, 14)])
        rail = geo.box(4.8, 6, 8.2, 7.5)
        field = geo.box(4.4, 4, 8.3, 9)
        walk = geo.box(3.3, 10, 4.5, 11)
        island = geo.box(5, 4, 6, 5)
        parking = geo.box(9, 3.8, 11, 5.5)
        measured = [*original, wedge.difference(rail), geo.box(8, 12, 12, 16)]
        survey = Survey(
            measured,
            [],
            [field],
            [walk],
            [island],
            [parking],
            rails=[rail, geo.box(-9, 3, -3, 14)],
        )
        asphalt, verge = original.copy(), geo.buffer(lines, 5)
        survey.repair_junctions(edges, asphalt, verge)
        after = geo.union_all(asphalt)
        self.assertTrue(after.contains(geo.Point(6.5, 6.8)))
        self.assertTrue(after.contains(geo.Point(4, 9)))
        self.assertTrue(geo.union_all(verge).contains(geo.Point(6.5, 6.8)))
        for obstacle in [walk, island, parking]:
            self.assertLess(after.intersection(obstacle).area, 0.001)
        for point in [(10, 14), (-6, 5), (14, 5)]:
            self.assertFalse(after.contains(geo.Point(point)))
        survey.repair_junctions(edges, asphalt, verge)
        self.assertAlmostEqual(geo.union_all(asphalt).area, after.area, places=4)
        for sample in [
            Survey(measured, [], []),
            Survey(measured, [], [field], max_change=0.15),
        ]:
            asphalt = original.copy()
            sample.repair_junctions(edges, asphalt, geo.buffer(lines, 5))
            self.assertTrue(geo.equals(asphalt, original).all())
        for key, value in [
            ("bridge", True),
            ("layer", 1),
            ("junction", "roundabout"),
            ("chokers", [(4.5, 6)]),
        ]:
            with self.subTest(key=key):
                edge = edges[2]
                previous = getattr(edge, key)
                setattr(edge, key, value)
                asphalt = original.copy()
                survey.repair_junctions(edges, asphalt, geo.buffer(lines, 5))
                self.assertTrue(geo.equals(asphalt, original).all())
                setattr(edge, key, previous)

    def test_crossing_recentres_without_moving_stop_bars_off_divider(self):
        from unittest.mock import patch

        from city_roads import Roads

        edge = road()
        edge.a, edge.b = 1, 2
        edge.crossings = edge.signals = [(50, 0)]
        edge.crossing_types, edge.signal_directions = ["zebra"], [0]
        edge.tables = edge.islands = edge.chokers = []
        survey = Survey(
            [geo.box(0, -2.9, 100, 4.2)],
            [],
            [],
            [geo.box(0, -5, 100, -2.9), geo.box(0, 4.2, 100, 6)],
        )
        with patch.object(Roads, "_grades"):
            roads = Roads(cities["zurich"], [edge], None, survey=survey)
        self.assertAlmostEqual(roads.crossings[0][0][1], 0.65)
        bars = roads.paint["cross"]
        self.assertEqual(len(bars), 7)
        self.assertTrue(all(roads.asphalt[0].covers(bar) for bar in bars))
        section = roads.asphalt[0].intersection(geo.LineString([(50, -8), (50, 8)]))
        self.assertEqual(section.bounds, (50, -2.9, 50, 4.2))
        stops = sorted(
            p.bounds for p in roads.paint["white"] if p.bounds[3] - p.bounds[1] > 1
        )
        self.assertAlmostEqual(stops[0][1], 0.09)
        self.assertAlmostEqual(stops[1][3], -0.09)
        lights = sorted(p[1] for kind, p, angle in roads.props if kind == "light")
        self.assertTrue(np.allclose(lights, [-3.68, 4.98]))

    def test_approach_uses_aerial_evidence_and_stops_at_side_streets(self):
        from ortho_paint import Pattern

        edge = road()
        edge.crossings = [(50, 0)]
        edge.chokers = edge.tables = edge.islands = []
        line = geo.LineString(edge.points)
        surfaces = [
            geo.box(0, -4.8, 47.5, 4.25),
            geo.box(47.5, -3.4, 100, 4.25),
            geo.box(70, -16, 76, 4.25),
        ]
        survey = Survey(surfaces, [], [], [geo.box(0, 4.25, 100, 7)])
        args = edge, line, 50, (-3.4, 4.25)
        aerial = Pattern(0, -3, 7, 1, 0, 0, 4.2)
        extra = survey.approaches(*args, aerial)
        self.assertTrue(extra.covers(geo.Point(24, -4.7)))
        self.assertTrue(extra.covers(geo.Point(57, 4.2)))
        self.assertLess(extra.bounds[2], 70)
        self.assertFalse(extra.covers(geo.Point(49, -4.7)))
        self.assertIsNone(survey.approaches(*args, Pattern(0, -2, 4, 1, 0, 0, 4)))
        edge.chokers = [(35, 0), (65, 0)]
        self.assertIsNone(survey.approaches(*args, aerial))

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
            (Survey(surface, [], [], walks, max_change=0.15), rows),
        ]:
            edge = candidate()
            test.fit(edge, mapped)
            self.assertIsNone(edge.bay)
        edge = candidate()
        Survey([geo.box(0, -3.5, 100, 3.5)], [], []).fit(edge, rows)
        self.assertEqual(edge.width, 7)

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
