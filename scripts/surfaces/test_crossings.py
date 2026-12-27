import unittest
from types import SimpleNamespace

import numpy as np
import shapely as geo
from city_roads import areas, crossing_island
from crossings import (
    approaches,
    choker,
    crosswalk,
    hatched_refuge,
    raised_surface,
    refuge,
    table_marks,
    turn_arrows,
)
from network import properties
from road_survey import Survey


def street(**tags):
    info, _ = properties({"highway": "tertiary", "maxspeed": "50", **tags})
    return SimpleNamespace(
        points=[(0, 0), (60, 0)], crossings=[], signals=[], tables=[], **info
    )


class CrossingTests(unittest.TestCase):
    point = np.array([30, 0])
    east = np.array([1, 0])
    right = np.array([0, 1])

    def test_clipped_walk_retains_only_real_kerbs(self):
        footpath = geo.box(0, 1, 2, 5).difference(geo.box(0.5, 2, 1.5, 3))
        clipped = geo.GeometryCollection([footpath, geo.LineString([(3, 2), (3, 4)])])
        self.assertTrue(areas(clipped).boundary.equals(footpath.boundary))

    def test_refuge_leaves_pedestrian_path_and_central_strip_clear(self):
        frame = self.point, self.east, self.right
        tip = refuge(*frame)
        paint = list(crosswalk("DE", 4.75, "zebra", *frame, island=True))
        self.assertEqual(len(paint), 8)
        self.assertTrue(tip.is_valid)
        self.assertTrue(tip.disjoint(geo.box(28, -5, 32, 5)))
        self.assertTrue(all(p.disjoint(geo.box(28, -0.725, 32, 0.725)) for p in paint))

    def test_single_surveyed_tip_moves_sign_and_split_on_a_three_plus_two_road(self):
        from unittest.mock import patch

        from city import cities
        from city_roads import Roads
        from live import Live

        edge = street(width="15", lanes="5", **{"lanes:forward": "3"})
        edge.a, edge.b, edge.bay = 1, 2, None
        edge.crossings = edge.islands = [(30, 0)]
        edge.crossing_types = ["zebra"]
        edge.signal_directions = edge.chokers = []
        # The mapped tip is wholly inside the road, but partly in the
        # centreline exclusion used for unrelated traffic islands.
        cap = geo.box(32.7, -2.6, 35, -0.6)
        survey = Survey([], [], [], islands=[cap])
        flat = SimpleNamespace(level=lambda p: np.zeros(len(p)))
        with patch.object(Roads, "_grades"):
            roads = Roads(cities["zurich"], [edge], flat, survey=survey)
        self.assertEqual(len(roads.island_signs), 1)
        self.assertTrue(cap.contains(geo.Point(roads.island_signs[0][0])))
        live = Live(cities["zurich"], roads, None)
        roads.emit((10, -10, 50, 10), lambda *_: None, lambda *_: None, live=live)
        self.assertTrue(geo.union_all(live.shapes["island"]).equals(cap))
        bars = geo.union_all(live.shapes["yellow"])
        self.assertTrue(bars.disjoint(geo.box(27, -2.6, 33, -0.6)))
        self.assertTrue(bars.intersects(geo.box(29, -0.4, 31, 0.4)))

    def test_refuge_tips_on_both_approaches_follow_the_rotated_crossing(self):
        edge = street(width="10")
        caps = [geo.box(29.9, 4.7, 31.8, 5.8), geo.box(30.2, -6.1, 32.1, -5)]
        survey = Survey([], [], [], islands=caps)
        bounds, tips, posts = crossing_island(
            survey, edge, self.point, self.right, -self.east, 5
        )
        np.testing.assert_allclose(bounds, [-2.1, 0.1])
        self.assertTrue(tips.equals(geo.union_all(caps)))
        self.assertEqual({side for side, _ in posts}, {-1, 1})
        for side, at in posts:
            self.assertTrue(tips.contains(geo.Point(at)))
            self.assertGreater(at[1] * side, 4.5)

    def test_adjacent_islands_and_stale_surveys_leave_fallback_refuge_intact(self):
        frame = self.point, self.east, self.right
        for shape, limit in [
            (geo.box(33, 3.5, 36, 4.5), None),
            (geo.box(24, -0.4, 36, 1.4), None),
            (geo.box(33, -1.3, 36, 1.3), 0.15),
        ]:
            survey = Survey([], [], [], islands=[shape], max_change=limit)
            _, tips, posts = crossing_island(survey, street(), *frame, 5)
            self.assertTrue(tips.equals(refuge(*frame)))
            self.assertEqual(len(posts), 2)

    def test_wide_street_choker_protects_the_zebra(self):
        frame = self.point, self.east, self.right
        cut, half = choker(street(width="9"), *frame)
        self.assertEqual(half, 3)
        self.assertTrue(cut.contains(geo.Point(30, 3.5)))
        self.assertTrue(
            cut.disjoint(geo.union_all(list(crosswalk("DE", half, "zebra", *frame))))
        )
        self.assertTrue(choker(street(width="6"), *frame)[0].is_empty)

    def test_choker_kerbs_cannot_become_partial_zebra_bars(self):
        from unittest.mock import Mock, patch

        from city import cities
        from city_roads import Roads
        from ortho_paint import Pattern

        edge = street(width="9")
        edge.a, edge.b, edge.bay = 1, 2, None
        edge.crossings = edge.chokers = [(30, 0)]
        edge.crossing_types = ["zebra"]
        edge.signal_directions = edge.islands = []
        aerial = Mock()
        aerial.crossing.return_value = Pattern(-0.1, -3.05, 7, 1.005, -0.03, 0, 3.8)
        with patch.object(Roads, "_grades"):
            roads = Roads(cities["berlin"], [edge], None, aerial=aerial)
        bars = roads.paint["cross"]
        self.assertEqual(len(bars), 5)
        self.assertTrue(all(roads.asphalt[0].covers(bar) for bar in bars))
        self.assertAlmostEqual(roads.crossings[0][0][0], 29.9)

    def test_crosswalk_style_and_rotation(self):
        frame = self.point, self.right, -self.east
        bars = list(crosswalk("DE", 3, "zebra", *frame))
        dashes = list(crosswalk("DE", 3, "traffic_signals", *frame))
        self.assertEqual(len(bars), 6)
        self.assertEqual(geo.union_all(bars).bounds, (27.25, -2, 32.75, 2))
        self.assertTrue(all(p.disjoint(geo.box(26, -1.7, 34, 1.7)) for p in dashes))
        self.assertEqual(len(dashes), 12)
        self.assertEqual(list(crosswalk("CH", 3, "lines:paired", *frame)), dashes)

    def test_swiss_approach_stays_on_divider(self):
        edge = street(**{"cycleway:right": "lane", "cycleway:right:width": "1.8"})
        line = geo.LineString(edge.points)
        paint = approaches("CH", edge, line, 30)
        self.assertEqual(len(paint), 1)
        self.assertAlmostEqual(paint[0].centroid.y, -0.9)
        self.assertFalse(approaches("IT", edge, line, 30))
        self.assertFalse(approaches("CH", street(maxspeed="30"), line, 30))
        signal = street(oneway="yes", lanes="3")
        self.assertFalse(approaches("CH", signal, line, 30))
        signal.signals = [(26, 0)]
        lead = approaches("CH", signal, line, 30)
        self.assertEqual(len(lead), 2)
        self.assertEqual(geo.union_all(lead).bounds[2], 30)

    def test_hatching_requires_an_island_and_keeps_the_crosswalk_clear(self):
        edge = street()
        line = geo.LineString(edge.points)
        edge.islands = []
        self.assertEqual(hatched_refuge("DE", edge, line, 30), ([], []))
        edge.islands = [self.point]
        wipe, paint = hatched_refuge("DE", edge, line, 30)
        self.assertEqual(len(wipe), 2)
        self.assertEqual(len(paint), 8)
        for part in paint:
            self.assertFalse(part.is_empty)
            self.assertTrue(part.is_valid)
            self.assertTrue(part.disjoint(geo.box(28, -5, 32, 5)))
        edge.signals = [(40, 0)]
        self.assertEqual(len(hatched_refuge("DE", edge, line, 30)[1]), 4)
        self.assertEqual(hatched_refuge("AT", edge, line, 30), ([], []))

    def test_aerial_hatching_is_measured_independently_on_each_side(self):
        from unittest.mock import Mock

        edge = street()
        line = geo.LineString(edge.points)
        edge.islands = [self.point]
        x, y = np.meshgrid(np.arange(-33, 34) / 10, np.arange(-25, 126) / 10)
        width = 1.2 - 0.15 * y
        border = (abs(abs(x) - width) < 0.10) & (y >= 0)
        stripes = (abs(x) < width) & (y > 0) & (abs((y - x) % 1.3 - 0.65) < 0.16)
        aerial = Mock()

        def crop(mask):
            return np.where(mask[:, :, None], 205, 105)

        # A single bright divider on one approach cannot create a wedge.
        aerial.patch.side_effect = [crop(abs(x) < 0.1), crop(border | stripes)]
        wipe, paint = hatched_refuge("DE", edge, line, 30, aerial)
        self.assertEqual(len(wipe), 1)
        self.assertGreaterEqual(len(paint), 4)
        for part in paint:
            self.assertTrue(part.is_valid)
            self.assertGreater(part.bounds[0], 33.8)
            self.assertLess(part.bounds[2], 43)
        # The two converging borders alone do not justify diagonal strokes.
        aerial.patch.side_effect = [crop(border), crop(border)]
        self.assertEqual(len(hatched_refuge("DE", edge, line, 30, aerial)[1]), 2)
        aerial.patch.side_effect = [crop(x > 10), crop(x > 10)]
        wipe, paint = hatched_refuge("DE", edge, line, 30, aerial)
        self.assertEqual(len(wipe), 2)
        self.assertFalse(paint)
        # Missing coverage leaves the original mapped fallback untouched.
        aerial.patch.side_effect = None
        aerial.patch.return_value = np.zeros((151, 67, 3), np.uint8)
        self.assertEqual(
            hatched_refuge("DE", edge, line, 30, aerial),
            hatched_refuge("DE", edge, line, 30),
        )

    def test_table_triangles_follow_approach_directions(self):
        edge = street()
        frame = self.point, self.east, self.right
        result = table_marks(edge, 30, *frame, "SI")
        self.assertEqual(len(result), 6)
        for triangle in result:
            center = triangle.centroid
            self.assertLess((center.x - 30) * center.y, 0)
            self.assertTrue(triangle.disjoint(geo.box(28, -3, 32, 3)))
        self.assertFalse(table_marks(edge, 30, *frame, "DE"))
        self.assertEqual(len(table_marks(edge, 30, *frame, "FR")), 8)

    def test_raised_one_way_table_marks_both_ramps_and_drapes_to_grade(self):
        edge = street(oneway="yes", lanes="2", width="6.2")
        frame = self.point, self.east, self.right
        warnings = table_marks(edge, 30, *frame, "SI", raised=True)
        self.assertEqual(len(warnings), 10)
        bars = list(crosswalk("SI", 3.1, "zebra", *frame, raised=True))
        self.assertEqual(len(bars), 12)
        self.assertTrue(geo.union_all(bars).disjoint(geo.union_all(warnings)))
        road = geo.box(0, -3.1, 60, 3.1)
        deck, level = raised_surface(
            road, lambda xy: xy[:, 0], [(self.point, self.east, 3.1)]
        )
        self.assertAlmostEqual(deck.area, road.area)
        x = np.array([25, 26, 27, 30, 33, 34, 35])
        y = level(np.column_stack((x, np.zeros_like(x))))
        np.testing.assert_allclose(y - x, [0, 0.05, 0.1, 0.1, 0.1, 0.05, 0])

    def test_arrows_stay_in_directional_lanes_and_clear_crossings(self):
        edge = street(
            **{"turn:lanes:forward": "through;right", "turn:lanes:backward": "left"}
        )
        edge.crossings = [(54, 0)]
        line = geo.LineString(edge.points)
        paint = turn_arrows(edge, line)
        self.assertEqual(len(paint), 6)
        for p in paint:
            self.assertTrue(p.is_valid)
            self.assertTrue(p.within(geo.box(0, -3, 60, 3)))
            self.assertTrue(p.disjoint(geo.box(51, -3, 57, 3)))
            self.assertEqual(p.centroid.y > 0, p.centroid.x > 30)
        self.assertFalse(turn_arrows(street(), line))
        self.assertFalse(turn_arrows(edge, geo.LineString([(0, 0), (10, 0)])))

    def test_tile_clipped_through_one_ramp_has_no_empty_deck(self):
        road = geo.box(25, -3, 26, 3)
        deck, _ = raised_surface(
            road, lambda xy: xy[:, 1], [(self.point, self.east, 3)]
        )
        self.assertAlmostEqual(deck.area, road.area)
        self.assertTrue(all(face.area > 0 for face in deck.geoms))
        self.assertAlmostEqual(geo.segmentize(deck, 6).area, road.area)
