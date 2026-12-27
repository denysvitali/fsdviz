import unittest
from types import SimpleNamespace

import numpy as np
import shapely as geo
from city_roads import areas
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

    def test_wide_street_choker_protects_the_zebra(self):
        frame = self.point, self.east, self.right
        cut, half = choker(street(width="9"), *frame)
        self.assertEqual(half, 3)
        self.assertTrue(cut.contains(geo.Point(30, 3.5)))
        self.assertTrue(
            cut.disjoint(geo.union_all(list(crosswalk("DE", half, "zebra", *frame))))
        )
        self.assertTrue(choker(street(width="6"), *frame)[0].is_empty)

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
