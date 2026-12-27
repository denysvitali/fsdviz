import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import shapely as geo
from approach_arrows import continuations, match, open_arrow, split_heads
from city import cities
from city_roads import Roads
from network import properties
from ortho_paint import Pattern, Stop


def approach(tail=48, heads=True):
    """Synthetic 10 cm orthophoto with a left arrow and a through arrow."""
    rgb = np.full((151, 101, 3), 90, dtype=np.uint8)
    for col in (34, 66):
        rgb[tail : tail + 37, col - 1 : col + 2] = 215
    if heads:
        rgb[tail + 31 : tail + 47, 28:32] = 215
        rgb[tail + 32 : tail + 45, 62:71] = 215
    return rgb


def road(a, start, end, **tags):
    info, _ = properties(
        {
            "highway": "secondary",
            "oneway": "yes",
            "name": "Main",
            "lanes": "2",
            "width": "6.4",
            **tags,
        }
    )
    return SimpleNamespace(
        a=a,
        b=a + 1,
        points=[(start, 0), (end, 0)],
        crossings=[],
        signals=[],
        crossing_types=[],
        signal_directions=[],
        tables=[],
        chokers=[],
        islands=[],
        bay=None,
        **info,
    )


class ApproachArrowTests(unittest.TestCase):
    def test_open_chevrons_need_matching_strokes_and_tips_in_two_lanes(self):
        centers, tags = [-1.6, 1.6], ("through", "through")
        image = np.full((151, 101, 3), 80, dtype=np.uint8)
        for col in (34, 66):
            image[48:108, col] = 205
            image[82:93, col - 3 : col + 4 : 6] = 210
        row = match(image, centers, tags)
        size = split_heads(image, row)
        np.testing.assert_allclose(size, [0.6, 6])
        east, south = np.array([1, 0]), np.array([0, 1])
        painted = geo.union_all(open_arrow("through", np.zeros(2), east, south, size))
        self.assertTrue(painted.is_valid)
        self.assertLess(painted.bounds[2], 6.05)
        self.assertLess(painted.bounds[3] - painted.bounds[1], 0.8)
        for side in [-1, 1]:
            self.assertTrue(painted.covers(geo.Point(3.5, side * 0.28)))
            self.assertFalse(painted.covers(geo.Point(3.5, side * 0.15)))
        missing = image.copy()
        missing[90:, 66] = 80
        self.assertIsNone(split_heads(missing, row))
        image[82:93, 63:70] = 210
        self.assertIsNone(split_heads(image, row))

    def test_rejects_dash_pairs_long_dividers_shadow_edges_and_wrong_heading(self):
        centers, tags = [-1.6, 1.6], ("left", "through")
        self.assertEqual(len(match(approach(), centers, tags)), 2)
        self.assertFalse(match(approach(), centers, ("right", "through")))
        for image in [approach(heads=False), np.zeros((151, 101, 3), np.uint8)]:
            self.assertFalse(match(image, centers, tags))
        for col in [34, 66]:
            image = approach()
            image[:, col - 9 : col + 10] = 90
            self.assertFalse(match(image, centers, tags))
            image[:, col - 1 : col + 2] = 215
            self.assertFalse(match(image, centers, tags))
        image = approach()
        image[:, :49] = 45
        self.assertFalse(match(image, centers, tags))

    def test_one_verified_row_before_a_fitted_stop_and_no_duplicates(self):
        before = road(0, 0, 100)
        before.crossings = [(92, 0)]
        before.signals = [(88, 0)]
        before.crossing_types, before.signal_directions = ["zebra"], [1]
        after = road(1, 100, 150, **{"turn:lanes": "left|through"})
        edges = [before, after]
        lines = [geo.LineString(e.points) for e in edges]
        self.assertEqual(continuations(edges, lines), {0: ("left", "through")})
        aerial = Mock()
        aerial.crossing.return_value = Pattern(0, -2.5, 6, 1, 0, 0, 4)
        aerial.stop.return_value = Stop(-4, 0, 0.5)
        aerial.solid.return_value = None
        aerial.patch.return_value = approach()
        with patch.object(Roads, "_grades"):
            roads = Roads(cities["zurich"], edges, None, aerial=aerial)
            aerial.patch.return_value = np.zeros_like(approach())
            plain = Roads(cities["zurich"], edges, None, aerial=aerial)
        arrows = [g for g in roads.paint["white"] if g not in plain.paint["white"]]
        self.assertEqual(len(arrows), 4)  # two shafts and two tips
        self.assertTrue(all(roads.asphalt[0].covers(g) for g in arrows))
        self.assertTrue(all(78 < g.bounds[0] < g.bounds[2] < 87 for g in arrows))
        self.assertFalse(continuations(edges + [after], lines + [lines[1]]))
        self.assertFalse(
            continuations(edges, [lines[0], geo.LineString([(100, 0), (100, 40)])])
        )
        before.turn_lanes = after.turn_lanes
        self.assertFalse(continuations(edges, lines))
