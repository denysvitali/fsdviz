"""Synthetic aerial validation of intermittent cycle lane recovery."""

import unittest
from types import SimpleNamespace

import numpy as np
import shapely as geo
from cycle_paint import (
    OFFSETS,
    continuations,
    hatch_paint,
    hatching,
    match,
    path_crossing,
    shoulders,
)
from network import properties
from ortho_paint import Pattern
from road_survey import Survey


class CyclePathTests(unittest.TestCase):
    def test_paint_only_the_separate_cadastral_strip_with_measured_bars(self):
        path = geo.LineString([(-12, 0), (15, 0)])
        point = np.array([0, 0])
        pattern = Pattern(0, -1, 3, 1, 0, 0, 3.5)
        aerial = SimpleNamespace(crossing=lambda *_: pattern)
        strip = geo.box(-15, -1.2, 15, 1.2)
        road = geo.box(-15, 1.8, 15, 8)

        def detect(aerial, survey):
            return path_crossing(
                aerial, survey, path, point, np.array([1, 0]), np.array([0, 1]), "CH"
            )

        survey = Survey([strip, road], [], [])
        paved, bars = detect(aerial, survey)
        self.assertEqual(len(bars), 3)
        self.assertFalse(paved.intersects(road))
        self.assertTrue(all(strip.covers(b) for b in bars))
        self.assertIsNone(detect(None, survey))
        self.assertIsNone(detect(aerial, Survey([road], [], [])))
        self.assertIsNone(detect(aerial, Survey([geo.box(-12, -1, 12, 0.7)], [], [])))


def road():
    args, _ = properties({"highway": "secondary", "lanes": "2"}, "CH")
    return SimpleNamespace(
        **args,
        crossings=[(50, 0)],
        tables=[],
        islands=[],
        chokers=[],
        fixed_width=False,
    )


def sample(s, x, side=1, white=True, pitch=2, count=9):
    image = np.full((*x.shape, 3), 102, dtype=np.uint8)
    lane = side * x - 3.05 - (s - 20) * 0.045
    span = (s > 17) & (s < 42)
    if white:
        image[span & (abs(lane - 1.5) < 0.08)] = [219, 218, 214]
    for i in range(count):
        image[(abs(s - 20 - i * pitch) < 0.5) & (abs(lane) < 0.08)] = [211, 184, 52]
    return image


class CyclePaintTests(unittest.TestCase):
    def test_hatching_requires_guide_repetition_and_direction(self):
        travel = np.arange(4, 50, 0.1)
        x, d = np.meshgrid(OFFSETS[OFFSETS >= 0], travel)

        def paint(slope=1.6, count=7, guide=True):
            marks = (abs(x - 3.35) < 0.085) & guide
            for i in range(count):
                bar = abs(d + slope * (x - 3.35) - 7 - i * 3.1) < 0.4
                marks |= bar & (x >= 3.35) & (x < 4.65)
            return np.where(marks[..., None], [213, 215, 221], [116, 118, 120])

        found = hatching(paint(), 3.1)
        offset, dashes, slope, width = found
        self.assertAlmostEqual(offset, 3.35, delta=0.1)
        np.testing.assert_allclose(
            travel[0] + dashes, 7 + np.arange(7) * 3.1, atol=0.35
        )
        self.assertAlmostEqual(slope, 1.6, delta=0.25)
        self.assertTrue(0.32 < width < 0.56)
        for patch in (
            paint(slope=0),
            paint(slope=-1.6),
            paint(count=4),
            paint(guide=False),
        ):
            self.assertIsNone(hatching(patch, 3.1))

        def shoulder(half):
            line = geo.LineString([(0, 0), (100, 0)])
            survey = Survey([geo.box(0, -half, 100, half)], [], [])
            return list(hatch_paint(survey, line, 50, -1, -1, travel, found))

        ((_, yellow, white),) = shoulder(4.6)
        self.assertFalse(yellow)
        self.assertEqual(len(white), 8)
        self.assertTrue(all(-4.6 <= mark.bounds[1] < -3.35 for mark in white))
        self.assertFalse(shoulder(3.6))

    def test_junction_split_preserves_measured_run_only_along_same_way(self):
        def segment(a, b):
            edge = road()
            edge.way = 17
            edge.a, edge.b = a, b
            edge.points = [(a, 0), (b, 0)]
            edge.crossings = [(50, 0)] if a < 50 < b else []
            return edge

        edges = [segment(0, 24), segment(24, 76), segment(76, 100)]
        lines = [geo.LineString(e.points) for e in edges]
        survey = Survey([geo.box(0, -6, 100, 6)], [], [])
        aerial = SimpleNamespace(
            project=SimpleNamespace(transform=lambda *xy: xy),
            city=SimpleNamespace(inverse=lambda *xy: xy),
            pixels=lambda xy: sample(abs(xy[..., 0] - 50), xy[..., 1]),
        )

        def observed():
            link = continuations(edges, lines).get(1)
            return list(shoulders(aerial, survey, edges[1], lines[1], 26, link))

        self.assertEqual(len(observed()), 2)
        edges[0].way = 18
        self.assertEqual(len(observed()), 1)
        edges[2].points[-1] = (76, 24)
        lines[2] = geo.LineString(edges[2].points)
        self.assertFalse(observed())

    def test_match_needs_repeated_yellow_dashes_and_a_parallel_white_edge(self):
        x, s = np.meshgrid(OFFSETS, np.arange(450) * 0.1)
        for side in (-1, 1):
            d, yellow, white = match(sample(s, x, side))
            np.testing.assert_allclose(d, 20 + np.arange(9) * 2, atol=0.15)
            np.testing.assert_allclose(white - yellow, side * 1.5, atol=0.15)
        for options in ({"count": 4}, {"pitch": 3}, {"white": False}):
            self.assertIsNone(match(sample(s, x, **options)))
        noise = np.random.default_rng(12).integers(
            0, 256, (*x.shape, 3), dtype=np.uint8
        )
        self.assertIsNone(match(noise))

    def test_shoulder_is_clipped_and_follows_only_the_confirmed_approach(self):
        line = geo.LineString([(0, 0), (100, 0)])
        edge = road()
        aerial = SimpleNamespace(
            project=SimpleNamespace(transform=lambda *xy: xy),
            city=SimpleNamespace(inverse=lambda *xy: xy),
        )

        def detect(limit):
            survey = Survey([geo.box(0, -limit, 100, limit)], [], [])
            return list(shoulders(aerial, survey, edge, line, 50))

        for sign in (-1, 1):
            aerial.pixels = lambda xy, sign=sign: sample(
                sign * (xy[..., 0] - 50), xy[..., 1], side=sign
            )
            ((extra, yellow, white),) = detect(5.5)
            self.assertEqual(len(yellow), 9)
            self.assertTrue(extra.covers(geo.union_all(yellow + white)))
            self.assertTrue(extra.contains(geo.Point(50 + sign * 27, sign * 4.6)))
            self.assertFalse(extra.intersects(geo.Point(50 + sign * 4, sign * 4.6)))
            self.assertFalse(detect(4.3))
        edge.crossings.append((76, 0))
        self.assertFalse(detect(5.5))
        edge.crossings.pop()
        edge.cycle = (True, False)
        self.assertFalse(detect(5.5))


if __name__ == "__main__":
    unittest.main()
