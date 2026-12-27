import json
import tempfile
import unittest
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

import network
import numpy as np
import shapely as geo
import wires
from city import City
from city_context import Context
from live import Live
from traction import Track, Traction, Wire


class WireTests(unittest.TestCase):
    def test_survey_heights_and_mast_clearance(self):
        city = City("zurich", "Zurich", "CH", 47.3769, 8.5417, radius=256)
        a = city.inverse(-10, 0)
        b = city.inverse(10, 0)
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)

            def source(layer, records):
                path = folder / f"fahrleitungen_{layer}.geojson"
                features = [
                    {"id": i, "properties": tags, "geometry": {"coordinates": [xy]}}
                    for i, (xy, tags) in enumerate(records)
                ]
                path.write_text(json.dumps({"features": features}))

            source(
                "fahrdrahtaufhaen",
                [
                    (a, {"hoehesok": 5.4, "hoehemuem": 410.4}),
                    (b, {"hoehesok": 5.7, "hoehemuem": 412.7}),
                ],
            )
            source("fahrdraht", [([a, b], {})])
            source(
                "tragwerk_linie",
                [
                    ([a, b], {"hoeheanfang": 412, "hoeheende": 415}),
                    ([a, b], {"hoeheanfang": 50, "hoeheende": 415}),
                ],
            )
            source("ausleger", [])
            tags = {"hoehemastok": 413.1, "hoehemastuk": 405}
            source("mast", [(a, tags), (city.inverse(10, 5), tags)])
            wires.stage([city], folder, folder)
            tr = Traction([], {})
            tr.overlay = wires.read(city, folder, [], [])
        roads = SimpleNamespace(crossings=[], traction=tr)
        live = Live(city, roads, Context([], defaultdict(list)))
        posts = []
        tr.overhead(
            (-20, -10, 20, 10),
            lambda p: np.zeros(len(p)),
            geo.box(-12, -3, 12, 3),
            lambda *_: None,
            live,
            lambda *args: posts.append(args),
        )
        self.assertEqual(
            [(w.contact, w.start, w.end) for w in live.wires],
            [(True, 5.4, 5.7), (False, 7, 8)],
        )
        self.assertEqual(len(posts), 1)
        self.assertEqual(posts[0][0], "mast")
        np.testing.assert_allclose(posts[0][1:], [10, 0, 5, 0, 8.1])

    def test_measured_path_replaces_only_parallel_contacts(self):
        horizontal = geo.LineString([(-12, 0), (12, 0)])
        crossing = geo.LineString([(0, -8), (0, 8)])
        tr = Traction([Track(horizontal, 1, True), Track(crossing, 1, True)], {})
        measured = Wire(geo.LineString([(-11, 0.5), (11, 0.5)]), 5.3, 5.6, True)
        tr.overlay = wires.Overlay([measured], [], [horizontal])
        live = SimpleNamespace(wires=[])
        tr.overhead(
            (-16, -16, 16, 16),
            lambda p: np.zeros(len(p)),
            geo.box(-15, -15, 15, 15),
            lambda *_: None,
            live,
        )
        self.assertEqual(len(live.wires), 2)
        self.assertTrue(live.wires[0].line.equals(measured.line))
        self.assertTrue(live.wires[1].line.equals(crossing))
        long = geo.LineString([(-50, 0), (50, 0)])
        self.assertEqual(len(geo.get_parts(tr.overlay.missing(long))), 2)

    def test_explicit_trolley_wire_direction_and_spacing(self):
        line = geo.LineString([(-50, 0), (50, 0)])

        def pairs(**tags):
            props, _ = network.properties(
                {"highway": "secondary", "lanes": "2", "width": "6", **tags}
            )
            overlay = wires.read(None, None, [SimpleNamespace(**props)], [line])
            return sorted(round(p.centroid.y, 2) for p in overlay.trolley.geometries)

        self.assertEqual(pairs(trolleybus="yes"), [])
        self.assertEqual(pairs(trolley_wire="yes"), [-1.78, -1.22, 1.22, 1.78])
        self.assertEqual(pairs(trolley_wire="forward"), [1.22, 1.78])
        self.assertEqual(
            pairs(trolley_wire="yes", **{"trolley_wire:forward": "no"}), [-1.78, -1.22]
        )
        self.assertEqual(pairs(trolley_wire="forward", oneway="-1"), [])
        self.assertEqual(pairs(trolley_wire="backward", oneway="-1"), [1.22, 1.78])
        self.assertEqual(pairs(trolley_wire="yes", lanes="3", width="9"), [])
        self.assertEqual(pairs(trolley_wire="yes", bridge="yes"), [])
