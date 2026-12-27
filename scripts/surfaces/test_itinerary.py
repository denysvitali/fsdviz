"""Synthetic adjoining grids, with different origins and local node IDs."""

import gzip
import json
import math
import tempfile
import unittest
from pathlib import Path

import streets
from check_streets import asset, catalog
from city import RADIUS, Z14, block
from itinerary import itinerary

WEST = block("west", "West", "CH", 8578, 5736)
EAST = block("east", "East", "IT", 8580, 5736)
SIDE = math.tau * RADIUS * math.cos(math.radians(WEST.lat)) / Z14


def point(x):
    lon, lat = WEST.inverse(SIDE + x, 0)
    return [round(float(lat), 7), round(float(lon), 7)]


START = ("West", *point(-160), 90)
FINISH = ("East", *point(160), 270)


def stage(root, *, legacy=False, oneway=False, way=99, drift=0):
    cities = {}
    for city in (WEST, EAST):
        offset = SIDE if city is WEST else -SIDE

        def edge(a, b, osm, path, service=False, one=False, named=True, offset=offset):
            xyz = []
            for x, z in path:
                xyz.extend([round((offset + x) * 100), 0, round(z * 100)])
            row = [a, b, int(one), int(named), 600, xyz, 0, 0, osm]
            return row if legacy else row + [int(service)]

        if city is WEST:
            edges = [
                edge(0, 1, 10, [(-200, 0), (-100, 0)]),
                # A short service road, an unnamed shortcut and a named through street.
                edge(1, 2, 11, [(-100, 0), (-40, 0)], service=True),
                edge(1, 2, 12, [(-100, 0), (-70, -5), (-40, 0)], named=False),
                edge(2, 1, 13, [(-40, 0), (-70, 12), (-100, 0)]),
                edge(2, 3, 99, [(-40, 0), (25, 0)]),
            ]
        else:
            edges = [
                edge(7, 8, way, [(-25, drift), (45, drift)]),
                edge(8, 9, 100, [(45, drift), (195, 0)], one=oneway),
                edge(8, 10, 101, [(45, drift), (45, 50)]),
            ]
        folder = root / city.id
        folder.mkdir(exist_ok=True)
        data = streets.compact({"names": ["", "Main"], "edges": edges})
        digest = streets.publish(folder, streets.compressed(data))
        cities[city.id] = {**city.metadata(), "graph": digest}
    (root / "index.json").write_bytes(streets.compact({"version": 1, "cities": cities}))


class RideTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.index = self.root / "index.json"
        stage(self.root)

    def test_two_directions_choose_next_way_and_flip_only_at_forks(self):
        before = self.index.read_bytes()
        data = itinerary(self.root, START, FINISH, both=True)
        self.assertEqual(self.index.read_bytes(), before)
        there, back = data["rides"]
        self.assertEqual(there["start"], list(START[1:]))
        self.assertEqual(there["arrival"], point(160))
        self.assertEqual(there["km"], 0.325)
        self.assertEqual(there["km"], back["km"])
        self.assertEqual(
            [t[2:] for t in there["turns"]], [[13, True], [99, False], [100, False]]
        )
        self.assertEqual(
            [t[2:] for t in back["turns"]], [[99, True], [13, False], [10, True]]
        )
        self.assertEqual(data, itinerary(self.root, START, FINISH, both=True))

    def test_old_shared_graph_has_no_service_flag(self):
        stage(self.root, legacy=True)
        ride = itinerary(self.root, START, FINISH)["rides"][0]
        self.assertEqual(ride["turns"][0][2:], [11, False])

    def test_arrival_inside_handoff_margin(self):
        finish = ("Border", *point(4), 90)
        ride = itinerary(self.root, START, finish)["rides"][0]
        self.assertEqual(ride["arrival"], point(4))
        self.assertEqual(len(ride["turns"]), 2)

    def test_reject_unrelated_or_offset_overlapping_ways(self):
        for options in ({"way": 1000}, {"drift": 1.2}):
            with (
                self.subTest(**options),
                self.assertRaisesRegex(ValueError, "No connected"),
            ):
                stage(self.root, **options)
                itinerary(self.root, START, FINISH)

    def test_one_way_failure_leaves_catalog_untouched(self):
        stage(self.root, oneway=True)
        before = self.index.read_bytes()
        with self.assertRaisesRegex(ValueError, "East to West"):
            itinerary(self.root, START, FINISH, both=True, publish=True)
        self.assertEqual(self.index.read_bytes(), before)
        self.assertEqual(len(itinerary(self.root, START, FINISH)["rides"]), 1)

    def test_publish_keeps_unrelated_and_same_core_rides(self):
        nearby = ("Square", *point(-120), 270)
        itinerary(self.root, START, nearby, both=True, publish=True)
        local = catalog(self.root)[WEST.id]["rides"]
        self.assertEqual(len(local), 2)
        data = itinerary(self.root, START, FINISH, both=True, publish=True)
        before = self.index.read_bytes()
        itinerary(self.root, START, FINISH, both=True, publish=True)
        self.assertEqual(self.index.read_bytes(), before)
        cities = catalog(self.root)
        self.assertEqual(cities[WEST.id]["rides"][:-1], local)
        for city, dest, ride in (
            (WEST, EAST, data["rides"][0]),
            (EAST, WEST, data["rides"][1]),
        ):
            item = cities[city.id]["rides"][-1]
            self.assertEqual(item["to"], dest.id)
            blob = asset(self.root / city.id, item["file"])
            self.assertEqual(json.loads(gzip.decompress(blob)), ride)
        (self.root / EAST.id / (item["file"] + ".bin")).write_bytes(b"bad")
        with self.assertRaisesRegex(ValueError, "Corrupt"):
            itinerary(self.root, START, FINISH, both=True, publish=True)
        self.assertEqual(self.index.read_bytes(), before)

    def test_reject_invalid_viewpoint_or_missing_coverage(self):
        for lat in (float("nan"), 0):
            with self.assertRaisesRegex(ValueError, "West"):
                itinerary(self.root, ("West", lat, 0, 0), FINISH)
        with self.assertRaisesRegex(ValueError, "same point"):
            itinerary(self.root, START, START)
