import math
import tempfile
import unittest
from itertools import count
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import osmium
import shapely as geo
from city import cities
from city_roads import stop_paint
from network import (
    background_road,
    bay_places,
    footprint,
    parked,
    properties,
    read,
    sections,
    signal_posts,
    street,
    trams,
)


class NetworkTests(unittest.TestCase):
    def test_separate_cycle_crossing_is_not_a_second_vehicle_zebra(self):
        city = cities["zurich"]
        signal = {"highway": "crossing", "crossing": "traffic_signals"}
        zebra = {**signal, "crossing:markings": "zebra"}
        points = [
            (-20, 0, {}),
            (-5, 0, {**signal, "foot": "no", "bicycle": "yes"}),
            (0, 0, {**zebra, "bicycle": "no"}),
            (20, 0, {}),
            (-20, 6, {}),
            (0, 6, zebra),
            (20, 6, {}),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "paths.osm.pbf"
            with osmium.SimpleWriter(str(path)) as writer:
                for i, (x, z, tags) in enumerate(points, start=1):
                    writer.add_node(
                        osmium.osm.mutable.Node(
                            id=i, location=city.inverse(x, z), tags=tags
                        )
                    )
                for key, highway, nodes in [
                    (1, "primary", [1, 2, 3, 4]),
                    (2, "cycleway", [5, 6, 7]),
                ]:
                    writer.add_way(
                        osmium.osm.mutable.Way(
                            id=key, nodes=nodes, tags={"highway": highway}
                        )
                    )
            paths = []
            (road,) = read(path, city, cycleways=paths)
        self.assertEqual(road.crossing_types, ["zebra"])
        self.assertEqual(road.signals, road.crossings)
        np.testing.assert_allclose(road.crossings, [[0, 0]], atol=0.02)
        self.assertEqual(len(paths), 1)
        np.testing.assert_allclose(paths[0][1], [0, 6], atol=0.02)

    def test_clipped_bridge_grade_uses_the_original_heads(self):
        from dataclasses import replace

        from city_roads import Roads
        from city_terrain import Terrain

        # This scene cuts the span over a valley. The adjoining one sees
        # both real bridgeheads on the plateau 25 metres above the cut.
        city = replace(cities["zurich"], radius=256, core=None, group=None)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bridge.osm.pbf"
            with osmium.SimpleWriter(str(path)) as writer:
                for i, x in enumerate([-380, -250, -120, 40], start=1):
                    writer.add_node(
                        osmium.osm.mutable.Node(id=i, location=city.inverse(x, 0))
                    )
                writer.add_way(
                    osmium.osm.mutable.Way(
                        id=1,
                        nodes=[1, 2, 3, 4],
                        tags={"highway": "primary", "bridge": "yes"},
                    )
                )
            clipped = read(path, city)
            whole = read(path, replace(city, radius=512))
        self.assertEqual(clipped[0].points[0][0], -256)
        self.assertEqual(list(clipped[0].bridge_span.coords), whole[0].points)

        def profile(edges):
            terrain = Terrain.__new__(Terrain)
            terrain.radius, terrain.step = 512, 4
            terrain.grid = np.zeros((257, 257), np.float32)
            terrain.grid[:, 40:82] = -25
            Roads(city, edges, terrain)
            return terrain.grid[128, 64:135]

        np.testing.assert_allclose(profile(clipped), profile(whole))
        clipped[0].bridge_span = None
        self.assertGreater(np.max(abs(profile(clipped) - profile(whole))), 10)

    def test_graph_uses_junction_ids_and_direction(self):
        city = cities["zurich"]
        points = [
            (-60, 0),
            (-30, 0),
            (0, 0),
            (30, 0),
            (60, 0),
            (0, 50),
            (-10, 20),
            (-10, -20),
        ]
        signs = {
            2: {
                "highway": "crossing",
                "crossing:markings": "zebra",
                "crossing:island": "yes",
            },
            3: {
                "highway": "traffic_signals",
                "crossing": "no",
                "traffic_calming": "choker",
                "traffic_signals:direction": "backward",
            },
            4: {
                "highway": "crossing",
                "crossing": "unmarked",
                "traffic_calming": "table",
            },
        }
        ways = [
            ([1, 2, 3, 4, 5], {"highway": "secondary"}),
            ([6, 3], {"highway": "residential", "oneway": "-1"}),
            # Geometrically crossing at x=-10, with no common node.
            ([7, 8], {"highway": "primary", "bridge": "yes"}),
            ([2, 6], {"highway": "service", "access": "private"}),
            ([1, 6], {"highway": "residential", "access": "private", "width": "4"}),
            (
                [1, 2],
                {"railway": "tram", "gauge": "1435", "electrified": "contact_line"},
            ),
            ([2, 3], {"railway": "tram"}),
            ([3, 4], {"railway": "tram", "tunnel": "yes"}),
            ([4, 5], {"railway": "tram", "layer": "-1"}),
        ]
        with tempfile.TemporaryDirectory() as cache:
            path = Path(cache) / "synthetic.osm.pbf"
            with osmium.SimpleWriter(str(path)) as writer:
                for i, point in enumerate(points, 1):
                    writer.add_node(
                        osmium.osm.mutable.Node(
                            id=i, location=city.inverse(*point), tags=signs.get(i, {})
                        )
                    )
                for i, (refs, tags) in enumerate(ways, 1):
                    writer.add_way(osmium.osm.mutable.Way(id=i, nodes=refs, tags=tags))
            tracks = trams(path, city)
            self.assertEqual([t.gauge for t in tracks], [1.435, 1])
            self.assertEqual([t.contact for t in tracks], [True, False])
            self.assertAlmostEqual(tracks[0].line.length, 30, delta=0.01)
            edges = read(path, city)
            self.assertEqual(read(path, city), edges)
            backdrop = []
            self.assertEqual(read(path, city, background=backdrop), edges)
            self.assertEqual(len(backdrop), 1)
            line, width = backdrop[0]
            self.assertEqual(width, 4)
            np.testing.assert_allclose(line.coords, [points[0], points[5]], atol=0.01)
        self.assertEqual([(e.a, e.b) for e in edges], [(1, 3), (3, 5), (3, 6)])
        left, right, side = edges
        self.assertFalse(left.oneway)
        self.assertTrue(side.oneway)
        self.assertEqual(left.crossing_types, ["zebra"])
        self.assertEqual(left.crossings, [left.points[1]])
        self.assertEqual(left.islands, left.crossings)
        self.assertEqual(side.chokers, [side.points[0]])
        self.assertEqual(right.tables, [right.points[1]])
        self.assertFalse(right.crossings)
        self.assertEqual(right.signals, [side.points[0]])
        self.assertEqual(list(signal_posts(side)), [(side.points[0], 1)])
        self.assertEqual(list(signal_posts(right)), [(side.points[0], -1)])
        self.assertAlmostEqual(side.points[-1][1], 50, delta=0.01)

    def test_background_only_includes_physical_ground_roads(self):
        tags = {"highway": "service", "access": "private"}
        self.assertFalse(background_road(tags))
        tags["surface"] = "asphalt"
        self.assertTrue(background_road(tags))
        self.assertFalse(street(tags))
        for key in ("bridge", "tunnel", "covered", "indoor", "area"):
            self.assertFalse(background_road({**tags, key: "yes"}))

    def test_surface_parking_avoids_travel_lanes_and_crossings(self):
        city = cities["zurich"]
        with tempfile.TemporaryDirectory() as cache:
            path = Path(cache) / "parking.osm.pbf"
            vertices = [(-60, 0), (0, 0), (60, 0)]
            bays = []
            for z in (-6, -10, -1):
                start = len(vertices) + 1
                vertices.extend([(-40, z), (-5, z), (-5, z - 2.4), (-40, z - 2.4)])
                bays.append([start, start + 1, start + 2, start + 3, start])
            with osmium.SimpleWriter(str(path)) as writer:
                for i, pt in enumerate(vertices, 1):
                    tags = (
                        {"highway": "crossing", "crossing": "zebra"} if i == 2 else {}
                    )
                    writer.add_node(
                        osmium.osm.mutable.Node(
                            id=i, location=city.inverse(*pt), tags=tags
                        )
                    )
                writer.add_way(
                    osmium.osm.mutable.Way(
                        id=1,
                        nodes=[1, 2, 3],
                        tags={
                            "highway": "secondary",
                            "parking:right": "lane",
                            "parking:right:orientation": "parallel",
                            "width": "9",
                        },
                    )
                )
                for i, refs in enumerate(bays, 2):
                    tags = {"amenity": "parking", "parking": "street_side"}
                    if i == 3:
                        tags["location"] = "underground"
                    writer.add_way(osmium.osm.mutable.Way(id=i, nodes=refs, tags=tags))
            edges = read(path, city)
            spots = parked(path, city, edges)
            self.assertEqual(spots, parked(path, city, edges))
        self.assertTrue(any(z < -6 for _, z, _ in spots))
        self.assertTrue(any(z > 3 for _, z, _ in spots))
        shapes = []
        for x, z, angle in spots:
            self.assertGreater(z, -10)
            self.assertAlmostEqual(abs(angle), math.pi / 2, delta=0.001)
            self.assertGreater(math.hypot(x, z), 5.5)
            axis = np.array([math.sin(angle), -math.cos(angle)])
            body = footprint(np.array([x, z]), axis, 2.25, 0.9)
            self.assertTrue(body.disjoint(geo.box(-60, -4.5, 60, 2.5)))
            self.assertTrue(all(body.disjoint(other) for other in shapes))
            shapes.append(body)

    def test_clipping_keeps_gaps_and_corner_contacts(self):
        # The way goes through the window, then outside, then back into it.
        points = [(-40, 0), (40, 0), (10, 3), (0, 3), (-10, 3), (-15, 5), (2, 5)]
        runs = list(sections(list(enumerate(points, 1)), set(), 10, count(-1, -1)))
        self.assertEqual(
            runs,
            [
                [(-1, (-10, 0)), (-2, (10, 0))],
                [(3, (10, 3)), (4, (0, 3)), (5, (-10, 3))],
                [(-3, (-10, 5)), (7, (2, 5))],
            ],
        )

    def test_closed_loop_has_two_navigable_ends(self):
        nodes = [(1, (0, 0)), (2, (1, 0)), (3, (1, 1)), (4, (0, 1))]
        a, b = sections([*nodes, nodes[0]], {1}, 10, count(-1, -1))
        self.assertEqual(a, nodes[:3])
        self.assertEqual(b, [*nodes[2:], nodes[0]])
        flags, _ = properties({"highway": "secondary", "junction": "roundabout"})
        self.assertTrue(flags["oneway"])

    def test_lane_tags_follow_reversed_geometry(self):
        info, reverse = properties(
            {
                "highway": "secondary",
                "oneway": "-1",
                "turn:lanes:backward": "left|through",
                "psv:lanes:backward": "designated|yes",
                "lanes:psv": "1",
                "cycleway:left": "lane",
                "cycleway:left:width": "1.7 m",
                "cycleway:left:lane": "exclusive",
                "sidewalk": "right",
                "width": "7,5 m",
            }
        )
        self.assertTrue(reverse)
        self.assertEqual(info["lanes"], 2)
        self.assertEqual(info["width"], 7.5)
        self.assertEqual(info["cycle"], (False, True))
        self.assertEqual(info["cycle_width"], (0.0, 1.7))
        self.assertEqual(info["cycle_solid"], (False, True))
        self.assertEqual(info["sidewalk"], (True, False))
        self.assertEqual(info["bus"], (True, False))
        self.assertEqual(info["turn_lanes"], ("left", "through"))

    def test_explicit_tags_precede_fallbacks(self):
        tags = {
            "highway": "secondary",
            "access": "no",
            "motorcar": "destination",
            "lanes:forward": "2",
            "lanes:backward": "1",
            "lanes:psv:forward": "1",
            "lane_markings": "no",
            "overtaking": "no",
        }
        self.assertTrue(street(tags))
        self.assertFalse(street({**tags, "tunnel": "yes"}))
        info, _ = properties(tags)
        self.assertEqual(info["divider"], "none")
        self.assertEqual(info["bus"], (False, True))
        self.assertEqual(info["lanes"], 3)
        self.assertEqual(info["forward"], 2)
        local, _ = properties({"highway": "residential", "width": "nan"})
        self.assertEqual(local["divider"], "none")
        self.assertGreater(local["width"], 0)

    def test_stop_markings_require_a_reserved_lane_and_a_clear_platform(self):
        city = cities["ljubljana"]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "stops.osm.pbf"
            with osmium.SimpleWriter(str(path)) as writer:
                for i, x in enumerate((-60, 60), 1):
                    writer.add_node(
                        osmium.osm.mutable.Node(id=i, location=city.inverse(x, 0))
                    )
                for i, x, z in [(3, 20, 4), (4, -20, -4), (5, 21, 4.5)]:
                    writer.add_node(
                        osmium.osm.mutable.Node(
                            id=i,
                            location=city.inverse(x, z),
                            tags={"highway": "bus_stop"},
                        )
                    )
                writer.add_way(
                    osmium.osm.mutable.Way(
                        id=1,
                        nodes=[1, 2],
                        tags={
                            "highway": "secondary",
                            "lanes": "2",
                            "lanes:psv": "1",
                            "oneway": "yes",
                        },
                    )
                )
            (edge,) = read(path, city)
        line = geo.LineString(edge.points)
        marks = list(stop_paint(edge, line))
        self.assertEqual(len(marks), 5)
        self.assertTrue(geo.box(4, 0, 25, 3.1).covers(geo.union_all(marks)))
        edge.crossings = [(5, 0)]
        self.assertFalse(list(stop_paint(edge, line)))
        edge.crossings = []
        edge.bus = (False, False)
        self.assertFalse(list(stop_paint(edge, line)))

    def test_french_busways_preserve_explicit_vehicle_lanes(self):
        legacy = {
            "highway": "secondary",
            "lanes": "2",
            "busway": "lane",
            "cycleway": "share_busway",
        }
        info, _ = properties(legacy, "FR")
        self.assertEqual((info["lanes"], info["forward"], info["width"]), (4, 2, 12))
        self.assertEqual(info["divider"], "bus")
        self.assertEqual(info["shared_bus"], (True, True))
        for country, explicit in [
            ("CH", {}),
            ("FR", {"width": "6"}),
            ("FR", {"lanes:forward": "1"}),
            ("FR", {"bus:lanes:forward": "designated"}),
        ]:
            info, _ = properties({**legacy, **explicit}, country)
            self.assertEqual(info["lanes"], 2)

    def test_parallel_parking_needs_space_and_direction(self):
        tags = {"highway": "residential", "parking:both": "lane", "width": "9"}
        info, _ = properties({**tags, "parking:left:orientation": "diagonal"})
        self.assertEqual(info["parking"], (False, True))
        info, _ = properties({**tags, "width": "4.5"})
        self.assertFalse(any(info["parking"]))
        info, _ = properties(
            {**tags, "parking:both": "yes", "parking:both:orientation": "parallel"}
        )
        self.assertTrue(all(info["parking"]))

    def test_separate_bays_need_explicit_width_and_slow_residential_road(self):
        tags = {
            "highway": "residential",
            "width": "10",
            "parking:both": "separate",
            "maxspeed": "30",
        }
        self.assertTrue(properties(tags)[0]["separate_bays"])
        for change in (
            {"width": "9"},
            {"width:carriageway": "10"},
            {"parking:left": "no"},
            {"cycleway": "lane"},
            {"turn:lanes": "left|through"},
            {"lanes": "3"},
            {"maxspeed": "50"},
        ):
            self.assertFalse(properties(tags | change)[0]["separate_bays"])

        city = cities["zurich"]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bays.osm.pbf"
            points = [
                (-60, 0),
                (0, 0),
                (60, 0),
                (-40, -3),
                (-10, -3),
                (-10, -5),
                (-40, -5),
            ]
            with osmium.SimpleWriter(str(path)) as writer:
                for i, pt in enumerate(points, 1):
                    attr = {"highway": "crossing"} if i == 2 else {}
                    writer.add_node(
                        osmium.osm.mutable.Node(
                            id=i, location=city.inverse(*pt), tags=attr
                        )
                    )
                writer.add_way(osmium.osm.mutable.Way(id=1, nodes=[1, 2, 3], tags=tags))
                writer.add_way(
                    osmium.osm.mutable.Way(
                        id=2,
                        nodes=[4, 5, 6, 7, 4],
                        tags={
                            "amenity": "parking",
                            "parking": "lane",
                            "orientation": "parallel",
                        },
                    )
                )
            edges = read(path, city)
            self.assertEqual(edges[0].parking, (True, False))
            places = parked(path, city, edges)
            self.assertGreater(len(places), 2)
            self.assertTrue(all(abs(x) > 7 and -5 < z < -3 for x, z, _ in places))

    def test_directional_signals_displace_crossing_proxies(self):
        edge = SimpleNamespace(
            signals=[(2, 0), (5, 0), (50, 0), (53, 0)],
            signal_directions=[0, -1, 1, 0],
            crossings=[(2, 0), (53, 0)],
            oneway=False,
        )
        self.assertEqual(list(signal_posts(edge)), [((5, 0), -1), ((50, 0), 1)])

    def test_diagonal_row_uses_measured_end_angles(self):
        strip = geo.Polygon([(0, 0), (21, 0), (24, 5), (3, 5)])
        spaces = list(bay_places(strip, "diagonal"))
        self.assertGreater(len(spaces), 2)
        for point, axis in spaces:
            self.assertAlmostEqual(axis[0] / axis[1], 3 / 5)
            self.assertTrue(
                strip.buffer(0.24).covers(footprint(point, axis, 2.25, 0.9))
            )
        self.assertEqual(list(bay_places(geo.box(0, 0, 21, 5), "diagonal")), [])

    def diagonal_road(self, tags=None, side=1, crossing=0, stop=False):
        city = cities["zurich"]
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "parking.osm.pbf"
        points = [
            (-60, 0),
            (crossing, 0),
            (60, 0),
            (-36, side * 0.55),
            (-16, side * 0.55),
            (-12, side * 5.55),
            (-32, side * 5.55),
        ]
        signs = {2: {"highway": "crossing", "traffic_calming": "choker"}}
        if stop:
            signs[7] = {"highway": "bus_stop"}
        street_tags = {"highway": "residential", "width": "9", "maxspeed": "30"}
        area = {"parking": "surface", "orientation": "diagonal"}
        with osmium.SimpleWriter(str(path)) as writer:
            for i, pt in enumerate(points, 1):
                writer.add_node(
                    osmium.osm.mutable.Node(
                        id=i, location=city.inverse(*pt), tags=signs.get(i, {})
                    )
                )
            writer.add_way(
                osmium.osm.mutable.Way(
                    id=1, nodes=[1, 2, 3], tags=street_tags | (tags or {})
                )
            )
            writer.add_way(
                osmium.osm.mutable.Way(id=2, nodes=[4, 5, 6, 7, 4], tags=area)
            )
        return path, city, read(path, city)[0]

    def test_diagonal_bays_leave_two_lanes_and_return_to_the_crossing(self):
        from streets import graph

        for side in [-1, 1]:
            path, city, edge = self.diagonal_road(side=side)
            line = geo.LineString(edge.points)
            self.assertAlmostEqual(line.length, 120, places=1)
            self.assertEqual(edge.chokers, [edge.points[1]])
            roads = SimpleNamespace(
                edges=[edge],
                lines=[line],
                terrain=SimpleNamespace(level=lambda xy: np.zeros(len(xy))),
            )
            *_, xyz, forward, reverse = graph(roads)["edges"][0]
            route = geo.LineString(np.array(xyz).reshape(-1, 3)[:, ::2] / 100)
            self.assertEqual(forward, reverse)
            self.assertGreaterEqual(forward, 117)
            # Exported XY is rounded to centimetres on both axes.
            self.assertLessEqual(
                route.distance(geo.Point(edge.chokers[0])), np.sqrt(2) / 200
            )
            self.assertGreater(route.distance(edge.bay), 2.4)
            spaces = parked(path, city, [edge])
            self.assertGreater(len(spaces), 0)
            for x, z, a in spaces:
                axis = np.array([np.sin(a), -np.cos(a)])
                body = footprint(np.array([x, z]), axis, 2.25, 0.91)
                self.assertTrue(edge.bay.covers(body))
                self.assertGreater(route.distance(body), 2.4)

    def test_diagonal_bays_never_override_width_markings_stops_or_crossings(self):
        for tags in [
            {"width": "7"},
            {"width:carriageway": "9"},
            {"lane_markings": "yes"},
            {"oneway": "yes"},
            {"parking:both": "no"},
            {"parking:both": "separate"},
            {"cycleway": "lane"},
            {"turn:lanes": "left|through"},
            {"maxspeed": "50"},
        ]:
            self.assertIsNone(self.diagonal_road(tags)[2].corridor)
        self.assertIsNone(self.diagonal_road(stop=True)[2].corridor)
        self.assertIsNone(self.diagonal_road(crossing=-8)[2].corridor)

    def test_parking_paint_needs_a_mapped_row_and_measured_separators(self):
        from unittest.mock import Mock, patch

        from city_roads import Roads
        from live import Live
        from ortho_paint import DISTANCE

        # Synthetic white buffer and six stripes on asphalt, in the
        # road-aligned 10 cm aerial frame of diagonal_road().
        x = np.arange(-160, 161) / 10
        y = DISTANCE[:, None]
        across = x - (y - 0.55) * 0.8
        stripes = (
            (y > np.where(across < 0, -0.5, 0.55))
            & (y < 5.55)
            & (abs((across + 12.2) % 3.4 - 1.7) < 0.1)
        )
        rails = (abs(x + 2) < 10) & (abs(abs(y) - 0.5) < 0.08)
        aerial = Mock()
        aerial.crossing.return_value = None
        aerial.patch.return_value = np.where((stripes | rails)[:, :, None], 220, 75)
        with patch.object(Roads, "_grades"):
            for side in [-1, 1]:
                path, city, edge = self.diagonal_road(side=side)
                roads = Roads(city, [edge], None, aerial=aerial)
                self.assertEqual(len(roads.parking_rows[edge.bay]), 5)
                marks = roads.paint["white"]
                self.assertEqual(len(marks), 8)
                # Only the four observed links reach through the door zone.
                middle = geo.LineString([(-40, 0), (-10, 0)])
                self.assertEqual(sum(m.intersects(middle) for m in marks), 4)
                self.assertTrue(all(roads.asphalt[0].covers(m) for m in marks))
                places = parked(path, city, [edge], measured=roads.parking_rows)
                self.assertTrue(places)
                live = Live(city, roads, None)
                for u, v, angle in places:
                    axis = np.array([np.sin(angle), -np.cos(angle)])
                    self.assertGreater(axis[1] * side, 0)
                    body = footprint(np.array([u, v]), axis, 2.25, 0.91)
                    self.assertGreater(body.distance(geo.union_all(marks)), 0.1)
                    self.assertGreater(body.distance(geo.Point(edge.chokers[0])), 7)
                    live.prop("car", u, v, 1)
                self.assertEqual({name for name, _ in live.info}, {"crossing"})

            for opts in [{"crossing": -8}, {"tags": {"parking:both": "separate"}}]:
                _, city, blocked = self.diagonal_road(**opts)
                self.assertFalse(
                    Roads(city, [blocked], None, aerial=aerial).parking_rows
                )
            for mask in [rails, stripes, stripes & (x < -3) | rails]:
                aerial.patch.return_value = np.where(mask[:, :, None], 220, 75)
                self.assertFalse(Roads(city, [edge], None, aerial=aerial).parking_rows)
