import gzip
import unittest
from collections import defaultdict
from types import SimpleNamespace

import bridge_decks
import numpy as np
import shapely as geo
from check_streets import decode, support
from city import cities
from city_context import Context, area_kind, tree_exclusion
from city_roads import Roads
from city_terrain import Terrain
from live import Live
from network import Edge, properties
from streets import cell, graph
from traction import Track


def edge(way, a, b, bridge=False):
    meta, _ = properties(
        {
            "highway": "primary",
            "lanes": "2",
            "sidewalk": "no",
            "bridge": "yes" if bridge else "no",
        }
    )
    return Edge(
        a=way * 2,
        b=way * 2 + 1,
        way=way,
        points=[a, b],
        crossings=[],
        islands=[],
        tables=[],
        chokers=[],
        signals=[],
        signal_directions=[],
        crossing_types=[],
        **meta,
    )


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.city = cities["como"]
        self.terrain = Terrain.__new__(Terrain)
        self.terrain.radius, self.terrain.step = 256, 4
        self.terrain.grid = np.full((129, 129), 18, dtype=np.float32)
        self.terrain.grid[:, 54:75] = 0
        self.edges = [
            edge(1, (-80, 0), (80, 0), True),
            edge(2, (0, -80), (0, 80)),
            edge(3, (-110, 0), (-80, 0)),
        ]

    def test_graph_and_paint_follow_each_road_but_live_only_gets_lower_surface(self):
        roads = Roads(self.city, self.edges, self.terrain)
        self.assertEqual(list(roads.decks), [0])
        top, lower, approach = graph(roads, shared=True)["edges"]
        self.assertEqual(top[5][1], approach[5][-2])
        np.testing.assert_allclose(top[5][1::3], 1800, atol=1)
        np.testing.assert_allclose(lower[5][1::3], 0, atol=1)

        live = Live(self.city, roads, None)
        layers = defaultdict(list)
        roads.emit(
            (-90, -70, 70, 70),
            lambda k, v: layers[k].append(v),
            lambda *args: None,
            live=live,
        )
        stripes = np.concatenate(layers["white"])
        near = stripes[np.abs(stripes[:, 0]) < 12]
        self.assertGreater(near[:, 1].max(), 18)
        self.assertLess(near[:, 1].min(), 0.03)
        for name in ("road", "white"):
            area = geo.union_all(live.shapes[name])
            self.assertTrue(area.intersects(geo.box(-1, -12, 1, 12)))
            self.assertFalse(area.intersects(geo.box(10, -2, 30, 2)))
        # A rounded road cap must not leave a kerb across a bridge entrance.
        walls = np.concatenate(layers["stone"])
        self.assertFalse(((abs(walls[:, 0] + 80) < 7) & (abs(walls[:, 2]) < 2)).any())

    def test_trees_clear_the_upper_deck_in_cells_shadows_and_car_tiles(self):
        roads = Roads(self.city, self.edges, self.terrain)
        scene = Context(
            [],
            defaultdict(
                list,
                point=[
                    ((20, 1), "tree", 1, "25"),  # Above the lower road.
                    ((30, 14), "tree", 2, "7"),
                    ((4.7, 1), "tree", 3, "9"),  # With a tree grate.
                ],
            ),
        )
        live = Live(self.city, roads, scene)
        shadows = []
        light = SimpleNamespace(prop=lambda *args: shadows.append(args))
        mask = tree_exclusion(roads.decks)
        self.assertTrue(mask.intersects(geo.Point(20, 1)))
        self.assertIsNone(tree_exclusion({}))
        data = cell(0, 0, roads, scene, light, {}, live, mask)
        _, _, props = decode(gzip.decompress(data), (12800, 12800))
        self.assertEqual(
            [(x, z) for k, x, _, z, *_ in props if k == "tree"], [(3000, 1400)]
        )
        self.assertNotIn("grate", [p[0] for p in props])
        self.assertEqual(
            [(x, z) for k, x, _, z, *_ in shadows if k == "tree"], [(30, 14)]
        )
        self.assertEqual(
            [(p.x, p.y) for p, (k, _) in zip(live.points, live.info) if k == "tree"],
            [(30, 14)],
        )

    def test_unclear_elevation_or_tram_stays_on_the_ground_fit(self):
        lines = np.array([geo.LineString(e.points) for e in self.edges])
        for tracks, gap in [([lines[0]], 18), ([], 3)]:
            self.terrain.grid[:, 54:75] = 18 - gap
            self.assertFalse(
                bridge_decks.elevated(
                    self.edges, lines, self.terrain, geo.STRtree(tracks)
                )
            )

    def test_trams_share_a_continuous_road_slab_and_parapets_stay_on_the_sides(self):
        self.terrain.grid.fill(12)
        layers = defaultdict(list)
        layers[area_kind({"man_made": "bridge"})].append(geo.box(-50, -15, 50, 15))
        layers["water"].append(geo.box(-52, -100, 52, 100))
        scenery = Context([], layers)
        edges = [edge(i, (-50, z), (50, z), True) for i, z in enumerate((-6, 6))]
        tracks = [
            Track(geo.LineString([(-50, z), (50, z)]), 1, True, on_bridge)
            for z, on_bridge in [(-1.4, True), (1.4, True), (12, False)]
        ]
        roads = Roads(self.city, edges, self.terrain, tracks)
        roads.add_background([], scenery)
        live = Live(self.city, roads, scenery)
        props = []
        for x in (-60, 0):
            bounds = (x, -30, x + 60, 30)
            asphalt = roads.emit(bounds, lambda *_: None, lambda *_: None, live=live)
            scenery.boundaries(
                bounds,
                geo.box(*bounds),
                asphalt,
                self.terrain.level,
                lambda *p: props.append(p),
            )
        road = geo.union_all(live.shapes["road"])
        self.assertTrue(road.covers(geo.box(-49, -8, 49, 8)))
        self.assertFalse(road.intersects(tracks[2].line))
        self.assertTrue(geo.union_all(live.shapes["walk"]).covers(tracks[2].line))
        self.assertGreater(len(props), 90)
        self.assertEqual(len(set(props)), len(props))
        for kind, x, y, z, angle, size in props:
            self.assertEqual((kind, abs(z)), ("rail", 15))
            self.assertAlmostEqual(y, 12.13, places=5)
            self.assertLess(abs(x), 50)
            self.assertAlmostEqual(abs(angle), np.pi / 2)
            self.assertLessEqual(size, 1)

    def test_slab_over_a_lower_street_does_not_fill_the_underpass(self):
        layers = defaultdict(list)
        layers["span"].append(geo.box(-80, -6, 80, 6))
        layers["water"].append(geo.box(10, -100, 25, 100))
        scenery = Context([], layers)
        roads = Roads(self.city, self.edges, self.terrain)
        roads.add_background([], scenery)
        self.assertEqual(list(roads.decks), [0])
        self.assertFalse(len(roads.spans))
        self.assertFalse(len(scenery.barriers["parapet"]))

    def test_paint_check_resolves_both_planes_without_interpolating_between(self):
        upper = np.array([[0, 18, 0], [10, 18, 0], [10, 18, 10]], dtype=float)
        triangles = np.stack((upper, upper - [0, 18, 0]))
        tree = geo.STRtree(geo.polygons(triangles[:, :, ::2]))
        points = np.array([[8, 4], [7, 2], [6, 3]])
        expected = np.array([18, 0, 8])
        np.testing.assert_equal(support(triangles, tree, points, expected), [18, 0, 0])
        np.testing.assert_equal(support(triangles, tree, points), [0, 0, 0])


if __name__ == "__main__":
    unittest.main()
