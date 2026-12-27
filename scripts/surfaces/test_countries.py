import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import shapely as geo
from check_streets import check_graph
from city import City, select
from city_roads import Roads
from countries import Countries
from live import Live, tiles
from network import connected
from test_crossings import street


class BorderTests(unittest.TestCase):
    def test_two_shores_have_disjoint_owned_tiles(self):
        places = select(["@lugano", "@como"])
        codes = {p.country for p in places}
        self.assertEqual(codes, {"CH", "IT"})
        addresses = [(x, y) for c in places for x, y, _ in tiles(c)]
        self.assertEqual(len(addresses), len(set(addresses)))
        self.assertIn("lugano", [p.id for p in places])
        self.assertIn("como", [p.id for p in places])

    def test_a_transit_road_may_rejoin_in_the_next_scene(self):
        def segment(i, x, y):
            return SimpleNamespace(a=i, b=i + 1, points=[(x, y), (x + 15, y)])

        edges = [
            segment(0, 10, 3),
            segment(1, 25, 3),
            segment(5, 85, 7),
            segment(9, 20, 55),
        ]
        self.assertEqual(connected(edges), edges[:2])
        self.assertEqual(connected(edges, 100), edges[:3])
        data = {
            "names": ["Main"],
            "edges": [
                [
                    e.a,
                    e.b,
                    0,
                    0,
                    600,
                    [v for x, z in e.points for v in (100 * x, 0, 100 * z)],
                ]
                for e in edges[:3]
            ],
        }
        check_graph(data, 25600, 100)
        with self.assertRaisesRegex(ValueError, "Disconnected"):
            check_graph(data, 25600)

    def test_short_road_crosses_the_owned_core_but_stays_in_the_apron(self):
        main = SimpleNamespace(a=1, b=2, points=[(-30, 0), (30, 0)])
        spur = SimpleNamespace(a=3, b=4, points=[(44, 5), (58, 5)])
        isolated = SimpleNamespace(a=5, b=6, points=[(10, 8), (12, 8)])
        core = (-50, -50, 50, 50)
        edges = [main, spur, isolated]
        self.assertEqual(connected(edges, 100), [main])
        self.assertEqual(connected(edges, 100, core), [main, spur])
        data = {
            "names": ["Main"],
            "edges": [
                [1, 2, 0, 0, 600, [-3000, 0, 0, 3000, 0, 0]],
                [3, 4, 0, 0, 600, [4400, 0, 500, 5800, 0, 500]],
            ],
        }
        check_graph(data, 25600, 100, core)
        with self.assertRaisesRegex(ValueError, "Disconnected"):
            check_graph(data, 25600, 100)
        data["edges"].append([5, 6, 0, 0, 600, [1000, 0, 800, 1200, 0, 800]])
        with self.assertRaisesRegex(ValueError, "Disconnected"):
            check_graph(data, 25600, 100, core)

    def test_an_enclave_changes_road_paint_and_car_crossing_at_the_same_point(self):
        city = City("border", "Border", "CH", 46, 9)
        outside = geo.box(-100, -100, 100, 100)
        inside = geo.box(5, -10, 25, 10)

        def feature(country, polygon):
            return {
                "type": "Feature",
                "properties": {"country": country},
                "geometry": geo.geometry.mapping(
                    geo.transform(
                        polygon, lambda xy: np.column_stack(city.inverse(*xy.T))
                    )
                ),
            }

        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "countries.geojson"
            file.write_text(
                json.dumps(
                    {
                        "features": [
                            feature("CH", outside - inside),
                            feature("IT", inside),
                        ]
                    }
                )
            )
            countries = Countries(city, folder)
        self.assertEqual(countries.at((15, 0)), "IT")
        self.assertEqual(countries.at((35, 0)), "CH")
        edge = street(width="7")
        edge.a, edge.b, edge.bay = 1, 2, None
        edge.crossings = [(15, 0), (40, 0)]
        edge.crossing_types = ["zebra", "zebra"]
        edge.chokers = edge.islands = edge.signal_directions = []
        with patch.object(Roads, "_grades"):
            roads = Roads(city, [edge], None, countries=countries)
        self.assertEqual(
            [props["yellow"] for _, props in Live(city, roads, None).info],
            [False, True],
        )
        self.assertAlmostEqual(geo.union_all(roads.paint["cross"]).centroid.x, 40)
        self.assertAlmostEqual(
            geo.union_all(roads.paint["foreign_cross"]).centroid.x, 15
        )
