"""Check the corridor selection without downloading country extracts."""
import runpy
import unittest
from pathlib import Path
from types import SimpleNamespace

audit = runpy.run_path(str(Path(__file__).with_name("maps-highways.py")))


def motorway(*nodes, **tags):
    return {"highway": "motorway", **tags}, nodes


class Motorways(unittest.TestCase):
    def test_membership_survives_a_renumbered_way_and_stops_at_a_foreign_route(self):
        def route(ref, network, ways):
            return SimpleNamespace(
                tags=dict(type="route", route="road", ref=ref, network=network),
                members=[SimpleNamespace(type="w", ref=i) for i in ways],
            )

        refs = audit["references"]("A 1;A2")
        roads = {
            1: motorway(1, 2, ref="A 1;A2"),
            2: motorway(2, 3, ref="A9"),
            3: motorway(5, 6, ref="A2"),
            4: motorway(6, 7, ref="A2"),
        }
        routes = [route("A1", "motorway", [2]), route("A2", "AT:A-road", [3, 4]), route("A2", "CH:motorway", [4])]
        local, foreign = audit["memberships"](routes, refs, "CH")
        self.assertEqual(audit["mainlines"](roads, refs, local, foreign),
                         {1: {"A1", "A2"}, 2: {"A1"}, 4: {"A2"}})

    def test_only_an_unambiguous_gap_can_inherit_the_number(self):
        roads = {
            1: motorway(1, 2, ref="A1"), 2: motorway(2, 3, tunnel="yes"),
            3: motorway(4, 3, oneway="-1", bridge="yes"), 4: motorway(4, 5, ref="A1"),
            5: ({"highway": "motorway_link"}, [3, 7]),
        }

        def selected():
            return set(audit["mainlines"](roads, {"A1", "A2"}, {}, {}))

        self.assertEqual(selected(), {1, 2, 3, 4})
        roads[6] = motorway(3, 8)
        self.assertEqual(selected(), {1, 4})
        del roads[6]
        roads[4] = motorway(5, 4, ref="A1")
        self.assertEqual(selected(), {1, 4})
        roads[4] = motorway(4, 5, ref="A2")
        self.assertEqual(selected(), {1, 4})
        roads[4] = motorway(4, 5, ref="A1var")
        self.assertEqual(selected(), {1})

    def test_a_long_tunnel_clips_even_the_corner_of_a_unit(self):
        a, b = (8590.2, 5740.1), (8592.1, 5741.1)
        units = list(audit["crossed"](a, b))
        self.assertEqual(units, [(8590, 5740), (8591, 5740), (8591, 5741), (8592, 5741)])
        self.assertEqual(units, list(reversed(list(audit["crossed"](b, a)))))


if __name__ == "__main__":
    unittest.main()
