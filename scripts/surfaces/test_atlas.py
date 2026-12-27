"""Synthetic z14 ownership, common camera coverage and offline planning."""

import json
import tempfile
import unittest
from dataclasses import replace
from io import StringIO
from pathlib import Path
from unittest.mock import patch

import atlas
import live
import network_extract
import shapely as geo
from check_streets import check_coverage, check_live
from city import TILE, City, cities, select


def box(x, y, w=2, h=2):
    return geo.box(atlas.lon(x), atlas.lat(y + h), atlas.lon(x + w), atlas.lat(y))


def plan(shape):
    return list(atlas.shards("central", "Zürich", "CH", shape))


class AtlasTests(unittest.TestCase):
    def test_urban_coverage_has_one_owner_per_tile_and_keeps_city_links(self):
        for name in ("zurich", "bern", "berlin"):
            group = select(["@" + name])
            self.assertEqual(group[0].id, name)
            tiles = [(x, y) for place in group for x, y, _ in live.tiles(place)]
            self.assertEqual(len(tiles), 36)
            self.assertEqual(len(set(tiles)), len(tiles))
            xs, ys = zip(*tiles)
            self.assertEqual((max(xs) - min(xs), max(ys) - min(ys)), (5, 5))

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "config.json"

    def test_neighbours_share_aprons_but_publish_disjoint_cores(self):
        group = plan(box(8580, 5736, 4, 4))
        self.assertEqual(len(group), 4)
        owners, payloads = {}, {}
        for city in group:
            self.assertEqual(city.radius % TILE, 0)
            x0, y0, x1, y1 = city.core
            live_tiles = []
            for x, y, bounds in live.tiles(city):
                self.assertTrue(x0 <= x < x1 and y0 <= y < y1)
                self.assertLessEqual(max(map(abs, bounds)), city.radius - TILE)
                raw = live.encode(
                    {"coverage": [{"geometry": geo.box(*bounds)}]}, bounds
                )
                key = f"{x},{y}"
                payloads[key] = raw
                live_tiles.append([x, y, key])
            self.assertEqual(len(live_tiles), 4)
            owners[city.id] = {**city.metadata(), "live": live_tiles}
            check_live(owners[city.id], lambda key, ext: payloads[key])
            # All four squares can render the common corner before handoff.
            position = city.project(atlas.lon(8582), atlas.lat(5738))
            self.assertGreaterEqual(city.radius - max(map(abs, position)), TILE)
        self.assertEqual(len(payloads), 16)
        check_coverage(owners)

    def test_group_selector_and_id_round_trip(self):
        group = plan(atlas.area([8.54, 47.38, 8.60, 47.39], None))
        self.assertEqual(len(group), 2)
        self.assertEqual(atlas.write(self.path, iter(group)), 2)
        self.assertEqual(select(["@central"], self.path), group)
        self.assertEqual(select([group[0].id, "@central"], self.path), group)
        self.assertEqual(group[0].core[2], group[1].core[0])
        self.assertEqual(group[0].id, "central-8580-5736")
        with self.assertRaisesRegex(ValueError, "Unknown group"):
            select(["@unlisted"], self.path)
        previous = self.path.read_bytes()
        with self.assertRaisesRegex(ValueError, "No blocks"):
            atlas.write(self.path, [])
        self.assertEqual(self.path.read_bytes(), previous)

    def test_cli_plan_reuses_one_local_snapshot_for_each_member(self):
        source = self.path.parent / "area.osm.pbf"
        source.touch()
        with patch("sys.stdout", new_callable=StringIO) as output:
            with patch(
                "sys.argv",
                [
                    "atlas.py",
                    "--group",
                    "central",
                    "--country",
                    "CH",
                    "--bbox",
                    "8.54",
                    "47.38",
                    "8.60",
                    "47.39",
                    "--out",
                    str(self.path),
                ],
            ):
                atlas.main()
            with (
                patch(
                    "sys.argv",
                    [
                        "network_extract.py",
                        "@central",
                        "--cache",
                        str(self.path.parent),
                        "--config",
                        str(self.path),
                        "--source",
                        f"@central={source}",
                        "--plan",
                    ],
                ),
                patch("network_extract.catalog") as catalog,
                patch("network_extract.extract") as clip,
            ):
                network_extract.main()
            catalog.assert_not_called()
            clip.assert_not_called()
        self.assertEqual(output.getvalue().count(f"{source} (local)"), 2)

    def test_southern_and_northern_hemisphere_use_local_ground_scale(self):
        for north in (60, 0, -34):
            with self.subTest(north=north):
                city = plan(geo.box(18.4, north - 0.001, 18.401, north))[0]
                per_side = next(live.tiles(city))[2]
                width = per_side[2] - per_side[0]
                self.assertGreaterEqual(city.radius - width, TILE)
                self.assertLess(city.radius - width, 2 * TILE)

    def test_feature_collection_holes_and_touching_boundaries_remain_empty(self):
        ring = box(8580, 5736, 6, 6).difference(box(8582, 5738))
        outside = box(8586, 5736)
        features = [
            {"type": "Feature", "geometry": geo.geometry.mapping(g), "properties": {}}
            for g in (ring, outside)
        ]
        self.path.write_text(
            json.dumps({"type": "FeatureCollection", "features": features})
        )
        selected = plan(atlas.area(box(8580, 5736, 6, 6).bounds, self.path))
        self.assertEqual(len(selected), 8)
        self.assertNotIn("central-8582-5738", {p.id for p in selected})
        self.assertEqual(len(plan(atlas.area(None, self.path))), 9)

    def test_legacy_city_unchanged_and_invalid_ownership_rejected(self):
        city = cities["paris"]
        self.assertNotIn("core", city.metadata())
        self.assertNotIn("group", city.metadata())
        self.assertEqual(city, City(**city.metadata()))
        self.assertGreater(len(list(live.tiles(city))), 4)
        (block,) = plan(box(8580, 5736))
        with self.assertRaisesRegex(ValueError, "overlap"):
            replace(block, radius=block.radius - TILE)
        for core in ([0, 0, 0, 1], [1, 2, 4], [0, 2, 3, 1 << 15], [1, 0, 2.5, 3]):
            with self.assertRaisesRegex(ValueError, "core"):
                replace(block, core=core)
        with self.assertRaisesRegex(ValueError, "group"):
            replace(block, group="../bad")
        with self.assertRaisesRegex(ValueError, "WGS84"):
            atlas.area([8, 44, -8, 45], None)
        self.path.write_text(geo.to_geojson(geo.Point(8, 44)))
        with self.assertRaisesRegex(ValueError, "polygon"):
            atlas.area(None, self.path)


if __name__ == "__main__":
    unittest.main()
