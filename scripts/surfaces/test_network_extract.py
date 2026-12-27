"""Offline checks of multi-region source planning, downloads and clipping."""

import json
import shutil
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import MagicMock, patch

import atlas
import network_extract as extract
import osmium
import requests
import shapely as geo
from city import cities


class ExtractTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name)
        self.place = cities["zurich"]
        self.outer = replace(self.place, id="zurich-north", lat=self.place.lat + 0.1)

    def pbf(self, filename="source.osm.pbf", broken=False):
        path = self.folder / filename
        header = osmium.io.Header()
        header.add_box(osmium.osm.Box(*self.place.bounds(1200)))
        with osmium.SimpleWriter(str(path), header=header) as writer:
            for ident, dx in [(1, 0), (12_000_000_001, 0.001)]:
                writer.add_node(
                    osmium.osm.mutable.Node(
                        id=ident, location=(self.place.lon + dx, self.place.lat)
                    )
                )
            writer.add_way(
                osmium.osm.mutable.Way(
                    id=1, nodes=[1, 12_000_000_001], tags={"highway": "residential"}
                )
            )
            if broken:
                writer.add_way(osmium.osm.mutable.Way(id=2, nodes=[1, 5]))
        return path

    def test_full_apron_and_holes_determine_which_source_covers_the_batch(self):
        def feature(key, shape, **attributes):
            return {
                "properties": {
                    "id": key,
                    "urls": {"pbf": extract.GEOFABRIK + key + ".osm.pbf"},
                    **attributes,
                },
                "geometry": geo.geometry.mapping(shape),
            }

        country = geo.box(*self.place.bounds(20000))
        small = geo.box(*self.place.bounds(900))
        hole = geo.Point(*self.place.inverse(2200, 0)).buffer(0.0003)
        features = [
            feature("country", country, **{"iso3166-1:alpha2": ["CH"]}),
            feature("district", small, parent="country"),
            feature("incomplete", small.difference(hole), parent="district"),
            feature("short", geo.box(*self.place.bounds()), parent="district"),
        ]
        (self.folder / "index-v1.json").write_text(json.dumps({"features": features}))
        (self.folder / "cities.csv").write_text("# none\n")

        def names(*places):
            return [path.name for _, path, _ in extract.plan(self.folder, places, {})]

        self.assertEqual(names(self.place), ["district.osm.pbf"])
        self.assertEqual(names(self.place, self.outer), ["country.osm.pbf"] * 2)
        (self.folder / "country.osm.pbf").touch()
        self.assertEqual(names(self.place), ["country.osm.pbf"])
        with self.assertRaisesRegex(ValueError, "no single|No single"):
            names(replace(self.place, lat=self.place.lat + 1))

    def test_city_extract_and_local_precedence(self):
        regions = list(
            extract.bbbike(b"Zuerich:::de:CH:eu:8.29 47.13 8.87 47.58:1::\n", {"CH"})
        )
        self.assertTrue(regions[0].shape.covers(geo.box(*self.place.bounds(512))))
        self.assertTrue(regions[0].url.endswith("/Zuerich/Zuerich.osm.pbf"))
        places = [self.place, self.outer]
        local = self.pbf()
        narrower = self.pbf("district.osm.pbf")
        paths = extract.overrides(places, [f"zurich={narrower}", f"CH={local}"])
        with patch("network_extract.requests.get") as get:
            rows = list(extract.plan(self.folder, places, paths))
            self.assertEqual(
                rows, [(self.place, narrower, None), (self.outer, local, None)]
            )
            get.assert_not_called()
        with self.assertRaisesRegex(ValueError, "selector"):
            extract.overrides(places, [f"unknown={local}"])

    def test_large_node_ids_and_missing_references_on_non_road_ways(self):
        source = self.pbf()
        extract.check_ways(source, self.place)
        with self.assertRaisesRegex(ValueError, "Incomplete ways"):
            extract.check_ways(self.pbf("broken.osm.pbf", broken=True), self.place)
        with self.assertRaisesRegex(ValueError, "cover"):
            extract.verify(source, self.outer)
        with self.assertRaisesRegex(ValueError, "No local highways"):
            extract.check_ways(source, self.outer)

    def test_group_override_only_applies_to_selected_group(self):
        a = replace(self.place, id="west", group="central")
        b = replace(self.place, id="east", group="central")
        first = self.pbf()
        second = self.pbf("town.osm.pbf")
        third = self.pbf("override.osm.pbf")
        local = extract.overrides(
            [a, b, self.outer], [f"east={third}", f"@central={second}", f"CH={first}"]
        )
        self.assertEqual(local, {"west": second, "east": third, self.outer.id: first})
        with self.assertRaisesRegex(ValueError, "selector"):
            extract.overrides([self.outer], [f"@central={second}"])

    def test_block_is_built_only_once_and_final_cache_survives_batch_changes(self):
        places = list(
            atlas.shards("central", "Central", "CH", geo.box(8.54, 47.36, 8.60, 47.39))
        )
        self.assertEqual(len(places), 4)
        path = self.folder / "region.osm.pbf"
        jobs = [(p, path, None) for p in places]
        self.assertFalse(extract.blocks(jobs[:3]))
        self.assertFalse(
            extract.blocks(jobs[:3] + [(places[-1], self.folder / "other", None)])
        )
        blocks = extract.blocks(jobs)
        block = blocks[places[0].id]
        header = osmium.io.Header()
        header.add_box(osmium.osm.Box(*block.bounds(1000)))
        with osmium.SimpleWriter(str(path), header=header) as writer:
            for i, p in enumerate(places, 1):
                for n in (0, 1):
                    writer.add_node(
                        osmium.osm.mutable.Node(
                            id=i * 2 + n, location=(p.lon + 0.0001 * n, p.lat)
                        )
                    )
            for i in range(1, 5):
                writer.add_way(
                    osmium.osm.mutable.Way(
                        id=i, nodes=[i * 2, i * 2 + 1], tags={"highway": "residential"}
                    )
                )

        def convert(args, **kwargs):
            shutil.copyfile(args[1], args[-1].removeprefix("-o="))

        def clip(place):
            return extract.extract(self.folder, place, path, 32, blocks[place.id])

        with patch("network_extract.subprocess.run", side_effect=convert) as convert:
            for p in places:
                clip(p)
            self.assertEqual(convert.call_count, 5)
            inputs = [call.args[0][1] for call in convert.call_args_list]
            self.assertEqual(inputs.count(path), 1)
            self.assertEqual(len(set(inputs[1:])), 1)
            result = extract.extract(self.folder, places[0], path, 32)
            self.assertEqual(convert.call_count, 5)
            result.unlink()
            clip(places[0])
            self.assertEqual(convert.call_count, 6)
            path.touch()
            clip(places[0])
            self.assertEqual(convert.call_count, 8)

    def test_extract_reuses_only_unchanged_source_shape_and_output(self):
        source = self.pbf()

        def convert(args, **kwargs):
            self.assertIn("--complete-multipolygons", args)
            self.assertIn("--hash-memory=128", args)
            shutil.copyfile(args[1], args[-1].removeprefix("-o="))

        def run(place):
            return extract.extract(self.folder, place, source, memory=128)

        with patch("network_extract.subprocess.run", side_effect=convert) as clip:
            result = run(self.place)
            run(self.place)
            self.assertEqual(clip.call_count, 1)
            result.write_bytes(b"truncated")
            run(self.place)
            smaller = replace(self.place, radius=1024)
            run(smaller)
            source.touch()
            run(smaller)
            self.assertEqual(clip.call_count, 4)
            original = result.read_bytes()
            self.pbf("broken.osm.pbf", broken=True).replace(source)
            with self.assertRaisesRegex(ValueError, "Incomplete ways"):
                run(smaller)
            self.assertEqual(result.read_bytes(), original)

    @patch("network_extract.requests.get")
    def test_interrupted_transfer_resumes_then_pins_and_refreshes(self, get):
        body = self.pbf().read_bytes()
        path = self.folder / "region.osm.pbf"
        url = extract.GEOFABRIK + "region.osm.pbf"

        def response(status, stream, **headers):
            result = MagicMock(status_code=status, url=url, headers=headers)
            result.__enter__.return_value = result
            result.iter_content.return_value = stream
            return result

        def partial():
            yield body[:100]
            raise requests.ConnectionError()

        get.side_effect = [
            response(200, partial(), ETag="v1"),
            response(
                206,
                [body[100:]],
                ETag="v1",
                **{"Content-Range": f"bytes 100-{len(body) - 1}/{len(body)}"},
            ),
            response(304, []),
            response(200, [b"partial"], ETag="v2", **{"Content-Length": "200"}),
            response(200, [body], ETag="v3"),
        ]
        with self.assertRaises(requests.ConnectionError):
            extract.fetch(path, url, self.place)
        self.assertFalse(path.exists())
        extract.fetch(path, url, self.place)
        self.assertEqual(get.call_args.kwargs["headers"]["Range"], "bytes=100-")
        self.assertEqual(get.call_args.kwargs["headers"]["If-Range"], "v1")
        self.assertEqual(path.read_bytes(), body)
        extract.fetch(path, url, self.place)
        self.assertEqual(get.call_count, 2)
        extract.fetch(path, url, self.place, refresh=True)
        self.assertEqual(get.call_args.kwargs["headers"]["If-None-Match"], "v1")
        with self.assertRaisesRegex(ValueError, "Incomplete PBF"):
            extract.fetch(path, url, self.place, refresh=True)
        self.assertEqual(path.read_bytes(), body)
        extract.fetch(path, url, self.place, refresh=True)
        self.assertEqual(path.read_bytes(), body)


if __name__ == "__main__":
    unittest.main()
