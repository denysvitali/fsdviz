"""End-to-end publisher tests with tiny, self-contained synthetic regions."""

import gzip
import json
import struct
import tempfile
import unittest
from dataclasses import asdict
from io import BytesIO
from pathlib import Path
from unittest.mock import patch

import live
import numpy as np
import shapely as geo
import street_search
from check_streets import asset, catalog, check_search
from city import TILE, City
from PIL import Image
from publish_streets import publish
from streets import compact, compressed, encode
from streets import publish as store


def texture(folder, color):
    data = BytesIO()
    Image.new("RGB", (2, 2), color).save(data, "WEBP", lossless=True)
    return store(folder, data.getvalue(), "webp")


def stage(root, slug, lon, version="red"):
    """Four identical flat cells share a binary pack. One road spans a seam."""
    folder = root / slug
    folder.mkdir(parents=True)
    city = City(slug, slug.title(), "CH", 47.37, lon, TILE)
    points = np.array([[0, 0, 0], [TILE, 0, 0], [TILE, 0, TILE], [0, 0, TILE]])
    count, vertices = encode(points[[0, 1, 2, 0, 2, 3]], (128, 0, 128), 3)
    header = compact({"y": 0, "props": [], "meshes": [["asphalt", 6, count, 3]]})
    header += b" " * (-len(header) % 4)
    chunk = compressed(
        struct.pack("<I", len(header)) + header + bytes(33 * 33 * 2) + vertices
    )
    block = [store(folder, chunk), 0, len(chunk)]
    graph = {
        "names": ["Road"],
        "edges": [[0, 1, 0, 0, 600, [-500, 0, -400, 500, 0, -400]]],
        "tiles": {cell: block for cell in ("-1,-1", "0,-1", "-1,0", "0,0")},
    }
    regional = []
    for x, y, bounds in live.tiles(city):
        raw = live.encode({"coverage": [{"geometry": geo.box(*bounds)}]}, bounds)
        regional.append([x, y, store(folder, raw, "zst")])
    place = {
        **asdict(city),
        "tile": TILE,
        "km": 0.01,
        "horizon": 6800,
        "graph": store(folder, compressed(compact(graph))),
        "elevation": store(folder, compressed(bytes(385 * 385 * 2))),
        "photo": texture(folder, version),
        "shade": texture(folder, "white"),
        "live": regional,
    }
    path = root / "index.json"
    data = (
        json.loads(path.read_bytes()) if path.exists() else {"version": 1, "cities": {}}
    )
    data["cities"][slug] = place
    path.write_bytes(compact(data))
    return place


class PublisherTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.a, self.b, self.out = (Path(root.name) / d for d in ("a", "b", "out"))
        self.old = stage(self.a, "alpha", 8.54)
        stage(self.a, "beta", 8.60)
        self.new = stage(self.b, "alpha", 8.54, "blue")

    def test_latest_wins_in_first_seen_order_without_unreferenced_files(self):
        store(self.b / "alpha", b"stale artifact")
        publish([self.a, self.b], self.out)
        cities = catalog(self.out)
        self.assertEqual(list(cities), ["alpha", "beta"])
        self.assertEqual(cities["alpha"], self.new)
        files = list((self.out / "alpha").iterdir())
        self.assertEqual(len(files), 6)  # graph, elevation, pack, photo, shade and MVT
        self.assertFalse(any(f.samefile(self.b / "alpha" / f.name) for f in files))

    def test_explicit_order_hardlink_and_incremental_update(self):
        publish([self.a], self.out, ["beta", "alpha"], hardlink=True)
        photo = Path("alpha") / f"{self.old['photo']}.webp"
        self.assertTrue((self.out / photo).samefile(self.a / photo))
        publish([self.out, self.b], self.out)
        self.assertEqual(list(catalog(self.out)), ["beta", "alpha"])
        self.assertEqual(catalog(self.out)["alpha"], self.new)
        self.assertTrue((self.out / photo).is_file())

    def test_search_regenerates_for_the_published_group_only(self):
        cities = catalog(self.a)
        for item in cities.values():
            item["group"] = "alpha"
        index = self.a / "index.json"
        index.write_bytes(compact({"version": 1, "cities": cities}))
        published = publish([self.a], self.out, ["beta", "alpha"])
        self.assertNotIn("search", published["beta"])
        check_search(published, self.out)
        key = published["alpha"]["search"]
        rows = json.loads(gzip.decompress(asset(self.out / "alpha", key)))
        self.assertEqual(
            rows,
            [["Road", "alpha", 0, -400, 900], ["Road", "beta", 0, -400, 900]],
        )
        # A changed graph in the second block updates the first block's index.
        folder = self.a / "beta"
        graph = json.loads(gzip.decompress(asset(folder, cities["beta"]["graph"])))
        graph["names"][0] = "Auguststraße"
        cities["beta"]["graph"] = store(folder, compressed(compact(graph)))
        index.write_bytes(compact({"version": 1, "cities": {"beta": cities["beta"]}}))
        changed = publish([self.out, self.a], self.out)
        check_search(changed, self.out)
        self.assertNotEqual(key, changed["alpha"]["search"])
        changed["alpha"]["search"] = key
        with self.assertRaisesRegex(ValueError, "Inconsistent street search"):
            check_search(changed, self.out)
        self.assertNotIn("search", publish([self.out], self.out, ["alpha"])["alpha"])

    def test_search_ignores_apron_roads_and_prefers_through_streets(self):
        city = City(
            "alpha", "Alpha", "CH", 47.37, 8.54, 4096, [8580, 5736, 8582, 5738], "alpha"
        )
        left, top, right, bottom = city.core_bounds() * 100
        x, z = round((left + right) / 2), round((top + bottom) / 2)

        def edge(name, a, b, service=0):
            return [0, 1, 1, name, 500, [a, 0, z, b, 0, z], 0, 0, 1, service]

        graph = {
            "names": ["Auguststraße", "Apron", ""],
            "edges": [
                edge(0, x - 2000, x + 2000, 1),
                edge(0, x + 500, x - 500),
                edge(1, round(left) - 200, round(left) - 100),
                edge(2, x - 600, x + 600),
            ],
        }
        self.assertEqual(
            street_search.positions(city.metadata(), graph),
            [["Auguststraße", "alpha", x, z, 2700]],
        )

    def test_vector_mirror_omits_explorer_files_and_uninstalled_ride_endpoints(self):
        self.new["rides"] = [{"to": "beta"}]
        (self.b / "index.json").write_bytes(
            compact({"version": 1, "cities": {"alpha": self.new}})
        )
        # A source prepared with just its vector data can still be installed.
        for path in (self.b / "alpha").glob("*.bin"):
            path.unlink()
        store(self.b / "alpha", b"unreferenced", "zst")
        publish([self.b], self.out, hardlink=True, vectors_only=True)
        index = json.loads((self.out / "index.json").read_bytes())
        self.assertEqual(
            index,
            {
                "version": 1,
                "cities": {"alpha": {"id": "alpha", "live": self.new["live"]}},
            },
        )
        files = {f.name for f in (self.out / "alpha").iterdir()}
        self.assertEqual(files, {f"{key}.zst" for _, _, key in self.new["live"]})
        for name in files:
            self.assertTrue(
                (self.out / "alpha" / name).samefile(self.b / "alpha" / name)
            )
        publish([self.a, self.out], self.out, vectors_only=True)
        self.assertEqual(list(catalog(self.out)), ["alpha", "beta"])
        for file in (self.out / "beta").iterdir():
            self.assertFalse(file.samefile(self.a / "beta" / file.name))
        with self.assertRaisesRegex(ValueError, "vectors-only"):
            publish([self.out], self.b)

    def test_vector_mirror_never_downgrades_a_complete_release(self):
        publish([self.a], self.out)
        before = (self.out / "index.json").read_bytes()
        with self.assertRaisesRegex(ValueError, "separate output"):
            publish([self.out], self.out, vectors_only=True)
        self.assertEqual((self.out / "index.json").read_bytes(), before)

    def test_vector_export_respects_the_native_file_limits(self):
        with (
            patch("publish_streets.MAX_VECTOR_INDEX", 20),
            self.assertRaisesRegex(ValueError, "Oversized vector index"),
        ):
            publish([self.b], self.out, vectors_only=True)
        self.assertFalse(self.out.exists())
        directory = self.out / "alpha"
        directory.mkdir(parents=True)
        name = f"{self.new['live'][0][2]}.zst"
        (directory / name).symlink_to(self.b / "alpha" / name)
        with self.assertRaisesRegex(ValueError, "symbolic link"):
            publish([self.b], self.out, vectors_only=True)
        self.assertFalse((self.out / "index.json").exists())

    def test_invalid_vector_update_cannot_replace_installed_tiles(self):
        publish([self.a], self.out, ["beta"], vectors_only=True)
        index = self.out / "index.json"
        before = index.read_bytes()
        key = self.new["live"][0][2]
        tile = self.b / "alpha" / f"{key}.zst"
        tile.write_bytes(b"partial")
        for reason in ["Corrupt", "Oversized"]:
            if reason == "Oversized":
                with tile.open("wb") as f:
                    f.truncate((4 << 20) + 1)
            with self.assertRaisesRegex(ValueError, reason):
                publish([self.out, self.b], self.out, vectors_only=True)
            self.assertEqual(index.read_bytes(), before)
            self.assertFalse((self.out / "alpha").exists())

    def test_vector_export_checks_original_ownership_before_stripping_metadata(self):
        self.new["live"] = []
        (self.b / "index.json").write_bytes(
            compact({"version": 1, "cities": {"alpha": self.new}})
        )
        with self.assertRaisesRegex(ValueError, "Missing regional tiles"):
            publish([self.b], self.out, vectors_only=True)

    def test_corrupt_update_leaves_running_catalog_and_files_intact(self):
        publish([self.a], self.out, ["alpha"])
        index = self.out / "index.json"
        before = index.read_bytes()
        (self.b / "alpha" / f"{self.new['shade']}.webp").write_bytes(b"bad")
        with self.assertRaisesRegex(ValueError, "Corrupt"):
            publish([self.a, self.b], self.out, ["beta", "alpha"])
        self.assertEqual(index.read_bytes(), before)
        self.assertFalse((self.out / "beta").exists())

    def test_coverage_checked_only_for_the_release(self):
        stage(self.b, "overlap", 8.60)
        with self.assertRaisesRegex(ValueError, "Overlapping z14"):
            publish([self.a, self.b], self.out)
        for bad in (["unknown"], ["alpha", "alpha"], []):
            with self.assertRaises(ValueError):
                publish([self.a], self.out, bad)
        self.assertFalse((self.out / "index.json").exists())
        publish([self.a, self.b], self.out, ["overlap"])
        self.assertEqual(list(catalog(self.out)), ["overlap"])

    def test_correctly_hashed_regional_data_still_needs_coverage(self):
        bounds = (0, 0, 10, 10)
        bad = live.encode({"road": [{"geometry": geo.box(*bounds)}]}, bounds)
        self.new["live"][0][2] = store(self.b / "alpha", bad, "zst")
        (self.b / "index.json").write_bytes(
            compact({"version": 1, "cities": {"alpha": self.new}})
        )
        with self.assertRaisesRegex(ValueError, "Missing regional coverage"):
            publish([self.b], self.out)
        with self.assertRaisesRegex(ValueError, "Missing regional coverage"):
            publish([self.b], self.out, vectors_only=True)
        self.assertFalse((self.out / "index.json").exists())

    def test_illustrative_parking_never_reaches_the_car_renderer(self):
        bounds = (0, 0, 10, 10)
        layers = {
            "coverage": [{"geometry": geo.box(*bounds)}],
            "car": [{"geometry": geo.Point(5, 5)}],
        }
        self.new["live"][0][2] = store(
            self.b / "alpha", live.encode(layers, bounds), "zst"
        )
        (self.b / "index.json").write_bytes(
            compact({"version": 1, "cities": {"alpha": self.new}})
        )
        with self.assertRaisesRegex(ValueError, "Simulated cars"):
            publish([self.b], self.out)
        self.assertFalse((self.out / "index.json").exists())
