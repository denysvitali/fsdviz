import json
import tempfile
import unittest
from pathlib import Path

from build import TO_MERCATOR, bounds, encode, geo, mvt, osm_kind, publish, tiles


class SurfaceTests(unittest.TestCase):
    def test_ground_only(self):
        self.assertEqual(osm_kind({"area:highway": "primary_link"}), "road")
        self.assertEqual(osm_kind({"area:highway": "footway"}), "walk")
        for extra in [{"layer": "-1"}, {"bridge": "yes"}, {"tunnel": "yes"}]:
            self.assertIsNone(osm_kind({"area:highway": "primary", **extra}))
        self.assertIsNone(osm_kind({"highway": "residential"}))

    def test_seam_hole_and_duplicate_windows(self):
        key = next(tiles(TO_MERCATOR.transform_bounds(8.54, 47.37, 8.541, 47.371)))
        _, y, x, _ = bounds(*key)
        road = geo.box(x - 100, y + 10, x + 100, y + 30) - geo.box(
            x - 50, y + 15, x - 45, y + 25
        )
        feature = ("road", road)
        left = encode(key, [feature])
        self.assertEqual(left, encode(key, [feature, feature]))
        right = encode((key[0] + 1, key[1]), [feature])

        def rings(data):
            return mvt.decode(data)["road"]["features"][0]["geometry"]["coordinates"]

        self.assertEqual(len(rings(left)), 2)
        a = {v for u, v in rings(left)[0] if u == 32768}
        b = {v for u, v in rings(right)[0] if u == 0}
        self.assertEqual(len(a), 2)
        self.assertEqual(a, b)

    def test_publication(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)

            def build(xs):
                ids = [(x, 5759) for x in xs]
                publish(
                    [(key, [("road", geo.box(*bounds(*key)))]) for key in ids],
                    out,
                    set(ids),
                )

            build([8570, 8571, 8573])
            before = (out / "index.json").read_bytes()
            self.assertEqual(
                list(json.loads(before).values()),
                [[[5759, 8570, 8571], [5759, 8573, 8573]]],
            )
            build([8570, 8571, 8573])
            self.assertEqual(before, (out / "index.json").read_bytes())
            with self.assertRaises(ValueError):
                build([8570])
            self.assertEqual(before, (out / "index.json").read_bytes())

    def test_survey_subdivision_and_cache(self):
        from unittest.mock import Mock

        from build import swiss

        # The first response was truncated. Children without numberMatched
        # are valid when below the service limit.
        session = Mock()
        pages = [{"numberMatched": 1, "features": []}] + [{"features": []}] * 4
        session.get.side_effect = [
            Mock(content=json.dumps(p).encode(), json=Mock(return_value=p))
            for p in pages
        ]
        with tempfile.TemporaryDirectory() as cache:
            for _ in range(2):
                self.assertEqual(list(swiss(session, Path(cache), (0, 0, 20, 20))), [])
        self.assertEqual(session.get.call_count, 5)

    def test_only_geometry_leaves_the_importer(self):
        from build import distribute, local

        feature = {
            "type": "Feature",
            "properties": {"surface": "walk", "name": "unused attribute"},
            "geometry": geo.geometry.mapping(geo.box(8.54, 47.37, 8.541, 47.371)),
        }
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "data.geojson"
            path.write_text(
                json.dumps({"type": "FeatureCollection", "features": [feature]})
            )
            keys = set(tiles(TO_MERCATOR.transform_bounds(8.54, 47.37, 8.541, 47.371)))
            chunks = distribute(keys, local(path))
            self.assertTrue(chunks)
            for key, features in chunks:
                layers = mvt.decode(encode(key, features))
                self.assertEqual(set(layers), {"walk"})
                self.assertEqual(layers["walk"]["features"][0]["properties"], {})


class BuildingTests(unittest.TestCase):
    def test_solid_roundtrip(self):
        import gzip
        import struct
        import zipfile

        from buildings import build

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "survey.zip"
            triangle = "2683000 1247000 410 2683004 1247000 421 2683000 1247004 410 2683000 1247000 410"
            with zipfile.ZipFile(path, "w") as sheet:
                sheet.writestr(
                    "test.gml",
                    f"<bldg:lod2Solid>\n<gml:posList>{triangle}</gml:posList>\n</bldg:lod2Solid>\n",
                )
            output = Path(tmp) / "pack"
            build([path], output, [(8.50, 47.35, 8.56, 47.40)])
            (name,) = json.loads((output / "index.json").read_text()).values()
            data = gzip.decompress((output / f"{name}.bin").read_bytes())
            count, floor, x, y, z, east, _, top, _, north, _ = struct.unpack(
                "<IfhhHhhHhhH", data
            )
            self.assertEqual((count, floor, z, top), (3, 410, 8200, 8420))
            self.assertGreater(east, x)
            self.assertLess(north, y)


class FacadeTests(unittest.TestCase):
    def test_walls(self):
        import numpy as np
        from facades import elevations, outward, planes, unroll

        def prism(corners, height):
            tris = []
            n = len(corners)
            for i, (a, b) in enumerate(zip(corners, corners[1:] + corners[:1])):
                a0, b0, a1, b1 = [(*p, y) for y in (0, height) for p in (a, b)]
                tris += [(a0, b0, b1), (a0, b1, a1)]
                if 0 < i < n - 1:
                    c = corners
                    tris.append([(*c[j], height) for j in (0, i, i + 1)])
                    tris.append([(*c[j], 0) for j in (0, i + 1, i)])
            return np.array(tris, dtype=float)

        # A block with one corner cut into short facets, like a round tower.
        arc = np.radians([0, 30, 60, 90])
        curve = [(10 + 3 * float(np.sin(a)), 3 - 3 * float(np.cos(a))) for a in arc]
        tris = prism([(0, 0), *curve, (13, 12), (0, 12)], 15)

        def walls(neighbour):
            normals = outward(tris)
            side = abs(normals[:, 2]) < 0.2
            found = []
            for normal, faces in planes(tris[side], normals[side]):
                found += elevations(normal, faces, 0, neighbour)
            return unroll(found)

        found = walls(lambda points: np.full(len(points), -10.0))
        # The facets join the straight walls on either side.
        self.assertEqual(sorted(len(w["path"]) for w in found), [2, 2, 6])
        for wall in found:
            self.assertAlmostEqual(wall["eave"], 15, places=1)
            # The outside is on the left of the path in x east, z south.
            a, b = wall["path"][0], wall["path"][-1]
            outside = (a + b) / 2 + np.array([a[1] - b[1], b[0] - a[0]])
            self.assertGreater(np.linalg.norm(outside - [6, 6]), 6)
        # A lower neighbour against half of the back wall leaves a step.
        found = walls(
            lambda points: np.where((points[:, 1] > 12) & (points[:, 0] < 6), 9, -10.0)
        )
        back = [w for w in found if all(abs(p[1] - 12) < 0.01 for p in w["path"])]
        self.assertEqual(sorted(w["base"] for w in back), [0.15, 9])


class StreetTests(unittest.TestCase):
    def test_mesh_recovery_closes_scan_cracks_but_preserves_paint(self):
        from city_detail import recover

        # The two metre strips just fail to meet along the third edge of
        # the first scan. A real gap between paint marks must remain open.
        pieces = geo.get_parts(
            geo.constrained_delaunay_triangles(
                geo.MultiPolygon([geo.box(0, 0, 6, 2), geo.box(0, 2.002, 6, 4)])
            )
        )
        self.assertTrue(recover(pieces, True).covers(geo.box(0.1, 0.1, 5.9, 3.9)))
        self.assertEqual(geo.get_num_geometries(recover(pieces, False)), 2)

    def test_published_street(self):
        import gzip

        import numpy as np
        from riva import survey

        public = Path(__file__).resolve().parents[2] / "public"
        path = public / "riva"
        trees = np.array(json.loads((path / "trees.json").read_text()))
        self.assertGreater(len(trees), 0)
        self.assertTrue(np.isfinite(trees).all())
        points = geo.MultiPoint(trees[:, :2])
        road = survey(next((public / "surfaces").glob("*/8599-5828.pbf")))
        self.assertGreaterEqual(points.distance(road), 1)
        header = json.loads((path / "street.json").read_text())
        data = np.frombuffer(
            gzip.decompress((path / "street.bin").read_bytes()), dtype="<f4"
        ).reshape(-1, 5)
        self.assertTrue(np.isfinite(data).all())
        self.assertEqual(len(data), sum(header["meshes"].values()))
        start = 0
        for key, count in header["meshes"].items():
            self.assertEqual(count % 3, 0)
            if key == "asphalt":
                faces = data[start : start + count][:, [0, 2]].reshape(-1, 3, 2)
                self.assertGreaterEqual(
                    points.distance(geo.union_all(geo.polygons(faces))), 1
                )
            if key == "wall":
                # Each vertex names its wall and stays between its ends. Facets
                # of a curved wall join across gaps of up to 20 cm.
                along, number = data[start : start + count, 3:].T
                paths = [np.reshape(f[4], (-1, 2)) for f in header["facades"]]
                length = np.array(
                    [np.linalg.norm(np.diff(p, axis=0), axis=1).sum() for p in paths]
                )
                self.assertTrue(np.all(along > -0.05))
                self.assertTrue(np.all(along < length[number.astype(int)] + 0.2))
            if key == "roof":
                numbers = np.unique(data[start : start + count, 3])
                np.testing.assert_array_equal(numbers, range(len(header["buildings"])))
            start += count
        self.assertEqual((path / "relief.bin").stat().st_size, 385 * 385 * 2)

    def test_published_markings(self):
        import gzip

        import numpy as np
        from markings import crossings, sample_road
        from riva import OX, OZ, K, stations, survey

        public = Path(__file__).resolve().parents[2] / "public"
        road = survey(next((public / "surfaces").glob("*/8599-5828.pbf")))
        d, p, n, edges, _ = stations(np.zeros((2400, 2400), np.float32), road)
        photo = sample_road(public / "ortho", d, p, n, (OX, OZ), K)
        stripes = crossings(photo, d[0], edges)
        self.assertEqual([c.count for c in stripes], [7, 7, 11, 11])
        np.testing.assert_allclose(
            [c.station for c in stripes], [126, 282.7, 466.5, 580.9], atol=0.3
        )

        # Check the actual published triangles, including the direction of
        # the through lane after it passes the hatched island.
        path = public / "riva"
        header = json.loads((path / "street.json").read_text())
        data = np.frombuffer(
            gzip.decompress((path / "street.bin").read_bytes()), dtype="<f4"
        ).reshape(-1, 5)
        layers = {}
        start = 0
        for name, count in header["meshes"].items():
            if name in ("white", "yellow", "asphalt"):
                xyz = data[start : start + count][:, [0, 2]].reshape(-1, 3, 2)
                layers[name] = geo.union_all(geo.polygons(xyz))
            start += count
        # Float32 endpoints and the overlay grid can leave submillimetre slivers.
        asphalt = layers["asphalt"].buffer(0.001)
        for color in ("white", "yellow"):
            self.assertTrue(asphalt.covers(layers[color]))
        self.assertLess(layers["white"].intersection(layers["yellow"]).area, 0.003)

        def sample(station, offset):
            j = station - d[0]
            return geo.Point(p[j] + n[j] * offset)

        for t, white, yellow in [
            (421, 0.21, 3.74),
            (450, -0.71, 2.9),
            (460, -0.56, 2.82),
            (540, 2.75, -0.4),
        ]:
            self.assertLess(sample(t, white).distance(layers["white"]), 0.10)
            self.assertLess(sample(t, yellow).distance(layers["yellow"]), 0.10)
        for t, count in [
            (126, 7),
            (283, 7),
            (466, 11),
            (581, 11),
            (154, 0),
            (307, 0),
            (444, 0),
            (662, 0),
        ]:
            line = geo.LineString([sample(t, -6.5), sample(t, 6.5)])
            bars = geo.get_parts(line.intersection(layers["yellow"]))
            self.assertEqual(sum(0.44 < bar.length < 0.56 for bar in bars), count, t)
            if count:
                self.assertFalse(line.intersects(layers["white"]))
        route = np.array(header["route"])[:, [0, 2]]
        lateral = np.sum((route - p) * n, axis=1)
        self.assertTrue(np.all(lateral[(d >= 410) & (d <= 460)] > 1))
        self.assertTrue(np.all(lateral[(d >= 515) & (d <= 658)] > 3.75))

    def test_published_materials(self):
        import gzip
        import hashlib
        import io
        import struct

        from PIL import Image
        from pmtiles.reader import MmapSource, Reader

        public = Path(__file__).resolve().parents[2] / "public"

        def index(folder):
            return json.loads((public / folder / "index.json").read_text())

        def asset(folder, name, extension):
            path = public / folder / f"{name}.{extension}"
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest()[:16], name)
            return path

        for mesh, levels in index("detail").items():
            self.assertIn(mesh, index("buildings").values())
            for name, size in zip(levels, (1024, 4096, 1024), strict=True):
                with Image.open(asset("detail", name, "webp")) as image:
                    self.assertEqual(image.size, (size, size))
        stems = 0
        for name in index("foliage").values():
            data = gzip.decompress(asset("foliage", name, "bin").read_bytes())
            count = struct.unpack_from("<I", data)[0]
            stems += count
            remaining = len(data) - 4 - count * 16
            self.assertGreaterEqual(remaining, 0)
            self.assertEqual(remaining % 12, 0)
        self.assertEqual(
            stems, len(json.loads((public / "riva/trees.json").read_text()))
        )
        for key, name in index("ortho").items():
            x, y = map(int, key.split("-"))
            with asset("ortho", name, "pmtiles").open("rb") as stream:
                archive = Reader(MmapSource(stream))
                for z in range(16, 20):
                    n = 2 ** (z - 16)
                    for i in range(n):
                        for j in range(n):
                            packet = archive.get(z, x * n + i, y * n + j)
                            with Image.open(io.BytesIO(packet)) as image:
                                self.assertEqual(image.size, (512, 512))
