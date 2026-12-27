"""Synthetic fixtures in the local metric frame of central Zurich."""

import tempfile
import unittest
from collections import defaultdict
from dataclasses import replace
from io import BytesIO
from pathlib import Path
from types import SimpleNamespace

import bike_stands
import canopy
import city_context as context
import frontage
import mapbox_vector_tile as mvt
import municipal
import numpy as np
import road_survey
import shapely as geo
import zstandard
from city import cities
from city_light import Light
from live import COURTS, Live
from PIL import Image


def flat(xz):
    return np.zeros(len(xz))


def block(shape, **tags):
    return context.describe(
        shape, 4, {"building": "yes"} | tags, frontage.Building(), "CH"
    )


def render(scene, bounds, roads=None, level=flat):
    if roads is None:
        roads = geo.Polygon()
    meshes = defaultdict(list)
    props = []

    def mesh(kind, values):
        if len(values):
            assert values.shape[1] == 5 and len(values) % 3 == 0
            assert np.isfinite(values).all() and np.max(np.abs(values[:, 3:])) < 512
            meshes[kind].append(values)

    scene.emit(bounds, level, roads, mesh, lambda *p: props.append(p))
    return {k: np.concatenate(v) for k, v in meshes.items()}, props


class BuildingTests(unittest.TestCase):
    def test_road_mismatch_trims_wall_while_a_through_passage_retains_its_roof(self):
        outline = geo.box(0, 0, 80, 20)
        building = block(
            outline,
            building="apartments",
            **{"building:levels": "5", "height": "17", "roof:shape": "flat"},
        )
        scene = context.Context([building], defaultdict(list))
        road = geo.box(-1, -3, 81, 1.5)
        scene.clear_roads([road])
        (trimmed,) = scene.blocks
        self.assertGreater(trimmed.shape.distance(road), 0.65)
        self.assertIsNone(trimmed.supports)
        self.assertEqual(trimmed.height, building.height)
        scene = context.Context([building], defaultdict(list))
        road = geo.box(35, -10, 45, 40)
        scene.clear_roads([road])
        (bridge,) = scene.blocks
        self.assertEqual(len(bridge.supports), 2)
        self.assertTrue(all(part.distance(road) > 0.65 for part in bridge.supports))
        meshes, _ = render(scene, (-1, -10, 81, 40), road)
        self.assertGreaterEqual(meshes["trim"][:, 1].min(), 3.9)
        self.assertAlmostEqual(meshes["roof_metal"][:, 1].max(), 17)

    def test_a_mapped_arcade_can_recess_an_unsplit_footprint(self):
        structure = block(geo.box(0, 0, 80, 30), building="apartments")
        arcade = geo.box(-2, -2, 82, 4)
        scene = context.Context([structure], defaultdict(list, passage=[arcade]))
        scene.clear_roads([])
        (building,) = scene.blocks
        self.assertEqual(len(building.supports), 1)
        self.assertGreater(building.supports[0].distance(arcade), 0.65)
        self.assertEqual(building.shape, structure.shape)

    def test_cladding_preserves_windows_in_occupied_buildings(self):
        shape = geo.box(5, 5, 80, 90)
        office = block(shape, building="office", **{"building:material": "glass"})
        public = block(
            shape,
            building="government",
            **{"building:material": "marble", "building:levels": "7"},
        )
        self.assertEqual(office.style, "glass")
        self.assertEqual((public.style, public.floors), ("civic", 7))

    def test_glass_towers_respect_occupancy_era_and_recorded_cladding(self):
        shape = geo.box(0, 0, 30, 18)
        highrise = block(shape, building="office", **{"building:levels": "14"})
        hotel = block(shape, tourism="hotel", height="75")
        self.assertEqual((highrise.style, hotel.style), ("glass", "glass"))
        for extra in (
            {"building:material": "stone"},
            {"historic": "yes"},
            {"start_date": "1900"},
            {"roof:shape": "gable"},
            {"height": "23"},
        ):
            self.assertNotEqual(
                block(shape, building="office", **({"height": "52"} | extra)).style,
                "glass",
            )
        scene = context.Context([highrise], defaultdict(list))
        meshes, _ = render(scene, (-1, -1, 60, 30), geo.box(-1, -12, 55, -8))
        self.assertEqual(set(meshes), {"wall_glass", "roof_metal"})
        self.assertEqual(np.ptp(meshes["wall_glass"][:, 3]), 18)
        self.assertEqual(block(geo.box(0, 0, 5, 4), building="kiosk").style, "cream")
        self.assertEqual(block(geo.box(0, 0, 5, 4), building="shed").style, "masonry")

    def test_commercial_blocks_need_roof_and_height_evidence_for_office_bays(self):
        shape = geo.box(0, 0, 40, 18)
        tags = {"building": "commercial", "building:levels": "6", "roof:levels": "0"}
        office = block(shape, **tags)
        self.assertEqual(
            (office.style, office.roof, office.pitch), ("office", "flat", 0)
        )
        mapped = block(
            shape, **tags, **{"roof:shape": "flat", "roof:colour": "#405A78"}
        )
        self.assertEqual((mapped.style, mapped.colour), ("office", "#405a78"))
        meshes, _ = render(context.Context([mapped], defaultdict(list)), (0, 0, 50, 50))
        self.assertEqual(set(meshes), {"wall_office", "roof_sampled"})
        for override in (
            {"building:levels": "3"},
            {"heritage": "4"},
            {"start_date": "1930"},
            {"roof:shape": "hipped"},
            {"roof:height": "3.5"},
            {"roof:levels": "1"},
            {"building:material": "sandstone"},
        ):
            self.assertNotEqual(block(shape, **(tags | override)).style, "office")

    def test_office_school_and_government_buildings_need_evidence_for_a_shop(self):
        for kind in ("school", "government", "office"):
            school = block(
                geo.box(0, 0, 20, 20), building=kind, **{"building:levels": "3"}
            )
            style = "office" if kind == "office" else "civic"
            self.assertEqual(school.style, style)
            for occupied in (False, True):
                scene = context.Context(
                    [replace(school, shop=occupied)], defaultdict(list)
                )
                meshes, _ = render(scene, (-5, -5, 30, 30))
                self.assertEqual(
                    meshes[f"wall_{style}"][:, 4].max(), 3 if occupied else 4
                )

    def test_belfry_inherits_neither_roof_levels_nor_nave_height(self):
        tower = geo.box(0, 0, 7, 7)
        nave = geo.box(0, 0, 24, 20)
        part = {
            "building:part": "yes",
            "height": "53",
            "tower:type": "bell_tower",
            "roof:shape": "onion",
        }
        layers = {
            "building": [
                (nave, 10, {"building": "church", "roof:levels": "1", "height": "22"})
            ],
            "part": [(tower, 12, part)],
        }
        _, _, tags = list(context.footprints(layers))[-1]
        bell = block(tower, **tags)
        self.assertTrue(bell.belfry)
        self.assertGreater(bell.pitch, 12)
        self.assertEqual(block(tower, **tags, **{"roof:height": "8"}).pitch, 8)
        meshes, _ = render(context.Context([bell], defaultdict(list)), (-1, -1, 9, 9))
        slate = meshes["roof_slate"]
        self.assertAlmostEqual(slate[:, 1].max(), 53)
        self.assertGreater(len(np.unique(slate[:, 1])), 12)
        self.assertLess(slate[:, 1].min(), bell.height)
        triangles = slate[:, :3].reshape(-1, 3, 3)
        a, b = (triangles[:, 1:] - triangles[:, :1]).transpose(1, 0, 2)
        self.assertTrue(np.all(np.linalg.norm(np.cross(a, b), axis=1) > 1e-7))
        self.assertIn("trim", meshes)

    def test_hotel_podium_uses_tower_cladding_at_its_own_elevation(self):
        hotel = {"building": "hotel", "height": "29"}
        tower = {"building:part": "yes", "height": "75"}
        layers = {
            "building": [(geo.box(0, 0, 40, 40), 3, hotel)],
            "part": [(geo.box(0, 0, 18, 25), 4, tower)],
        }
        peaks = {}
        parts = [
            context.describe(g, i, t, frontage.Building(), "CH", peak=peaks[i])
            for g, i, t in context.footprints(layers, peaks)
        ]
        self.assertEqual(
            [(p.style, p.height) for p in parts], [("glass", 29), ("glass", 75)]
        )

    def test_extract_preserves_courtyard_and_deduplicates_outline(self):
        city = cities["zurich"]
        xml = ['<osm version="0.6">']
        for i, ring in enumerate([geo.box(15, 20, 60, 50), geo.box(20, 25, 50, 40)]):
            for j, (x, z) in enumerate(geo.get_coordinates(ring)[:-1]):
                lon, lat = city.inverse(x, z)
                xml.append(f'<node id="{1 + 4 * i + j}" lon="{lon}" lat="{lat}" />')
        for i in range(2):
            xml.append(f'<way id="{i + 1}">')
            xml.extend(f'<nd ref="{1 + 4 * i + j}"/>' for j in (0, 1, 2, 3, 0))
            if i == 0:
                xml.append('<tag k="building" v="yes"/>')
            xml.append("</way>")
        xml.append("""<relation id="10">
          <member type="way" role="outer" ref="1"/>
          <member type="way" role="inner" ref="2"/>
          <tag k="type" v="multipolygon"/>
          <tag k="building" v="apartments"/>
          <tag k="building:levels" v="4"/>
          <tag k="height" v="16 m"/>
          <tag k="roof:height" v="3,0 m"/>
          <tag k="roof:shape" v="gabled"/>
        </relation></osm>""")
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "survey.osm"
            source.write_text("".join(xml))
            scene = context.read(source, city)
        (building,) = scene.blocks
        self.assertEqual((building.floors, building.height, building.pitch), (4, 13, 3))
        meshes, _ = render(scene, (0, 0, 256, 256))
        roof = meshes["roof"]
        faces = geo.polygons(roof[:, [0, 2]].reshape(-1, 3, 2))
        self.assertAlmostEqual(geo.area(faces).sum(), building.shape.area, places=5)
        self.assertFalse(geo.intersects(geo.union_all(faces), geo.Point(35, 35)))
        self.assertAlmostEqual(np.max(roof[:, 1]), 16, places=4)

    def test_parts_and_raised_arcade_replace_outline(self):
        outer = geo.box(0, 0, 20, 20)
        layers = {
            "building": [(outer, 3, {"building": "hotel"})],
            "part": [
                (geo.box(0, 0, 8, 20), 10, {"building:part": "yes"}),
                (
                    geo.box(8, 0, 20, 20),
                    12,
                    {
                        "building:part": "yes",
                        "min_height": "4",
                        "height": "16",
                        "roof:shape": "flat",
                    },
                ),
            ],
        }
        parts = [
            context.describe(g, i, t, frontage.Building(), "CH")
            for g, i, t in context.footprints(layers)
        ]
        self.assertEqual(len(parts), 2)
        self.assertEqual(parts[1].bottom, 4)
        self.assertEqual(parts[1].style, "hotel")
        scene = context.Context([parts[1]], defaultdict(list))
        meshes, _ = render(scene, (0, 0, 256, 256))
        self.assertEqual(np.min(meshes["wall_hotel"][:, 1]), 4)
        # A ceiling closes the underside over a public passage.
        self.assertTrue((meshes["trim"][:, 1] == 4).all())
        soffit = geo.polygons(meshes["trim"][:, [0, 2]].reshape(-1, 3, 2))
        self.assertAlmostEqual(geo.area(soffit).sum(), parts[1].shape.area)

    def test_centroid_owns_seam_and_only_street_front_has_awnings(self):
        hotel = block(geo.box(245, 10, 267, 35), building="hotel", height="14")
        scene = context.Context([hotel], defaultdict(list))
        road = geo.box(200, 0, 320, 6)
        left, _ = render(scene, (0, 0, 256, 256), road)
        right, props = render(scene, (256, 0, 512, 256), road)
        self.assertEqual(left, {})
        self.assertIn("wall_hotel", right)
        self.assertTrue(any(p[0] == "balcony" for p in props))
        self.assertLessEqual(right["linen"][:, 2].max(), 10)


class InventoryTests(unittest.TestCase):
    def test_only_small_post_symbols_are_kept(self):
        city = cities["zurich"]
        center = city.inverse(20, 30)

        def circle(radius):
            xy = geo.get_coordinates(geo.Point(20, 30).buffer(radius, quad_segs=18))
            return {
                "geometry": {
                    "type": "LineString",
                    "coordinates": np.column_stack(city.inverse(*xy.T)).tolist(),
                }
            }

        arc = circle(0.16)
        arc["geometry"]["coordinates"].pop()
        rows = [circle(0.16), circle(0.07), circle(0.2), arc]
        (post,) = municipal.posts(city, rows)
        np.testing.assert_allclose(
            post["geometry"]["coordinates"], center, atol=1e-8, rtol=0
        )

    def test_survey_does_not_override_explicit_dimensions_or_newer_building(self):
        shape = geo.box(0, 0, 20, 12)
        measured = {"era": "historic", "height": 22}
        tags = {"building": "office", "building:levels": "6"}
        old = context.describe(shape, 2, tags, frontage.Building(), "CH", measured)
        self.assertNotEqual(old.style, "office")
        self.assertAlmostEqual(old.height + old.pitch, 22)
        new = context.describe(
            shape,
            2,
            tags | {"height": "19 m", "start_date": "2004"},
            frontage.Building(),
            "CH",
            measured,
        )
        self.assertEqual(new.style, "office")
        self.assertEqual(new.height + new.pitch, 19)
        low = context.describe(
            shape, 2, tags, frontage.Building(), "CH", measured | {"height": 5}
        )
        self.assertGreater(low.height, 15)

    def test_roof_measurements_preserve_courtyards_and_reject_implausible_peaks(self):
        city = cities["zurich"]
        shape = geo.box(0, 0, 24, 20).difference(geo.box(7, 6, 17, 14))
        row = {
            "c_forme_toit": 4,
            "c_toiture_mat": "A",
            "c_perconst": 3,
            "an_const": None,
            "h_med": 21,
            "h_max": 24,
        }
        data = municipal.paris_volume(row)
        self.assertEqual(data["height"], 24)
        self.assertEqual(municipal.paris_volume(row | {"h_max": 70})["height"], 21)
        block = context.describe(
            shape, 4, {"building": "yes"}, frontage.Building(), city.country, data
        )
        self.assertEqual((block.roof, block.material), ("mansard", "roof_metal"))
        scene = context.Context([block], defaultdict(list))
        meshes, _ = render(scene, (-2, -2, 28, 24))
        vertices = meshes["roof_metal"]
        self.assertGreaterEqual(len(np.unique(vertices[:, 1])), 3)
        self.assertAlmostEqual(vertices[:, 1].max(), 24)
        triangles = geo.polygons(vertices[:, [0, 2]].reshape(-1, 3, 2))
        self.assertAlmostEqual(geo.area(triangles).sum(), shape.area, places=4)
        self.assertLess(geo.union_all(triangles).symmetric_difference(shape).area, 1e-5)
        explicit = context.describe(
            shape,
            4,
            {"roof:shape": "gabled", "roof:material": "slate"},
            frontage.Building(),
            city.country,
            data,
        )
        self.assertEqual((explicit.roof, explicit.material), ("gabled", "roof_slate"))

    def test_optional_context_clips_permits_and_disallows_posts_on_the_road(self):
        city = cities["zurich"]
        a = geo.box(0, 0, 20, 12)
        b = geo.box(30, 0, 50, 12)
        footprint = geo.transform(a, city.inverse, interleaved=False)
        features = [
            {
                "type": "Feature",
                "geometry": geo.geometry.mapping(footprint),
                "properties": {"kind": "building", "height": 21.0},
            },
            municipal.point("terrace", city.inverse(4, -1), width=11, depth=2.5),
            municipal.point("shop", city.inverse(4, -1), width=5, depth=1.5),
            municipal.point("shop", city.inverse(35, -8), width=5, depth=1.5),
            municipal.point("post", city.inverse(3, -1)),
            municipal.point("post", city.inverse(3, -1.02)),
            municipal.point("post", city.inverse(6, -1)),
            municipal.point("post", city.inverse(8, -4)),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road_survey.write(folder, city.id, "test", [])
            self.assertIsNone(road_survey.load(city, folder).context)
            road_survey.write(folder, city.id + ".context", "test", features)
            inv = municipal.Inventory(city, road_survey.load(city, folder).context)
        self.assertEqual(inv.building(a)["height"], 21)
        self.assertIsNone(inv.building(b))
        self.assertIsNone(inv.building(geo.box(-8, -8, 28, 20)))
        layers = defaultdict(list, point=[(np.array([6.0, -1.0]), "post", 1, None)])
        scene = context.Context([block(a), block(b)], layers, inventory=inv)
        meshes, props = render(scene, (-5, -14, 55, 20), geo.box(-5, -10, 55, -2))
        self.assertEqual(sum(p[0] == "post" for p in props), 2)
        self.assertNotIn("linen", meshes)
        self.assertEqual(len(meshes["wine"]), 12)
        self.assertGreaterEqual(meshes["wine"][:, 0].min(), 0)
        self.assertGreaterEqual(meshes["wine"][:, 2].min(), -1.66)

    def test_permitted_pavilion_has_windows_and_an_oblique_terrace(self):
        city = cities["zurich"]
        shape = geo.affinity.rotate(geo.box(-5, 10, 5, 13), 55)
        features = [
            {
                "type": "Feature",
                "geometry": geo.geometry.mapping(
                    geo.transform(shape, city.inverse, interleaved=False)
                ),
                "properties": {"kind": "building", "height": 4.1},
            },
            municipal.point("terrace", city.inverse(0, 11.5), width=10, depth=3),
        ]
        xml = ['<osm version="0.6">']
        for i, (x, z) in enumerate(geo.get_coordinates(shape)[:-1]):
            lon, lat = city.inverse(x, z)
            xml.append(f'<node id="{i + 1}" lon="{lon}" lat="{lat}"/>')
        xml.append('<way id="10">')
        xml.extend(f'<nd ref="{i}"/>' for i in (1, 2, 3, 4, 1))
        xml.append('<tag k="building" v="yes"/></way></osm>')
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            path = folder / "pavilion.osm"
            path.write_text("".join(xml))
            road_survey.write(folder, city.id, "test", [])
            road_survey.write(folder, city.id + ".context", "test", features)
            scene = context.read(path, city, survey=road_survey.load(city, folder))
        (building,) = scene.blocks
        self.assertEqual((building.shop, building.height), (True, 4.1))
        meshes, _ = render(scene, (-12, -10, 12, 25), geo.box(-15, -10, 15, 0))
        self.assertIn("wall_cream", meshes)
        self.assertGreater(
            np.linalg.norm(meshes["wine"][0, [0, 2]] - meshes["wine"][2, [0, 2]]), 9
        )


class LightingTests(unittest.TestCase):
    def test_world_frame_shadow_direction_and_contact(self):
        city = replace(cities["zurich"], radius=256, core=None, group=None)
        wall = replace(block(geo.box(18, 25, 38, 38)), height=25)
        scene = context.Context([wall], defaultdict(list))
        light = Light(city, scene)
        light.prop("tree", -80, 0, -60, 0, 15)
        light.prop("lamp", 0, 0, -100, 0)
        with Image.open(BytesIO(light.webp())) as image:
            self.assertEqual(image.size, (512, 512))
            pixels = np.asarray(image.convert("L"))

        def at(x, z):
            return int(pixels[z + city.radius, x + city.radius])

        self.assertGreater(at(-180, 100), 245)
        self.assertLess(at(4, 24) + 30, at(51, 38))
        self.assertLess(at(38, 30) + 30, at(51, 38))
        self.assertLess(at(-89, -65) + 24, at(-71, -55))
        self.assertLess(at(-80, -60), 215)
        self.assertLess(at(0, -100), 230)


class ContextTests(unittest.TestCase):
    def test_outdoor_courts_stay_out_of_lane_paint_and_cross_tile_seams(self):
        soccer = {"sport": "soccer", "surface": "artificial_turf", "leisure": "pitch"}
        tennis = {"sport": "tennis", "surface": "tartan", "leisure": "pitch"}
        self.assertEqual(context.area_kind(soccer), "court_green")
        self.assertEqual(context.area_kind(tennis), "court_red")
        self.assertIsNone(context.area_kind(soccer | {"indoor": "yes"}))
        self.assertIsNone(context.area_kind(tennis | {"leisure": "track"}))
        self.assertEqual(
            context.area_kind(tennis | {"leisure": "track", "area": "yes"}), "court_red"
        )
        self.assertFalse(list(context.sidelines(geo.Point(0, 0).buffer(10), soccer)))
        pitch = geo.box(-35, -18, 35, 18)
        layers = defaultdict(
            list,
            court_green=[pitch],
            court_red=[geo.box(-16, 20, 16, 36)],
            point=[(np.array([3, 4]), "tree", 1, None)],
        )
        layers["court_white"].extend(context.sidelines(pitch, soccer))
        scene = context.Context([], layers)
        visible = []
        for a, b in ((-42, 0), (0, 42)):
            meshes, props = render(scene, (a, -21, b, 42), geo.box(28, -20, 42, 42))
            self.assertEqual(set(meshes), set(COURTS))
            self.assertEqual(props, [])
            for key, faces in meshes.items():
                surface = geo.union_all(
                    geo.polygons(faces[:, [0, 2]].reshape(-1, 3, 2))
                )
                self.assertLessEqual(surface.bounds[2], 28)
                if key == "court_white":
                    visible.append(surface)
        boundary = geo.union_all(visible)
        self.assertLess(boundary.distance(geo.Point(0, 17.55)), 0.01)
        self.assertGreater(boundary.distance(geo.Point(0, 0)), 17)
        roads = SimpleNamespace(
            lines=[], crossings=[], traction=SimpleNamespace(clipped=lambda zone: [])
        )
        live = Live(
            replace(cities["zurich"], radius=256, core=None, group=None), roads, scene
        )
        names = set()
        for _, _, data in live.packs():
            tile = mvt.decode(zstandard.ZstdDecompressor().decompress(data))
            names.update(tile)
        self.assertEqual(names, {"coverage", *COURTS})

    def test_waterfront_objects_and_ground_are_available_offline(self):
        layers = defaultdict(
            list, lake=[geo.box(-50, -50, 0, 20)], park=[geo.box(5, 5, 50, 20)]
        )
        scene = context.Context([], layers)
        roads = SimpleNamespace(
            lines=[], crossings=[], traction=SimpleNamespace(clipped=lambda zone: [])
        )
        live = Live(
            replace(cities["zurich"], radius=256, core=None, group=None), roads, scene
        )
        live.prop("bench", 4, 0, 1, 1.57)
        live.prop("rail", 2, 0, 0.8, -1.12)
        live.prop("rack", 12, 3, 1, -2.852)
        live.prop("car", 8, 0, 1)
        features = defaultdict(list)
        for _, _, data in live.packs():
            for key, layer in mvt.decode(
                zstandard.ZstdDecompressor().decompress(data)
            ).items():
                features[key].extend(layer["features"])
        self.assertEqual(
            set(features), {"coverage", "water", "park", "bench", "rail", "rack"}
        )
        self.assertEqual(
            [f["properties"] for f in features["rail"]], [{"yaw": -1120, "length": 168}]
        )
        self.assertEqual([f["properties"] for f in features["bench"]], [{"yaw": 1570}])
        self.assertEqual([f["properties"] for f in features["rack"]], [{"yaw": -2852}])

    def test_racks_follow_the_mapped_row_and_clear_the_kerb_at_both_ends(self):
        shape = geo.box(-2, 0.1, 2, 1.7)
        (row,) = bike_stands.rows(shape.exterior.coords, "8")
        self.assertAlmostEqual(row.length, 2.6)
        self.assertEqual(list(bike_stands.rows(shape.exterior.coords, "2")), [])
        scene = context.Context([], defaultdict(list, stands=[row]))
        road = geo.box(-8, -8, 8, 0)
        west = (-8, -8, 0, 8)
        east = (0, -8, 8, 8)
        self.assertFalse(render(scene, west, road)[1])
        (rack,) = render(scene, east, road)[1]
        self.assertEqual(rack[0], "rack")
        np.testing.assert_allclose(rack[1:4], [0, 0.13, 0.9])
        self.assertAlmostEqual(abs(rack[4]), np.pi / 2)
        flare = road.union(geo.box(1.2, 0, 3.5, 0.7))
        self.assertFalse(render(scene, east, flare)[1])

    def test_area_rack_does_not_duplicate_a_mapped_point(self):
        shape = geo.box(-2, 1, 2, 3)
        stands = list(bike_stands.rows(shape.exterior.coords, "12"))
        point = (np.array([0, 2]), "rack", 42, None)
        scene = context.Context([], defaultdict(list, stands=stands, point=[point]))
        road = geo.box(-8, -8, 8, 0.15)
        (_, props) = render(scene, (-8, -8, 8, 8), road)
        self.assertEqual([p[0] for p in props], ["rack"])

    def test_only_mapped_lamps_get_a_static_mast(self):
        scene = context.Context(
            [], defaultdict(list, point=[((4, 0), "lamp", 1, None)])
        )
        roads = SimpleNamespace(
            lines=[], crossings=[], traction=SimpleNamespace(clipped=lambda zone: [])
        )
        live = Live(
            replace(cities["zurich"], radius=256, core=None, group=None), roads, scene
        )
        live.prop("lamp", 4, 0, 1, -1.5712)
        live.prop("lamp", 36, 0, 1, 1.5)
        lamps = []
        for _, _, data in live.packs():
            tile = mvt.decode(zstandard.ZstdDecompressor().decompress(data))
            if "lamp" in tile:
                lamps.extend(f["properties"] for f in tile["lamp"]["features"])
        self.assertCountEqual(lamps, [{"yaw": -1571}, {}])

    def test_canopy_quadkeys_match_map_extent(self):
        # A small grid around central Zurich fits within one or two COGs.
        for city in [
            cities["zurich"],
            replace(cities["zurich"], radius=256, core=None, group=None),
        ]:
            expected = set()
            for x in (-city.radius - 12, city.radius + 12):
                for z in (-city.radius - 12, city.radius + 12):
                    lon, lat = city.inverse(x, z)
                    tx = int((lon + 180) * 1024 / 360)
                    ty = int((1 - np.arcsinh(np.tan(np.deg2rad(lat))) / np.pi) * 512)
                    expected.add((tx, ty))
            actual = set()
            for url in canopy.meta_tiles(city):
                key = Path(url).stem
                self.assertEqual(len(key), 10)
                actual.add(
                    tuple(
                        int("".join(str((int(ch) >> axis) & 1) for ch in key), 2)
                        for axis in range(2)
                    )
                )
            self.assertEqual(expected, actual)

    def test_canopy_height_raster_surveys_and_road_clearance(self):
        city = replace(cities["zurich"], radius=256, core=None, group=None)
        size = city.radius + 12
        y, x = np.mgrid[-size:size, -size:size]
        # A broad peak crosses a processing boundary. The isolated high
        # pixel and the candidate on asphalt must never become trunks.
        raster = np.zeros(x.shape, np.float32)
        for u, v in ((21, -12), (58, 40), (109, 85)):
            raster = np.maximum(raster, 15 - np.hypot(x - u, y - v) * 3)
        raster[190, 180] = 42
        self.assertEqual(len(list(canopy.peaks(raster))), 3)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            canopy.write(city, folder, raster.astype(np.float32))
            lon, lat = city.inverse(20.25, -12)
            (folder / "zurich.csv").write_text(f"lon,lat,height\n{lon},{lat},11.3\n")
            points = [((21, -11), "tree", 3, None), ((58, 40), "tree", 4, None)]
            measured = canopy.combine(city, folder, points)
        # Raster, survey and OSM overlap at the same site.
        self.assertEqual(len(points), 3)
        layers = defaultdict(list, point=points, park=[geo.box(0, 0, 140, 140)])
        scene = context.Context([], layers, measured)
        _, props = render(scene, (-150, -150, 150, 150), geo.box(95, 82, 126, 88))
        self.assertEqual(len(props), 2)
        _, a, _, c, _, size = min(props, key=lambda p: p[1])
        self.assertAlmostEqual(a, 20.25)
        self.assertAlmostEqual(c, -12)
        self.assertAlmostEqual(size, 11.3)
        self.assertAlmostEqual(max(p[-1] for p in props), 15)

    def test_continuous_canopy_only_fills_supported_gaps_in_mapped_woods(self):
        city = replace(cities["zurich"], radius=256, core=None, group=None)
        size = city.radius + 12
        forest = geo.box(-45, -45, 45, 45)
        path = geo.LineString([(0, -55), (0, 55)])
        pixels = np.full((2 * size, 2 * size), 11, dtype=np.float32)
        pixels[:size] = 0
        points = [((-8, 16), "tree", 1, "18")]
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            canopy.write(city, folder, pixels)
            canopy.combine(city, folder, points, [forest], [path])
        self.assertGreater(len(points), 5)
        for pt, _, _, height in points[1:]:
            site = geo.Point(pt)
            self.assertTrue(forest.contains(site))
            self.assertGreater(site.y, 0)
            self.assertGreater(site.distance(path), 1.9)
            self.assertGreater(site.distance(geo.Point(points[0][0])), 6.5)
            self.assertEqual(float(height), 11)

    def test_only_sidewalks_extend_the_raised_paving(self):
        city = cities["zurich"]
        xml = ['<osm version="0.6">']
        for j, (x, z) in enumerate([(5, 10), (195, 10), (195, 60)], start=1):
            lon, lat = city.inverse(x, z)
            xml.append(f'<node id="{j}" lon="{lon}" lat="{lat}" />')
        xml.append("""<way id="10">
            <nd ref="1"/><nd ref="2"/>
            <tag k="highway" v="footway"/><tag k="footway" v="sidewalk"/>
            <tag k="width" v="3 m"/>
          </way><way id="11">
            <nd ref="2"/><nd ref="3"/>
            <tag k="highway" v="footway"/><tag k="footway" v="crossing"/>
          </way></osm>""")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "walk.osm"
            path.write_text("".join(xml))
            scene = context.read(path, city)
        walk = scene.walks(geo.box(0, 0, 256, 256))
        self.assertTrue(walk.contains(geo.Point(30, 11.4)))
        self.assertFalse(walk.contains(geo.Point(30, 11.6)))
        self.assertFalse(walk.contains(geo.Point(195, 35)))

    def test_surveyed_pavement_raises_posts_beyond_an_inferred_verge(self):
        survey = road_survey.Survey([], [], [], walks=[geo.box(1, 2, 15, 8)])
        layers = defaultdict(
            list, point=[((7, 6), "post", 1, None), ((18, 6), "post", 2, None)]
        )
        scene = context.Context([], layers, survey=survey)
        _, props = render(scene, (0, 0, 24, 12), geo.box(0, 0, 24, 2))
        self.assertEqual([(p[1], p[2]) for p in props], [(7, 0.13), (18, -0.32)])

    def test_barrier_seams_and_clearance_for_entire_panel(self):
        layers = defaultdict(
            list,
            fence=[geo.LineString([(234, 12), (278, 12)])],
            rail=[geo.LineString([(234, 20), (278, 20)])],
            post=[geo.LineString([(234, 6), (278, 6)])],
            point=[((249, 12), "tree", 1, "7")],
        )
        scene = context.Context([], layers)
        roads = geo.union_all([geo.box(230, 0, 280, 5), geo.box(253, 0, 254, 24)])

        def pieces(x0, x1):
            _, props = render(scene, (x0, 0, x1, 256), roads)
            return {p for p in props if p[0] != "tree"}

        left, right = pieces(0, 256), pieces(256, 512)
        self.assertFalse(left & right)
        self.assertEqual(left | right, pieces(0, 512))
        self.assertEqual({p[0] for p in left | right}, {"rail", "fence", "post"})
        for kind, x, _, z, angle, size in left | right:
            dx = size * 1.05 if kind != "post" else 0.04
            panel = geo.LineString([(x - dx, z), (x + dx, z)])
            self.assertAlmostEqual(angle, np.pi / 2)
            self.assertGreater(panel.distance(roads), 0.28)
            self.assertGreater(panel.distance(geo.Point(249, 12)), 0.33)

    def test_park_and_mapped_tree_clearance_across_tiles(self):
        layers = defaultdict(
            list, park=[geo.box(0, 0, 512, 190)], lake=[geo.box(215, 25, 290, 65)]
        )
        layers["point"] = [
            ((20, 19), "tree", 1, "8"),
            ((35, 23.8), "tree", 2, "7"),
            ((45, 24.5), "tree", 3, "10"),
            ((90, 90), "tree", 4, None),
            ((240, 30), "tree", 5, "8"),
            ((255, 24.5), "lamp", 6, None),
        ]
        layers["path"] = [geo.LineString([(0, 99), (512, 99)])]
        house = block(geo.box(80, 80, 95, 95))
        scene = context.Context([house], layers)
        road = geo.box(-20, 15, 532, 23)

        def sites(bounds):
            _, props = render(scene, bounds, road)
            return {(x, z) for kind, x, y, z, angle, size in props if kind == "tree"}

        left = sites((0, 0, 256, 256))
        right = sites((256, 0, 512, 256))
        self.assertFalse(left & right)
        self.assertEqual(left | right, sites((0, 0, 512, 256)))
        self.assertIn((45, 24.5), left)
        self.assertGreater(len(left | right), 30)
        points = geo.MultiPoint(list(left | right))
        for shape in [road, house.shape, layers["lake"][0], layers["path"][0]]:
            self.assertGreaterEqual(shape.distance(points), 1)
        self.assertTrue(scene.has_lamp((256, 25)))
        self.assertFalse(scene.has_lamp((150, 25)))

    def test_lake_height_and_wall_do_not_restart_at_tile_boundary(self):
        scene = context.Context([], defaultdict(list, lake=[geo.box(20, 30, 450, 200)]))

        def slope(xz):
            return 0.02 * xz[:, 0]

        water = []
        for x in (0, 256):
            meshes, _ = render(scene, (x, 0, x + 256, 256), level=slope)
            water.extend(meshes["water"][:, 1])
            walls = meshes["stone"][:, 0].reshape(-1, 3)
            self.assertFalse((walls == 256).all(axis=1).any())
        self.assertEqual(np.ptp(water), 0)
        bed, land = scene.water_level(np.array([[300, 40], [500, 40]]), slope)
        self.assertLess(bed, water[0])
        self.assertEqual(land, 10)

    def test_river_does_not_climb_bridge_or_split_at_survey_boundary(self):
        scene = context.Context(
            [],
            defaultdict(list, water=[geo.box(0, 0, 128, 60), geo.box(128, 0, 256, 60)]),
        )

        def bridge(xz):
            return 6.0 * (np.abs(xz[:, 0] - 128) < 12)

        meshes, _ = render(scene, (0, 0, 256, 256), level=bridge)
        self.assertLess(meshes["water"][:, 1].max(), 0)
        self.assertFalse(
            (meshes["stone"][:, 0].reshape(-1, 3) == 128).all(axis=1).any()
        )


class SatelliteCanopyTests(unittest.TestCase):
    def test_correct_surveyed_offset_only_on_satellite_estimates(self):
        city = replace(cities["zurich"], radius=256, core=None, group=None)
        r = city.radius + 12
        raster = np.zeros((2 * r, 2 * r), np.float32)
        trees = []
        for x in range(-144, 144, 24):
            for z in range(-144, 144, 24):
                # The image sees each crown 4 m east and 3 m north of its trunk.
                u, v = r + x + 4, r + z - 3
                raster[v - 3 : v + 4, u - 3 : u + 4] = 10
                trees.append(((x + 0.5, z + 0.5), "tree", len(trees), None))
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            canopy.write(city, folder, raster)
            survey = trees.copy()
            canopy.combine(city, folder, survey)
            self.assertEqual(len(survey), 2 * len(trees))
            canopy.write(city, folder, raster, estimated_canopy="CHMv2")
            survey = trees.copy()
            canopy.combine(city, folder, survey)
            self.assertEqual([p[:3] for p in survey], [p[:3] for p in trees])
            self.assertTrue(all(float(p[3]) == 10 for p in survey))


if __name__ == "__main__":
    unittest.main()
