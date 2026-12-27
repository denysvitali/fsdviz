"""Compile OSM building solids, land cover and roadside objects in a city's metric grid."""

import re
from collections import defaultdict
from dataclasses import dataclass, replace
from pathlib import Path

import bike_stands
import canopy as canopy_data
import frontage
import ground
import numpy as np
import osmium
import shapely as geo
from build import polygons
from city import RADIUS
from city_buildings import building_mesh, fittings
from pyproj import Transformer
from scipy.spatial import cKDTree


def number(value):
    """OSM heights default to metres, but may specify feet or a unit suffix."""
    match = re.match(r"^\s*(\d+(?:[.,]\d+)?)\s*(m|ft|')?\s*$", value or "")
    if not match:
        return 0
    return float(match[1].replace(",", ".")) * (
        0.3048 if match[2] in ("ft", "'") else 1
    )


def registry(city, gwr, limit):
    if not gwr or city.country != "CH":
        return None
    canton = {"zurich": "zh", "bern": "be", "lugano": "ti"}.get(city.group or city.id)
    if not canton:
        return None
    scale = city.scale / RADIUS
    local = [
        scale,
        0,
        0,
        -scale,
        -city.scale * np.deg2rad(city.lon),
        city.scale * city.origin,
    ]
    return frontage.Register(
        Path(gwr) / f"{canton}.zip",
        Transformer.from_crs(2056, 3857, always_xy=True),
        local,
        limit,
    )


def area_kind(tags):
    if (
        tags.get("location") == "underground"
        or tags.get("building") == "underground"
        or tags.get("tunnel")
        in (
            "yes",
            "building_passage",
        )
    ):
        return None
    if tags.get("man_made") == "bridge":
        return "span"
    if tags.get("building:part") not in (None, "no", "viaduct", "bridge"):
        return "part"
    if tags.get("building") not in (
        None,
        "no",
        "bridge",
        "ruins",
        "demolished",
        "construction",
    ):
        return "building"
    nature, use, leisure = tags.get("natural"), tags.get("landuse"), tags.get("leisure")
    if (
        nature == "water"
        or tags.get("waterway") in ("riverbank", "dock")
        or use in ("reservoir", "basin")
    ):
        if tags.get("water") in ("lake", "reservoir", "pond") or use == "reservoir":
            return "lake"
        return "water"
    if nature == "wood" or use == "forest":
        return "wood"
    if leisure == "park":
        return "park"
    if leisure in ("pitch", "track"):
        # Closed track centrelines enclose a field. Only area=yes traces
        # the track surface itself. Leave indoor or rooftop areas alone.
        if (
            (leisure == "track" and tags.get("area") != "yes")
            or tags.get("indoor") == "yes"
            or tags.get("location") in ("indoor", "roof", "rooftop")
        ):
            return None
        surface = tags.get("surface")
        if surface in ("tartan", "clay", "red_clay", "rubber"):
            return "court_red"
        if surface in ("grass", "artificial_turf", "artificial_grass"):
            return "court_green"
        if surface in ("asphalt", "concrete", "paving_stones"):
            return "paving"
        if surface in ("sand", "gravel", "earth"):
            return "earth"
    if (
        nature in ("grassland", "heath", "scrub", "wetland")
        or use
        in (
            "grass",
            "meadow",
            "village_green",
            "cemetery",
            "flowerbed",
            "orchard",
            "allotments",
            "vineyard",
        )
        or leisure in ("garden", "pitch", "golf_course", "dog_park")
    ):
        return "grass"
    if (
        tags.get("area") == "yes" and tags.get("highway") in ("pedestrian", "footway")
    ) or tags.get("area:highway") in ("footway", "pedestrian", "cycleway", "plaza"):
        return "paving"
    return None


def fixture(tags):
    if tags.get("barrier") == "bollard":
        return "post"
    if tags.get("natural") == "tree":
        return "tree"
    if tags.get("highway") == "street_lamp":
        return "lamp"
    if tags.get("highway") == "bus_stop":
        return "shelter" if tags.get("shelter") == "yes" else "stop"
    return {
        "bench": "bench",
        "drinking_water": "tap",
        "waste_basket": "bin",
        "bicycle_parking": "rack",
        "fountain": "fountain",
    }.get(tags.get("amenity"))


def barrier(tags):
    if tags.get("barrier") == "bollard":
        return "post"
    if tags.get("barrier") == "hedge":
        return "hedge"
    if tags.get("barrier") in ("railing", "railings", "handrail"):
        return "rail"
    if tags.get("barrier") == "fence":
        if (
            tags.get("fence_type") in ("railing", "railings")
            or 0 < number(tags.get("height")) <= 1.25
        ):
            return "rail"
        return "fence"


def storefront(tags):
    return tags.get("shop") not in (None, "no", "vacant") or tags.get("amenity") in (
        "restaurant",
        "cafe",
        "bar",
        "ice_cream",
        "pub",
        "fast_food",
    )


def sidelines(shape, tags):
    """Infer a narrow boundary only on mapped rectangular playing fields.
    Use the full sports outline so clipping cannot add a line on a tile seam.
    """
    if tags.get("leisure") != "pitch" or tags.get("sport") not in (
        "soccer",
        "tennis",
        "basketball",
        "handball",
        "volleyball",
        "field_hockey",
    ):
        return
    for pitch in polygons(shape):
        if pitch.interiors or pitch.area < 80:
            continue
        if pitch.area < 0.95 * geo.minimum_rotated_rectangle(pitch).area:
            continue
        edge = pitch.buffer(-0.4, join_style="mitre")
        if not edge.is_empty:
            yield from polygons(edge.difference(edge.buffer(-0.1, join_style="mitre")))


def scan(path, city, limit):
    """Pass entire multipolygons through libosmium, retaining inner courtyards and islands."""
    source = osmium.FileProcessor(path).with_areas()
    factory = osmium.geom.WKBFactory()
    layers = defaultdict(list)
    wkb = []
    records = []
    points = []
    details = []
    for obj in source:
        if not obj.tags:
            continue
        if obj.is_node():
            kind = fixture(obj.tags)
            if not kind and storefront(obj.tags):
                kind = "shop"
            if kind:
                points.append((obj.location.lon, obj.location.lat))
                details.append((kind, obj.id, obj.tags.get("height")))
        elif obj.is_area():
            kind = area_kind(obj.tags)
            if kind:
                wkb.append(factory.create_multipolygon(obj))
                records.append(
                    (
                        kind,
                        obj.id,
                        dict(obj.tags)
                        if kind in ("building", "part", "court_green", "court_red")
                        else None,
                    )
                )
        elif obj.is_way():
            if (
                obj.tags.get("amenity") == "bicycle_parking"
                and obj.tags.get("bicycle_parking") == "stands"
                and obj.tags.get("indoor", "no") == "no"
                and obj.tags.get("location", "surface") == "surface"
                and obj.tags.get("level", "0") == "0"
                and len(obj.nodes) >= 4
                and obj.is_closed()
                and all(n.location.valid() for n in obj.nodes)
            ):
                points_xz = [city.project(n.lon, n.lat) for n in obj.nodes]
                layers["stands"].extend(
                    bike_stands.rows(points_xz, obj.tags.get("capacity"))
                )
                continue
            passage = obj.tags.get("tunnel") == "building_passage" or obj.tags.get(
                "covered"
            ) in ("arcade", "colonnade")
            if (
                (not passage and obj.tags.get("tunnel", "no") != "no")
                or obj.tags.get("indoor") == "yes"
                or obj.tags.get("location") == "underground"
            ):
                continue
            if passage and obj.tags.get("highway"):
                kind = "passage"
            elif obj.tags.get("natural") == "tree_row":
                kind = "row"
            elif edge := barrier(obj.tags):
                kind = edge
            elif (
                obj.tags.get("highway")
                in ("path", "footway", "steps", "pedestrian", "cycleway")
                and obj.tags.get("area") != "yes"
            ):
                kind = "path"
            else:
                continue
            if len(obj.nodes) < 2 or not all(n.location.valid() for n in obj.nodes):
                continue
            line = geo.transform(
                geo.LineString([(n.lon, n.lat) for n in obj.nodes]),
                city.project,
                interleaved=False,
            )
            if line.length > 0 and limit.intersects(line):
                for part in geo.get_parts(line.intersection(limit)):
                    if part.geom_type == "LineString" and part.length > 0.05:
                        if kind == "passage":
                            width = number(obj.tags.get("width")) or 3
                            layers[kind].append(
                                part.buffer(min(width, 10) / 2, quad_segs=2)
                            )
                            continue
                        layers[kind].append(part)
                        if (
                            kind == "path"
                            and obj.tags.get("footway") == "sidewalk"
                            and obj.tags.get("bridge", "no") == "no"
                        ):
                            width = number(obj.tags.get("width")) or 2.4
                            layers["walk"].append((part, min(max(width, 0.8), 8)))
    if points:
        for xz, info in zip(
            np.column_stack(city.project(*np.array(points).T)), details
        ):
            if geo.contains_xy(limit, *xz):
                if info[0] == "shop":
                    layers["shop"].append(geo.Point(xz))
                else:
                    layers["point"].append((xz, *info))
    geometries = geo.transform(geo.from_wkb(wkb), city.project, interleaved=False)
    for shape, (kind, ident, tags) in zip(geometries, records):
        if not shape.intersects(limit):
            continue
        if not shape.is_valid:
            shape = geo.make_valid(shape)
        if kind in ("court_green", "court_red"):
            plan = shape.simplify(0.1)
            layers[kind].extend(polygons(plan.intersection(limit)))
            for line in sidelines(plan, tags):
                layers["court_white"].extend(polygons(line.intersection(limit)))
        elif tags is not None:
            for poly in polygons(shape.simplify(0.15)):
                if poly.area > 2 and poly.intersects(limit):
                    layers[kind].append((poly, ident, tags))
        else:
            layers[kind].extend(polygons(shape.intersection(limit).simplify(0.22)))
    return layers


def footprints(layers, heights=None):
    """Let detailed parts replace the corresponding area of their outline."""
    parts = layers["part"]
    index = geo.STRtree([p for p, _, _ in parts])
    parents = {}
    # A standalone closed outer way can also have a building tag. Prefer
    # the multipolygon with courtyards over its duplicate filled outline.
    unique = {}
    for shape, ident, tags in layers["building"]:
        key = shape.exterior.normalize().wkb
        previous = unique.get(key)
        if previous is None or len(shape.interiors) > len(previous[0].interiors):
            unique[key] = (shape, ident, tags)
    for shape, ident, tags in unique.values():
        cut = []
        raised = []
        members = []
        for i in index.query(shape, predicate="intersects"):
            part, _, detail = parts[i]
            if not shape.covers(part.representative_point()):
                continue
            parents[i] = tags
            members.append(i)
            if number(detail.get("min_height")) or number(
                detail.get("building:min_level")
            ):
                raised.append(part)
            else:
                cut.append(part)
        if members and heights is not None:
            # A tower and its lower podium can share a facade treatment.
            # Keep their measured roof elevations independent.
            peak = max(number(parts[i][2].get("height")) for i in members)
            if peak >= 42:
                heights[ident] = peak
                for i in members:
                    heights[parts[i][1]] = peak
        # Roofs and raised arcades can cover a whole outline. In that case
        # extruding it from the ground would fill the space beneath them.
        if (
            raised
            and shape.difference(geo.union_all(cut + raised)).area < shape.area * 0.03
        ):
            continue
        if cut:
            rest = shape.difference(geo.union_all(cut))
            if rest.area < shape.area * 0.03:
                continue
            for poly in polygons(rest):
                if poly.area > 3:
                    yield poly, ident, tags
        else:
            yield shape, ident, tags
    for i, (shape, ident, tags) in enumerate(parts):
        parent = parents.get(i, {})
        if tags.get("roof:shape") and tags["roof:shape"] != parent.get("roof:shape"):
            # A steeple's roof is independent of the nave below it.
            parent = {
                k: v
                for k, v in parent.items()
                if k not in ("roof:height", "roof:levels")
            }
        yield shape, ident, parent | tags


@dataclass(slots=True)
class Block:
    shape: object
    height: float
    bottom: float
    floors: int
    style: str
    roof: str
    pitch: float
    material: str
    across: bool
    seed: int
    shop: bool
    residential: bool
    supports: list | None = None
    permits: tuple = ()
    belfry: bool = False
    institutional: bool = False
    colour: str | None = None


def describe(shape, ident, tags, entry, country, survey=None, occupied=False, peak=0):
    """Explicit dimensions take precedence over register counts and typology."""
    kind = tags.get("building:part")
    if not kind or kind == "yes":
        kind = tags.get("building")
    small = (
        kind
        in (
            "shed",
            "garages",
            "garage",
            "hut",
            "kiosk",
            "carport",
            "roof",
            "service",
            "barn",
        )
        or shape.area < 34
    )
    belfry = kind == "bell_tower" or tags.get("tower:type") == "bell_tower"
    church = (
        belfry
        or kind in ("church", "cathedral", "chapel", "mosque", "synagogue")
        or entry.use == 1272
    )
    shop = (
        occupied
        or storefront(tags)
        or kind in ("retail", "kiosk", "hotel")
        or entry.use in (1211, 1230)
    )
    survey = survey or {}
    age = number(tags.get("start_date")) or entry.year or survey.get("year")
    historic = age <= 1914 if age else survey.get("era") == "historic"
    residential = kind in (
        "residential",
        "apartments",
        "house",
        "detached",
        "terrace",
        "semidetached_house",
    ) or entry.use in (1110, 1121, 1122, 1130)
    institutional = kind in (
        "public",
        "government",
        "civic",
        "university",
        "school",
        "college",
        "hospital",
        "kindergarten",
        "museum",
        "townhall",
        "fire_station",
    ) or tags.get("amenity") in (
        "school",
        "university",
        "kindergarten",
        "hospital",
        "courthouse",
        "townhall",
        "library",
        "fire_station",
        "police",
    )
    # OSM way areas have even IDs, relations odd. Vary bays independently
    # of that parity and of the row order in the extract.
    seed = (ident >> 1) ^ (ident >> 12)
    minimum = round(number(tags.get("building:min_level")))
    base = number(tags.get("min_height")) or minimum * 3.1
    total = number(tags.get("height"))
    floors = round(number(tags.get("building:levels")) or entry.floors)
    roof = tags.get("roof:shape")
    if not roof and not small and not church and not base:
        roof = survey.get("roof")
    # A low shop and a multi-storey office block can both be tagged
    # commercial. Require evidence of the roofline as well as the size.
    commercial = (
        kind == "commercial"
        and floors >= 4
        and not (tags.get("heritage") or tags.get("historic"))
        and (not age or age >= 1950)
        and tags.get("building:material") not in ("marble", "sandstone")
        and (
            roof == "flat"
            or (
                not roof
                and tags.get("roof:levels") == "0"
                and not number(tags.get("roof:height"))
            )
        )
    )
    modern = not historic and (
        kind
        in (
            "office",
            "industrial",
            "warehouse",
            "train_station",
            "parking",
            "factory",
            "supermarket",
        )
        or commercial
        or (age >= 1950 if age else survey.get("era") == "modern")
    )
    if small and shop and kind in ("kiosk", "yes", "retail", "commercial"):
        style = "cream"
    elif small or church or kind in ("tower", "castle", "fortress"):
        style = "masonry"
    elif tags.get("building:material") == "glass":
        style = "glass"
    elif kind == "hotel" or tags.get("tourism") == "hotel" or entry.use == 1211:
        style = "hotel"
    # Cladding tags describe the opaque portions of an occupied building.
    # They must not replace several storeys of windows with a solid wall.
    elif tags.get("historic") or (institutional and not modern):
        style = "civic"
    elif historic:
        style = ("palace", "cream", "civic")[seed % 3]
    elif modern:
        style = ("flat" if seed % 4 else "cream") if residential else "office"
    elif tags.get("building:material") in ("marble", "sandstone"):
        style = "civic"
    else:
        styles = ["flat", "cream", "civic", "palace", "flat", "cream"]
        style = styles[seed % len(styles)]
    # Surveyed roof medians can include a low rear extension. Reject a
    # conflict with explicit floors or the base of an elevated volume.
    measured = survey.get("height") or 0
    if (
        not total
        and not base
        and (not small or (shop and measured <= 5.7))
        and not church
        and 3 <= measured <= 200
        and (not floors or 2.5 <= measured / floors <= 5.7)
    ):
        total = measured
    if not floors and not total:
        if small:
            floors = 1
        elif (
            kind in ("house", "terrace", "detached", "semidetached_house")
            or shape.area < 95
        ):
            floors = 2
        else:
            floors = (5 if country == "FR" else 4) + (seed % 3 - 1)
    floors = min(100, max(1, floors - minimum)) if floors else 0
    if not total and church:
        total = 22 if shape.area > 200 else 11
    if kind == "roof":
        total = total or max(base + 0.4, 3.4)
        base = max(0, total - 0.35)
    if not roof:
        if (
            small
            or (modern and not (residential and floors <= 3))
            or (total and total >= 28)
        ):
            roof = "flat"
        else:
            roof = "gabled" if residential and floors < 4 and seed % 2 else "hipped"
    extra = number(tags.get("roof:height")) or number(tags.get("roof:levels")) * 2.3
    if roof == "flat":
        extra = 0
    elif not extra and roof in ("onion", "dome", "cone"):
        aspect = {"onion": 2.35 if belfry else 1.0, "dome": 0.45, "cone": 0.85}
        extra = min(42, np.sqrt(shape.area) * aspect[roof])
    elif not extra:
        extra = min(4.5, np.sqrt(shape.area) * 0.15)
        if roof == "mansard":
            extra = min(4.5, max(2.8, extra * 1.3))
        if survey and floors and total:
            extra = min(extra, max(0, total - 2.5 * floors))
    extra = min(extra, max(0, (total - base) * 0.45)) if total else extra
    if not floors:
        floors = min(100, max(1, round((total - base - extra) / 3.4)))
    if not total:
        total = base + floors * (2.9 if small else 3.25) + extra
    # Infer curtain walls only for tall, modern commercial buildings
    # with no recorded cladding. Explicit glass also covers low offices.
    skyline = max(total, peak)
    if (
        not tags.get("building:material")
        and not tags.get("historic")
        and (not age or age >= 1950)
        and not historic
        and roof == "flat"
        and (
            (kind == "office" and (floors >= 12 or skyline >= 42))
            or (style == "hotel" and skyline >= 60)
        )
    ):
        style = "glass"
    material = tags.get("roof:material")
    color = tags.get("roof:colour")
    if not (material or color):
        material = survey.get("material")
    cover = "roof"
    if material in ("green", "grass", "vegetation"):
        cover = "roof_green"
    elif material in ("metal", "tin", "zinc", "concrete"):
        cover = "roof_metal"
    elif (
        material == "slate"
        or color in ("gray", "grey", "darkgrey", "black")
        or roof == "onion"
        and not (material or color)
    ):
        cover = "roof_slate"
    elif roof == "flat" and not material:
        cover = "roof_metal"
    elif country == "FR" and not material:
        cover = "roof_slate"
    if base >= total or total > 500:
        return None
    return Block(
        geo.orient_polygons(shape, exterior_cw=True),
        total - extra,
        base,
        floors,
        style,
        roof,
        extra,
        cover,
        tags.get("roof:orientation") == "across",
        seed,
        shop,
        residential,
        belfry=belfry,
        institutional=institutional,
        colour=color.lower()
        if color and re.fullmatch("#[a-fA-F0-9]{6}", color)
        else None,
    )


def tree_exclusion(decks):
    """Upper decks are absent from the asphalt used to place ground props.

    Keep the full span and its sidewalks clear of trunks across cell seams.
    Use the same metre of clearance and quantization allowance as roads.
    """
    if not decks:
        return None
    mask = geo.union_all([d.slab.buffer(1.04) for d in decks.values()])
    geo.prepare(mask)
    return mask


def terrain(mesh, surface, points, heights, repeat):
    if len(points):
        # Shift whole repeats so distant cities fit the signed UV channel.
        uv = points / repeat
        uv -= np.floor(uv.mean(axis=0))
        mesh(surface, np.column_stack([points[:, 0], heights, points[:, 1], uv]))


class Context:
    def __init__(self, blocks, layers, measured=None, survey=None, inventory=None):
        self.measured = measured
        self.index_blocks(blocks)
        self.passages = layers["passage"]
        # Higher-priority surfaces cut later ones. Sports lines are part
        # of the ground, and never enter either renderer's lane paint.
        self.cover = {
            kind: geo.STRtree(layers[kind])
            for kind in (
                "court_white",
                "court_red",
                "court_green",
                "earth",
                "paving",
                "wood",
                "grass",
                "park",
            )
        }
        self.paths = geo.STRtree(layers["path"])
        self.sidewalks = geo.STRtree(
            [
                line.simplify(0.045).buffer(width / 2, quad_segs=3)
                for line, width in layers["walk"]
            ]
        )
        # Roads.emit raises both surveyed and OSM sidewalks. Use both
        # indexes for the feet of furniture, including wide promenades.
        self.walk_indexes = (
            (self.sidewalks, survey.sidewalks) if survey else (self.sidewalks,)
        )
        self.barriers = {
            kind: geo.STRtree(layers[kind])
            for kind in ("rail", "fence", "post", "hedge")
        }
        # Merge adjacent ways before computing banks. A river often
        # consists of many polygons split at bridge centre lines.
        lakes, rivers = [
            list(polygons(geo.union_all(layers[k], grid_size=0.01)))
            for k in ("lake", "water")
        ]
        self.water = geo.STRtree(lakes + rivers)
        self.spans = geo.STRtree(layers["span"])
        self.lakes = len(lakes)
        self.heights = {}
        self.objects = list(layers["point"])
        self.stands = geo.STRtree(layers["stands"])
        self.lamps = geo.STRtree(
            [geo.Point(pt) for pt, kind, *_ in self.objects if kind == "lamp"]
        )
        stems = geo.STRtree(
            [geo.Point(pt) for pt, kind, *_ in self.objects if kind == "tree"]
        )
        bays = geo.union_all(survey.bays) if survey and survey.bays else None
        for line in layers["row"]:
            points = geo.line_interpolate_point(line, np.arange(0, line.length, 7.5))
            if bays is not None:
                survey.align_row(points, bays)
            free = np.ones(len(points), bool)
            free[stems.query(points, predicate="dwithin", distance=3.5)[0]] = False
            self.objects.extend(
                (pt, "tree", i, None)
                for i, pt in enumerate(geo.get_coordinates(points[free]))
            )
        if inventory:
            inventory.apply(self)
        self.points = geo.STRtree([geo.Point(pt) for pt, *_ in self.objects])

    def index_blocks(self, blocks):
        self.blocks = blocks
        self.solids = geo.STRtree([b.shape for b in blocks])
        self.centers = geo.STRtree([b.shape.centroid for b in blocks])

    def clear_roads(self, asphalt):
        """Reconcile building outlines with the compiled road, before tiling.

        Small overlaps are usual where OSM carriageway widths are inferred.
        Trim those facades. For passages through a building keep the upper
        floors intact, with their supports on solid ground beside the road.
        """
        nearby = defaultdict(list)
        shapes = np.asarray([*asphalt, *self.passages], dtype=object)
        segments, walls = self.solids.query(shapes, predicate="intersects")
        for j, i in zip(segments, walls):
            if self.blocks[i].bottom < 3.9:
                nearby[i].append(j)
        result = []
        for i, block in enumerate(self.blocks):
            if i not in nearby:
                result.append(block)
                continue
            ids = nearby[i]
            mask = geo.union_all(shapes[ids], grid_size=0.001)
            cut = mask.buffer(0.82, quad_segs=2, join_style="mitre")
            shape = block.shape
            parts = [
                geo.orient_polygons(poly.simplify(0.13), exterior_cw=True)
                for poly in polygons(shape.difference(cut))
                if poly.area >= 3 and not poly.buffer(-0.35).is_empty
            ]
            if not parts:
                continue
            through = sum(part.area >= shape.area * 0.08 for part in parts) >= 2
            passage = any(j >= len(asphalt) for j in ids)
            if (through or passage) and block.floors >= 2 and block.height >= 6:
                result.append(replace(block, supports=parts))
            else:
                result.extend(replace(block, shape=part) for part in parts)
        self.index_blocks(result)

    def has_lamp(self, pt, distance=12):
        return bool(
            len(self.lamps.query(geo.Point(pt), predicate="dwithin", distance=distance))
        )

    def walks(self, tile):
        """Union explicit sidewalk widths before generating kerbs and clipping."""
        ids = self.sidewalks.query(tile)
        if not len(ids):
            return geo.Polygon()
        return geo.union_all(self.sidewalks.geometries[ids], grid_size=0.00001)

    def walk_surface(self, pts, dist):
        on_walk = dist <= 1.92
        for index in self.walk_indexes:
            on_walk[index.query(pts, predicate="intersects")[0]] = True
        return on_walk

    def surface(self, i, points, level):
        """Use a lake's offshore elevation across all tiles. Narrow channels
        follow the local gradient of the DEM instead of one regional datum."""
        if i not in self.heights:
            shape = self.water.geometries[i]
            x0, z0, x1, z1 = shape.bounds
            lake = i < self.lakes
            step = max(10, max(x1 - x0, z1 - z0) / 36) if lake else 10
            samples = np.mgrid[x0:x1:step, z0:z1:step].reshape(2, -1).T
            deep = shape.buffer(-12 if lake else -2)
            inside = samples[geo.contains_xy(deep, *samples.T)]
            if not len(inside):
                inside = geo.get_coordinates(shape.representative_point())
            if lake or len(inside) < 12:
                self.heights[i] = (
                    None,
                    np.median(level(inside)) - (0.5 if lake else 1.05),
                )
            else:
                # Use nearby lower elevations to avoid raising river water to
                # a bridge deck on a DEM which includes the carriageway.
                index = cKDTree(inside)
                _, nearby = index.query(inside, k=min(52, len(inside)))
                self.heights[i] = (
                    index,
                    np.percentile(level(inside)[nearby], 25, axis=1) - 0.65,
                )
        index, height = self.heights[i]
        if index is None:
            return np.full(len(points), height)
        d, near = index.query(points, k=8)
        return np.average(height[near], axis=1, weights=1 / (100 + d * d))

    def water_level(self, xz, level):
        """Lower the coarse 8m base terrain under and just beyond the shore."""
        xz = np.asarray(xz)
        heights = level(xz).copy()
        samples, ids = self.water.query(geo.points(xz), predicate="dwithin", distance=5)
        for i in np.unique(ids):
            at = samples[ids == i]
            heights[at] = np.minimum(heights[at], self.surface(i, xz[at], level) - 1.35)
        return heights

    def banks(self, tile, level, mesh):
        water = geo.Polygon()
        edges = []
        for i in sorted(self.water.query(tile, predicate="dwithin", distance=18)):
            shape = self.water.geometries[i]
            wet = shape.intersection(tile).difference(water)
            if not wet.is_empty:
                pts = ground.triangles(
                    wet, tile, step=64 if i < self.lakes else 16
                ).reshape(-1, 2)
                terrain(mesh, "water", pts, self.surface(i, pts, level), 7)
                water = water.union(wet)
            shore = shape.boundary.intersection(tile.buffer(18))
            for j in self.water.query(shore, predicate="dwithin", distance=0.15):
                if j != i:
                    shore = shore.difference(self.water.geometries[j].buffer(0.16))
            if shore.is_empty:
                continue
            edges.append(shore)
            # Cut the surveyed shoreline, never the clipped water boundary.
            # The latter would create walls between adjacent tiles.
            lines = geo.get_parts(shore.intersection(tile))
            xy, ids = geo.get_coordinates(geo.segmentize(lines, 4), return_index=True)
            starts = np.flatnonzero(ids[1:] == ids[:-1])
            if len(starts):
                indices = (starts[:, None] + [0, 1, 0, 0, 1, 1]).ravel()
                y = self.surface(i, xy, level)
                top = np.maximum(y + 0.05, level(xy))
                h = np.where(
                    np.tile([1, 1, 0, 0, 1, 0], len(starts)),
                    top[indices],
                    y[indices] - 0.25,
                )
                terrain(mesh, "stone", xy[indices], h, 3)
        if edges:
            # Replace the affected strip of terrain right to the water's edge.
            bank = (
                geo.buffer(geo.union_all(edges), 17, quad_segs=2)
                .intersection(tile)
                .difference(water)
            )
            pts = ground.triangles(bank, tile, step=8).reshape(-1, 2)
            terrain(mesh, "earth", pts, level(pts) - 0.26, 7)
        return water

    def emit(self, bounds, level, roads, mesh, prop):
        x0, z0, x1, z1 = bounds
        tile = geo.box(*bounds)
        fronts = []
        for i in sorted(self.centers.query(tile)):
            c = self.centers.geometries[i]
            if x0 <= c.x < x1 and z0 <= c.y < z1:
                building_mesh(self.blocks[i], level, mesh, fronts)
        fittings(fronts, roads, self.solids, mesh, prop)
        water = self.banks(tile, level, mesh)
        occupied = roads.union(water)
        areas = {}
        for kind, tree in self.cover.items():
            nearby = tree.geometries[tree.query(tile)]
            if not len(nearby):
                continue
            plan = geo.union_all(
                geo.intersection(nearby, tile), grid_size=0.01
            ).difference(occupied)
            if plan.is_empty:
                continue
            occupied = occupied.union(plan)
            if kind in ("wood", "park"):
                routes = self.paths.geometries[
                    self.paths.query(plan, predicate="intersects")
                ]
                if len(routes):
                    path = geo.union_all(
                        geo.buffer(routes, 0.92, quad_segs=2), grid_size=0.01
                    ).intersection(plan)
                    pts = ground.triangles(path, tile, step=8).reshape(-1, 2)
                    terrain(mesh, "paving", pts, level(pts) - 0.05, 3)
                    plan = plan.difference(path)
            areas[kind] = plan
            # Drape against the same eight-metre grid as the base terrain.
            # Coarser triangles cut across steep slopes and expose the base.
            pts = ground.triangles(plan, tile, step=8).reshape(-1, 2)
            terrain(
                mesh,
                "grass" if kind in ("wood", "park") else kind,
                pts,
                level(pts) - 0.05,
                5,
            )
        self.furniture(bounds, tile, areas, roads, level, prop)
        bike_stands.emit(self, bounds, tile, roads, level, prop)
        if not roads.is_empty:
            self.boundaries(bounds, tile, roads, level, prop)

    def boundaries(self, bounds, tile, roads, level, prop):
        """Own each full panel by its midpoint and check its entire footprint.

        Segment before clipping so the posts line up when a fence crosses
        the seam. Rows of bollards are points rather than connected panels.
        """
        x0, z0, x1, z1 = bounds
        for kind, index in self.barriers.items():
            nearby = index.geometries[sorted(index.query(tile))]
            if not len(nearby):
                continue
            xyz, ids = geo.get_coordinates(
                geo.segmentize(geo.simplify(nearby, 0.06), 2.1), return_index=True
            )
            i = np.flatnonzero(ids[:-1] == ids[1:])
            center = (xyz[i] + xyz[i + 1]) / 2
            delta = xyz[i + 1] - xyz[i]
            length = np.linalg.norm(delta, axis=1)
            x, z = center.T
            keep = (x >= x0) & (x < x1) & (z >= z0) & (z < z1) & (length > 0.25)
            if not keep.any():
                continue
            pts = geo.points(center)
            footprint = (
                pts
                if kind == "post"
                else geo.linestrings(np.stack([xyz[i], xyz[i + 1]], axis=1))
            )
            dist = geo.distance(footprint, roads)
            margin = 0.62 if kind == "hedge" else 0.32
            keep &= (dist > margin) & (dist <= 16)
            # Bridge sides are clipped to water in bridge_decks. All
            # ordinary roadside furniture must stay clear of the water.
            for tree in (
                (self.solids,) if kind == "parapet" else (self.solids, self.water)
            ):
                keep[tree.query(footprint, predicate="intersects")[0]] = False
            # A mapped trunk takes precedence over inferred post spacing.
            keep[
                self.points.query(footprint, predicate="dwithin", distance=0.35)[0]
            ] = False
            if not keep.any():
                continue
            raised = kind == "parapet" or self.walk_surface(pts, dist)
            height = level(center) + np.where(raised, 0.13, -0.32)
            for j in np.flatnonzero(keep):
                angle = np.arctan2(delta[j, 0], delta[j, 1])
                size = 1 if kind == "post" else length[j] / 2.1
                prop(
                    "rail" if kind == "parapet" else kind,
                    x[j],
                    height[j],
                    z[j],
                    angle,
                    size,
                )

    def inferred(self, bounds, area, spacing):
        """Jitter a shared grid, then clip, so tile boundaries leave no gaps."""
        x0, z0, x1, z1 = bounds
        grid = (
            np.mgrid[
                x0 // spacing - 1 : x1 // spacing + 2,
                z0 // spacing - 1 : z1 // spacing + 2,
            ]
            .reshape(2, -1)
            .T
        )
        sites = spacing * (
            grid + 0.32 * np.sin(grid @ np.array([[12.71, 5.48], [-1.93, 8.29]]))
        )
        x, z = sites.T
        keep = (x >= x0) & (x < x1) & (z >= z0) & (z < z1) & geo.contains_xy(area, x, z)
        if self.measured is not None and keep.any():
            i = np.flatnonzero(keep)
            radius = len(self.measured) // 2
            u, v = np.floor(sites[i] + radius).astype(int).T
            keep[i] &= ~self.measured[v, u]
        if not keep.any():
            return []
        pts = geo.points(sites)
        for index, gap in (
            (self.points, spacing * 0.75),
            (self.paths, 1.9),
            (self.solids, 2.6),
        ):
            keep[index.query(pts, predicate="dwithin", distance=gap)[0]] = False
        return [(pt, "tree", 10 + np.cos(pt[0] * pt[1]) * 3) for pt in sites[keep]]

    def furniture(self, bounds, tile, areas, roads, level, prop):
        x0, z0, x1, z1 = bounds
        objects = []
        for i in sorted(self.points.query(tile)):
            pt, kind, ident, size = self.objects[i]
            if x0 <= pt[0] < x1 and z0 <= pt[1] < z1:
                h = (
                    (number(size) or 5.85 + (ident % 11) * 0.38)
                    if kind == "tree"
                    else 1
                )
                objects.append((pt, kind, min(h, 30)))
        for kind, spacing in (("wood", 11), ("park", 23)):
            if kind in areas:
                objects.extend(self.inferred(bounds, areas[kind], spacing))
        if not objects:
            return
        pts = geo.points([o[0] for o in objects])
        radius = {
            "rack": 1.7,
            "bench": 1.1,
            "shelter": 3.1,
            "fountain": 1.1,
            "tree": 1.04,
        }
        clear = np.array([radius.get(kind, 0.31) for _, kind, _ in objects])
        distance = np.nan_to_num(geo.distance(pts, roads), nan=np.inf)
        skip = distance < clear
        for index in (self.solids, self.water):
            skip[index.query(pts, predicate="dwithin", distance=clear)[0]] = True
        bases = level(geo.get_coordinates(pts)) - 0.32
        for name, area in areas.items():
            inside = geo.contains(area, pts)
            bases[inside] += 0.27
            if name.startswith("court_"):
                # Tall crowns beside a fence can project into the field.
                skip |= inside & np.array([kind == "tree" for _, kind, _ in objects])
        walk = self.walk_surface(pts, distance)
        bases[walk] = level(geo.get_coordinates(pts[walk])) + 0.13
        for i, (pt, kind, size) in enumerate(objects):
            if skip[i]:
                continue
            if kind == "tree":
                prop("tree", pt[0], bases[i] - 0.05, pt[1], 0, size)
                if walk[i] and distance[i] <= 12:
                    prop("grate", pt[0], bases[i], pt[1], 0, 1)
            elif kind == "post" and distance[i] <= 25:
                prop(kind, pt[0], bases[i], pt[1], 0, size)
            elif distance[i] <= 25:
                dx, dz = np.diff(
                    geo.get_coordinates(geo.shortest_line(roads, pts[i])), axis=0
                )[0]
                prop(kind, pt[0], bases[i], pt[1], np.arctan2(-dz, dx), size)


def read(path, city, gwr=None, canopy=None, survey=None, photos=None):
    d = city.radius + 160
    limit = geo.box(-d, -d, d, d)
    layers = scan(path, city, limit)
    if survey:
        layers["lake"] = survey.shorelines(layers["lake"])
    register = registry(city, gwr, limit)
    inventory = None
    if survey and survey.context:
        from municipal import Inventory

        inventory = Inventory(city, survey.context)
    blocks = []
    # A licensed shop or terrace can occupy a small, otherwise untagged
    # pavilion. Resolve occupancy before choosing its ground-floor material.
    permits = list(geo.points(inventory.shops)) if inventory else []
    shops = geo.STRtree(layers["shop"] + permits)
    heights = {}
    for shape, ident, tags in footprints(layers, heights):
        if not limit.contains(shape.centroid):
            continue
        entry = frontage.Building()
        if register:
            idx = register.index.query(shape, predicate="contains")
            if len(idx):
                i = geo.distance(
                    register.index.geometries[idx], shape.centroid
                ).argmin()
                entry = register.entries[idx[i]]
        data = inventory.building(shape) if inventory else None
        occupied = bool(len(shops.query(shape, predicate="intersects")))
        block = describe(
            shape,
            ident,
            tags,
            entry,
            city.country,
            data,
            occupied,
            heights.get(ident, 0),
        )
        if block:
            blocks.append(block)
    measured = None
    if canopy:
        measured = canopy_data.combine(
            city,
            canopy,
            layers["point"],
            layers["wood"] + layers["park"],
            layers["path"],
            photos=photos,
            walks=layers["walk"],
            water=layers["lake"] + layers["water"],
            sidewalks=survey.sidewalks if survey else None,
        )
    return Context(blocks, layers, measured, survey, inventory)
