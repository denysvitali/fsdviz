"""Stage public road polygons and use optional WGS84 municipal survey overlays.

Each <city>.geojson contains 'surface' polygons (road, walk, island, parking, rail) or
additional 'kind' polygons (bus, crossing). A crossing polygon is the
footprint of the whole marked crossing.
"""

import argparse
import json
import shutil
from collections import defaultdict
from pathlib import Path
from zipfile import ZipFile

import countries
import lombardy
import numpy as np
import requests
import shapely as geo
from build import TO_MERCATOR, TO_SWISS, swiss
from city import cities, select
from markings import stroke
from pyproj import Transformer
from requests.adapters import HTTPAdapter, Retry
from shapely.ops import substring

SWISS = {
    "bern": (
        "BE",
        "Amtliche Vermessung vereinfacht © Amt für Geoinformation des Kantons Bern",
    ),
    "zurich": ("ZH", "Amtliche Vermessung © GIS-ZH, Kanton Zürich"),
    "lugano": ("TI", "Misurazione ufficiale © Cantone Ticino"),
}

PARIS = {
    "chaussees": {"Chaussée": "road"},
    "trottoirs-emprises": {"Trottoir": "walk"},
    "passages-pietons": {"Passage piéton": "crossing"},
    "pistes-cyclables-et-couloirs-de-bus": {
        "Couloir mixte bus-vélo": "bus",
        "Couloir bus": "bus",
    },
}

# DBGT classes 010101 and 010102, carriageway and pedestrian subareas.
# Keep lateral parking out of the width probes for through lanes.
LOMBARDY = {
    33: ("AC_VEI", {"01": "road", "02": "road", "04": "parking", "06": "road"}),
    37: ("AC_PED", {"01": "walk", "03": "island", "07": "walk"}),
}
DBGT_CREDIT = "Regione Lombardia, DBGT 2.0 (CC BY 4.0)"


def vienna_file(cache):
    """Stream the annual city release to disk, then use its spatial index."""
    url = "https://www.wien.gv.at/ma41datenviewer/downloads/Wien/FMZK/FMZK_WIEN_20260112_GP.zip"
    cache.mkdir(exist_ok=True, parents=True)
    path = cache / "FMZK_WIEN_20260112.gpkg"
    if path.exists():
        return path
    packed, pending = path.with_suffix(".zip"), path.with_suffix(".tmp")
    try:
        with requests.get(url, stream=True, timeout=(15, 120)) as response:
            response.raise_for_status()
            with packed.open("wb") as target:
                for chunk in response.iter_content(1024 * 1024):
                    target.write(chunk)
        with (
            ZipFile(packed) as archive,
            archive.open("FMZK_WIEN_GP.gpkg") as src,
            pending.open("wb") as dst,
        ):
            shutil.copyfileobj(src, dst, 1024 * 1024)
        pending.replace(path)
    finally:
        packed.unlink(missing_ok=True)
        pending.unlink(missing_ok=True)
    return path


def stage_vienna(city, folder, cache, source=None):
    """MA 41 Flächen-Mehrzweckkarte. GDAL linearises curved parcel boundaries."""
    from pyogrio.raw import read

    path = source / "FMZK_WIEN_GP.gpkg" if source else vienna_file(cache)
    local = Transformer.from_crs(4326, 31256, always_xy=True)
    inverse = Transformer.from_crs(31256, 4326, always_xy=True)
    bbox = local.transform_bounds(*city.bounds(70))
    meta, _, wkb, columns = read(
        path,
        columns=["F_KLASSE", "KLASSE_SUB"],
        where="F_KLASSE IN (21,22,23,24,27,30,33) OR KLASSE_SUB IN (21,22,23,24,30,33)",
        bbox=bbox,
    )
    if meta["crs"] != "EPSG:31256":
        raise ValueError("Unexpected FMZK reference system")
    main, below = columns
    # Under covered passages, roofs and elevated railways use the ground surface.
    codes = np.where(np.isin(main, [12, 13, 27, 28, 29]), below, main)
    # At grade, keep each rail strip separate until a cross section confirms
    # carriageway on both sides of it. Dedicated tram and railway beds stay out.
    codes[(main == 27) & (below == 0)] = 27
    labels = {
        21: "road",
        22: "island",
        23: "walk",
        24: "walk",
        27: "rail",
        30: "road",
        33: "parking",
    }
    result = []
    clip = geo.box(*bbox)
    for start in range(0, len(wkb), 512):
        shapes = geo.from_wkb(wkb[start : start + 512])
        repair = ~geo.is_valid(shapes)
        shapes[repair] = geo.make_valid(shapes[repair], method="structure")
        pieces, row = geo.get_parts(geo.intersection(shapes, clip), return_index=True)
        keep = (geo.get_type_id(pieces) == 3) & (geo.area(pieces) > 1)
        pieces = geo.simplify(pieces[keep], 0.025)
        projected = geo.transform(pieces, inverse.transform, interleaved=False)
        for shape, code in zip(
            geo.set_precision(projected, 1e-8), codes[start + row[keep]], strict=True
        ):
            if code not in labels or shape.is_empty:
                continue
            geometry = geo.geometry.mapping(shape)
            result.append(
                {
                    "type": "Feature",
                    "properties": {"surface": labels[code]},
                    "geometry": geometry,
                }
            )
            # Crossing fields fill gaps in the carriageway and register paint.
            if code == 30:
                result.append(
                    {
                        "type": "Feature",
                        "properties": {"kind": "crossing"},
                        "geometry": geometry,
                    }
                )
    if not any(f["properties"].get("surface") == "road" for f in result):
        raise ValueError(f"No FMZK roads in {city.id}")
    return write(
        folder,
        city.id,
        "Datenquelle: Stadt Wien – data.wien.gv.at, FMZK 2026 (CC BY 4.0)",
        result,
    )


def stage_berlin(city, folder, source=None):
    """Use Berlin's 2014/15 road survey for corroboration, excluding old paint."""
    projection = Transformer.from_crs(4326, 25833, always_xy=True)
    w, s, e, n = projection.transform_bounds(*city.bounds(50))
    result = []
    for layer, label in [("cm_fahrbahn", "road"), ("cl_gehweg", "walk")]:
        if source:
            data = json.loads((source / f"berlin-{layer}.geojson").read_bytes())
        else:
            response = requests.get(
                "https://gdi.berlin.de/services/wfs/strassenbefahrung",
                params={
                    "service": "WFS",
                    "version": "2.0.0",
                    "request": "GetFeature",
                    "typeNames": f"strassenbefahrung:{layer}",
                    "srsName": "EPSG:4326",
                    "bbox": f"{int(w)},{int(s)},{int(e) + 1},{int(n) + 1},EPSG:25833",
                    "outputFormat": "application/json",
                },
                timeout=(15, 120),
            )
            response.raise_for_status()
            data = response.json()
        if not data["features"] or len(data["features"]) != int(data["numberMatched"]):
            raise ValueError(f"Incomplete Berlin WFS response for {layer}")
        for feature in data["features"]:
            result.append(
                {
                    "type": "Feature",
                    "geometry": feature["geometry"],
                    "properties": {"surface": label},
                }
            )
    return write(
        folder,
        city.id,
        "Straßenbefahrung 2014/2015 SenMVKU Berlin (dl-de-zero-2.0)",
        result,
    )


def lombardy_surfaces(city, source=None):
    """Use only at-grade surfaces from the regional topographic database."""
    result = []
    for layer, (prefix, zones) in LOMBARDY.items():
        export = source / f"dbgt-{layer}.geojson" if source else None
        fields = f"{prefix}_ZON,{prefix}_SED,{prefix}_LIV"
        for feature in lombardy.features(
            city, lombardy.TRANSPORT, layer, fields, export
        ):
            attrs = feature["properties"]
            # SED 01 is at grade. LIV 01 denotes an underpass. The first
            # two digits of a zone identify the class, e.g. 0101 is a road.
            if attrs[f"{prefix}_SED"] != "01" or attrs[f"{prefix}_LIV"] == "01":
                continue
            surface = zones.get((attrs[f"{prefix}_ZON"] or "")[:2])
            if surface and feature["geometry"]:
                feature.pop("id", None)
                feature["properties"] = {"surface": surface}
                result.append(feature)
    return result


def stage_lombardy(city, folder, source=None):
    result = lombardy_surfaces(city, source)
    if not result:
        raise ValueError(f"No DBGT road surfaces in {city.id}")
    return write(folder, city.id, DBGT_CREDIT, result)


def stage_paris(folder, source=None):
    """Clip the Ville de Paris Plan de Voirie (ODbL) to the city and apron."""
    west, south, east, north = cities["paris"].bounds(150)
    result = []
    for name, kind in PARIS.items():
        if source:
            data = json.loads((source / f"pvp-{name}.geojson").read_bytes())
        else:
            response = requests.get(
                "https://opendata.paris.fr/api/explore/v2.1/catalog/datasets/"
                f"plan-de-voirie-{name}/exports/geojson",
                params={
                    "select": "lib_classe,geo_shape",
                    "where": f"in_bbox(geo_point_2d, {south:.7f}, {west:.7f}, {north:.7f}, {east:.7f})",
                },
                timeout=(15, 90),
            )
            response.raise_for_status()
            data = response.json()
        start = len(result)
        for feature in data["features"]:
            label = kind.get(feature["properties"]["lib_classe"])
            if label and feature["geometry"]:
                feature["properties"] = {"kind": label}
                result.append(feature)
        if len(result) == start:
            raise ValueError(f"No features from Paris PVP {name}")
    return write(
        folder, "paris", "Ville de Paris, Plan de Voirie de Paris (ODbL)", result
    )


def swiss_surfaces(city, cache, canton):
    """Reuse the LCSF downloader for roads, paths and surveyed sidewalks."""
    cache.mkdir(parents=True, exist_ok=True)
    w, s, e, n = TO_MERCATOR.transform_bounds(*city.bounds(40))
    clip = geo.box(w, s, e, n)
    a, b, x, y = TO_SWISS.transform_bounds(w, s, e, n)
    inverse = Transformer.from_crs(3857, 4326, always_xy=True)
    with requests.Session() as session:
        retry = Retry(total=4, backoff_factor=1, status_forcelist=(429, 502, 503, 504))
        session.mount("https://", HTTPAdapter(max_retries=retry))
        surfaces = set()
        # Several thousand parcels can fit within one city. Fetch windows
        # sequentially and deduplicate complete features at their boundaries.
        for west in range(int(a), int(x) + 1, 2200):
            for south in range(int(b), int(y) + 1, 2200):
                rect = (
                    west,
                    south,
                    min(west + 2200, int(x) + 1),
                    min(south + 2200, int(y) + 1),
                )
                for label in [
                    {"strada_sentiero": "road"},
                    {"marciapiede": "walk"},
                    {"spartitraffico": "island"},
                    {"specchio_acqua": "lake"},
                ]:
                    for kind, shape in swiss(session, cache, rect, label, canton):
                        if not shape.is_valid:
                            shape = geo.make_valid(shape)
                        surfaces.update(
                            (kind, g)
                            for g in geo.get_parts(shape.intersection(clip))
                            if g.area > 1
                        )
    result = []
    for kind, surface in sorted(surfaces, key=lambda p: (p[0], p[1].wkb)):
        shape = geo.transform(surface, inverse.transform, interleaved=False)
        result.append(
            {
                "type": "Feature",
                "properties": {"surface": kind},
                "geometry": geo.geometry.mapping(geo.set_precision(shape, 1e-8)),
            }
        )
    return result


def stage_swiss(city, folder, cache):
    canton, credit = SWISS[city.group or city.id]
    result = swiss_surfaces(city, cache, canton)
    if not any(f["properties"]["surface"] == "road" for f in result):
        raise ValueError(f"No roads from LCSF for {city.id}")
    return write(folder, city.id, f"{credit}, via geodienste.ch", result)


def stage_lakes(city, folder, cache):
    """A shard may span Ticino, Lombardy and water on either side of the border."""
    area = geo.box(-city.radius, -city.radius, city.radius, city.radius)
    regions = {
        name
        for name, shape in countries.Countries(city, folder).areas
        if shape.intersection(area).area > 0
    }
    if not regions or regions - {"CH", "IT"}:
        raise ValueError(f"Missing or unexpected country coverage for {city.id}")
    result, credits = [], []
    if "CH" in regions:
        canton, credit = SWISS["lugano"]
        result.extend(swiss_surfaces(city, cache, canton))
        credits.append(f"{credit}, via geodienste.ch")
    if "IT" in regions:
        # The WFS already caches by window. Key the completed DBGT query by
        # its exact envelope too, including successful empty lake windows.
        key = "dbgt-" + "-".join(f"{v:.8f}" for v in city.bounds(150))
        path = cache / f"{key}.geojson"
        if path.exists():
            features = json.loads(path.read_bytes())["features"]
        else:
            features = lombardy_surfaces(city)
            write(cache, key, DBGT_CREDIT, features)
        result.extend(features)
        credits.append(DBGT_CREDIT)
    # Let transport, parsing and incomplete-page errors propagate. Never
    # replace a complete shard with one side of a failed cross-border read.
    if not any(f["properties"]["surface"] == "road" for f in result):
        raise ValueError(f"No surveyed roads on either side of {city.id}")
    return write(folder, city.id, " · ".join(credits), result)


def write(folder, name, source, features):
    collection = {
        "type": "FeatureCollection",
        "source": source,
        "features": features,
    }
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / f"{name}.geojson"
    temp = target.with_suffix(".geojson.tmp")
    temp.write_text(json.dumps(collection, separators=(",", ":")), encoding="utf-8")
    temp.replace(target)
    return target


def load(city, folder):
    """No network access during compilation. Missing overlays leave OSM intact."""
    if folder is None:
        return None
    path = Path(folder) / f"{city.id}.geojson"
    if not path.exists():
        return None
    layers = defaultdict(list)
    for feature in json.loads(path.read_bytes())["features"]:
        shape = feature["geometry"]
        if shape and shape["type"] in ("Polygon", "MultiPolygon"):
            props = feature["properties"]
            layers[props.get("kind") or props["surface"]].append(
                geo.geometry.shape(shape)
            )
    for key, values in layers.items():
        local = geo.transform(values, lambda xy: np.column_stack(city.project(*xy.T)))
        shapes = geo.get_parts(local)
        layers[key] = shapes[geo.is_valid(shapes) & (geo.area(shapes) > 1)]
    survey = Survey(
        layers["road"],
        layers["bus"],
        layers["crossing"],
        layers["walk"],
        layers["island"],
        layers["parking"],
        max_change=0.15 if (city.group or city.id) == "berlin" else None,
        rails=layers["rail"],
        lakes=layers["lake"],
    )
    if len(survey.lakes):
        # A cadastral lake parcel can end in open water at the national
        # boundary. Keep the rest of a shared lake in the adjacent country.
        areas = countries.Countries(city, folder).areas
        swiss = [area for country, area in areas if country == "CH"]
        r = city.radius + 4
        survey.lake_extent = geo.union_all(swiss) if swiss else geo.box(-r, -r, r, r)
    context = path.with_suffix(".context.geojson")
    if context.exists():
        survey.context = context
    return survey


def transverse(line, d):
    """Transverse survey probes in the local frame of a curved road."""
    a, points, b = geo.get_coordinates(
        geo.line_interpolate_point(line, [d - 1.5, d, d + 1.5])
    ).reshape(3, -1, 2)
    normals = (b - a)[:, ::-1] * [-1, 1]
    normals /= np.maximum(0.01, np.linalg.norm(normals, axis=1)[:, None])
    probes = geo.linestrings(
        np.stack([points - 22 * normals, points + 22 * normals], axis=1)
    )
    return probes, points, normals


def spans(tree, probes, points, normals):
    """Resolve adjacent parcels to continuous spans on each transverse probe."""
    i, j = tree.query(probes)
    out = [[] for _ in probes]
    if len(i):
        parts, parent = geo.get_parts(
            geo.intersection(probes[i], tree.geometries[j]), return_index=True
        )
        for shape, k in zip(parts, i[parent], strict=True):
            if shape.length < 0.1:
                continue
            u = (geo.get_coordinates(shape) - points[k]) @ normals[k]
            out[k].append((u.min(), u.max()))
    for row in out:
        merged = []
        for a, b in sorted(row):
            if merged and a <= merged[-1][1] + 0.08:
                merged[-1] = (merged[-1][0], max(merged[-1][1], b))
            else:
                merged.append((a, b))
        yield merged


def clipped(tree, area):
    ids = tree.query(area, predicate="intersects")
    shapes = geo.intersection(tree.geometries[ids], area, grid_size=0.001)
    return geo.union_all(shapes[geo.area(shapes) > 0], grid_size=0.001)


class Survey:
    def __init__(
        self,
        roads,
        buses,
        crossings,
        walks=(),
        islands=(),
        parking=(),
        max_change=None,
        rails=(),
        lakes=(),
    ):
        self.max_change = max_change
        self.context = None
        self.roads = geo.STRtree(roads)
        self.buses = geo.STRtree(buses)
        self.crossings = geo.STRtree(crossings)
        self.sidewalks = geo.STRtree(walks)
        self.islets = geo.STRtree(islands)
        self.parking = geo.STRtree(parking)
        self.rails = geo.STRtree(rails)
        self.lakes = lakes
        self.lake_extent = None
        self.bays = []
        self.stops = geo.STRtree([])

    def asphalt(self, area):
        """Surveyed pavement inside a caller-supplied corridor, in scene metres."""
        return clipped(self.roads, area)

    def shorelines(self, outlines):
        """Cut matching water bodies to the same survey as their quays."""
        if not len(self.lakes) or self.lake_extent is None:
            return outlines
        measured = geo.union_all(self.lakes, grid_size=0.01)
        result = [measured]
        for lake in outlines:
            inside = lake.intersection(self.lake_extent)
            # An isolated garden pond or a partial export is not evidence
            # that an entire surrounding, unsurveyed reservoir disappeared.
            if inside.area and inside.intersection(measured).area > 0.5 * inside.area:
                lake = lake.difference(self.lake_extent)
            if not lake.is_empty:
                result.append(lake)
        return result

    def walks(self, area):
        return clipped(self.sidewalks, area)

    def islands(self, area):
        return clipped(self.islets, area)

    def repair_junctions(self, edges, asphalt, verge):
        """Restore missed junction corners where straight road buffers diverge.

        Only a measured crossing bridging two ground-level arms can justify
        the extra road. Keep the graph, through-lane widths and paint intact.
        """
        if not self.roads or not self.crossings or self.max_change is not None:
            return
        # A newly recovered corner cannot support another nearby recovery.
        # Base each decision on the original fitted roads in any graph order.
        original = np.array(asphalt, dtype=object, copy=True)
        incident = defaultdict(list)
        for i, edge in enumerate(edges):
            if edge.bridge or edge.layer or edge.junction == "roundabout":
                continue
            incident[edge.a].append(i)
            if edge.b != edge.a:
                incident[edge.b].append(i)
        for node, ids in incident.items():
            if len(ids) < 3:
                continue
            edge = edges[ids[0]]
            center = geo.Point(edge.points[0 if node == edge.a else -1])
            radius = min(30, max(14, 3.2 * max(edges[i].width for i in ids)))
            hits = self.crossings.query(center, predicate="dwithin", distance=radius)
            if not len(hits):
                continue
            window = center.buffer(radius, quad_segs=6)
            fields = geo.intersection(self.crossings.geometries[hits], window)
            arms = original[ids]
            present = geo.union_all(geo.intersection(arms, window), grid_size=0.001)
            if not np.any(geo.area(geo.difference(fields, present)) > 1):
                continue
            # No isolated spurs and at most two extra lanes of flare.
            reach = present.buffer(7, quad_segs=3).intersection(window)
            measured = self.asphalt(reach)
            if self.rails:
                # Bridge narrow rail strips surrounded by the carriageway.
                # A separate track beyond its kerb has no far-side support.
                embedded = measured.buffer(1.8).buffer(-1.8)
                measured = measured.union(
                    clipped(self.rails, reach).intersection(embedded)
                )
            # Survey polygons can be simplified independently by a few cm.
            measured = measured.buffer(0.04, quad_segs=2).buffer(-0.04, quad_segs=2)
            for tree in (self.sidewalks, self.islets, self.parking):
                if tree:
                    measured = measured.difference(clipped(tree, reach))
            for part in geo.get_parts(measured.difference(present)):
                if not 5 < part.area < 230 or part.buffer(-0.55).is_empty:
                    continue
                if geo.area(geo.intersection(fields, part)).sum() < 1:
                    continue
                contact = part.buffer(0.08, quad_segs=2)
                shared = geo.length(geo.intersection(geo.boundary(arms), contact))
                if np.count_nonzero(shared > 1.5) < 2:
                    continue
                if any(
                    contact.distance(geo.Point(p)) < 4
                    for i in ids
                    for p in edges[i].chokers
                ):
                    continue
                owner = ids[shared.argmax()]
                patch = contact.intersection(measured)
                asphalt[owner] = asphalt[owner].union(patch)
                verge[owner] = verge[owner].union(patch)

    def sections(self, probes, points, normals):
        """Join only embedded rail strips, bounded by road on both sides."""
        roads = list(spans(self.roads, probes, points, normals))
        embedded = 0
        if self.rails:
            rails = spans(self.rails, probes, points, normals)
            for row, strips in zip(roads, rails, strict=True):
                joined = False
                for a, b in strips:
                    if b - a > 3.6:
                        continue
                    for i in range(len(row) - 1):
                        lo, end = row[i]
                        start, hi = row[i + 1]
                        if abs(a - end) <= 0.08 and abs(b - start) <= 0.08:
                            row[i : i + 2] = [(lo, hi)]
                            joined |= lo < 0 < hi
                            break
                embedded += int(joined)
        return roads, embedded

    def kerbs(self, edge, point, direction, normal):
        """Local crossing limits relative to the unchanged through-lane axis."""
        if (
            self.max_change is not None
            or edge.fixed_width
            or edge.layer
            or edge.bridge
            or edge.junction
            or edge.bay is not None
            or any(edge.parking)
            or not self.sidewalks
        ):
            return None
        # An intersection, turning pocket or parking opening can be much wider
        # than the crossing. Demand both measured kerbs over the zebra itself.
        points = point + np.arange(-2, 3)[:, None] * 1.5 * direction
        normals = np.broadcast_to(normal, points.shape)
        probes = geo.linestrings(
            np.stack([points - 22 * normal, points + 22 * normal], axis=1)
        )
        roads, embedded = self.sections(probes, points, normals)
        walks = spans(self.sidewalks, probes, points, normals)
        limits = np.full((len(points), 2), np.nan)
        for i, (road, walk) in enumerate(zip(roads, walks, strict=True)):
            for lo, hi in road:
                if (
                    lo < 0 < hi
                    and any(abs(b - lo) < 0.15 for a, b in walk)
                    and any(abs(a - hi) < 0.15 for a, b in walk)
                ):
                    limits[i] = lo, hi
        supported = limits[np.max(abs(limits - limits[2]), axis=1) <= 0.45]
        if len(supported) < 4:
            return None
        lo, hi = np.median(supported, axis=0)
        width = hi - lo
        lane = (width - sum(edge.cycle_width)) / edge.lanes
        half = edge.width / 2
        if (
            not 2.15 <= lane <= (5.0 if embedded >= 3 else 4.7)
            or abs(lo + hi) > 2.2
            or min(-lo, hi) < half - 0.72
            or max(-lo, hi) > half + 1.25
        ):
            return None
        return lo, hi

    def approaches(self, edge, line, station, kerbs, pattern):
        """Continue an aerial-confirmed crossing along surveyed kerbs.

        The mapped centreline can follow the through lanes on a wider street.
        Keep those lanes intact, stopping the extra pavement at intersections,
        nearby crossings, tight bends or abrupt changes in road width.
        """
        lo, hi = kerbs
        width = hi - lo
        half = edge.width / 2
        painted = (pattern.count - 1) * pattern.spacing + 0.5
        if (
            max(-lo, hi) < half + 0.25
            or not 0.74 * width <= painted <= width + 0.4
            or abs(pattern.distance) > 1.8
        ):
            return None
        nearby = [
            line.project(geo.Point(p)) - station
            for p in (*edge.crossings, *edge.chokers, *edge.tables, *edge.islands)
        ]
        station += pattern.distance
        strips = []
        for sign, room in ((-1, station), (1, line.length - station)):
            for offset in nearby:
                if sign * offset > 0.1:
                    room = min(room, sign * (offset - pattern.distance) - 5)
            if room < 14:
                continue
            d = np.arange(0, min(60, room - 1.6), 3)
            probes, p, n = transverse(line, station + sign * d)
            roads = spans(self.roads, probes, p, n)
            walks = spans(self.sidewalks, probes, p, n)
            limits = []
            for i, (road, walk) in enumerate(zip(roads, walks, strict=True)):
                if not i:
                    limits.append(kerbs)
                    continue
                left, right = next(((a, b) for a, b in road if a < 0 < b), (0, 0))
                lane = (right - left - sum(edge.cycle_width)) / edge.lanes
                # Allow a step at the crossing, where a kerb extension can
                # finish. Beyond it require slowly varying kerbs on both sides.
                if (
                    not 2.15 <= lane <= 4.7
                    or min(-left, right) < half - 0.72
                    or max(-left, right) > half + 3
                    or abs(left + right) > 2.9
                    or n[i] @ n[i - 1] < 0.98
                    or not any(
                        abs(b - left) < 0.15 or abs(a - right) < 0.15 for a, b in walk
                    )
                    or max(abs(left - limits[-1][0]), abs(right - limits[-1][1]))
                    > (1.65 if i == 1 else 0.48)
                ):
                    break
                limits.append((left, right))
            if len(limits) < 4:
                continue
            k = len(limits)
            # Fade to the graph width before the evidence runs out. Use
            # measured parcels as a final clip, retaining small kerb returns.
            widths = np.array(limits)
            fade = np.clip((d[k - 1] - d[:k]) / 7, 0, 1)[:, None]
            margins = widths * fade + np.array([-half + 0.12, half - 0.12]) * (1 - fade)
            sides = p[:k, None, :] + margins[:, :, None] * n[:k, None, :]
            strip = geo.Polygon(np.vstack([sides[:, 0], sides[::-1, 1]]))
            if strip.is_valid:
                strips.append(strip)
        if strips:
            return self.asphalt(geo.union_all(strips, grid_size=0.001))
        return None

    def fit(self, edge, rows=None):
        """Measure a stable road cross-section, preserving the graph centreline."""
        if edge.bridge or edge.layer or edge.junction == "roundabout":
            return
        line = geo.LineString(edge.points)
        if line.length < 18:
            return
        d = np.linspace(0.2, 0.8, 5) * line.length
        probes, points, normals = transverse(line, d)
        widths = []
        measured, embedded = self.sections(probes, points, normals)
        if (
            self.max_change is None
            and rows
            and self._bay(edge, line, rows, measured, probes, points, normals)
        ):
            return
        for row in measured:
            for left, right in row:
                # Reject an off-centre match to adjoining parking, a parallel
                # service road or the other side of a central reservation.
                if left < 0 < right and abs(left + right) <= min(
                    3, (right - left) * 0.3
                ):
                    widths.append(right - left)
        if len(widths) < 4:
            return
        width = float(np.median(widths))
        if (
            self.max_change is not None
            and abs(width - edge.width) > self.max_change * edge.width
        ):
            return
        # On an embedded tramway the road can vary by a parking bay's
        # width between blocks while still carrying the same through lanes.
        tolerance = 1.05 if embedded >= 4 else 0.65
        if np.count_nonzero(np.abs(np.array(widths) - width) <= tolerance) < 4:
            return
        lanes = edge.lanes
        # The legacy lane count can omit a single shared bus/bicycle lane.
        # Require measured room AND a bus corridor at the corresponding kerb.
        if (
            not edge.oneway
            and lanes == 2
            and not edge.forward
            and sum(edge.shared_bus) == 1
            and 8.3 <= width <= 10.5
        ):
            sign = 1 if edge.shared_bus[1] else -1
            matches = 0
            for row in spans(self.buses, probes, points, normals):
                if any(
                    2.3 <= hi - lo <= 4
                    and abs((lo + hi) / 2 - sign * (width - 3) / 2) < 0.7
                    for lo, hi in row
                ):
                    matches += 1
            if matches >= 3:
                lanes = 3
        usable = width - sum(edge.cycle_width) - 2 * sum(edge.parking)
        if 2.15 <= usable / lanes <= (5.0 if embedded >= 4 else 4.7):
            if lanes != edge.lanes:
                edge.lanes = lanes
                edge.forward = 1 + int(edge.shared_bus[1])
            edge.width = round(width, 2)

    def _bay(self, edge, line, rows, measured, probes, points, normals):
        """Recognise stable roadside strips where the OSM line follows traffic.

        A survey can include a parking lane in the same polygon as the road.
        Require corroborating kerb and tree-row geometry on the wider side.
        Keep the through lanes centred and do not infer parking paint.
        """
        if (
            edge.oneway
            or edge.lanes != 2
            or edge.junction
            or edge.highway not in ("residential", "unclassified", "tertiary")
            or edge.signals
            or edge.chokers
            or edge.tables
            or edge.islands
            or not 0 < edge.speed <= 50
            or not 32 <= line.length <= 135
            or any(edge.bus)
            or any(edge.parking)
            or any(edge.cycle)
        ):
            return False
        sides = np.array([[-a, b] for row in measured for a, b in row if a < 0 < b])
        if len(sides) < 4:
            return False
        median = np.median(sides, axis=0)
        narrow, wide = sorted(median)
        if not (
            2.7 <= narrow <= 3.85
            and 2.5 <= wide - narrow <= 3.9
            and np.sum(np.max(abs(sides - median), axis=1) < 0.55) >= 4
        ):
            return False
        sign = 1 if median[1] > median[0] else -1
        kerbs = spans(self.sidewalks, probes, points, normals)
        if (
            sum(
                any(abs((a if sign > 0 else -b) - wide) < 0.7 for a, b in row)
                for row in kerbs
            )
            < 4
        ):
            return False
        centres = geo.points(points + sign * (narrow + 1.15) * normals)
        nearby, _ = rows.query(centres, predicate="dwithin", distance=0.9)
        if len(np.unique(nearby)) < 4 or len(
            self.parking.query(line, predicate="dwithin", distance=wide)
        ):
            return False
        lane = substring(line, 7, line.length - 7)
        half = round(float(narrow), 2)
        strip = lane.buffer(sign * (half + 2.3), single_sided=True).difference(
            line.buffer(half)
        )
        if (
            not isinstance(strip, geo.Polygon)
            or strip.area < 30
            or not self.asphalt(strip).buffer(0.02).covers(strip)
        ):
            return False
        edge.width = 2 * half
        edge.bay = strip
        return True

    def align_row(self, points, bays):
        """Move interpolated row points inside a bay to the surveyed sidewalk."""
        for i in np.flatnonzero(geo.contains(bays, points)):
            nearest = self.sidewalks.nearest(points[i])
            if nearest is None:
                continue
            walk = self.sidewalks.geometries[nearest]
            a, b = geo.get_coordinates(geo.shortest_line(points[i], walk))
            distance = np.linalg.norm(b - a)
            if 0.2 < distance < 3:
                stem = geo.Point(b + (b - a) * (0.5 / distance))
                if walk.contains(stem) and bays.distance(stem) > 1.1:
                    points[i] = stem

    def crosswalk(self, point, direction, normal, half):
        """Fit white stripes to a matched crossing field, including its skew."""
        ids = self.crossings.query(geo.Point(point), predicate="dwithin", distance=1)
        if len(ids) != 1:
            return None
        shape = self.crossings.geometries[ids[0]]
        rect = geo.get_coordinates(shape.minimum_rotated_rectangle)[:4]
        if len(rect) != 4:
            return None
        vectors = np.diff(rect[:3], axis=0)
        lengths = np.linalg.norm(vectors, axis=1)
        axes = vectors / lengths[:, None]
        i = int(np.argmax(np.abs(axes @ normal)))
        across, along = axes[i], axes[1 - i]
        width, depth = lengths[i], lengths[1 - i]
        center = rect.mean(axis=0)
        if (
            abs(across @ normal) < 0.88
            or abs((center - point) @ direction) > 1.6
            or abs((center - point) @ normal) > 1.3
            or not 2.5 <= depth <= 7.5
            or not 1.45 * half <= width <= 2.55 * half
            or shape.area < 0.78 * width * depth
        ):
            return None
        limit = stroke(
            [point - 10 * direction, point + 10 * direction], 2 * half - 0.12
        )
        field = shape.intersection(limit)
        count = max(1, int(np.floor(width + 0.1)))
        bars = []
        for offset in np.arange(count) - (count - 1) * 0.5:
            p = center + offset * across
            bar = stroke([p - depth * along, p + depth * along], 0.5).intersection(
                field
            )
            if bar.area >= 0.25 * depth:
                bars.append(bar)
        return bars or None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "city",
        nargs="*",
        default=["paris"],
        help="Survey target(s), including complete @lugano and @como groups",
    )
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--cache", type=Path, help="Reusable survey and boundary download cache"
    )
    parser.add_argument(
        "--source",
        type=Path,
        help="Directory of saved pvp-*, dbgt-* or berlin-*.geojson exports or FMZK_WIEN_GP.gpkg",
    )
    parser.add_argument("--config", type=Path)
    args = parser.parse_args(argv)
    try:
        targets = select(args.city, args.config)
    except (KeyError, ValueError) as err:
        parser.error(f"Unknown survey target: {err}")
    for city in targets:
        if (city.group or city.id) not in {"paris", "como", "berlin", "vienna", *SWISS}:
            parser.error(f"No survey provider for {city.id}")
    if args.source and (
        len(targets) != 1 or targets[0].id not in {"paris", "como", "berlin", "vienna"}
    ):
        parser.error(
            "Use --source for one local export, or --cache for regional surveys"
        )
    cache = args.cache or args.out / "cache"
    borders = args.out / "countries.geojson"
    if (
        any(c.group in ("lugano", "como") and c.id != c.group for c in targets)
        and not borders.exists()
    ):
        countries.stage(args.out, cache)
    for city in targets:
        group = city.group or city.id
        if city.group in ("lugano", "como") and borders.exists() and not args.source:
            path = stage_lakes(city, args.out, cache)
        elif group in SWISS:
            path = stage_swiss(city, args.out, cache)
        elif city.id == "como":
            path = stage_lombardy(city, args.out, args.source)
        elif group == "berlin":
            path = stage_berlin(city, args.out, args.source)
        elif city.id == "vienna":
            path = stage_vienna(city, args.out, cache, args.source)
        else:
            path = stage_paris(args.out, args.source)
        print(path, flush=True)


if __name__ == "__main__":
    main()
