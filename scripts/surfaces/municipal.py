"""Stage optional street fixtures, commercial frontages and building surveys.

The intermediate file is plain WGS84 GeoJSON. Only geometry and physical
attributes enter the compiler. Business names and identifiers are not needed.
"""

import argparse
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
import requests
import shapely as geo
from city import cities
from requests.adapters import HTTPAdapter, Retry
from scipy.spatial import cKDTree

PARIS = "https://opendata.paris.fr/api/explore/v2.1/catalog/datasets/"
POSTS = "plan-de-voirie-mobiliers-urbains-bornes-barrieres-potelets"
APUR = "https://carto2.apur.org/apur/rest/services/OPENDATA/EMPRISE_BATIE_PARIS/MapServer/0/query"


def cached(cache):
    cache.mkdir(parents=True, exist_ok=True)
    session = requests.Session()
    session.mount(
        "https://",
        HTTPAdapter(
            max_retries=Retry(
                total=3, backoff_factor=1, status_forcelist=[429, 502, 503, 504]
            )
        ),
    )

    def fetch(url, params):
        key = hashlib.sha256(
            json.dumps([url, params], sort_keys=True).encode()
        ).hexdigest()[:20]
        path = cache / f"{key}.geojson"
        if path.exists():
            return json.loads(path.read_bytes())["features"]
        response = session.get(url, params=params, timeout=(15, 120))
        response.raise_for_status()
        features = response.json()["features"]
        tmp = path.with_suffix(".tmp")
        tmp.write_bytes(response.content)
        tmp.replace(path)
        return features

    return fetch


def point(kind, at, **properties):
    return {
        "type": "Feature",
        "geometry": {"type": "Point", "coordinates": [round(v, 8) for v in at]},
        "properties": {"kind": kind, **properties},
    }


def posts(city, rows):
    """PVP renders the 32 cm post symbol as a closed CAD circle. Reject
    bicycle hoops, barrier strokes and concentric symbols for larger fixtures.
    """
    for row in rows:
        shape = row["geometry"]
        if not shape or shape["type"] != "LineString":
            continue
        path = shape["coordinates"]
        if len(path) < 16 or path[0] != path[-1]:
            continue
        xy = np.asarray(path[:-1])[:, :2]
        center = xy.mean(axis=0)
        radius = np.linalg.norm(
            np.column_stack(city.project(*xy.T)) - city.project(*center), axis=1
        )
        if radius.min() > 0.15 and radius.max() < 0.17:
            yield point("post", center)


def paris_volume(attrs):
    """Normalize Apur roof codes and remote sensing measurements.

    Material A is the zinc/other group. Use metal as the visual default
    for this group only. A mapped material always takes precedence.
    """
    period = attrs["c_perconst"]
    era = (
        "historic"
        if period in (1, 2, 3)
        else "modern"
        if period in (7, 8, 9, 10, 11, 12)
        else None
    )
    roof = {1: "flat", 2: "gabled", 3: "gabled", 4: "mansard"}.get(
        attrs["c_forme_toit"]
    )
    area = attrs.get("shape_Area") or attrs.get("Shape_Area")
    if roof is None and area and (attrs["m2_penteinf10"] or 0) >= area * 0.9:
        roof = "flat"
    material = {"T": "tile", "V": "green", "M": "concrete", "A": "metal"}.get(
        attrs["c_toiture_mat"]
    )
    if not material and area:
        for key, name in (
            ("tuile", "tile"),
            ("mineral", "concrete"),
            ("vegetal", "green"),
            ("autre", "metal"),
        ):
            if (attrs["m2_" + key] or 0) > area * 0.6:
                material = name
    height, peak = attrs["h_med"], attrs["h_max"]
    # The measured maximum can be a tree, chimney or neighbouring wall.
    # Only accept a plausible rise above the median on a pitched roof.
    if roof in ("mansard", "gabled") and height and peak and 0 < peak - height <= 4.5:
        height = peak
    return {
        "kind": "building",
        "height": height,
        "year": attrs["an_const"],
        "era": era,
        "roof": roof,
        "material": material,
    }


def paris(city, fetch):
    def within(bounds):
        w, s, e, n = bounds
        return f"in_bbox(geo_point_2d, {s:.7f}, {w:.7f}, {n:.7f}, {e:.7f})"

    bounds = city.bounds(160)
    # Query bounded cells. The unfiltered CAD layer has many millions of
    # vertices, even for a single district.
    west, south, east, north = bounds
    xs = np.linspace(west, east, 5)
    ys = np.linspace(south, north, 5)
    for x0, x1 in itertools.pairwise(xs):
        for y0, y1 in itertools.pairwise(ys):
            rows = fetch(
                PARIS + POSTS + "/exports/geojson",
                {
                    "select": "geo_shape",
                    "where": "igds_level=13 and " + within((x0, y0, x1, y1)),
                },
            )
            yield from posts(city, rows)
            del rows

    rows = fetch(
        PARIS + "terrasses-autorisations/exports/geojson",
        {
            "select": "typologie,longueur,largeur,geo_shape",
            "where": within(bounds),
        },
    )
    for row in rows:
        props = row["properties"]
        kind = props["typologie"] or ""
        shape = row["geometry"]
        if (
            not shape
            or shape["type"] != "Point"
            or not kind.startswith(("TERRASSE", "ETALAGE", "ÉTALAGE"))
        ):
            continue
        yield point(
            "terrace" if kind.startswith("TERRASSE") else "shop",
            shape["coordinates"],
            width=props["longueur"],
            depth=props["largeur"],
        )

    offset = 0
    last = -1
    while True:
        rows = fetch(
            APUR,
            {
                "where": "1=1",
                "geometry": ",".join(f"{v:.7f}" for v in bounds),
                "geometryType": "esriGeometryEnvelope",
                "inSR": 4326,
                "outSR": 4326,
                "spatialRel": "esriSpatialRelIntersects",
                "outFields": (
                    "OBJECTID,an_const,c_perconst,h_med,h_max,Shape_Area,"
                    "m2_tuile,m2_mineral,m2_vegetal,m2_autre,m2_penteinf10,c_forme_toit,c_toiture_mat"
                ),
                "orderByFields": "OBJECTID",
                "f": "geojson",
                "resultOffset": offset,
                "resultRecordCount": 2500,
            },
        )
        if not rows:
            break
        for row in rows:
            attrs = row["properties"]
            if attrs["OBJECTID"] <= last:
                raise ValueError("Apur did not return a stable, ordered page")
            last = attrs["OBJECTID"]
            shape = row["geometry"]
            if shape and shape["type"] in ("Polygon", "MultiPolygon"):
                yield {
                    "type": "Feature",
                    "geometry": shape,
                    "properties": paris_volume(attrs),
                }
        offset += len(rows)
        if len(rows) < 2500:
            break


class Inventory:
    """Optional local survey in the same city grid as the OSM extract."""

    def __init__(self, city, path):
        sites, posts, shops = [], [], []
        self.specs = []
        self.permits = []
        for row in json.loads(path.read_bytes())["features"]:
            shape = row["geometry"]
            props = row["properties"]
            kind = props["kind"]
            if kind == "building":
                sites.append(geo.geometry.shape(shape))
                self.specs.append(props)
            elif kind == "post":
                posts.append(shape["coordinates"][:2])
            elif kind in ("shop", "terrace"):
                width, depth = props.get("width") or 0, props.get("depth") or 0
                if 1.2 <= width <= 35 and 0.25 <= depth <= 8:
                    shops.append(shape["coordinates"][:2])
                    self.permits.append((width, depth, kind == "terrace"))

        def local(xy):
            return np.column_stack(city.project(*xy.T))

        projected = geo.transform(sites, local)
        projected[~geo.is_valid(projected)] = None
        self.sites = geo.STRtree(projected)
        self.shops = local(np.asarray(shops).reshape(-1, 2))
        self.posts = local(np.asarray(posts).reshape(-1, 2))

    def building(self, shape):
        """Only transfer heights and dates when a single surveyed volume
        accounts for most of the footprint. Keep split courtyards independent.
        """
        for i in self.sites.query(shape.representative_point(), predicate="within"):
            if self.sites.geometries[i].intersection(shape).area > shape.area * 0.5:
                return self.specs[i]
        return None

    def apply(self, scene):
        # Permits may lie between the facade and the kerb. Only consider
        # the nearest footprint. Actual wall visibility is checked at mesh time.
        if len(self.shops):
            points, buildings = scene.solids.query_nearest(
                geo.points(self.shops), max_distance=5, all_matches=False
            )
            for i, j in zip(points, buildings):
                block = scene.blocks[j]
                if block.bottom or block.style == "masonry":
                    continue
                block.shop = True
                block.permits += ((self.shops[i], *self.permits[i]),)
        if len(self.posts):
            pts = geo.points(self.posts)
            free = np.ones(len(pts), bool)
            nearby = cKDTree(self.posts).query_pairs(0.35, output_type="ndarray")
            free[nearby[:, 1]] = False
            fixtures = geo.STRtree([geo.Point(pt) for pt, *_ in scene.objects])
            for index in (fixtures, scene.barriers["post"]):
                free[index.query(pts, predicate="dwithin", distance=0.65)[0]] = False
            scene.objects.extend((pt, "post", 0, None) for pt in self.posts[free])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("city", choices=["paris"])
    parser.add_argument("--cache", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    from road_survey import write

    features = list(paris(cities[args.city], cached(args.cache)))
    if not {"building", "post", "terrace"}.issubset(
        f["properties"]["kind"] for f in features
    ):
        raise ValueError(
            "Incomplete Paris inventory, refusing to replace the previous survey"
        )
    print(
        write(
            args.out,
            args.city + ".context",
            "Ville de Paris, PVP et terrasses · Apur, Emprises bâties (ODbL)",
            features,
        )
    )
