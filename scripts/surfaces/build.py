"""Compile public polygon datasets to a sparse set of z14 vector tiles."""

import argparse
import json
import tempfile
from collections import defaultdict
from hashlib import sha256
from pathlib import Path

import mapbox_vector_tile as mvt
import requests
import shapely as geo
from pyproj import Transformer
from requests.adapters import HTTPAdapter, Retry
from shapely.geometry import shape

HALF = 20037508.342789244
STEP = 2 * HALF / 2**14
EXTENT = 32768
TO_MERCATOR = Transformer.from_crs(4326, 3857, always_xy=True)
TO_SWISS = Transformer.from_crs(3857, 2056, always_xy=True)
FROM_SWISS = Transformer.from_crs(2056, 3857, always_xy=True)
TI = {
    "strada_sentiero": "road",
    "marciapiede": "walk",
    "spartitraffico": "island",
    "altro_rivestimento_duro": "hard",
}
# Individual WFS windows are also useful to the regional scenery compiler.
# Keep the original road tile's default selection separate.
SURFACES = {**TI, "specchio_acqua": "lake"}
ROADS = {
    "motorway",
    "trunk",
    "primary",
    "secondary",
    "tertiary",
    "residential",
    "living_street",
    "service",
    "unclassified",
    "road",
}


def bounds(x, y):
    left, top = x * STEP - HALF, HALF - y * STEP
    return left, top - STEP, left + STEP, top


def tiles(rect):
    w, s, e, n = rect
    for x in range(int((HALF + w) / STEP), int((HALF + e) / STEP) + 1):
        for y in range(int((HALF - n) / STEP), int((HALF - s) / STEP) + 1):
            yield x, y


def swiss(session, cache, rect, kinds=TI, canton="TI"):
    """Request complete windows. Subdivide instead of relying on unstable WFS page order."""
    # A single-class query only populates that class's own cache.
    single = next(iter(kinds)) if len(kinds) == 1 and set(kinds) <= SURFACES.keys() else None
    suffix = f".{SURFACES[single]}.json" if single else ".json"
    path = cache / ("-".join(map(str, rect)) + suffix)
    if path.exists():
        page = json.loads(path.read_bytes())
    else:
        crs = "urn:ogc:def:crs:EPSG::2056"
        query = {"BBOX": ",".join(map(str, rect)) + "," + crs}
        if single:
            # Avoid downloading every building and garden in a city.
            w, s, e, n = rect
            query = {
                "FILTER": (
                    '<Filter xmlns="http://www.opengis.net/fes/2.0" xmlns:gml="http://www.opengis.net/gml/3.2">'
                    '<And><BBOX><ValueReference>msGeometry</ValueReference>'
                    f'<gml:Envelope srsName="{crs}"><gml:lowerCorner>{w} {s}</gml:lowerCorner>'
                    f'<gml:upperCorner>{e} {n}</gml:upperCorner></gml:Envelope></BBOX>'
                    '<PropertyIsEqualTo><ValueReference>Genere</ValueReference>'
                    f'<Literal>{single}</Literal></PropertyIsEqualTo></And></Filter>'
                )
            }
        response = session.get(
            "https://geodienste.ch/db/av_0/ita",
            timeout=90,
            params={
                "SERVICE": "WFS",
                "VERSION": "2.0.0",
                "REQUEST": "GetFeature",
                "TYPENAMES": "ms:LCSF",
                "OUTPUTFORMAT": "application/json; subtype=geojson",
                "SRSNAME": "EPSG:2056",
                "COUNT": 5000,
                **query,
            },
        )
        response.raise_for_status()
        page = response.json()
        if "features" not in page:
            raise ValueError("Missing survey features")
        path.with_suffix(".tmp").write_bytes(response.content)
        path.with_suffix(".tmp").replace(path)
    count = len(page["features"])
    if int(page.get("numberMatched", count)) != count or count >= 5000:
        w, s, e, n = rect
        if min(e - w, n - s) < 10:
            raise ValueError("Incomplete WFS response")
        a, b = (w + e) // 2, (s + n) // 2
        for part in [(w, s, a, b), (a, s, e, b), (w, b, a, n), (a, b, e, n)]:
            yield from swiss(session, cache, part, kinds, canton)
        return
    for f in page["features"]:
        p = f["properties"]
        if p["Cantone"] == canton and p["Genere"] in kinds:
            yield (
                kinds[p["Genere"]],
                geo.transform(shape(f["geometry"]), FROM_SWISS.transform, interleaved=False),
            )


def ticino(ids, cache, kinds=TI):
    cache.mkdir(parents=True, exist_ok=True)
    with requests.Session() as session:
        session.mount(
            "https://",
            HTTPAdapter(max_retries=Retry(total=4, backoff_factor=1, status_forcelist=(429, 502, 503, 504))),
        )
        for x, y in sorted(ids):
            w, s, e, n = TO_SWISS.transform_bounds(*bounds(x, y))
            rect = int(w) - 1, int(s) - 1, int(e) + 1, int(n) + 1
            yield (x, y), swiss(session, cache, rect, kinds)


def polygons(g):
    if g.geom_type == "Polygon":
        if g.area > 0.05:
            yield g
    elif hasattr(g, "geoms"):
        for part in g.geoms:
            yield from polygons(part)


def encode(key, features):
    rect = bounds(*key)
    clip = geo.box(*rect)
    areas = defaultdict(set)
    for kind, g in features:
        if not g.is_valid:
            g = geo.make_valid(g)
        areas[kind].update(polygons(g.intersection(clip)))
    layers = []
    for kind in sorted(areas):
        merged = geo.union_all(sorted(areas[kind], key=lambda p: p.wkb), grid_size=0.01).simplify(0.06)
        features = [{"geometry": g} for g in polygons(geo.normalize(merged))]
        if features:
            layers.append({"name": kind, "features": features})
    if not layers:
        return b""
    data = mvt.encode(
        layers,
        default_options={
            "quantize_bounds": rect,
            "extents": EXTENT,
            "on_invalid_geometry": mvt.encoder.on_invalid_geometry_make_valid,
        },
    )
    decoded = mvt.decode(data)
    rings = [
        r
        for layer in decoded.values()
        for f in layer["features"]
        for g in polygons(shape(f["geometry"]))
        for r in (g.exterior, *g.interiors)
    ]
    if len(data) > 4 << 20 or len(rings) > 16384 or sum(len(r.coords) for r in rings) > 131072:
        raise ValueError(f"Tile {key} exceeds viewer budget")
    return data


def publish(source, out, ids):
    """Replace a region without invalidating other regions or in-flight readers."""
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out) as tmp:
        digest = sha256()
        rows = defaultdict(list)
        for key, features in source:
            data = encode(key, features)
            if not data:
                continue
            x, y = key
            name = f"{x}-{y}.pbf"
            print(name, len(data), flush=True)
            digest.update(name.encode() + sha256(data).digest())
            (Path(tmp) / name).write_bytes(data)
            rows[y].append(x)
        if not rows:
            raise ValueError("No mapped surfaces")
        version = digest.hexdigest()[:16]
        target = out / version
        runs = []
        for y in sorted(rows):
            for x in sorted(rows[y]):
                if runs and runs[-1][0] == y and runs[-1][2] == x - 1:
                    runs[-1][2] = x
                else:
                    runs.append([y, x, x])
        catalog = out / "index.json"
        index = json.loads(catalog.read_text()) if catalog.exists() else {}
        # A job owns whole tiles. Never quietly discard a neighbouring region.
        for old, spans in list(index.items()):
            covered = {(x, y) for y, a, b in spans for x in range(a, b + 1)}
            if ids & covered:
                if not covered <= ids:
                    raise ValueError(f"Partial overlap with {old}. Rebuild the full region.")
                del index[old]
        if not target.exists():
            Path(tmp).chmod(0o755)
            Path(tmp).rename(target)
        elif any(
            not (target / f.name).is_file() or f.read_bytes() != (target / f.name).read_bytes()
            for f in Path(tmp).iterdir()
        ):
            raise ValueError(f"Damaged existing pack {version}")
        index[version] = runs
        catalog.with_suffix(".tmp").write_text(json.dumps(index, sort_keys=True) + "\n")
        catalog.with_suffix(".tmp").replace(catalog)


def osm_kind(tags):
    if tags.get("layer", "0") != "0" or any(
        tags.get(k, "no") != "no" for k in ("bridge", "tunnel", "indoor")
    ):
        return None
    value = tags.get("area:highway", "")
    if value.removesuffix("_link") in ROADS:
        return "road"
    if value == "traffic_island":
        return "island"
    if value in {"pedestrian", "footway", "cycleway"}:
        return "walk"
    return None


def osm(path):
    import osmium

    factory = osmium.geom.WKBFactory()
    processor = osmium.FileProcessor(str(path)).with_areas(osmium.filter.KeyFilter("area:highway"))
    areas = processor.with_filter(osmium.filter.EntityFilter(osmium.osm.AREA))
    for area in areas.with_filter(osmium.filter.KeyFilter("area:highway")):
        kind = osm_kind(area.tags)
        if kind:
            yield kind, geo.from_wkb(factory.create_multipolygon(area))


def local(path):
    for f in json.loads(path.read_bytes())["features"]:
        if f["geometry"]["type"] not in {"Polygon", "MultiPolygon"}:
            raise ValueError("Expected GeoJSON polygons")
        kind = f["properties"]["surface"]
        if kind not in TI.values():
            raise ValueError("Unknown surface")
        yield kind, shape(f["geometry"])


def distribute(ids, features):
    grouped = defaultdict(list)
    for kind, g in features:
        if g.is_empty:
            continue
        g = geo.transform(g, TO_MERCATOR.transform, interleaved=False)
        for key in tiles(g.bounds):
            if key in ids:
                grouped[key].append((kind, g))
    return sorted(grouped.items())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bbox", type=float, nargs=4, required=True, metavar=("W", "S", "E", "N"))
    parser.add_argument("--out", type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--ticino", type=Path, metavar="WFS_CACHE")
    source.add_argument("--osm", type=Path, metavar="EXTRACT")
    source.add_argument("--geojson", type=Path, metavar="FILE")
    args = parser.parse_args()
    w, s, e, n = args.bbox
    if not (-180 <= w < e < 180 and -85 <= s < n <= 85):
        parser.error("Expected west south east north in degrees")
    if args.ticino and not (8.3 < w and e < 9.3 and 45.7 < s and n < 46.7):
        parser.error("The survey adapter only covers Ticino")
    rect = TO_MERCATOR.transform_bounds(*args.bbox)
    if (rect[2] - rect[0]) / STEP > 255 or (rect[3] - rect[1]) / STEP > 255:
        parser.error("Split large jobs into regions of at most 256 tiles per side")
    ids = set(tiles(rect))
    if args.ticino:
        data = ticino(ids, args.ticino)
    else:
        data = distribute(ids, osm(args.osm) if args.osm else local(args.geojson))
    publish(data, args.out, ids)


if __name__ == "__main__":
    main()
