"""Compile a metric road graph plus content-addressed street mesh tiles.

A manifest and a single graph per region provide free navigation. Each cell is
an independent gzip member which can be requested from a static HTTP host by
byte range. Material groups use quantized, transposed vertex data.
"""

import argparse
import gzip
import hashlib
import json
import struct
from collections import defaultdict
from pathlib import Path

import city_context
import city_detail
import land_colour
import network
import numpy as np
import ortho_paint
import road_grades
import road_survey
import shapely as geo
import skyline
import wires
from city import TILE, select
from city_light import Light
from city_roads import Roads, lanes
from city_terrain import Terrain
from countries import Countries
from live import Live


def compact(value):
    return json.dumps(
        value, separators=(",", ":"), ensure_ascii=False, allow_nan=False
    ).encode()


def compressed(data):
    return gzip.compress(data, compresslevel=6, mtime=0)


def publish(directory, data, extension="bin"):
    key = hashlib.sha256(data).hexdigest()[:20]
    path = directory / f"{key}.{extension}"
    if not path.exists():
        temp = path.with_suffix(".tmp")
        temp.write_bytes(data)
        temp.replace(path)
    return key


def graph(roads, shared=False):
    nodes, names, records = {}, {}, []
    decks = getattr(roads, "decks", {})
    for e, line in zip(roads.edges, roads.lines, strict=True):
        offsets = lanes(e)
        if e.corridor is not None:
            line = e.corridor.path
            offsets = (e.corridor.offset,) * 2
        xy = geo.get_coordinates(geo.segmentize(line, 8))
        y = decks.get(len(records), roads.terrain).level(xy)
        xyz = np.column_stack([xy[:, 0], y, xy[:, 1]])
        points = np.rint(xyz * 100).astype(int)
        records.append(
            [
                nodes.setdefault(e.a, len(nodes)),
                nodes.setdefault(e.b, len(nodes)),
                int(e.oneway),
                names.setdefault(e.name, len(names)),
                round(e.width * 100),
                points.ravel().tolist(),
                *offsets,
                # Adjacent regions split a road at different local nodes.
                # Retain its public OSM way ID for an unambiguous handoff.
                *([e.way, int(e.highway == "service")] if shared else []),
            ]
        )
    return {"names": list(names), "edges": records}


def quantized(values):
    rounded = np.rint(values)
    if (
        not np.isfinite(rounded).all()
        or (rounded < -32768).any()
        or (rounded > 32767).any()
    ):
        raise ValueError(
            f"Tile overflow: {rounded.min(axis=0)} to {rounded.max(axis=0)}"
        )
    return rounded.astype("<i2")


def deltas(words):
    """Zigzag signed 16-bit differences, then separate the two byte planes.

    Each attribute restarts at zero. Arithmetic wraps at 16 bits so that a
    transition between opposite extremes still takes exactly two bytes.
    """
    values = words.astype("<i2", copy=True)
    values[..., 1:] -= values[..., :-1]
    encoded = (values << 1) ^ (values >> 15)
    return encoded.ravel().view("u1").reshape(-1, 2).T.tobytes()


def encode(points, origin, stride):
    # Keep the first occurrence order so consecutive indices stay close.
    packed = quantized(
        (points[:, :stride] - origin[:stride]) * (50, 100, 50, 64, 64)[:stride]
    )
    _, first, indices = np.unique(
        packed.view(f"V{stride * 2}").ravel(), return_index=True, return_inverse=True
    )
    order = first.argsort()
    vertices = packed[first[order]].T
    lookup = order.argsort().astype("<u2")
    if len(lookup) > 65535:
        raise ValueError("Too many vertices for a material batch")
    return len(lookup), deltas(vertices) + deltas(lookup[indices])


def parking(path, city, roads, scenery):
    """Orient each parked car to its bay and the local slope."""
    cells = defaultdict(list)
    candidates = network.parked(
        path, city, roads.edges, roads.survey, roads.parking_rows
    )
    if not candidates:
        return cells
    x, z, angle = np.array(candidates).T
    sites = np.column_stack([x, z])
    axis = np.column_stack([np.sin(angle), -np.cos(angle)])
    bodies = [network.footprint(p, d, 2.25, 0.91) for p, d in zip(sites, axis)]
    keep = np.ones(len(candidates), bool)
    for tree in (scenery.solids, scenery.water, scenery.points, roads.prop_index):
        keep[tree.query(bodies, predicate="dwithin", distance=0.32)[0]] = False
    points = geo.points(sites)
    level = roads.terrain.level
    on_street = np.zeros(len(keep), bool)
    on_street[roads.index.query(points, predicate="intersects")[0]] = True
    curb = geo.STRtree(roads.verge)
    on_walk = scenery.walk_surface(points, np.full(len(points), np.inf))
    on_walk[curb.query(points, predicate="intersects")[0]] = True
    paved = np.zeros(len(points), bool)
    paved[scenery.cover["paving"].query(points, predicate="intersects")[0]] = True
    h = level(sites) + np.select(
        [on_street, on_walk, paved], [0.0, 0.13, -0.05], default=-0.32
    )
    dy = level(sites + axis * 1.4) - level(sites - axis * 1.4)
    for k in np.flatnonzero(keep & (abs(dy) < 0.56)):
        pitch = np.arctan2(dy[k], 2.8)
        cells[(int(x[k] // TILE), int(z[k] // TILE))].append(
            ("car", x[k], h[k] + 0.02, z[k], -angle[k], pitch * 10)
        )
    return cells


def cell(i, j, roads, scenery, light, cars, live, no_trees):
    x, z = i * TILE, j * TILE
    bounds = (x, z, x + TILE, z + TILE)
    layers = defaultdict(list)
    props = []
    level = roads.terrain.level

    def mesh(name, values):
        if len(values):
            layers[name].append(values)

    def record(key, px, py, pz, angle, size=1):
        # Survey props also pass here. Keep the mesh, shadow atlas and
        # car vectors in agreement before any of them record the trunk.
        if (
            key in ("tree", "grate")
            and no_trees is not None
            and geo.intersects_xy(no_trees, px, pz)
        ):
            return
        live.prop(key, px, pz, size, angle)
        light.prop(key, px, py, pz, angle, size)
        props.append(
            [
                key,
                round(px * 100),
                round(py * 100),
                round(pz * 100),
                round(angle * 1000),
                round(size * 100),
            ]
        )

    def prop(key, px, py, pz, angle, size=1):
        if roads.detail and roads.detail.replaces(key, px, pz):
            return
        record(key, px, py, pz, angle, size)

    paved = roads.emit(bounds, mesh, prop, scenery.has_lamp, scenery.walks, live)
    roads.traction.overhead(bounds, level, paved, mesh, live, prop)
    scenery.emit(bounds, level, paved, mesh, prop)
    if roads.detail:
        roads.detail.emit(i, j, level, paved, scenery, record)
    for car in cars.get((i, j), ()):
        prop(*car)
    axis = np.linspace(0, TILE, 33)
    ground = np.stack(np.meshgrid(axis + x, axis + z), axis=-1).reshape(-1, 2)
    ground = scenery.water_level(ground, level)
    # Centre vertical quantization on the entire scene, including tall towers.
    layers = {key: np.concatenate(arrays) for key, arrays in layers.items()}
    low = min([ground.min()] + [layer[:, 1].min() for layer in layers.values()])
    high = max([ground.max()] + [layer[:, 1].max() for layer in layers.values()])
    base = round((low + high) / 2)
    origin = (x + TILE / 2, base, z + TILE / 2, 0, 0)
    # Adjacent tiles choose different bases. Round before subtracting the
    # base, otherwise half-centimetre ties can open cracks at shared edges.
    chunks = [quantized(np.rint((ground - 0.32) * 100) - base * 100).tobytes()]
    meshes = []
    for key, values in sorted(layers.items()):
        # Most UVs derive from position. Facades need bay coordinates,
        # and sampled roofs carry the two words of their registered colour.
        stride = 5 if key.startswith("wall_") or key == "roof_sampled" else 3
        size, data = encode(values, origin, stride)
        meshes.append([key, len(values), size, stride])
        chunks.append(data)
    header = compact({"y": base, "meshes": meshes, "props": props})
    header += b" " * (-len(header) % 4)
    return compressed(struct.pack("<I", len(header)) + header + b"".join(chunks))


def build(
    city,
    cache,
    out,
    gwr=None,
    canopy=None,
    survey_folder=None,
    detail_folder=None,
    photos=None,
):
    if photos is None:
        photos = cache / "photos"
    path = cache / f"{city.id}.osm.pbf"
    terrain = Terrain(city, cache / "dem")
    survey = road_survey.load(city, survey_folder)
    detail = city_detail.read(city, detail_folder)
    countries = Countries(city, survey_folder)
    background = []
    cycleways = []
    with ortho_paint.survey(city, photos) as aerial:
        if not aerial:
            print(
                f"{city.id}: no aerial tiles in {photos / city.id}, "
                "using survey and mapped markings",
                flush=True,
            )
        roads = Roads(
            city,
            network.read(path, city, survey, background, cycleways),
            terrain,
            network.trams(path, city),
            survey,
            detail,
            aerial,
            countries,
            road_grades.read(city, survey_folder),
            cycleways,
        )
        if aerial:
            print(
                f"{city.id}: registered {aerial.detected} of {aerial.checked} zebra crossings"
                f" ({aerial.uncovered} outside coverage)"
                f" and {aerial.stops} stop lines from aerial images, {aerial.solids} solid approaches",
                flush=True,
            )
    roads.traction.overlay = wires.read(city, survey_folder, roads.edges, roads.lines)
    scenery = city_context.read(path, city, gwr, canopy, survey, photos=photos)
    scenery.clear_roads(roads.asphalt)
    colour = land_colour.surface(terrain, photos)
    land_colour.roofs(scenery.blocks, colour)
    surface = land_colour.webp(colour)
    del colour
    roads.add_background(background, scenery)
    no_trees = city_context.tree_exclusion(roads.decks)
    light = Light(city, scenery)
    live = Live(city, roads, scenery)
    cars = parking(path, city, roads, scenery)
    km = float(roads.lengths.sum()) / 1000
    print(
        f"{city.id}: {len(roads.edges)} edges, {km:.1f} km, {len(scenery.blocks)} buildings",
        flush=True,
    )
    data = graph(roads, shared=bool(city.core))
    packs = defaultdict(list)
    n = city.radius // TILE
    for j in range(-n, n):
        for i in range(-n, n):
            packs[(i // 4, j // 4)].append((i, j))
    directory = out / city.id
    directory.mkdir(exist_ok=True, parents=True)
    tiles = {}
    for group, ids in packs.items():
        buf = bytearray()
        offsets = {}
        for i, j in ids:
            try:
                payload = cell(i, j, roads, scenery, light, cars, live, no_trees)
            except Exception as error:
                raise RuntimeError(f"{city.id} tile {i},{j}") from error
            offsets[f"{i},{j}"] = (len(buf), len(payload))
            buf.extend(payload)
        key = publish(directory, buf)
        for name, (start, size) in offsets.items():
            tiles[name] = [key, start, size]
        print(f"{city.id} {group} {len(buf) / 1024:.0f} KiB", flush=True)
    data["tiles"] = tiles
    radius, elev, photo = terrain.horizon()
    maps = [[x, y, publish(directory, blob, "zst")] for x, y, blob in live.packs()]
    print(city.id, len(maps), "regional tiles", flush=True)
    return {
        **city.metadata(),
        **({"countries": countries.names} if len(countries.names) > 1 else {}),
        "tile": TILE,
        "km": round(km, 1),
        "buildings": len(scenery.blocks),
        "datum": terrain.datum,
        "horizon": radius,
        "graph": publish(directory, compressed(compact(data))),
        "elevation": publish(directory, compressed(elev)),
        "photo": publish(directory, photo, "webp"),
        "shade": publish(directory, light.webp(), "webp"),
        "surface": publish(directory, surface, "webp"),
        "skyline": publish(
            directory, compressed(skyline.build(directory, tiles, city.radius))
        ),
        "live": maps,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("cities", nargs="*")
    ap.add_argument("--cache", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument(
        "--gwr", type=Path, help="Swiss federal building register canton zips"
    )
    ap.add_argument("--config", type=Path)
    ap.add_argument("--canopy", type=Path, help="Canopy rasters and tree inventories")
    ap.add_argument(
        "--photos",
        type=Path,
        help="Projected 1 km orthophoto tiles by city (default CACHE/photos)"
    )
    ap.add_argument("--survey", type=Path, help="Surveyed road and crossing polygons")
    ap.add_argument(
        "--detail", type=Path, help="Local street survey (e.g. public/riva)"
    )
    args = ap.parse_args()
    manifest = args.out / "index.json"
    index = (
        json.loads(manifest.read_text())
        if manifest.exists()
        else {"version": 1, "cities": {}}
    )
    for city in select(args.cities, args.config):
        index["cities"][city.id] = build(
            city,
            args.cache,
            args.out,
            args.gwr,
            args.canopy,
            args.survey,
            args.detail,
            args.photos,
        )
        pending = manifest.with_suffix(".tmp")
        pending.write_bytes(compact(index) + b"\n")
        pending.replace(manifest)


if __name__ == "__main__":
    main()
