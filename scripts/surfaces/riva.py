"""Build the Riva Vincenzo Vela street pilot from Swiss LiDAR and cadastral surfaces."""

import argparse
import gzip
import json
from pathlib import Path

import foliage
import frontage
import ground as landcover
import mapbox_vector_tile as mvt
import markings
import numpy as np
import riva_furniture as furniture
import riva_osm as osm
import riva_paint
import riva_photo as photo
import riva_scan as scan
import riva_trees as trees
import shapely as geo
from facades import compile_buildings
from PIL import Image
from riva_ground import TOWN, WATER, Ground, aggregate, colours, shade
from riva_scan import COS, LEVEL, OX, OZ, TO_WORLD, K
from scipy import ndimage
from shapely.affinity import affine_transform, scale

# The boardwalk beside the promenade in the aerial photo: from, to, offset.
BOARDWALK = 423, 462, 13.3
# Squares of porphyry cobbles there and the lawn around the fountain on one of
# them, in metres along and right.
COBBLES = [
    [(402, -10), (402, -26), (405, -37), (414, -41.5)]
    + [(467, -41.5), (466, -30), (462, -17), (460, -10.5)],
    [(460.6, 5.8), (483.8, 5.8), (483, 10), (478.5, 14.5), (477, 18), (460.6, 18)],
]
LAWN = scale(geo.Point(435.4, -16.1).buffer(1), 6.7, 5.9)
# Approximate centre line, © OpenStreetMap contributors via OpenFreeMap.
ROUTE = [
    [1114, 3616],
    [1130, 3592],
    [1154, 3569],
    [1191, 3543],
    [1207, 3528],
    [1222, 3511],
    [1233, 3491],
    [1241, 3466],
    [1262, 3253],
    [1280, 3032],
    [1294, 2929],
    [1302, 2894],
    [1320, 2842],
    [1379, 2682],
    [1415, 2596],
    [1431, 2573],
    [1458, 2546],
    [1480, 2529],
    [1721, 2384],
    [1783, 2349],
    [1809, 2338],
    [1836, 2332],
    [1919, 2319],
    # Continued by hand along the middle of the surveyed road.
    [1955, 2319],
    [2003, 2315.5],
    [2051, 2311],
    [2099, 2304.5],
    [2148, 2297],
    [2196, 2289],
    [2244, 2281],
]
LINE = geo.LineString((np.array(ROUTE) - [1280, 3032]) * K)
# The camera rides the first of the stations. The rest continues the view.
STATIONS, RIDE = np.arange(80, 812), 615
# Everything around the street that the pack covers.
EXTENT = LINE.buffer(300).intersection(geo.box(-405, -484, 705, 412))
# The green middle of the roundabout before the start, paved in the cadastre.
ROUNDABOUT = geo.Point(-78.35, 239.7).buffer(5.55)
LOCAL = [COS, 0, 0, -COS, (2**25 - OX) * K, (2**25 - OZ) * K]


def survey(path):
    tile = mvt.decode(path.read_bytes(), default_options={"y_coord_down": True})["road"]
    scale = K * 4096 / tile["extent"]
    return affine_transform(
        geo.union_all([geo.geometry.shape(f["geometry"]) for f in tile["features"]]),
        [scale, 0, 0, scale, -1280 * K, -3032 * K],
    )


def stations(road):
    """Frames at every metre of the route, the kerbs on either side of it, and
    where a side street opens on the left."""
    distances = STATIONS
    centers = ndimage.gaussian_filter1d(
        geo.get_coordinates(geo.line_interpolate_point(LINE, distances)),
        6,
        axis=0,
        mode="nearest",
    )
    direction = np.gradient(centers, axis=0)
    normals = np.stack([-direction[:, 1], direction[:, 0]], axis=1)
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    widths = []
    for p, n in zip(centers, normals):
        cut = geo.LineString([p - 20 * n, p + 20 * n])
        segments = geo.get_parts(road.intersection(cut))
        segment = min(segments, key=lambda s: s.distance(geo.Point(p)))
        bounds = (geo.get_coordinates(segment) - p) @ n
        widths.append([bounds.min(), bounds.max()])
    left, right = np.array(widths).T
    mouths = left < -8
    left = np.interp(distances, distances[~mouths], left[~mouths])
    edges = np.column_stack([left.clip(-8, -3.2), right.clip(1.2, 6.8)])
    return (
        distances,
        centers,
        normals,
        ndimage.gaussian_filter1d(edges, 1.3, axis=0),
        mouths,
    )


def faces(corners):
    """Two triangles for each cell of a grid of vertices."""
    a, b = corners[:-1, :-1], corners[:-1, 1:]
    c, d = corners[1:, :-1], corners[1:, 1:]
    return np.stack([a, b, c, b, d, c], axis=2).reshape(-1, 5)


def packed(vertices):
    """Little-endian vertices. Steps of 2 mm compress to half the size."""
    return (np.round(np.asarray(vertices) * 512) / 512).astype("<f4").tobytes()


def surfaces(ground, streets):
    """Road, kerbs, pavement and quay as triangles by material.

    Texture coordinates are metres to the right of the route and along it.
    """
    meshes = {}
    rows = np.arange(len(ground.centres))

    def strip(material, offsets, heights, rows=rows):
        offsets = np.column_stack(np.broadcast_arrays(*offsets))
        t = np.broadcast_to(rows[:, None], offsets.shape)
        x, z = np.moveaxis(ground.locate(t, offsets), -1, 0)
        heights = np.column_stack(np.broadcast_arrays(*heights))
        grid = np.stack([x, heights, z, offsets, t], axis=-1)
        meshes.setdefault(material, []).append(packed(faces(grid)))

    left, right, edge, shore = ground.left, ground.right, ground.edge, ground.shore
    low, high = ground.sides.T
    strip("asphalt", [left, right], [low, high])
    # The pavement changes slowly, so every other metre is enough.
    sparse = np.append(rows[:-1:2], rows[-1])

    def pavement(offsets):
        columns = [np.broadcast_to(w, rows.shape)[sparse] for w in offsets]
        strip("paving", columns, [ground.level(sparse, w) for w in columns], sparse)

    pavement([left - w for w in (TOWN, 44, 35, 27, 20, 14, 9, 5, 2, 0.2)])
    inner = right + 2
    pavement([right + 0.2, *(inner + k * (edge - inner) for k in (0, 0.33, 0.66, 1))])
    town, quay = (
        np.frombuffer(raw, "<f4").reshape(-1, 5) for raw in meshes.pop("paving")
    )

    def region(shape):
        return geo.transform(geo.segmentize(shape, 2), lambda c: ground.locate(*c.T))

    squares = geo.union_all([region(geo.Polygon(corners)) for corners in COBBLES])
    lawn = region(LAWN)
    kerb = lawn.buffer(0.25)
    streets = streets.difference(squares)
    plain = EXTENT.difference(geo.union_all([streets, squares]))
    for material, layer, shape in [
        ("asphalt", town, streets),
        ("grass", town, lawn),
        ("stone", town, kerb.difference(lawn)),
        ("cobbles", town, squares.difference(kerb)),
        ("cobbles", quay, squares),
        ("paving", town, plain),
        ("paving", quay, plain),
    ]:
        meshes.setdefault(material, []).append(packed(markings.clip(layer, shape)))
    start, stop, inner = BOARDWALK
    deck = rows[start:stop]
    boards = [inner + k * (edge[deck] - inner) for k in (0, 0, 0.33, 0.66, 1)]
    heights = [ground.level(deck, w) + 0.05 for w in boards]
    heights[0] = heights[0] - 0.08
    strip("timber", boards, heights, deck)
    rim, foot = ground.level(rows, edge), ground.foot
    strip("stone", [edge, edge], [rim + 0.01, np.minimum(foot, rim)])
    strip("stone", [edge - 0.42, edge], [rim + 0.01, rim + 0.01])
    bed = np.where(shore > edge, np.maximum(foot - 0.15, WATER - 0.2), foot)
    strip("paving", [edge, shore], [foot, bed])
    strip("stone", [shore, shore], [bed, WATER - 1])
    for kerb, y, rise, side in zip((left, right), (low, high), ground.kerb.T, (-1, 1)):
        strip("stone", [kerb, kerb], [y - 0.05, y + rise])
        strip("stone", [kerb, kerb + side * 0.28], [y + rise, y + rise])
        inside = kerb - side * 0.19
        strip("gutter", [kerb, inside], [y + 0.005, ground.level(rows, inside) + 0.005])
    return meshes


def surroundings(meshes, ground, strip, lake, streets, lawns):
    """Ground beyond the detailed strip, with a wall where it meets the lake."""

    def vertices(points):
        t, w = ground.find(points)
        return np.column_stack([points[:, 0], ground.at(points), points[:, 1], w, t])

    land = EXTENT.difference(lake).difference(strip)
    for material, shape in [
        ("asphalt", land.intersection(streets)),
        ("grass", land.intersection(lawns).difference(streets)),
        ("paving", land.difference(streets).difference(lawns)),
    ]:
        points = landcover.triangles(shape, EXTENT).reshape(-1, 2)
        meshes.setdefault(material, []).append(packed(vertices(points)))
    quay = land.boundary.intersection(lake.boundary.buffer(0.05))
    for line in geo.get_parts(geo.line_merge(geo.force_2d(quay))):
        top = vertices(geo.get_coordinates(line.segmentize(3)))
        # Slabs follow the wall. The offset lies outside the atlases.
        top[:, 4] = np.append(0, np.hypot(*np.diff(top[:, [0, 2]], axis=0).T).cumsum())
        foot = top.copy()
        foot[:, 1] = WATER - 1
        top[:, 3], foot[:, 3] = 99, 101
        meshes["stone"].append(packed(faces(np.stack([top, foot], axis=1))))


def jetties(survey, ground):
    """Decks of the landing stages and the posts that carry them."""
    parts = []
    for shape, y in furniture.piers(survey, ground):
        y = max(y, WATER + 0.25)
        ring = geo.get_coordinates(shape.exterior)
        turn = furniture.box(ring)[2]
        axis = np.array([np.cos(turn), -np.sin(turn)])
        for face in geo.get_parts(geo.constrained_delaunay_triangles(shape)):
            top = geo.get_coordinates(face)[:3]
            height, across = np.full(3, y), np.zeros(3)
            parts.append(
                np.column_stack([top[:, 0], height, top[:, 1], top @ axis, across])
            )
        for a, b in zip(ring, ring[1:]):
            run = np.hypot(*(b - a))
            wall = [(a, y, 0), (b, y, run), (a, y - 0.3, 0), (b, y - 0.3, run)]
            wall = np.array([[p[0], h, p[1], 0, u] for p, h, u in wall])
            parts.append(wall[[0, 1, 2, 1, 3, 2]])
    return packed(np.concatenate(parts))


def compile_street(survey, sheets, features, road, cover, register, out, folder):
    """Write the street pack. Return the trees of the whole scan."""
    d, p, n, edges, mouths = stations(road)
    ride = slice(RIDE)
    rgb = markings.sample_road(
        Path("public/ortho"), d[ride], p[ride], n[ride], (OX, OZ), K
    )
    zebras = markings.crossings(rgb, d[0], edges)
    crossings = np.array([cross.station for cross in zebras])
    print("Crossings", crossings.round(1))
    # An imagery revision can invalidate the manually reviewed lane transitions.
    if len(crossings) != 4 or not np.allclose(
        crossings, [126, 283, 466.5, 581], atol=1
    ):
        raise ValueError("Review Riva lane transitions against the new crossing survey")
    ground = Ground(survey, p, n, edges, mouths)
    station = np.arange(len(p))

    def between(a, b, rows=slice(None)):
        ring = [ground.locate(station, a)[rows], ground.locate(station, b)[rows][::-1]]
        return geo.Polygon(np.concatenate(ring)).buffer(0)

    # The surroundings reach a little below the ends and the back of the strip.
    strip = between(ground.left - TOWN + 0.5, ground.shore, slice(1, -1)).segmentize(1)
    drive = between(ground.left, ground.right)
    streets = road.difference(ROUNDABOUT).difference(cover["island"])
    lawns = geo.union_all(
        [
            cover["grass"],
            cover["island"],
            ROUNDABOUT,
            *(geo.Polygon(ring) for ring in features.shapes(leisure="park")),
        ]
    )
    meshes = surfaces(ground, streets.intersection(strip).difference(drive))
    surroundings(meshes, ground, strip, cover["lake"], streets, lawns)
    # Two independent clearance checks. A simplified display mesh may
    # disagree slightly with the legal parcel at a curb or side street.
    road = road.union(drive).buffer(1.0)
    lake = between(ground.shore - 0.6, ground.shore + 40)
    stock = trees.inventory(
        survey, sheets, features.spots(natural="tree"), road.union(lake), ground
    )
    grove = [t for t in stock if ground.lookup.query([t.x, t.z])[0] < 110]
    meshes["timber"].append(jetties(survey, ground))
    markings.drape(meshes, d, p, n, edges, ground, riva_paint.paint(d), zebras)
    asphalt = np.frombuffer(b"".join(meshes["asphalt"]), "<f4").reshape(-1, 5)
    for colour, paint in riva_paint.approaches().items():
        coat = markings.clip(asphalt, paint) + [0, 0.012, 0, 0, 0]
        meshes[colour].append(packed(coat))
    buildings, facades = compile_buildings(
        folder, Path("public/ortho"), (OX, OZ), K, LINE, ground, register, meshes
    )
    props, wires, chains, cars = furniture.furnish(
        survey, sheets, features, ground, grove, crossings - d[0]
    )

    # Three streams share one file: triangles with float32 XYZ and UV, then the
    # leaf clumps as int16 centimetres. The JSON file gives their counts.
    header = {key: sum(map(len, data)) // 20 for key, data in meshes.items()}
    body = b"".join(chunk for group in meshes.values() for chunk in group)
    heights = ground.at([[t.x, t.z] for t in grove])
    rows = []
    for tree, y in zip(grove, heights):
        body += np.round(tree.clumps * 100).astype("<i2").tobytes()
        shape = tree.height, tree.base, tree.radius
        row = [tree.x, round(float(y), 2), tree.z, *shape, tree.kind, *tree.colour]
        rows.append([*row, len(tree.clumps)])
    out.mkdir(parents=True, exist_ok=True)
    (out / "street.bin").write_bytes(gzip.compress(body, 9, mtime=0))

    roofs = [np.frombuffer(raw, "<f4").reshape(-1, 3, 5) for raw in meshes["roof"]]
    solids = [face[:, [0, 2]] for group in roofs for face in group]
    solids += [furniture.footprint(p) for p in props if p[0] in ("kiosk", "hall")]
    lines = [(station, w) for w in (ground.left, ground.right, ground.edge)]
    spots = [(t.x, t.z, 0.3) for t in grove]
    spots += [(x, z, 0.45) for kind, x, _, z, *_ in props if kind == "bench"]
    crowns = [(t.x, t.z, t.radius) for t in grove]
    light, covered = shade(ground, solids, lines, spots, crowns)
    tones = colours(sheets, ground, grove, covered) ** (1 / 2.2)
    stones = aggregate(Path("assets/landscape/asphalt.webp")) / 255
    for name, image, quality in [
        ("ground", tones, 88),
        ("shade", light, 92),
        ("asphalt", stones, 70),
    ]:
        pixels = (np.clip(image, 0, 1) * 255).round().astype(np.uint8)
        Image.fromarray(pixels).save(out / f"{name}.webp", quality=quality, method=6)

    lane, normal = riva_paint.ride_path(d, p, n, edges)
    ahead = ground.path(np.sum((lane - p) * n, axis=1))
    data = {
        # Web Mercator origin in fractions of the world, metres around the
        # world and the level of zero height, for the regional compiler.
        "frame": [OX / 2**26, OZ / 2**26, K * 2**26, LEVEL],
        "meshes": header,
        "trees": rows,
        "props": props,
        "wires": wires,
        "chains": chains,
        "cars": cars,
        "buildings": buildings,
        "facades": facades,
        "route": [
            [*spot, *turn] for spot, turn in zip(ahead[ride], normal.round(4).tolist())
        ],
        "paths": {
            "ride": ahead,
            "oncoming": ground.path(riva_paint.oncoming(d, edges)),
            **furniture.walks(survey, ground, grove, props),
        },
    }
    (out / "street.json").write_text(json.dumps(data, separators=(",", ":")) + "\n")
    print(len(grove), "trees,", len(props), "props")
    return stock


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("las", nargs="+", type=Path)
    parser.add_argument("--photos", nargs="+", type=Path, required=True)
    parser.add_argument("--osm", type=Path, required=True)
    parser.add_argument("--survey", type=Path, required=True)
    parser.add_argument("--ticino", type=Path, required=True)
    parser.add_argument("--gwr", type=Path, required=True)
    parser.add_argument("--public", type=Path, default=Path("public"))
    args = parser.parse_args()
    points = scan.read(args.las)
    stock = compile_street(
        points,
        photo.read(args.photos),
        osm.Features(args.osm),
        survey(args.survey),
        landcover.parcels((8599, 5828), args.ticino, LOCAL, EXTENT),
        frontage.Register(args.gwr, TO_WORLD, LOCAL, EXTENT),
        args.public / "riva",
        args.public / "buildings",
    )
    foliage.build(stock, points.terrain, args.public / "foliage")
