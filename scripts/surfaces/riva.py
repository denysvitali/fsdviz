"""Build the Riva Vincenzo Vela street pilot from Swiss LiDAR and cadastral surfaces."""

import argparse
import gzip
import json
from pathlib import Path

import facades
import fixtures
import frontage
import ground
import laspy
import mapbox_vector_tile as mvt
import markings
import numpy as np
import plantings
import riva_paint
import shapely as geo
from pyproj import Transformer
from scipy import ndimage
from shapely.affinity import affine_transform

# Local east/south in metres. Origin at z14 (8599,5828) plus (1280,3032)/4096.
COS = np.cos(np.deg2rad(46))
K = 40075016.68557849 * COS / 2**26
OX, OZ = 8599 * 4096 + 1280, 5828 * 4096 + 3032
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
]
LINE = geo.LineString((np.array(ROUTE) - [1280, 3032]) * K)
TO_WORLD = Transformer.from_crs(2056, 3857, always_xy=True)
LOCAL = [COS, 0, 0, -COS, (2**25 - OX) * K, (2**25 - OZ) * K]


def survey(path):
    tile = mvt.decode(path.read_bytes(), default_options={"y_coord_down": True})["road"]
    scale = K * 4096 / tile["extent"]
    return affine_transform(
        geo.union_all([geo.geometry.shape(f["geometry"]) for f in tile["features"]]),
        [scale, 0, 0, scale, -1280 * K, -3032 * K],
    )


def laser(files):
    # Work at half-metre resolution. Ground and vegetation are classified
    # returns, not colours or unregistered globs of canopy.
    ground = np.zeros((2400, 2400), np.float32)
    crowns = np.zeros_like(ground)
    for file in files:
        with laspy.open(file) as reader:
            for chunk in reader.chunk_iterator(500000):
                classes = np.asarray(chunk.classification)
                keep = ((classes == 2) | (classes == 3)) & (
                    np.asarray(chunk.x) > 2716600
                )
                x, y = TO_WORLD.transform(
                    np.asarray(chunk.x)[keep], np.asarray(chunk.y)[keep]
                )
                u = np.floor(2 * (x * COS + (2**25 - OX) * K + 450)).astype(int)
                v = np.floor(2 * (-y * COS + (2**25 - OZ) * K + 650)).astype(int)
                for layer, c in ((ground, 2), (crowns, 3)):
                    mask = (
                        (classes[keep] == c)
                        & (u >= 0)
                        & (v >= 0)
                        & (u < 2400)
                        & (v < 2400)
                    )
                    np.maximum.at(
                        layer, (v[mask], u[mask]), np.asarray(chunk.z)[keep][mask]
                    )
    indices = ndimage.distance_transform_edt(
        ground == 0, return_distances=False, return_indices=True
    )
    terrain = ndimage.median_filter(ground[tuple(indices)], size=3)
    height = np.maximum(crowns - terrain, 0)
    smoothed = ndimage.gaussian_filter(ndimage.maximum_filter(height, size=3), 1.8)
    rows, cols = np.nonzero(
        (smoothed == ndimage.maximum_filter(smoothed, size=11)) & (smoothed > 3.6)
    )
    return terrain, np.stack(
        [cols * 0.5 - 449.75, rows * 0.5 - 649.75, smoothed[rows, cols]], axis=1
    )


def stations(terrain, road):
    distances = np.arange(80, 695)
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
        widths.append(
            [np.clip(bounds.min(), -6.5, -3.2), np.clip(bounds.max(), 3.2, 6.8)]
        )
    edges = ndimage.gaussian_filter1d(widths, 1.3, axis=0)
    u, v = np.rint((centers + [450, 650]) * 2).astype(int).T
    h = ndimage.gaussian_filter1d(np.clip(terrain[v, u], 272, 274), 6)
    return distances, centers, normals, edges, h


def ground_light(out, meshes, trees, paths, props):
    """Contact and diffuse occlusion at 20 cm per texel, shared by street materials."""
    from PIL import Image, ImageDraw, ImageFilter

    size = (2400, 3200)

    def xy(x, z):
        return (round((x + 120) * 5), round((z + 380) * 5))

    obstacles = Image.new("L", size)
    pen = ImageDraw.Draw(obstacles)
    for raw in meshes["roof"]:
        triangles = np.frombuffer(raw, dtype="<f4").reshape(-1, 3, 5)
        for face in triangles:
            pen.polygon([xy(x, z) for x, _, z, _, _ in face], fill=255)
    for path in paths:
        pen.line([xy(x, z) for x, z in path], fill=185, width=2)
    for kind, x, _, z, *_ in props:
        if kind == "balcony":
            continue
        u, v = xy(x, z)
        r = 3 if kind == "bench" else 1
        pen.ellipse((u - r, v - r, u + r, v + r), fill=230)
    crown = Image.new("L", size)
    shade = ImageDraw.Draw(crown)
    for x, z, h in trees:
        u, v = xy(x, z)
        pen.ellipse((u - 3, v - 3, u + 3, v + 3), fill=255)
        r = max(8, round(h * 1.75))
        shade.ellipse((u - r, v - r, u + r, v + r), fill=155)
    light = np.full((size[1], size[0]), 255, dtype=np.float32)
    for img, radius, k in [
        (obstacles, 1.1, 0.49),
        (obstacles, 5, 0.44),
        (obstacles, 27, 0.45),
        (crown, 7, 0.68),
    ]:
        light -= k * np.asarray(img.filter(ImageFilter.GaussianBlur(radius)))
    Image.fromarray(np.clip(light, 35, 255).astype(np.uint8)).save(
        out / "shade.webp", quality=94
    )


def railings(props, lake, level):
    # Resample the actual quay. Follow the changing distance from the road,
    # leaving openings at the landing stages visible in the aerial survey.
    result = []
    lines = lake.buffer(0.26).boundary.intersection(geo.box(-155, -410, 510, 310))
    for line in geo.get_parts(lines):
        if line.length < 4:
            continue
        edges = np.linspace(0, line.length, round(line.length / 2) + 1)
        pts = geo.get_coordinates(geo.line_interpolate_point(line, edges))
        result.append(pts)
        middle = (pts[1:] + pts[:-1]) / 2
        directions = pts[1:] - pts[:-1]
        for (x, z), (dx, dz), y in zip(middle, directions, level(middle)):
            if (-225 < z < -161 and x < 178) or (92 < z < 127 and x < 26):
                continue
            if dx < 0:
                dx, dz = -dx, -dz
            angle = np.arctan2(-dx, -dz)
            props.append(
                ["rail", round(x, 3), round(y + 0.145, 3), round(z, 3), round(angle, 5)]
            )
    return result


def landings(props, d, p, n):
    """Surveyed docks at the small harbour. SWISSIMAGE 2024, 2717-1095.

    The two ferry pontoons in OSM are separate structures farther north.
    Endpoints here use the same station and offset frame as the lane survey.
    """

    def site(t, offset):
        return np.array(
            [
                np.interp(t, d, a) + offset * np.interp(t, d, b)
                for a, b in zip(p.T, n.T, strict=True)
            ]
        )

    structures = []
    gates = []
    for kind, start, end in (
        ("gangway", (397.1, 12.9), (397.1, 23.2)),
        ("landing", (394.2, 24.6), (400.3, 24.6)),
        ("gangway", (413.4, 17.0), (413.4, 24.1)),
        ("landing", (410.3, 25.4), (416.6, 25.4)),
        ("landing", (448.8, 17.4), (444.0, 32.2)),
        ("gangway", (472.0, 12.4), (470.6, 26.2)),
    ):
        a, b = site(*start), site(*end)
        x, z = (a + b) / 2
        gates.append(geo.LineString([a, b]).buffer(0.78 if kind == "gangway" else 1.65))
        structures.append(
            [
                kind,
                round(float(x), 3),
                -0.86,
                round(float(z), 3),
                round(float(np.arctan2(*(b - a))), 5),
                round(float(np.linalg.norm(b - a)), 3),
            ]
        )
    gates = geo.union_all(gates)
    props[:] = [
        obj
        for obj in props
        if obj[0] != "rail" or not geo.contains_xy(gates, obj[1], obj[3])
    ]
    props.extend(structures)


def waterfront(cache, road, shape, guard, features):
    extent = geo.box(-405, -484, 705, 412)
    cover = ground.parcels((8599, 5828), cache, LOCAL, extent)
    lake = cover["lake"]
    # Parco Belvedere and the Luini roundabout are still largely pavement
    # in the cadastral layer. Check the roundabout inset against DOP10.
    lawn = geo.union_all(features.parks)
    circle = geo.Point(-78.35, 239.7).buffer(5.55)
    grass = geo.union_all([cover["grass"], cover["island"], lawn, circle])
    streets = (
        road.intersection(extent).difference(guard).difference(lake).difference(circle)
    )
    streets = geo.union_all([poly for poly in geo.get_parts(streets) if poly.area > 5])
    return extent, lake, grass, shape.union(streets), streets


def compile_street(
    terrain, trees, road, out, cache, photos, gwr, osm, folder=Path("public/buildings")
):
    d, p, n, e, h = stations(terrain, road)
    rgb = markings.sample_road(Path("public/ortho"), d, p, n, (OX, OZ), K)
    zebras = markings.crossings(rgb, d[0], e)
    crossings = [cross.station for cross in zebras]
    print("Crossings", [round(float(t), 1) for t in crossings])
    # An imagery revision can invalidate the manually reviewed lane transitions.
    if len(crossings) != 4 or not np.allclose(
        crossings, [126, 283, 466.5, 581], atol=1
    ):
        raise ValueError("Review Riva lane transitions against the new crossing survey")
    clearance = np.min(abs(d[:, None] - crossings), axis=1)
    h = h.astype(float) - 272.0
    left, right = e.T
    level = ground.Elevation(terrain, [-450, -650], 2, 272, p, h)

    # Two independent clearance checks. A simplified display mesh may
    # disagree slightly with the legal parcel at a curb or side street.
    def path(w):
        return p + n * np.broadcast_to(w, len(p))[:, None]

    shape = geo.Polygon(np.concatenate([path(left), path(right)[::-1]])).buffer(0)
    guard = geo.Polygon(np.concatenate([path(-14), path(16)[::-1]])).buffer(0)
    # The inland kerb flares out into the Albertolli junction.
    guard = guard.difference(geo.box(242, -345, 316, -287)).union(shape)
    features = fixtures.read(osm, LINE, LOCAL)
    extent, lake, grass, asphalt, extensions = waterfront(
        cache, road, shape, guard, features
    )
    forbidden = road.union(asphalt).buffer(1.0)
    dry = extent.difference(lake).buffer(-0.55)
    continuation = geo.get_coordinates(LINE.segmentize(6))
    lakeside = np.vstack(
        [continuation, [[x, -295 - (x - 263) * 0.14] for x in range(263, 560, 6)]]
    )
    inferred = plantings.crowns(photos, (-120, -370, 565, 270), LOCAL, lakeside)
    # A lateral peak in mature foliage need not be a trunk. Use the mapped
    # row at Rezzonico and the nearest local canopy height for these gaps.
    mapped = []
    for x, z in features.trees:
        neighbours = trees[np.linalg.norm(trees[:, :2] - [x, z], axis=1) < 13]
        height = np.percentile(neighbours[:, 2], 75) if len(neighbours) else 6
        mapped.append([x, z, height])
    keep = plantings.stems(trees, [*mapped, *inferred], dry, forbidden)
    assert not geo.contains_xy(forbidden, *np.array(keep)[:, :2].T).any()
    out.mkdir(parents=True, exist_ok=True)
    trunks = np.column_stack((keep, (level(np.array(keep)[:, :2]) + 0.145).round(3)))
    (out / "trees.json").write_text(
        json.dumps(trunks.tolist(), separators=(",", ":")) + "\n"
    )
    print(
        len(keep),
        "trees, minimum road clearance",
        round(road.union(shape).distance(geo.MultiPoint(np.array(keep)[:, :2])), 2),
    )

    meshes = {}

    # Bake triangle strips with metric UVs, including vertical curb faces.
    def ribbon(material, a, b, ya, yb, repeat, end=695):
        x, z = path(a).T
        u, v = path(b).T
        width = np.hypot(np.asarray(b) - a, np.asarray(yb) - ya)
        first = np.stack([x, h + ya, z, np.zeros_like(d), d / repeat], axis=1)
        second = np.stack(
            [u, h + yb, v, np.broadcast_to(width / repeat, d.shape), d / repeat], axis=1
        )
        if material == "asphalt":
            # UVs follow the road frame, so the cracks stay straight across bays.
            first[:, 3], second[:, 3] = a / repeat, b / repeat
        faces = np.stack(
            [first[:-1], second[:-1], first[1:], second[:-1], second[1:], first[1:]],
            axis=1,
        )
        faces = faces[d[:-1] < end]
        meshes.setdefault(material, []).append(faces.astype("<f4").tobytes())

    ribbon("asphalt", left, right, 0, 0, 7)
    ground.publish(meshes, extent, lake, grass, asphalt, extensions, level)
    for edge, sign in [(left, -1), (right, 1)]:
        end = 676 if sign < 0 else 695
        ribbon("stone", edge, edge, 0, 0.145, 1, end)
        ribbon("stone", edge, edge + sign * 0.28, 0.148, 0.148, 1, end)
        ribbon("gutter", edge, edge - sign * 0.19, 0.005, 0.005, 1, end)
    markings.drape(meshes, d, p, n, e, h, riva_paint.paint(d), zebras)
    markings.drape_triangles(meshes, meshes["asphalt"][-1], riva_paint.approaches())
    clear = clearance > 3
    # A compact binary stream. The JSON header gives each material's
    # vertex count. Vertices are little-endian interleaved XYZ, UV.
    props = []
    register = frontage.Register(gwr, TO_WORLD, LOCAL, extent)
    buildings, walls = facades.compile_buildings(
        folder, Path("public/ortho"), (OX, OZ), K, LINE, meshes, register
    )
    header = {key: sum(map(len, data)) // 20 for key, data in meshes.items()}
    body = b"".join(chunk for group in meshes.values() for chunk in group)
    (out / "street.bin").write_bytes(gzip.compress(body, 6, mtime=0))
    # Repeated street furniture is baked as instance transforms relative to
    # the kerb, with a gap around each detected trunk.

    def place(kind, j, offset, y=0.145):
        x, z = p[j] + n[j] * offset
        if kind not in ("rail", "stripe") and any(
            (x - a) ** 2 + (z - b) ** 2 < 1.5 for a, b, _ in keep
        ):
            return
        props.append(
            [
                kind,
                round(x, 3),
                round(h[j] + y, 3),
                round(z, 3),
                round(float(np.arctan2(-n[j, 1], n[j, 0])), 5),
            ]
        )

    for i, t in enumerate(d):
        if t % 23 == 2 and clearance[i] > 6:
            place("lamp", i, right[i] + 0.72)
        if t % 3 == 0 and clear[i] and t < 676:
            place("post", i, left[i] - 0.58)
        if t % 6 == 2:
            place("drain", i, right[i] - 0.22, 0.012)
    for t in crossings:
        if 560 < t < 590 or t < 150:
            j = round(t - d[0] - 3)
            place("signal", j, right[j] + 0.52)
        else:
            j = round(t - d[0] - 2)
            place("crossing", j, right[j] + 0.58)
            place("crossing", j, left[j] - 0.58)
    for j in (176, 183, 457, 463, 469, 475, 481):
        place("cafe", j, left[j] - 6)
    for x, z, height in keep:
        j = np.argmin(np.sum((p - [x, z]) ** 2, axis=1))
        if np.linalg.norm(p[j] - [x, z]) < 16:
            props.append(["grate", x, round(h[j] + 0.15, 3), z, 0])
    quays = railings(props, lake, level)
    fixtures.place(features, props, p, n, e, level, lake, asphalt, keep)
    ground_light(out, meshes, keep, [path(left), path(right), *quays], props)
    landings(props, d, p, n)
    camera, normal = riva_paint.ride_path(d, p, n, e)
    data = {
        # Web Mercator origin (fractions of one world), metres per world,
        # and vertical datum. The regional compiler can reuse this survey.
        "frame": [OX / 2**26, OZ / 2**26, K * 2**26, 272],
        "meshes": header,
        "props": props,
        "buildings": buildings,
        "facades": walls,
        "route": np.column_stack([camera[:, 0], h, camera[:, 1], normal])
        .round(5)
        .tolist(),
    }
    (out / "street.json").write_text(json.dumps(data, separators=(",", ":")) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("las", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--survey", type=Path, required=True)
    parser.add_argument("--photos", type=Path, required=True, nargs="+")
    parser.add_argument("--ticino", type=Path, required=True)
    parser.add_argument("--gwr", type=Path, required=True)
    parser.add_argument("--osm", type=Path, required=True)
    args = parser.parse_args()
    compile_street(
        *laser(args.las),
        survey(args.survey),
        args.out,
        args.ticino,
        args.photos,
        args.gwr,
        args.osm,
    )
