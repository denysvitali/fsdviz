"""Build the Riva Vincenzo Vela street pilot from Swiss LiDAR and cadastral surfaces."""

import argparse
import gzip
import json
from pathlib import Path

import laspy
import mapbox_vector_tile as mvt
import markings
import numpy as np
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


def buildings(folder, meshes):
    """Reproject just the street's visible buildings into the local mesh."""
    import struct

    for key, name in json.loads((folder / "index.json").read_text()).items():
        x, y = map(int, key.split("-"))
        origin = np.array([x * 1024 - OX, y * 1024 - OZ]) * K
        if np.any(origin > [380, 270]) or np.any(origin + 1024 * K < [-200, -420]):
            continue
        raw = gzip.decompress((folder / (name + ".bin")).read_bytes())
        offset = 0
        while offset < len(raw):
            count, floor = struct.unpack_from("<If", raw, offset)
            offset += 8
            positions = (
                np.frombuffer(raw, dtype="<i2", count=count * 3, offset=offset)
                .astype(float)
                .reshape(-1, 3)
            )
            offset += count * 6
            positions[:, :2] = positions[:, :2] * K / 8 + origin
            center = positions[:, :2].mean(axis=0)
            if LINE.distance(geo.Point(center)) > 155:
                continue
            positions[:, 2] = positions[:, 2] / 20 - 272
            floor -= 272
            positions[positions[:, 2] < floor + 0.08, 2] = min(-1, floor - 2)
            tris = positions.reshape(-1, 3, 3)
            normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
            norm = np.linalg.norm(normals, axis=1)
            normals /= np.maximum(norm[:, None], 0.0001)
            roof = abs(normals[:, 2]) > 0.52
            along = normals[:, [1, 0]] * [-1, 1]
            # Restrained 3D window ledges, cornices and awnings on the
            # street-facing elevations. Use the continuous bottom edges of
            # surveyed wall triangles, never cross the pavement boundary.
            if LINE.distance(geo.Point(center)) < 46:
                for face in tris[~roof]:
                    bottom = face[face[:, 2] <= -1, :2]
                    if len(bottom) != 2:
                        continue
                    a, b = bottom
                    length = np.linalg.norm(b - a)
                    if length < 2.5:
                        continue
                    midpoint = (a + b) * 0.5
                    station = LINE.interpolate(LINE.project(geo.Point(midpoint)))
                    front = np.array([station.x, station.y]) - midpoint
                    if np.linalg.norm(front) > 41:
                        continue
                    normal = np.array([a[1] - b[1], b[0] - a[0]]) / length
                    if normal @ front < 0:
                        normal *= -1
                    if normal @ front < 4.6:
                        continue

                    def ledge(key, y, depth, rise):
                        q, r = a + depth * normal, b + depth * normal
                        verts = np.array(
                            [
                                [u[0], h, u[1], 0, 0]
                                for u, h in [
                                    (a, y),
                                    (b, y),
                                    (r, y + rise),
                                    (q, y + rise),
                                    (q, y + rise - 0.12),
                                    (r, y + rise - 0.12),
                                ]
                            ],
                            dtype="<f4",
                        )
                        meshes.setdefault(key, []).append(
                            verts[[0, 1, 2, 0, 2, 3, 3, 2, 4, 4, 2, 5]].tobytes()
                        )

                    high = face[:, 2].max()
                    if high < 4:
                        continue
                    ledge("trim", high - 0.24, 0.27, 0)
                    start = max(0.12, floor)
                    if high > start + 4.2:
                        ledge("trim", start + 3.65, 0.18, 0)
                        if length > 4 and int(length * 17) % 3:
                            ledge(
                                "wine" if int(length * 13) % 3 == 0 else "linen",
                                start + 3.16,
                                1.24,
                                -0.53,
                            )
            uv = np.empty((len(tris), 3, 2))
            uv[:, :, 0] = (tris[:, :, :2] * along[:, None, :]).sum(axis=2) / (
                12 + (floor % 2)
            )
            uv[:, :, 1] = (tris[:, :, 2] - max(0.12, floor)) / 14.0
            uv[roof] = tris[roof, :, :2] / 7
            for kind, mask in [
                ("roof", roof),
                ("wall" + str(int(abs(floor * 13)) % 4), ~roof),
            ]:
                faces = np.concatenate((tris[mask][:, :, [0, 2, 1]], uv[mask]), axis=2)
                meshes.setdefault(kind, []).append(faces.astype("<f4").tobytes())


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
    for kind, x, _, z, _ in props:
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


def compile_street(terrain, trees, road, out, folder=Path("public/buildings")):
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
    shore = right + np.interp(d, [80, 135, 175, 197, 680], [35, 15, 9, 7.8, 7.8])

    # Two independent clearance checks. A simplified display mesh may
    # disagree slightly with the legal parcel at a curb or side street.
    def path(w):
        return p + n * np.broadcast_to(w, len(p))[:, None]

    shape = geo.Polygon(np.concatenate([path(left), path(right)[::-1]])).buffer(0)
    forbidden = road.union(shape).buffer(1.0)
    geo.prepare(forbidden)
    keep = []
    for x, z, height in sorted(trees, key=lambda t: -t[2]):
        if not (-400 < x < 520 and -590 < z < 390) or geo.contains_xy(forbidden, x, z):
            continue
        j = np.argmin(np.sum((p - [x, z]) ** 2, axis=1))
        offset = n[j] @ ([x, z] - p[j])
        if offset > shore[j] - 0.4 or height > 33:
            continue
        if any(
            (x - a) ** 2 + (z - b) ** 2 < max(3, height * 0.37) ** 2 for a, b, _ in keep
        ):
            continue
        keep.append([x, z, round(float(height), 2)])
    # Infill gaps in the observed promenade rows only where both road
    # tests pass. Never shift a rejected trunk onto the carriageway.
    for j, t in enumerate(d):
        if t < 171 or t > 658 or t % 9 or clearance[j] < 7:
            continue
        for w in [right[j] + 1.55, shore[j] - 1.25]:
            x, z = p[j] + n[j] * w
            if (
                geo.contains_xy(forbidden, x, z)
                or min((x - a) ** 2 + (z - b) ** 2 for a, b, _ in keep) < 32
            ):
                continue
            keep.append(
                [round(x, 2), round(z, 2), round(float(6.3 + 1.4 * np.sin(t)), 2)]
            )
    assert not geo.contains_xy(forbidden, *np.array(keep)[:, :2].T).any()
    out.mkdir(parents=True, exist_ok=True)
    (out / "trees.json").write_text(json.dumps(keep, separators=(",", ":")) + "\n")
    print(
        len(keep),
        "trees, minimum road clearance",
        round(road.union(shape).distance(geo.MultiPoint(np.array(keep)[:, :2])), 2),
    )

    meshes = {}

    # Bake triangle strips with metric UVs, including vertical curb faces.
    def ribbon(material, a, b, ya, yb, repeat):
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
        meshes.setdefault(material, []).append(faces.astype("<f4").tobytes())

    ribbon("asphalt", left, right, 0, 0, 7)
    ribbon("paving", left - 46, left - 0.28, 0.145, 0.145, 3)
    ribbon("paving", right + 0.28, shore, 0.145, 0.145, 3)
    # Continue the distant urban bank beyond the ends of the ride.
    for x0, z0, x1, z1 in [
        (-500, -740, 650, -294),
        (-500, -300, -44, 480),
        (-50, 163, 270, 480),
    ]:
        corners = np.array(
            [
                [x, -0.22, z, x / 4, z / 4]
                for x, z in [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]
            ],
            dtype="<f4",
        )
        meshes["paving"].append(corners[[0, 1, 2, 2, 3, 0]].tobytes())
    ribbon("stone", shore, shore, 0.15, -3, 1)
    ribbon("stone", shore - 0.42, shore, 0.15, 0.15, 1)
    for edge, sign in [(left, -1), (right, 1)]:
        ribbon("stone", edge, edge, 0, 0.145, 1)
        ribbon("stone", edge, edge + sign * 0.28, 0.145, 0.145, 1)
        ribbon("gutter", edge, edge - sign * 0.19, 0.005, 0.005, 1)
    markings.drape(meshes, d, p, n, e, h, riva_paint.paint(d), zebras)
    clear = clearance > 3
    # A compact binary stream. The JSON header gives each material's
    # vertex count. Vertices are little-endian interleaved XYZ, UV.
    buildings(folder, meshes)
    header = {key: sum(map(len, data)) // 20 for key, data in meshes.items()}
    body = b"".join(chunk for group in meshes.values() for chunk in group)
    (out / "street.bin").write_bytes(gzip.compress(body, 6, mtime=0))
    # Repeated street furniture is baked as instance transforms relative to
    # the kerb, with a gap around each detected trunk.
    props = []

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
        if t % 2 == 0:
            place("rail", i, shore[i] - 0.18)
        if t % 23 == 2 and clearance[i] > 6:
            place("lamp", i, right[i] + 0.72)
        if t % 15 == 4 and clear[i]:
            place("bench", i, shore[i] - 1.45)
        if t % 3 == 0 and clear[i]:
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
    ground_light(out, meshes, keep, [path(left), path(right), path(shore)], props)
    camera, normal = riva_paint.ride_path(d, p, n, e)
    data = {
        "meshes": header,
        "props": props,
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
    args = parser.parse_args()
    compile_street(*laser(args.las), survey(args.survey), args.out)
