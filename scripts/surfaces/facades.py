"""Recover elevations from surveyed building solids for the street viewer.

The solids are loose triangles. Windows need whole walls: this joins coplanar
triangles, unrolls curved corners and splits where the roofline or a neighbour
steps. All coordinates are local metres: x east, z south, y up.
"""

import gzip
import io
import itertools
import json
import struct

import frontage
import numpy as np
import shapely as geo
from PIL import Image, ImageDraw
from pmtiles.reader import MmapSource, Reader
from scipy import ndimage

STEP = 0.25
RASTER = 4  # Roof height samples per metre.


def solids(folder, origin, metres, include):
    """Yield (floor, triangles) with x, z, y vertices for the accepted buildings."""
    for key, name in sorted(json.loads((folder / "index.json").read_text()).items()):
        x, y = map(int, key.split("-"))
        corner = (np.array([x, y]) * 1024 - origin) * metres
        raw = gzip.decompress((folder / (name + ".bin")).read_bytes())
        offset = 0
        while offset < len(raw):
            count, floor = struct.unpack_from("<If", raw, offset)
            packed = np.frombuffer(raw, "<i2,<i2,<u2", count=count, offset=offset + 8)
            offset += 8 + count * 6
            points = np.column_stack([packed[f] for f in packed.dtype.names]) * 1.0
            points[:, :2] = points[:, :2] * metres / 8 + corner
            points[:, 2] = points[:, 2] / 20 - 272
            if include(points[:, :2].mean(axis=0)):
                tris = points.reshape(-1, 3, 3)
                area = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
                # Rounding to the grid leaves some triangles without area.
                yield floor - 272, tris[np.linalg.norm(area, axis=1) > 1e-6]


def outward(tris):
    """Unit normals pointing out of a closed solid, whichever way it is wound."""
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    volume = np.einsum("ij,ij->", tris[:, 0] - tris[0, 0], normals)
    length = np.linalg.norm(normals, axis=1)
    return normals * np.sign(volume or 1) / np.maximum(length, 1e-6)[:, None]


def planes(tris, normals):
    """Group wall triangles that touch and lie in one plane."""
    owners = {}
    for i, face in enumerate(np.rint(tris / 0.05).astype(int)):
        for vertex in face:
            owners.setdefault(tuple(vertex), []).append(i)
    pending = set(range(len(tris)))
    area = np.linalg.norm(
        np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1
    )
    # Start with large triangles. Slivers have unreliable normals.
    for seed in np.argsort(-area, kind="stable"):
        if seed not in pending:
            continue
        pending.remove(seed)
        normal = normals[seed, :2] / np.linalg.norm(normals[seed, :2])
        group, queue = [], [seed]
        while queue:
            i = queue.pop()
            group.append(i)
            for vertex in np.rint(tris[i] / 0.05).astype(int):
                for j in owners[tuple(vertex)]:
                    if (
                        j in pending
                        and normals[j, :2] @ normal > 0.97
                        and np.ptp(tris[[seed, j], :, :2] @ normal) < 0.16
                    ):
                        pending.remove(j)
                        queue.append(j)
        yield normal, tris[group]


def height_map(roofs):
    """Highest roof at each point, to find the walls hidden by a neighbour."""
    points = np.concatenate([t.reshape(-1, 3) for t in roofs])
    low = np.floor(points[:, :2].min(axis=0)) - 2
    size = np.ceil((points[:, :2].max(axis=0) + 2 - low) * RASTER).astype(int)
    image = Image.new("F", tuple(size.tolist()), -10)
    pen = ImageDraw.Draw(image)
    faces = np.concatenate(roofs)
    for face in faces[np.argsort(faces[:, :, 2].mean(axis=1), kind="stable")]:
        pixels = ((face[:, :2] - low) * RASTER).ravel().tolist()
        pen.polygon(pixels, fill=float(face[:, 2].mean()))
    heights = np.asarray(image)

    def sample(points):
        u, v = np.floor((points - low) * RASTER).astype(int).T
        inside = (u >= 0) & (v >= 0) & (u < size[0]) & (v < size[1])
        return np.where(
            inside, heights[v.clip(0, size[1] - 1), u.clip(0, size[0] - 1)], -10
        )

    return sample


def survey_corners(faces, flat):
    """Map points in the fitted plane back to the survey, so walls share corners."""
    known, corners = flat.reshape(-1, 2), faces.reshape(-1, 3)[:, :2]
    order = np.argsort(known[:, 0], kind="stable")

    def locate(points):
        gap = np.linalg.norm(points[:, None] - known, axis=2)
        along = known[order, 0]
        between = [np.interp(points[:, 0], along, c) for c in corners[order].T]
        return np.where(
            gap.min(axis=1)[:, None] < 0.03,
            corners[gap.argmin(axis=1)],
            np.column_stack(between),
        )

    return locate


def elevations(normal, faces, floor, neighbour, earth):
    """Split one plane into walls with a steady roofline and exposed height."""
    right = np.array([normal[1], -normal[0]])
    plane = float(np.median(faces[:, :, :2] @ normal))
    flat = np.stack([faces[:, :, :2] @ right, faces[:, :, 2]], axis=-1)
    shape = geo.union_all(geo.make_valid(geo.polygons(flat)), grid_size=0.01)
    left, bottom, end, top = shape.bounds
    if end - left < 0.02 or top < 1:
        return
    locate = survey_corners(faces, flat)
    s = (
        np.arange(left + STEP / 2, end, STEP)
        if end - left > STEP
        else [(left + end) / 2]
    )
    s = np.asarray(s)
    rows = np.full((len(s), 2), np.nan)
    for i, cut in enumerate(
        geo.intersection(
            shape, [geo.LineString([(a, bottom - 1), (a, top + 1)]) for a in s]
        )
    ):
        if not cut.is_empty:
            rows[i] = cut.bounds[1], cut.bounds[3]
    good = np.isfinite(rows[:, 0])
    if not good.any():
        return
    for column in rows.T:
        column[~good] = np.interp(s[~good], s[good], column[good])
    outside = s[:, None] * right + (plane + 0.8) * normal
    # Neighbours a little lower than the roofline cover the whole wall.
    cover = ndimage.median_filter(neighbour(outside), 5, mode="nearest")
    street = earth(outside)
    start = np.where(rows[:, 0] < floor + 2, street, rows[:, 0])
    start = np.maximum(start, np.where(cover > street + 1.5, cover, street))
    jumps = (abs(np.diff(rows[:, 1])) > 1.5) | (abs(np.diff(start)) > 1.8)
    cuts = [left, *(s[:-1][jumps] + STEP / 2), end]
    for a, b in itertools.pairwise(cuts):
        piece = shape.intersection(geo.box(a, bottom - 1, b, top + 1))
        inside = (s > a) & (s < b)
        if piece.area < 0.005 or not inside.any():
            continue
        roof = rows[inside, 1]
        yield {
            "path": list(locate(np.array([[a, bottom], [b, bottom]]))),
            "base": float(np.median(start[inside])),
            "grounded": bool(np.median((start - street)[inside]) < 0.3),
            "eave": float(np.percentile(roof, 12)),
            "level": bool(np.ptp(roof) < 0.6),
            "shapes": [(piece, a, locate)],
        }


def unroll(walls):
    """Join the narrow facets of a curved corner into one wall."""
    walls = list(walls)

    def joins(a, b):
        u, v = a["path"][-1] - a["path"][-2], b["path"][1] - b["path"][0]
        lengths = np.linalg.norm(u), np.linalg.norm(v)
        return (
            np.linalg.norm(a["path"][-1] - b["path"][0]) < 0.2
            and u @ v > 0.8 * lengths[0] * lengths[1]
            and min(lengths) < 4
            and abs(a["eave"] - b["eave"]) < 1
            and abs(a["base"] - b["base"]) < 1
        )

    i = 0
    while i < len(walls):
        match = next(
            (b for b in walls if b is not walls[i] and joins(walls[i], b)), None
        )
        if match is None:
            i += 1
            continue
        a = walls[i]
        a["path"] += match["path"][1:]
        a["shapes"] += match["shapes"]
        a["eave"] = min(a["eave"], match["eave"])
        a["level"] &= match["level"]
        j = next(k for k, b in enumerate(walls) if b is match)
        walls.pop(j)
        i -= j < i
    return walls


def wall_mesh(wall, index):
    """Triangles as x, y, z, metres along the wall and the wall's number."""
    distance = 0
    for (shape, a, locate), p, q in zip(wall["shapes"], wall["path"], wall["path"][1:]):
        polygons = [g for g in geo.get_parts(shape) if g.geom_type == "Polygon"]
        for part in geo.get_parts(geo.constrained_delaunay_triangles(polygons)):
            for ring in geo.get_parts(part):
                points = geo.get_coordinates(ring)[:3]
                # Anticlockwise seen from the street.
                if (
                    np.cross(
                        np.append(points[1] - points[0], 0),
                        np.append(points[2] - points[0], 0),
                    )[2]
                    < 0
                ):
                    points = points[::-1]
                xz = locate(points)
                # Hide the foot of the solid below uneven paving.
                y = np.where(points[:, 1] < 0.1, -1, points[:, 1])
                yield np.column_stack(
                    [
                        xz[:, 0],
                        y,
                        xz[:, 1],
                        distance + points[:, 0] - a,
                        np.full(3, index),
                    ]
                )
        distance += np.linalg.norm(q - p)


def roof_colours(folder, roofs, origin, metres):
    """Median aerial colour of each roof. None outside the published photos."""
    archives = json.loads((folder / "index.json").read_text())
    zoom, pixels = 18, 2  # Two pixels per local unit at zoom 18.
    images = {}

    def tile(x, y):
        if (x, y) not in images:
            images[x, y] = None
            if archive := archives.get(f"{x // 4}-{y // 4}"):
                with (folder / (archive + ".pmtiles")).open("rb") as stream:
                    raw = Reader(MmapSource(stream)).get(zoom, x, y)
                images[x, y] = np.asarray(Image.open(io.BytesIO(raw)).convert("RGB"))
        return images[x, y]

    for faces in roofs:
        # Triangle interiors, weighted by area. Away from the gutters.
        a, b, c = faces[:, 0, :2], faces[:, 1, :2], faces[:, 2, :2]
        area = abs(np.cross(np.c_[b - a, a[:, 0] * 0], np.c_[c - a, a[:, 0] * 0])[:, 2])
        rng = np.random.default_rng(7)
        pick = rng.choice(len(faces), 500, p=area / area.sum())
        w = rng.dirichlet([2, 2, 2], 500)[:, :, None]
        points = (faces[pick, :, :2] * w).sum(axis=1)
        found = []
        for u, v in np.floor((points / metres + origin) * pixels).astype(int):
            image = tile(u // 512, v // 512)
            if image is not None:
                found.append(image[v % 512, u % 512])
        yield (
            np.median(found, axis=0).astype(int).tolist() if len(found) > 250 else None
        )


def compile_buildings(folder, photos, origin, metres, line, ground, register, meshes):
    """Append walls and roofs to the street mesh. Return the tables they index."""
    origin = np.array(origin)
    found = list(
        solids(folder, origin, metres, lambda p: line.distance(geo.Point(p)) < 280)
    )
    split = []
    for floor, tris in found:
        normals = outward(tris)
        vertical = abs(normals[:, 2]) < 0.2
        split.append((floor, tris, normals, vertical))
    roofs = [tris[normals[:, 2] > 0.2] for _, tris, normals, _ in split]
    neighbour = height_map(roofs)
    buildings, facades = [], []
    colours = roof_colours(photos, roofs, origin, metres)
    for number, ((floor, tris, normals, vertical), colour) in enumerate(
        zip(split, colours)
    ):
        up = normals[:, 2] > 0.2
        area = np.linalg.norm(
            np.cross(tris[up, 1] - tris[up, 0], tris[up, 2] - tris[up, 0]), axis=1
        )
        pitched = area[normals[up, 2] < 0.985].sum() > area.sum() * 0.4
        entry = register.match(tris[up])
        finish = frontage.finish(entry, tris[:, :, :2].mean(axis=(0, 1)), number)
        buildings.append([int(pitched), colour, entry.floors, finish])
        # Keep the undersides of overhangs, but not the buried floor.
        cover = ~vertical & (up | (tris[:, :, 2].min(axis=1) > floor + 2))
        faces = tris[cover][:, :, [0, 2, 1]]
        tag = np.zeros((*faces.shape[:2], 2))
        tag[:, :, 0] = number
        meshes.setdefault("roof", []).append(
            np.concatenate([faces, tag], axis=2).astype("<f4").tobytes()
        )
        walls = []
        for normal, group in planes(tris[vertical], normals[vertical]):
            walls += elevations(normal, group, floor, neighbour, ground.at)
        for wall in unroll(walls):
            for face in wall_mesh(wall, len(facades)):
                meshes.setdefault("wall", []).append(face.astype("<f4").tobytes())
            facades.append(
                [
                    number,
                    round(wall["base"], 2),
                    round(wall["eave"], 2),
                    int(wall["level"]),
                    int(wall["grounded"]),
                    np.round(wall["path"], 2).ravel().tolist(),
                ]
            )
    return buildings, facades
