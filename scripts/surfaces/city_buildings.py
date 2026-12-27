"""Build wall bays, commercial frontage, roof planes and towers on surveyed footprints."""

from collections import defaultdict

import numpy as np
import shapely as geo


def building_mesh(block, level, mesh, fronts):
    """Wall bays follow complete survey edges. Eaves stay level even on a slope."""
    shape = block.shape
    heights = level(geo.get_coordinates(shape))
    datum = np.median(heights)
    base = datum + block.bottom
    # Bury the lowest edge on hillsides, avoiding gaps under walls.
    floor = base if block.bottom else min(heights.min(), datum) - 0.7
    eave = max(datum + block.height, heights.max() + 0.6)
    bottom = (floor - base) * block.floors / (eave - base)
    if block.supports:
        # Both parts use one vertical datum. Sloped ground must not open a
        # vertical gap between the upper storeys and a supporting side wall.
        ceiling = max(base + (eave - base) / block.floors, heights.max() + 3.9)
        ceiling = min(ceiling, eave - 0.4)
        for part in block.supports:
            wall_mesh(part, block, floor, ceiling, bottom, 1, mesh)
        floor, bottom = ceiling, 1
    ends, exterior, width, bays = wall_mesh(
        shape, block, floor, eave, bottom, block.floors, mesh
    )
    if block.bottom or block.supports:
        roof_mesh(shape, floor, "trim", mesh)
    if (
        not block.bottom
        and not block.supports
        and block.style not in ("masonry", "marble", "glass")
        and (eave - base > 5.5 or (block.shop and eave - base > 2.7))
    ):
        for j in np.flatnonzero(exterior & (width >= 3.0)):
            fronts.append((ends[j], int(bays[j]), block, base, eave))

    def roof(material, values):
        # The two signed UV words can carry one 24-bit colour per vertex.
        # Keep all sampled roofs in one draw independent of the roof count.
        if block.colour and material == block.material:
            r, g, b = bytes.fromhex(block.colour[1:])
            values[:, 3:] = ((r * 256 + g - 32768) / 64, b)
            material = "roof_sampled"
        mesh(material, values)

    if block.pitch > 0.1 and block.roof != "flat":
        pitched(block, eave, roof)
    else:
        roof_mesh(shape, eave, block.material, roof)
    if block.belfry and eave - base > 10:
        belfry(ends[exterior], eave, mesh)


def wall_mesh(shape, block, floor, eave, bottom, top, mesh):
    points, ids = geo.get_coordinates(geo.get_rings(shape), return_index=True)
    i = np.nonzero(ids[1:] == ids[:-1])[0]
    ends = np.stack([points[i], points[i + 1]], axis=1)
    width = np.linalg.norm(ends[:, 1] - ends[:, 0], axis=1)
    bay = {"office": 3.74, "civic": 3.74, "glass": 1.65}.get(block.style, 3.15)
    bays = np.maximum(1, np.rint(width / bay))
    # Door and window textures should not compress into a 20cm return wall.
    bays = np.where(width < 1.3, width / 5, bays)
    walls = np.empty((len(ends), 4, 5))
    walls[:, :, [0, 2]] = ends[:, [0, 1, 0, 1]]
    walls[:, :, 1] = [floor, floor, eave, eave]
    walls[:, :, 3] = bays[:, None] * [0, 1, 0, 1] + block.seed % 4
    walls[:, :, 4] = np.array([bottom, bottom, top, top]) + int(
        block.bottom > 0
        or (
            (block.residential or block.institutional or block.style == "office")
            and not block.shop
        )
    )
    if block.belfry:
        # Church storeys include the entire nave and make poor masonry units.
        walls[:, :, 4] = (walls[:, :, 1] - floor) / 1.65
    mesh("wall_" + block.style, walls[:, [0, 1, 2, 2, 1, 3]].reshape(-1, 5))
    return ends, ids[i] == 0, width, bays


def awnings(shelves, fronts, ids, roads, buildings):
    """Limit registered commercial spans to the nearest street-facing wall.
    Municipal permits give frontage and depth. Their fabric and colour are
    inferred. Seasonal and permanent licenses can cover the same frontage.
    """
    block = fronts[ids[0]][2]
    faces = np.array([fronts[i][0] for i in ids])
    lines = geo.linestrings(faces)
    taken = defaultdict(list)
    for site, width, depth, terrace in sorted(block.permits, key=lambda p: -p[1]):
        distance = geo.distance(lines, geo.Point(site))
        j = distance.argmin()
        if distance[j] > 5:
            continue
        (a, b), _, _, base, eave = fronts[ids[j]]
        length = np.linalg.norm(b - a)
        direction = (b - a) / length
        normal = direction[::-1] * [-1, 1]
        along = (site - a) @ direction
        left = max(0.08, along - width / 2)
        right = min(length - 0.08, along + width / 2)
        if right - left < 1.2 or any(left < y and x < right for x, y in taken[j]):
            continue
        start, end = a + left * direction, a + right * direction
        span = geo.LineString([start, end])
        depth = min(2.25, depth, span.distance(roads) - 0.35)
        if depth < 0.5:
            continue
        extent = geo.Polygon(
            [
                start + normal * 0.05,
                end + normal * 0.05,
                end + normal * depth,
                start + normal * depth,
            ]
        )
        if len(buildings.query(extent, predicate="intersects")):
            continue
        taken[j].append((left, right))
        rise = (eave - base) / block.floors
        shelves["wine" if terrace else "linen"].append(
            (start, end, normal, base + rise * 0.96, depth, min(depth * 0.28, 0.44))
        )


def fittings(fronts, roads, buildings, mesh, prop):
    """Only fit walls with an unobstructed view of the street. Do this in
    one batch per tile, so a dense block doesn't require a query per bay."""
    if not fronts or roads.is_empty:
        return
    edges = np.array([f[0] for f in fronts])
    centers = edges.mean(axis=1)
    vectors = edges[:, 1] - edges[:, 0]
    widths = np.linalg.norm(vectors, axis=1)
    normals = vectors[:, ::-1] * [-1, 1] / widths[:, None]
    nearest = geo.get_coordinates(
        geo.get_point(geo.shortest_line(geo.points(centers), roads), 1)
    )
    delta = nearest - centers
    distance = np.linalg.norm(delta, axis=1)
    # A terrace may face the street obliquely across a plaza. Its permit
    # identifies the individual wall after the visibility test below.
    facing = np.array([0.42 if f[2].permits else 0.68 for f in fronts])
    visible = (
        (distance > 0.65)
        & (distance < 18)
        & ((delta * normals).sum(axis=1) > distance * facing)
    )
    ids = np.flatnonzero(visible)
    if not len(ids):
        return
    sight = geo.linestrings(
        np.stack([centers[ids] + normals[ids] * 0.1, nearest[ids]], axis=1)
    )
    visible[ids[buildings.query(sight, predicate="intersects")[0]]] = False
    shelves = defaultdict(list)
    registered = defaultdict(list)
    for i in np.flatnonzero(visible):
        (a, b), bays, block, base, eave = fronts[i]
        n = normals[i]
        rise = (eave - base) / block.floors
        shelves["trim"].append((a, b, n, eave, 0.27, 0.0))
        if block.permits and rise > 2.7:
            registered[id(block)].append(i)
        elif block.shop and rise > 2.8 and distance[i] > 1.8:
            colour = "wine" if block.seed % 3 == 0 else "linen"
            for j in range(min(bays, 6)):
                start = a + vectors[i] * (j + 0.05) / bays
                shelves[colour].append(
                    (
                        start,
                        start + vectors[i] * 0.9 / bays,
                        n,
                        base + rise * 0.96,
                        1.35,
                        0.4,
                    )
                )
        elif block.style in ("palace", "hotel", "civic") and block.floors >= 3:
            shelves["trim"].append((a, b, n, base + rise, 0.18, 0.0))
        if (
            block.style in ("hotel", "palace")
            and block.floors >= 3
            and distance[i] > 1.4
        ):
            angle = np.arctan2(-n[1], n[0])
            for j in range(block.seed % 3, min(8, bays), 3):
                x, z = a + vectors[i] * (j + 0.5) / bays
                prop(
                    "balcony", x, base + rise * 1.04, z, angle, widths[i] * 0.69 / bays
                )
    for ids in registered.values():
        awnings(shelves, fronts, ids, roads, buildings)
    for material, parts in shelves.items():
        verts = np.zeros((len(parts), 6, 5))
        for j, (a, b, n, h, depth, fall) in enumerate(parts):
            q, r = a + n * depth, b + n * depth
            verts[j, :, 0] = [a[0], b[0], q[0], r[0], q[0], r[0]]
            verts[j, :, 2] = [a[1], b[1], q[1], r[1], q[1], r[1]]
            verts[j, :, 1] = h - np.array([0, 0, fall, fall, fall + 0.15, fall + 0.15])
        mesh(material, verts[:, [0, 2, 1, 1, 2, 3, 2, 4, 3, 3, 4, 5]].reshape(-1, 5))


def triangles(polygon):
    faces = geo.get_parts(geo.constrained_delaunay_triangles(polygon))
    return geo.get_coordinates(faces).reshape(-1, 4, 2)[:, :3].reshape(-1, 2)


def roof_mesh(shape, height, material, mesh):
    points = triangles(shape)
    world = height(points) if callable(height) else np.full(len(points), height)
    if len(points):
        uv = points / 7
        mesh(
            material,
            np.column_stack(
                [points[:, 0], world, points[:, 1], uv - np.floor(uv.mean(axis=0))]
            ),
        )


def belfry(ends, eave, mesh):
    """Fit a recessed arch and cornice to broad faces of mapped bell towers."""
    for a, b in ends:
        width = np.linalg.norm(b - a)
        if not 2.6 <= width <= 14:
            continue
        axis = (b - a) / width
        normal = axis[::-1] * [-1, 1]
        center = (a + b) / 2
        radius = min(1.4, width * 0.17)
        angle = np.linspace(0, np.pi, 13)
        parts = []
        for r, depth in ((radius * 1.18, 0.06), (radius, 0.085)):
            arch = np.column_stack([r * np.cos(angle), r * np.sin(angle)])
            shape = geo.Polygon(np.vstack([[r, -2.8 * r], arch, [-r, -2.8 * r]]))
            u, v = triangles(shape).T
            x, z = (center + normal * depth + u[:, None] * axis).T
            parts.append(np.column_stack([x, eave - 1.5 * radius - 0.8 + v, z, u, v]))
        mesh("roof_slate", parts[1])
        # Projecting stone bands below the eaves and the opening.
        for down in (0.28, 4.3 * radius + 0.85):
            p = (
                np.array([a, b, a, b, a, b])
                + normal * np.array([0, 0, 0.3, 0.3, 0.3, 0.3])[:, None]
            )
            y = eave - down - np.array([0, 0, 0, 0, 0.2, 0.2])
            strip = np.column_stack([p[:, 0], y, p[:, 1], np.zeros((6, 2))])
            parts.append(strip[[0, 1, 2, 2, 1, 3, 2, 3, 4, 4, 3, 5]])
        mesh("trim", np.vstack([parts[0], *parts[2:]]))


def cupola(block, eave, mesh):
    """Sweep an axial roof profile around a compact tower or rotunda."""
    box = geo.get_coordinates(geo.minimum_rotated_rectangle(block.shape))[:-1]
    axes = (box[1:3] - box[:2]) / 2
    center = box.mean(axis=0)
    if block.shape.interiors or geo.Point(center).distance(block.shape.boundary) < 0.5:
        return False
    if block.shape.area < geo.Polygon(box).area * 0.65 or not block.shape.contains(
        geo.Point(center)
    ):
        return False
    if block.roof == "onion":
        # Height and radius as fractions of total rise and footprint.
        profile = [
            (0, 1),
            (0.04, 0.98),
            (0.09, 0.81),
            (0.15, 0.8),
            (0.24, 0.98),
            (0.32, 1.04),
            (0.4, 0.96),
            (0.48, 0.72),
            (0.56, 0.38),
            (0.64, 0.23),
            (0.71, 0.22),
            (0.73, 0.32),
            (0.77, 0.34),
            (0.82, 0.23),
            (0.87, 0.1),
            (1, 0),
        ]
    elif block.roof == "dome":
        theta = np.linspace(0, np.pi / 2, 10)
        profile = np.column_stack([np.sin(theta), np.cos(theta)])
    else:
        profile = [(0, 1), (1, 0)]
    y, radius = np.asarray(profile).T
    n = 8 if block.belfry else 20
    angle = (np.arange(n + 1) + 0.5) * 2 * np.pi / n
    ring = np.column_stack([np.cos(angle), np.sin(angle)]) @ axes
    verts = np.zeros((len(y), n + 1, 5))
    verts[:, :, [0, 2]] = center + radius[:, None, None] * ring
    verts[:, :, 1] = (eave + block.pitch * y)[:, None]
    steps, sides = np.indices((len(y) - 1, n)).reshape(2, -1)
    faces = verts[
        steps[:, None] + [0, 0, 1, 1, 0, 1], sides[:, None] + [0, 1, 0, 0, 1, 1]
    ]
    # The final ring converges to a single point.
    roof_mesh(block.shape, eave, block.material, mesh)
    mesh(
        block.material,
        np.vstack([faces[:-n].reshape(-1, 5), faces[-n:, :3].reshape(-1, 5)]),
    )
    return True


def mansard(block, eave, mesh):
    """Follow the actual walls, including courtyards, with steep sides
    and a shallow upper slope. Narrow wings can split at each inset.
    """
    run = min(1.4, block.pitch * 0.38)
    crown = block.shape.buffer(-run, join_style="mitre", mitre_limit=2)
    if crown.is_empty:
        return False
    width = min(3.8, 0.8 * crown.area / crown.length)
    cap = crown.buffer(-width, join_style="mitre", mitre_limit=2)
    peak = eave + block.pitch
    knee = peak if cap.is_empty else eave + 0.75 * block.pitch

    def band(outer, inner, low, high):
        def height(points):
            # Constrained triangles use only the two original rings.
            distance = geo.distance(geo.points(points), outer.boundary)
            return np.where(distance < 0.0001, low, high)

        roof_mesh(outer.difference(inner), height, block.material, mesh)

    band(block.shape, crown, eave, knee)
    if not cap.is_empty:
        band(crown, cap, knee, peak)
    roof_mesh(crown if cap.is_empty else cap, peak, block.material, mesh)
    return True


def pitched(block, eave, mesh):
    """Intersect the footprint with roof planes so the ridge never crosses a courtyard."""
    if block.roof in ("onion", "dome", "cone") and cupola(block, eave, mesh):
        return
    if block.roof == "mansard" and mansard(block, eave, mesh):
        return
    box = geo.get_coordinates(geo.minimum_rotated_rectangle(block.shape))[:-1]
    deltas = np.roll(box, -1, axis=0) - box
    sizes = np.linalg.norm(deltas, axis=1)
    k = sizes.argmin() if block.across else sizes.argmax()
    axis = deltas[k] / sizes[k]
    frame = np.stack([axis, axis[::-1] * [1, -1]])
    center = box.mean(axis=0)
    a, b = sizes[k] / 2 + 0.001, sizes[(k + 1) % 4] / 2 + 0.001
    if block.roof in ("pyramidal", "dome", "onion", "cone"):
        ridge = 0
    elif block.roof in ("gabled", "round", "gambrel", "skillion"):
        ridge = a
    else:
        ridge = max(0, a - b)
    regions = [
        [[-a, -b], [a, -b], [ridge, 0], [-ridge, 0]],
        [[-a, b], [a, b], [ridge, 0], [-ridge, 0]],
    ]
    if block.roof == "skillion":
        regions = [[[-a, -b], [a, -b], [a, b], [-a, b]]]
    elif ridge < a:
        regions.extend(
            [
                [[-a, -b], [-ridge, 0], [-a, b]],
                [[a, -b], [ridge, 0], [a, b]],
            ]
        )
    planes = geo.polygons(
        [geo.linearrings(np.array(section) @ frame + center) for section in regions]
    )

    def heights(xy):
        if block.roof == "skillion":
            return eave + block.pitch * np.clip(
                0.5 + (xy - center) @ frame[1] / (2 * b), 0, 1
            )
        u, v = np.abs((xy - center) @ frame.T).T
        slope = 1 - v / b
        if ridge < a:
            slope = np.minimum(slope, (a - u) / (a - ridge))
        return eave + block.pitch * np.clip(slope, 0, 1)

    cuts = geo.intersection(planes, block.shape)
    roof_mesh(cuts, heights, block.material, mesh)
    # Fill exposed gables where an irregular wall intersects a sloping plane.
    lines = geo.get_parts(geo.intersection(planes, block.shape.boundary))
    pts, ids = geo.get_coordinates(lines, return_index=True)
    if len(pts) < 2:
        return
    h = heights(pts)
    i = np.flatnonzero(
        (ids[:-1] == ids[1:]) & (np.maximum(h[:-1], h[1:]) > eave + 0.025)
    )
    if len(i):
        ij = i[:, None] + [0, 1, 0, 0, 1, 1]
        y = np.where([0, 0, 1, 1, 0, 1], h[ij], eave)
        width = np.linalg.norm(pts[i + 1] - pts[i], axis=1)
        u = width[:, None] / 3 * [0, 1, 0, 0, 1, 1]
        valid = (h[ij[:, [2, 5]]] > eave + 0.015) & (width[:, None] > 0.015)
        x, z = pts[ij].transpose(2, 0, 1)
        faces = np.stack([x, y, z, u, 1 + (y - eave) / 3], axis=-1).reshape(-1, 3, 5)
        mesh("wall_masonry", faces[valid.ravel()].reshape(-1, 5))
