"""Street furniture where the scan, the aerial photo and OpenStreetMap show it.

Rows are kind, x, y, z and heading, then sizes. The model's x axis points along
the heading, away from the road for most things, see furniture.ts.
"""

import numpy as np
import riva_photo as photo
import riva_scan as scan
import shapely as geo
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

# Too thin for the scan. The aerial photo shows their lines, in metres along
# the route.
RAILINGS = [(88, 352), (430, 460), (593, 639), (643, 729)]
GUARDS = [(481, 498), (500, 573)]  # Plain ones at the edge of the lower quay.
CHAINS = [(358, 575)]
# Three-armed lanterns on the railing: first, last, spacing, 1 for pale ones.
LANTERNS = [(95.6, 340, 13.53, 0), (603.3, 633, 14.5, 1), (657.6, 729, 13.08, 1)]
# Signals above the road: metres along, from the kerb to the mast, length.
GANTRIES = [(628.7, 3, 10)]
# Pedal boats for hire, drawn up beside the promenade: metres along, right.
PEDALOS = [
    (380.5, 15.2),
    (384.5, 15.2),
    (387.2, 14.9),
    (393.1, 14.4),
    (395.1, 14.4),
    (397.3, 15.2),
    (402.2, 15.3),
    (416, 15.7),
    (418, 15.6),
    (419.9, 15.4),
]
# Manhole covers in the aerial photo: metres along and right, 1 if it is filled
# with concrete.
COVERS = [
    (126.9, -1.65, 1),
    (142.3, 7.1, 0),
    (153.9, -1.6, 1),
    (171, 7.2, 0),
    (182.7, -1.4, 1),
    (218.6, -2.7, 0),
    (234.3, 0.9, 1),
    (260.2, 0.6, 0),
    (264, 2.5, 0),
    (290.1, -6.1, 0),
    (291.6, 2.4, 0),
    (293.3, -2.9, 1),
    (308.3, 0.2, 0),
    (331.2, -0.2, 0),
    (331.7, -6.4, 0),
    (344.2, 4.1, 0),
    (363.1, 0.5, 1),
    (484.3, 1.1, 0),
    (503.8, -3.4, 0),
]

# Light buildings on the quay that swissBUILDINGS3D leaves out. The scan has their
# roofs: metres along and right of the centre, turn in degrees, width along the
# quay, depth, height of the flat roof above LEVEL.
KIOSKS = [
    (61.9, 11.1, 0, 4.2, 2, 2.41),
    (63.4, 15.7, 1, 7.5, 4.7, 2.3),
    (69.2, 14.4, 2, 4.4, 5.5, 2.7),
    (482.2, 18.1, -2.5, 4.5, 3.1, 2.65),
    (584.6, 15.8, 0, 4.1, 4.3, 2.01),
]
# Vaults on columns at the landing stages. Here the eaves and the crest.
HALLS = [
    (471.5, 20.1, -8.7, 8.5, 11.3, 2.6, 4.99),
    (578.2, 15.1, 4.4, 6.9, 5.9, 1.95, 3.86),
]
# The lake steamer in the aerial photo: metres along and right of its stern and
# of its bow, and its beam.
SHIPS = [(438.5, 35.5, 484.6, 42.7, 8.8)]

PANEL = 2.1  # Metres of railing in a model of size 1.
# People walk around these.
OBSTACLES = {
    "bench",
    "bin",
    "cafe",
    "crossing",
    "lantern",
    "light",
    "pole",
    "rack",
    "shelter",
    "stanchion",
    "stop",
    "tap",
}


def groups(points, gap):
    """Indices of the points that hang together."""
    if not len(points):
        return []
    size = len(points)
    pairs = cKDTree(points).query_pairs(gap, output_type="ndarray")
    links = coo_matrix((np.ones(len(pairs)), pairs.T), shape=(size, size))
    label = connected_components(links, directed=False)[1]
    order = np.argsort(label, kind="stable")
    return np.split(order, np.flatnonzero(np.diff(label[order])) + 1)


def box(points):
    """Centre, heading of the long side, length and width of the tightest box."""
    hull = geo.MultiPoint(points).minimum_rotated_rectangle
    if hull.geom_type != "Polygon":
        return None
    corners = geo.get_coordinates(hull)
    a, b = corners[1] - corners[0], corners[2] - corners[1]
    if np.hypot(*a) < np.hypot(*b):
        a, b = b, a
    return (*corners[:4].mean(axis=0), heading(a), np.hypot(*a), np.hypot(*b))


def heading(direction):
    return float(np.arctan2(-direction[1], direction[0]))


def footprint(row):
    """Corners of a kiosk or a hall."""
    _, x, _, z, angle, width, depth, *_ = row
    away = np.array([np.cos(angle), -np.sin(angle)]) * depth / 2
    along = np.array([np.sin(angle), np.cos(angle)]) * width / 2
    return [x, z] + np.array([-away - along, away - along, away + along, along - away])


class Street:
    """Loose returns beside the road, with their station and offset."""

    def __init__(self, survey, ground):
        points = survey.only(scan.LOOSE)
        points = points[ground.lookup.query(points[:, :2])[0] < 48]
        self.walls = ndimage.binary_dilation(survey.roofs, iterations=2)
        points = points[~self.walls[scan.cells(points)]]
        t, w = ground.find(points[:, :2])
        inside = (t > 1) & (t < len(ground.centres) - 2)
        self.points, self.t, self.w = points[inside], t[inside], w[inside]
        self.ground = ground

    def clusters(self, low, high, gap, near=48):
        h = self.points[:, 2]
        pick = np.flatnonzero((h > low) & (h < high) & (abs(self.w) < near))
        for group in groups(np.column_stack([self.t, self.w])[pick], gap):
            yield pick[group]


def lights(street):
    """Tall poles beside the road and the lamps that hang between them."""
    poles, lamps = [], []
    for group in street.clusters(3.2, 13, 0.8, 16):
        t, w, h = street.t[group], street.w[group], street.points[group, 2]
        if len(group) < 4 or max(np.ptp(t), np.ptp(w)) > 4.8:
            continue
        top = h > h.max() - 1.2
        spot = np.median(t[top]), np.median(w[top]), float(np.median(h))
        if 8.8 < spot[2] < 10.8 and np.ptp(h) < 0.9 and abs(spot[1]) < 6:
            lamps.append(spot)
        elif h.max() > 9.8 and np.ptp(h) > 1.5:
            poles.append((spot[0], spot[1], float(h.max())))
    return sorted(poles), sorted(lamps)


def benches(sheets, features, ground):
    """Red benches in the aerial photo, plus the others that are mapped."""
    end = len(ground.centres) - 2
    t, w = np.meshgrid(np.arange(1, end, 0.2), np.arange(-30, 20, 0.2))
    spots = ground.locate(t, w).reshape(-1, 2)
    r, g, b = photo.at(sheets, spots).T
    red = (r > 125) & (r > 1.55 * g) & (r > 1.5 * b)
    t, w = t.ravel(), w.ravel()
    red &= (w > ground.along(ground.right, t) + 1) | (
        w < ground.along(ground.left, t) - 2
    )
    red &= w < ground.along(ground.edge, t) - 0.3
    found = []
    pick = np.flatnonzero(red)
    for group in groups(spots[pick], 0.45):
        fit = box(spots[pick[group]])
        if len(group) > 9 and fit and 1.2 < fit[3] < 2.9 and fit[4] < 1.3:
            found.append(fit[:3])
    known = cKDTree([f[:2] for f in found]) if found else None
    for spot in features.spots(amenity="bench"):
        if known is None or known.query(spot)[0] > 2.5:
            found.append((*spot, None))
    return found


def piers(survey, ground):
    """Outlines and heights of the jetties. They are classed as bridges."""
    deck = survey.only(scan.BRIDGE)
    deck = deck[ground.lookup.query(deck[:, :2])[0] < 50]
    for group in groups(deck[:, :2], 1.1):
        points = deck[group]
        t, w = ground.find(points[:, :2])
        inside = 0 < np.median(t) < len(ground.centres) - 1
        if len(group) < 25 or w.max() < 0 or not inside:
            continue
        shape = geo.MultiPoint(points[:, :2]).buffer(0.6).buffer(-0.55)
        for part in geo.get_parts(shape):
            straight = part.minimum_rotated_rectangle
            if part.area > 0.72 * straight.area:
                part = straight
            if part.area > 3:
                yield part.simplify(0.4), float(np.median(points[:, 3]))


def afloat(street, low, high, off):
    """Returns above the lake, `off` metres from the quay, as indices. With the
    height of all returns above the water."""
    above = street.points[:, 3] + 1.54
    outside = street.w > street.ground.along(street.ground.shore, street.t) + off
    return np.flatnonzero(outside & (above > low) & (above < high)), above


def boats(street):
    pick, _ = afloat(street, 0.25, 3, -1)
    for group in groups(street.points[pick, :2], 0.75):
        fit = box(street.points[pick[group], :2]) if len(group) > 12 else None
        if fit and 3 < fit[3] < 13 and 1.3 < fit[4] < 4.5 and fit[3] > 1.6 * fit[4]:
            yield fit


def moorings(street):
    """Slim posts in the water and on the jetties: x, z and height."""
    pick, above = afloat(street, 0.3, 6, 0.8)
    hulls = [geo.Point(b[0], b[1]).buffer(b[3] / 2) for b in boats(street)]
    hulls = geo.union_all(hulls)
    for group in groups(street.points[pick, :2], 0.45):
        group = pick[group]
        spots = street.points[group, :2]
        top = above[group].max()
        x, z = np.median(spots, axis=0)
        if len(group) > 1 and top > 1.9 and np.ptp(spots, axis=0).max() < 0.8:
            if not hulls.contains(geo.Point(x, z)):
                yield x, z, top


def cars(street):
    """Parked cars on the squares when the scan was flown."""
    ground = street.ground
    aside = street.w < ground.along(ground.left, street.t) - 1.5
    h = street.points[:, 2]
    pick = np.flatnonzero(aside & (h > 0.3) & (h < 2.4))
    for group in groups(street.points[pick, :2], 0.62):
        points = street.points[pick[group]]
        fit = box(points[:, :2]) if len(group) > 25 else None
        if (
            fit
            and 3.4 < fit[3] < 5.6
            and 1.4 < fit[4] < 2.4
            and points[:, 2].max() > 1.2
        ):
            yield fit


def stroll(ground, near, far, obstacles):
    """Offsets of a walk between two lines that keeps clear of the obstacles."""
    w = near[:, None] + (far - near)[:, None] * np.linspace(0, 1, 25)
    spots = ground.locate(np.arange(len(w))[:, None], w)
    gap = cKDTree(obstacles).query(spots)[0]
    cost = 30 * np.clip(1.3 - gap, 0, None) ** 2 + 0.3 * np.linspace(-1, 1, 25) ** 2
    total, back = cost[0], []
    for i in range(1, len(w)):
        step = total[:, None] + 4 * (w[i] - w[i - 1][:, None]) ** 2
        back.append(step.argmin(axis=0))
        total = step.min(axis=0) + cost[i]
    path = [int(total.argmin())]
    for before in reversed(back):
        path.append(int(before[path[-1]]))
    chosen = w[np.arange(len(w)), path[::-1]]
    return ndimage.gaussian_filter1d(chosen, 1.5)


def walks(survey, ground, trees, props):
    """Paths for people: under the trees and past the shops."""
    spots = [[t.x, t.z] for t in trees]
    spots += [[x, z] for kind, x, _, z, *_ in props if kind in OBSTACLES]
    walls = (
        np.argwhere(ndimage.binary_dilation(survey.roofs))[:, ::-1] / 2 + scan.CORNER
    )
    walls = walls[ground.lookup.query(walls)[0] < 30]
    clear = np.vstack([spots, walls])
    left, right, edge = ground.left, ground.right, ground.edge
    return {
        "promenade": ground.path(
            stroll(ground, right + 1.2, np.maximum(edge - 1, right + 1.6), clear)
        ),
        "town": ground.path(stroll(ground, left - 1, left - 4, clear)),
    }


def furnish(survey, sheets, features, ground, trees, crossings):
    """Rows of furniture, wires, chains and parked cars."""
    street = Street(survey, ground)
    left, right, edge = ground.left, ground.right, ground.edge
    end = len(ground.centres) - 1
    trunks = cKDTree([[t.x, t.z] for t in trees])
    props, wires, chains = [], [], []
    cabins = geo.Polygon()

    def free(x, z, gap):
        spot = geo.Point(x, z)
        return trunks.query([x, z])[0] > gap and not cabins.dwithin(spot, gap)

    def row(values):
        return [round(float(v), 3) for v in values]

    def add(kind, x, z, angle, *sizes, y=None):
        height = float(ground.at([[x, z]])[0]) if y is None else y
        props.append([kind, *row((x, height, z, angle, *sizes))])

    def lakeward(t):
        i = int(np.clip(round(t), 0, end))
        return heading(ground.normals[i])

    def place(kind, t, w, *sizes, turn=0.0, gap=0.7, y=None):
        x, z = ground.locate(t, w)
        if free(x, z, gap):
            add(kind, x, z, lakeward(t) + turn, *sizes, y=y)
            return True
        return False

    def point(t, w, height):
        x, z = ground.locate(t, w)
        return x, height, z

    def spots(near, far, **tags):
        """Mapped features as x, z, station and offset."""
        for x, z in features.spots(**tags):
            t, w = (float(v[0]) for v in ground.find([[x, z]]))
            if 1 < t < end - 1 and near < w < far:
                yield x, z, t, w

    for kind, table in [("kiosk", KIOSKS), ("hall", HALLS)]:
        for t, w, turn, width, depth, *tops in table:
            floor = float(ground.level(t, w - depth / 2)) + 0.03
            angle = lakeward(t) + np.radians(turn)
            rises = np.diff([floor, *tops])
            add(kind, *ground.locate(t, w), angle, width, depth, *rises, y=floor)
    solid = [footprint(row) for row in props if row[0] == "kiosk"]
    cabins = geo.union_all(geo.polygons(solid))
    for *stern, t, w, beam in SHIPS:
        stern, bow = ground.locate(*stern), ground.locate(t, w)
        length = np.hypot(*(bow - stern))
        add("ship", *(stern + bow) / 2, heading(bow - stern), length, beam, y=-1.5)

    # Lamps hang on wires between a pole at the lake and the houses.
    poles, lamps = lights(street)
    for t, w, height in poles:
        place("pole", t, w, height, turn=0 if w > 0 else np.pi, gap=0)
    lines = []
    for lamp in lamps:
        if lines and lamp[0] - lines[-1][-1][0] < 2.5:
            lines[-1].append(lamp)
        else:
            lines.append([lamp])
    for line in lines:
        line.sort(key=lambda lamp: -lamp[1])
        t = float(np.mean([lamp[0] for lamp in line]))
        held = [p for p in poles if abs(p[0] - t) < 3 and p[1] > 2]
        # The scan gives heights above the ground below.
        base = [float(ground.level(a, w)) for a, w, _ in line]
        ends = [point(a, w, h + y + 0.25) for (a, w, h), y in zip(line, base)]
        for (a, w, h), y in zip(line, base):
            place("pendant", a, w, y=h + y, gap=0)
        if held:
            a, w, h = held[0]
            ends.insert(0, point(a, w, h + float(ground.level(a, w)) - 0.3))
            far = line[-1][1]
            for w in np.arange(far - 1, -18, -0.5):
                if street.walls[scan.cells(ground.locate(t, w)[None])][0]:
                    break
            else:
                w = float(ground.along(left, t)) - 0.8
                place("pole", t, w, line[-1][2] + 0.9, turn=np.pi, gap=0)
            ends.append(point(t, w, ends[-1][1] + 0.5))
        else:
            w = float(ground.along(right, t)) + 0.7
            place("pole", t, w, line[0][2] + 0.4, gap=0)
            ends.insert(0, point(t, w, ends[0][1]))
        wires += [row((*a, *b)) for a, b in zip(ends, ends[1:])]

    focus = [
        *features.spots(amenity="fountain"),
        *features.spots(historic="memorial"),
    ]
    for x, z, angle in benches(sheets, features, ground):
        t, w = (float(v[0]) for v in ground.find([[x, z]]))
        if not 1 < t < end - 1 or not -45 < w < edge[int(t)]:
            continue
        if left[int(t)] - 0.6 < w < right[int(t)] + 0.3:
            continue
        # People face the lake, or the middle of a square.
        aim = ground.normals[int(t)]
        if w < 0:
            away = [f - [x, z] for f in focus]
            closest = min(away, key=np.linalg.norm)
            aim = closest if np.linalg.norm(closest) < 22 else -aim
        if angle is None:
            angle = heading(aim) + np.pi / 2
        # The heading points to the backrest.
        back = angle - np.pi / 2
        if np.cos(back - heading(aim)) > 0:
            back += np.pi
        if free(x, z, 0.5):
            add("bench", x, z, back)

    # Railings follow the quay, which curves away from the road and back again.
    for kind, runs, line, foot in [
        ("rail", RAILINGS, edge, ground.rim),
        ("guard", GUARDS, ground.shore, ground.foot),
    ]:
        for start, stop in runs:
            t = np.arange(start, stop + 1)
            path = geo.LineString(ground.locate(t, line[t] - 0.2))
            count = round(path.length / 2)
            posts = np.linspace(0, path.length, count + 1)
            posts = geo.get_coordinates(geo.line_interpolate_point(path, posts))
            for a, b in zip(posts, posts[1:]):
                x, z = (a + b) / 2
                along = b - a
                y = ground.along(foot, float(ground.find([[x, z]])[0][0]))
                away = heading([-along[1], along[0]])
                add(kind, x, z, away, np.hypot(*along) / PANEL, y=y)
    for start, stop, gap, pale in LANTERNS:
        for t in np.arange(start, stop, gap):
            place("lantern", t, ground.along(edge, t) - 0.18, pale, gap=0)
    for t, away, length in GANTRIES:
        place("gantry", t, ground.along(right, t) + away, length, gap=0)
    for t, w in PEDALOS:
        place("pedalo", t, w, gap=0)
    for start, stop in CHAINS:
        last = None
        for t in np.arange(start, stop, 2.4):
            w = float(ground.along(right, t)) + 0.5
            clear = min(abs(t - c) for c in crossings) > 3.4
            if not clear or not place("stanchion", t, w, gap=0.45):
                last = None
                continue
            top = point(t, w, float(ground.level(t, w)) + 0.78)
            if last:
                chains.append(row((*last, *top)))
            last = top
    for t in np.arange(7, end, 21.4):
        w = right[int(t)] - 0.22
        place("drain", t, w, gap=0, y=float(ground.level(t, w)) + 0.012)
    for t, w, filled in COVERS:
        place("cover", t, w, filled, gap=0)
    for amenity, kind, gap in [
        ("waste_basket", "bin", 0.5),
        ("bicycle_parking", "rack", 1.6),
        ("drinking_water", "tap", 0.6),
    ]:
        for x, z, t, _ in spots(-45, 45, amenity=amenity):
            if free(x, z, gap):
                add(kind, x, z, lakeward(t))
    for shelter, kind, depth, gap in [
        ("yes", "shelter", 2.3, 2.6),
        ("no", "stop", 0.9, 0.7),
    ]:
        for *_, t, w in spots(-12, 12, highway="bus_stop", shelter=shelter):
            side = 1 if w > 0 else -1
            offset = ground.along(right if w > 0 else left, t) + side * depth
            # The mapped spot is the stop. Shift its furniture clear of the trees.
            for shift in (0, 2, -2, 4, -4, 6, -6):
                turn = 0 if side > 0 else np.pi
                if place(kind, t + shift, offset, turn=turn, gap=gap):
                    break
    for t in crossings:
        for side, kerb in ((-1, left), (1, right)):
            kind = "light" if t < 60 or t > 480 else "crossing"
            # Lenses and signs face the traffic on their side of the road.
            turn = 0 if side > 0 else np.pi
            place(kind, t - 2.6 * side, kerb[round(t)] + side * 0.6, turn=turn, gap=0.3)
    # Umbrellas stand in front of the restaurants, clear of the kerb.
    for amenity in ("cafe", "restaurant", "bar"):
        for *_, t, w in spots(-25, 45, amenity=amenity, outdoor_seating="yes"):
            for shift in (-6.4, -3.2, 0, 3.2, 6.4):
                a = np.clip(t + shift, 1, end - 1)
                rows = np.arange(left[round(a)] - 3.4, w - 6, -0.4)
                if w > 0:
                    rows = np.arange(right[round(a)] + 4, edge[round(a)] - 2, 0.4)
                    rows = rows[::-1]
                for w_ in rows:
                    spot = ground.locate(a, w_)
                    around = spot + 1.6 * np.array(
                        [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]]
                    )
                    if not street.walls[scan.cells(around)].any():
                        place("cafe", a, w_, gap=1.6)
                        break
    for shape in features.shapes(amenity="fountain"):
        fit = box(shape) if len(shape) > 3 else None
        if fit and ground.lookup.query(fit[:2])[0] < 40:
            x, z, angle, length, width = fit
            add("fountain", x, z, angle, length / 2, width / 2)
    for x, z, t, _ in spots(-40, 40, historic="memorial"):
        add("bust", x, z, lakeward(t))
    for x, z, *shape in boats(street):
        add("boat", x, z, *shape, y=-1.5)
    for x, z, height in moorings(street):
        add("mooring", x, z, 0, height, y=-1.5)
    for tree in trees:
        t, w = (float(v[0]) for v in ground.find([[tree.x, tree.z]]))
        if 0 < t < end and -30 < w < ground.along(edge, t):
            add("grate", tree.x, tree.z, 0, 1.45 if tree.height > 9 else 0.95)
    parked = []
    for x, z, *shape in cars(street):
        parked.append(row((x, ground.at([[x, z]])[0], z, *shape)))
    return props, wires, chains, parked
