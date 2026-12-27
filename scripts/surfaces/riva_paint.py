"""Linear survey of Riva Vincenzo Vela, in the station frame of riva.py.

Control points measured on SWISSIMAGE DOP10 sheet 2717-1095 © swisstopo,
2024 with 2021 for areas obscured by leaves, vehicles and event tents.
"""

import numpy as np
import shapely as geo
from markings import stroke
from scipy import ndimage

# Signed offset from the OSM reference curve. The bus lane starts on
# the right and moves to the middle after the hatched traffic island.
DIVIDER = [
    (80, 0),
    (105, 0.2),
    (126, 0.1),
    (170, -0.2),
    (222, 0.12),
    (255, 0.33),
    (267, 0.21),
    (283, -0.34),
    (293, -0.22),
    (305, -0.06),
    (320, -0.14),
    (341, 0.18),
    (370, 0.35),
    (409, 0.45),
    (420, 0.25),
    (436, -0.32),
    (447, -0.78),
    (457, -0.59),
    (466, -0.48),
    (475, -0.89),
    (484, -1.02),
    (500, -0.65),
    (535, -0.61),
    (568, -0.62),
    (592, -0.42),
    (608, -0.4),
    (622, -0.75),
    (632, -0.96),
    (643, -0.51),
    (655, -0.2),
    (675, -0.16),
    (694, 0.2),
    (713, -0.4),
    (716, -1.9),
    (745, -1.1),
    (811, -1.7),
]
LAKE_SIDE = [
    (295, 3.4),
    (312, 3.44),
    (330, 3.57),
    (352, 3.74),
    (384, 3.85),
    (409, 3.94),
    (424, 3.68),
    (444, 2.98),
    (453, 2.83),
    (466, 2.8),
    (473, 3.26),
    (481, 4.13),
    (488, 4.8),
    (491, 4.9),
]
ISLAND = [
    (469, -0.32),
    (473, -0.09),
    (479, 0.35),
    (486, 1.21),
    (491, 1.64),
    (495, 1.3),
    (500, 0.56),
    (504, 0.08),
    (508, -0.36),
]
THROUGH = [
    (496, 2.23),
    (515, 2.65),
    (548, 2.77),
    (578, 2.82),
    (597, 2.94),
    (619, 2.69),
    (631, 2.43),
    (644, 2.85),
    (654, 3.18),
    (670, 3.26),
    (694, 3.68),
    (713, 1),
    (745, -1.1),
    (811, -1.7),
]


def curve(d, points, smooth=2):
    return ndimage.gaussian_filter1d(np.interp(d, *np.array(points).T), smooth)


def ride_path(d, p, n, edges):
    """Follow the general traffic lane through the bus lane crossover."""
    divider = curve(d, DIVIDER)
    near = curve(d, LAKE_SIDE)
    through = curve(d, THROUGH)
    # Through traffic passes to the right of the hatch, then stays right of BUS CITY.
    start = (divider + np.minimum(edges[:, 1], near)) / 2
    end = (through + edges[:, 1]) / 2
    offset = np.where(
        d < 468, start, np.where(d < 500, (curve(d, ISLAND) + edges[:, 1]) / 2, end)
    )
    offset = ndimage.gaussian_filter1d(offset, 5)
    center = p + n * offset[:, None]
    direction = ndimage.gaussian_filter1d(np.gradient(center, axis=0), 2, axis=0)
    normal = np.stack([-direction[:, 1], direction[:, 0]], axis=1)
    return center, normal / np.linalg.norm(normal, axis=1)[:, None]


def oncoming(d, edges):
    """Middle of the lane towards the rider, metres to the right of the route."""
    return ndimage.gaussian_filter1d((edges[:, 0] + curve(d, DIVIDER)) / 2, 5)


def paint(d):
    white, yellow = [], []
    divider = curve(d, DIVIDER)
    lake = curve(d, LAKE_SIDE)
    through = curve(d, THROUGH)
    island = curve(d, ISLAND, 1)

    def line(color, path, a, b, width=0.13, dash=None):
        run, gap = dash or (b - a, 0)
        for t in np.arange(a, b, run + gap):
            end = min(b, t + run)
            samples = np.r_[t, d[(d > t) & (d < end)], end]
            color.append(
                stroke(np.column_stack((samples, np.interp(samples, d, path))), width)
            )

    # The continuous centreline south of the old town gives way to short
    # warning dashes on the approach to the promenade crossing.
    line(white, divider, 80, 230)
    line(white, divider - 0.22, 183, 190, 0.11, (1, 1))
    line(white, divider, 236, 239)
    line(white, divider, 240.5, 249, 0.13, (1, 1))
    line(white, divider, 249, 263)
    line(white, divider, 264, 276, 0.13, (1, 1))
    line(white, divider, 276, 295)
    line(white, divider, 295, 303, 0.13, (1, 1))
    line(white, divider, 303.4, 434, 0.13, (3, 6))
    line(white, divider, 435, 441)
    line(white, divider, 441, 448, 0.13, (1, 1))
    line(white, divider, 448, 683)
    line(yellow, lake, 298.5, 341, 0.16, (1.05, 1.05))
    line(yellow, lake, 341, 405, 0.16)
    line(yellow, lake, 405, 413, 0.16, (1, 1))
    line(yellow, lake, 413, 466, 0.16)
    line(yellow, lake, 469, 489, 0.16, (1, 1))
    line(yellow, through, 496, 528, 0.15, (1, 1))
    line(white, through, 528, 694, 0.14)
    line(yellow, divider + 0.22, 508, 680, 0.13)

    # Tapered white island between opposing lanes. The eastern edge
    # changes colour where buses move into the reserved centre lane.
    line(white, island, 469, 492)
    line(yellow, island, 492, 508)
    border = np.column_stack([d, divider])
    opposite = np.column_stack([d, island])
    sel = (d >= 469) & (d <= 504)
    zone = geo.Polygon(np.vstack([border[sel], opposite[sel][::-1]]))
    white.append(zone.intersection(geo.box(469, -2, 476, 2)))
    for t in np.arange(477, 503, 3.9):
        white.append(stroke([(t - 1.2, -2), (t + 2.8, 2)], 0.46).intersection(zone))

    def zigzag(a, b, inner, outer, steps):
        points = (
            [(a, outer)]
            + [
                (t, inner if j % 2 == 0 else outer)
                for j, t in enumerate(np.linspace(a, b, steps + 1))
            ]
            + [(b, outer)]
        )
        yellow.append(stroke(points, 0.11))

    zigzag(108.3, 122.1, -0.97, -3.17, 6)
    zigzag(130, 143.6, 1.16, 3.28, 6)
    zigzag(351, 371, 4.48, 6.21, 8)
    zigzag(492, 506.6, -3.86, -5.92, 6)
    zigzag(644.4, 667.2, -3.76, -5.91, 10)
    # Stop bars and yield triangles at the two city-side entrances.
    for t, a, b in [
        (120.25, 0.25, 3.55),
        (131.3, -3.4, 0.11),
        (566.3, 2.82, 5.6),
        (589.8, -6, -0.43),
    ]:
        white.append(stroke([(t, a), (t, b)], 0.55))
    yellow.append(stroke([(566.3, -0.4), (566.3, 2.8)], 0.55))
    yellow.append(stroke([(678.84, 0.14), (678.84, 3.45)], 0.5))
    for a, b, x in [(439, 448, -4.21), (518, 523, -4.38)]:
        for t in np.arange(a, b, 1):
            white.append(geo.Polygon([(t - 0.29, x), (t + 0.29, x), (t, x - 0.52)]))
    # Parking edge dashes and individual bay separators.
    for t in np.arange(390, 414, 1.05):
        white.append(stroke([(t, -3.16), (t + 0.55, -3.16)], 0.12))
    for t in np.arange(406, 415, 1.05):
        white.append(stroke([(t, -3.2), (t, -5.08)], 0.1))
    for a, b, x in [(350, 361, -4.16), (391, 401, -4.28), (421, 432, -4.53)]:
        for t in [a, (a + b) / 2, b]:
            for side in [-1, 1]:
                yellow.append(
                    stroke(
                        [(t - 0.34, x - side * 0.36), (t + 0.34, x + side * 0.36)], 0.1
                    )
                )
            if t < b:
                yellow.append(stroke([(t + 0.56, x), (t + (b - a) / 2 - 0.56, x)], 0.1))
    yellow.append(
        stroke(
            [
                (592, -6.1),
                (592, -3.7),
                (611, -3.7),
                (633, -4.2),
                (641, -4),
                (641, -6.2),
            ],
            0.11,
        )
    )
    yellow.append(stroke([(620, -6.1), (620, -3.9)], 0.11))
    yellow.append(
        stroke([(476, -6.15), (476, -4.14), (489.5, -4), (489.5, -6.08)], 0.11)
    )
    for t in [389, 421]:
        bus(yellow, t, 5.28, city=False)
    for t, x in [(502, 1.35), (593, 1.3), (629, 0.94), (665, 1.62)]:
        bus(yellow, t, x)
    bus(yellow, 559.3, 1.17, arrow_first=True)
    for t, x in [(515, 4.26), (553.4, 1.14), (600.5, 1.3), (635.3, 0.96), (671, 1.65)]:
        arrow(yellow, t, x, left=True)
    for t, x in [(553, 4.26), (600.5, 4.31), (635.4, 3.92), (670, 4.57)]:
        arrow(white, t, x)
    arrow(white, 667, -2, reverse=True)
    return {"white": white, "yellow": yellow}


def arrow(parts, t, x, left=False, reverse=False):
    """Longitudinal arrows are stretched for foreshortening from a vehicle."""
    if left:
        points = [(0, -0.1), (6.35, -0.1), (4.38, 0.94), (4.81, 0.13), (0, 0.13)]
    else:
        points = [
            (0, -0.1),
            (4, -0.1),
            (3.7, -0.46),
            (6.15, 0),
            (3.7, 0.46),
            (4, 0.1),
            (0, 0.1),
        ]
    sign = -1 if reverse else 1
    parts.append(geo.Polygon([(t + sign * a, x + sign * b) for a, b in points]))


# Condensed paint stencils in a 4 by 8 cell grid. Separate strokes keep
# the counters open even at the shallow angle of the street camera.
LETTERS = {
    "B": ["00 08 38 47 45 34 04", "34 43 41 30 00"],
    "U": ["08 01 10 30 41 48"],
    "S": ["47 38 18 07 05 14 34 43 41 30 10 01"],
    "C": ["47 38 18 07 01 10 30 41"],
    "I": ["20 28"],
    "T": ["08 48", "28 20"],
    "Y": ["08 24 48", "24 20"],
}


def bus(parts, t, x, city=True, arrow_first=False):
    for text, base in [("BUS", t + 3.25 if city else t + 1.8), ("CITY", t + 1.25)][
        : 2 if city else 1
    ]:
        for i, letter in enumerate(text):
            offset = x + 0.51 * (i - (len(text) - 1) / 2)
            for path in LETTERS[letter]:
                parts.append(
                    stroke(
                        [
                            (base + 0.17 * int(b), offset + 0.085 * (int(a) - 2))
                            for a, b in path.split()
                        ],
                        0.105,
                    )
                )
    # Bicycle symbol below the words, or below the arrow at the signal.
    y = t + 0.42 if not arrow_first else t - 7.45
    for side in [-0.48, 0.48]:
        wheel = geo.Point(y, x + side).buffer(0.27, quad_segs=8)
        parts.append(wheel.difference(wheel.buffer(-0.065)))
    for path in [
        [(0, -0.48), (0, 0), (0.4, 0.29), (0.4, -0.22), (0, -0.48)],
        [(0, 0), (0.55, -0.28)],
        [(0.52, -0.39), (0.52, -0.13)],
        [(0, 0.48), (0.58, 0.22), (0.6, 0.41)],
    ]:
        parts.append(stroke([(y + a, x + b) for a, b in path], 0.065))


def approaches():
    """DOP10 control lines beyond the ride, in the local east/south frame."""
    white, yellow = [], []

    def bars(origin, step, along, count):
        direction = np.array(along) / 2
        for i in range(count):
            peak = origin + np.array(step) * i
            yellow.append(stroke([peak - direction, peak + direction], 0.50))

    # Albertolli junction. Parallel stripes across each
    # arm with separate stop lines and a long, tapering painted island.
    bars((277.45, -301.65), (0.124, 0.99), (3.98, -0.48), 11)
    bars((257.05, -304.9), (0.99, -0.093), (0.38, 4.1), 16)
    white.append(stroke([(259.6, -291.19), (270.55, -293.12)], 0.14))
    white.append(stroke([(270.55, -293.12), (270.93, -290.82)], 0.5))
    yellow.append(stroke([(283.0, -302.12), (283.38, -298.23)], 0.50))
    yellow.append(stroke([(256.3, -310.6), (261.85, -311.18)], 0.5))
    for x in np.arange(261, 275, 1):
        z = -301.7 - 0.093 * (x - 261)
        yellow.append(stroke([(x, z), (x + 0.5, z - 0.047)], 0.15))
    island = geo.Polygon(
        [
            (280.68, -296.35),
            (281.17, -297.47),
            (282.13, -297.97),
            (312, -299.46),
            (282.38, -294.98),
            (281.26, -295.28),
        ]
    )
    white.append(island.difference(island.buffer(-0.16)))
    for x in np.arange(279, 312, 3.1):
        white.append(stroke([(x, -300), (x + 9, -295)], 0.48).intersection(island))
    white.append(stroke([(311.9, -299.46), (326.5, -301.72), (370, -308.3)]))
    white.append(stroke([(287.6, -299.91), (293.53, -300.24)], 0.17))
    white.append(geo.Polygon([(287.2, -299.88), (289.7, -300.55), (289.7, -299.47)]))

    # Southern continuation into the Luini roundabout. Smooth a few metres
    # either side of each control point to avoid kinks in the centre line.
    samples = np.array(
        [
            (-16.7, 180.88),
            (-17.97, 186.2),
            (-20.17, 191.55),
            (-23.76, 198.0),
            (-28.4, 203.66),
            (-34.7, 209.91),
            (-40.6, 214.6),
            (-47.0, 219.0),
            (-55.1, 224.0),
            (-63.7, 228.83),
        ]
    )
    t = np.arange(0, len(samples) - 0.99, 0.08)
    line = np.stack(
        [np.interp(t, np.arange(len(axis)), axis) for axis in samples.T], axis=1
    )
    smooth = ndimage.gaussian_filter1d(line, 5, axis=0)
    smooth[0], smooth[-1] = samples[[0, -1]]
    white.append(stroke(smooth))
    for i in range(7):
        a = np.deg2rad(290.5 + 3.42 * i)
        forward = np.array([np.cos(a), np.sin(a)])
        across = np.array([-forward[1], forward[0]])
        base = np.array([-78.35, 239.7]) + forward * 13.78
        white.append(
            geo.Polygon(
                [base - across * 0.28, base + across * 0.28, base + forward * 0.51]
            )
        )
    ring = geo.Point(-78.35, 239.7)
    white.append(ring.buffer(6.49).difference(ring.buffer(6.34)))
    bars((-101.0, 220.15), (-0.06, 1.03), (3.9, 1.03), 8)
    for first, count in [
        ((-98.0, 250.46), 4),
        ((-94.0, 255.46), 3),
        ((-90.7, 259.16), 3),
    ]:
        bars(first, (0.64, 0.75), (2.54, -2.28), count)
    return {"white": geo.union_all(white), "yellow": geo.union_all(yellow)}
