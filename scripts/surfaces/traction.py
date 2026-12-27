"""Tram track heads, flangeways and contact lines from mapped OSM ways."""

from dataclasses import dataclass

import numpy as np
import shapely as geo


@dataclass(frozen=True)
class Track:
    line: geo.LineString
    gauge: float
    contact: bool


def _ribbon(mesh, points, y, width):
    """Crossed ribbons stay thin but visible both overhead and along the street."""
    direction = np.gradient(points, axis=0)
    direction /= np.maximum(np.linalg.norm(direction, axis=1, keepdims=True), 0.001)
    axis = np.column_stack([-direction[:, 1], np.zeros(len(points)), direction[:, 0]])
    middle = np.column_stack([points[:, 0], y, points[:, 1]])
    for offset in [axis * width / 2, np.array([0.0, width / 2, 0.0])]:
        left, right = middle - offset, middle + offset
        mesh(
            "wire",
            np.stack(
                [left[:-1], right[:-1], right[1:], left[:-1], right[1:], left[1:]],
                axis=1,
            ).reshape(-1, 3),
        )


class Traction:
    def __init__(self, tracks, paint):
        self.tracks = tracks
        self.lines = geo.STRtree([t.line for t in tracks])
        for track in tracks:
            # Gauge is between the inner edges of the two polished heads.
            for sign in (-1, 1):
                rail = geo.offset_curve(
                    track.line, sign * (track.gauge * 0.5 + 0.035), join_style="mitre"
                )
                for key, half in (("steel", 0.035), ("groove", 0.09)):
                    paint.setdefault(key, []).append(
                        rail.buffer(half, cap_style="flat", join_style="mitre")
                    )

    def clipped(self, zone):
        for i in sorted(self.lines.query(zone)):
            track = self.tracks[i]
            for line in geo.get_parts(track.line.intersection(zone)):
                if line.geom_type == "LineString" and line.length > 0.1:
                    yield track, line

    def overhead(self, bounds, level, paved, mesh):
        """Only explicitly electrified tramways where the rail pair is draped."""
        if not self.tracks or paved.is_empty:
            return
        tile = geo.box(*bounds)
        for track, line in self.clipped(tile):
            if not track.contact:
                continue
            for part in geo.get_parts(line.intersection(paved)):
                if part.length < 0.1:
                    continue
                points = geo.get_coordinates(geo.segmentize(part, 6))
                _ribbon(mesh, points, level(points) + 5.5, 0.032)
