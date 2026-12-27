"""Tram track heads, flangeways and contact lines from mapped OSM ways."""

from dataclasses import dataclass

import numpy as np
import shapely as geo
from road_survey import clipped


@dataclass(frozen=True)
class Track:
    line: geo.LineString
    gauge: float
    contact: bool
    bridge: bool = False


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

    def survey_beds(self, survey):
        """Recover paved tram reservations without widening the driving lanes.

        Track pairs often run on measured asphalt between independently
        mapped carriageways. Use the same axes as the heads and wire. A
        nearby road along an unpaved right of way is insufficient evidence.
        """
        if not survey or not survey.roads:
            return []
        beds = []
        for track in self.tracks:
            if track.bridge:
                continue
            # Round ends meet the next way even when the tangent changes.
            axis = track.line
            bed = axis.buffer(1.72, quad_segs=4)
            reach = axis.buffer(3.6, quad_segs=4) if survey.rails else bed
            paved = survey.asphalt(reach)
            if paved.is_empty:
                continue
            if survey.rails:
                # Some surveys split out narrow embedded rails. As for
                # junctions, require asphalt on both sides of the strip.
                strip = clipped(survey.rails, bed)
                if not strip.is_empty:
                    embedded = paved.buffer(1.8).buffer(-1.8)
                    paved = paved.union(strip.intersection(embedded))
            # Close centimetre seams between independently surveyed parts
            # before cutting out the measured platforms and refuge islands.
            paved = paved.buffer(0.04, quad_segs=2).buffer(-0.04, quad_segs=2)
            paved = paved.intersection(bed)
            for tree in (survey.sidewalks, survey.islets, survey.parking):
                if tree:
                    paved = paved.difference(clipped(tree, bed))
            for part in geo.get_parts(paved):
                if part.area > 0.1 and part.intersection(axis).length > 0.1:
                    beds.append(part)
        return beds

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
