"""Tram track heads, flangeways and contact lines from mapped OSM ways."""

from dataclasses import dataclass
from itertools import pairwise

import numpy as np
import shapely as geo
from road_survey import clipped


@dataclass(frozen=True)
class Track:
    line: geo.LineString
    gauge: float
    contact: bool
    bridge: bool = False


@dataclass(frozen=True)
class Wire:
    """A straight span with heights in metres relative to the surface below."""

    line: geo.LineString
    start: float
    end: float
    contact: bool

    def clip(self, zone):
        line = self.line.intersection(zone)
        if line.length < 0.1:
            return None
        # A boundary span belongs to just one tile, as for street props.
        x, z = line.centroid.coords[0]
        x0, z0, x1, z1 = zone.bounds
        if not (x0 <= x < x1 and z0 <= z < z1):
            return None
        if self.start == self.end:
            return Wire(line, self.start, self.end, self.contact)
        t = self.line.project(geo.points(geo.get_coordinates(line)), normalized=True)
        a, b = self.start + (self.end - self.start) * t
        return Wire(line, a, b, self.contact)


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
        self.overlay = None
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

    def overhead(self, bounds, level, paved, mesh, live=None, prop=None):
        """Keep measured spans intact across pavements and track reservations.

        In gaps, follow only explicitly wired tracks and trolleybus lanes,
        limited to the paved surface.
        """
        tile = geo.box(*bounds)
        if self.overlay:
            for wire in self.overlay.spans(tile):
                xy = geo.get_coordinates(wire.line)
                y = level(xy) + [wire.start, wire.end]
                _ribbon(mesh, xy, y, 0.032 if wire.contact else 0.023)
                if live:
                    live.wires.append(wire)
            if prop and live:
                for p, h in self.overlay.poles(tile, paved, live.scenery):
                    y = level(geo.get_coordinates(p))[0]
                    prop("mast", p.x, y, p.y, 0, h)
        if paved.is_empty:
            return
        estimates = [line for track, line in self.clipped(tile) if track.contact]
        if self.overlay:
            trolley = self.overlay.trolley
            estimates.extend(
                trolley.geometries[i].intersection(tile)
                for i in sorted(trolley.query(tile))
            )
        for line in estimates:
            for part in geo.get_parts(line.intersection(paved)):
                if part.geom_type != "LineString" or part.length < 0.1:
                    continue
                uncovered = self.overlay.missing(part) if self.overlay else part
                for run in geo.get_parts(uncovered):
                    if run.length < 0.1:
                        continue
                    points = geo.get_coordinates(geo.segmentize(run, 6))
                    _ribbon(mesh, points, level(points) + 5.5, 0.032)
                    if live:
                        xy = geo.get_coordinates(geo.segmentize(run, 80))
                        for a, b in pairwise(xy):
                            if a[0] == b[0] == bounds[2] or a[1] == b[1] == bounds[3]:
                                continue
                            live.wires.append(
                                Wire(geo.LineString([a, b]), 5.5, 5.5, True)
                            )
