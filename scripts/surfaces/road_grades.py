"""Stage and apply surveyed elevations of at-grade road centrelines."""

import argparse
import json
from pathlib import Path

import lombardy
import numpy as np
import shapely as geo
from city import select
from road_survey import DBGT_CREDIT, write
from scipy import ndimage, sparse
from scipy.sparse.linalg import spsolve


def stage(city, folder, source=None):
    records = lombardy.features(
        city, lombardy.TRANSPORT, 54, "EL_STR_SED,EL_STR_STA", source, heights=True
    )
    features = []
    for record in records:
        tags = record["properties"]
        # A lower street under a viaduct is still at grade. The upper
        # roadway, tramways and underground infrastructure are excluded.
        if tags["EL_STR_SED"] != "01" or tags["EL_STR_STA"] != "01":
            continue
        line = record["geometry"]
        if line and line["type"] == "LineString":
            if any(len(p) != 3 for p in line["coordinates"]):
                raise ValueError(f"Missing elevations for {city.id}")
            features.append({"type": "Feature", "properties": {}, "geometry": line})
    return write(folder, f"{city.id}.grades", DBGT_CREDIT, features)


def read(city, folder):
    """Optional WGS84 LineStringZ surveys. Heights are metres above sea level."""
    if folder is None:
        return None
    path = Path(folder) / f"{city.id}.grades.geojson"
    if not path.exists():
        return None
    features = json.loads(path.read_bytes())["features"]
    if not features:
        return None
    lines = [geo.geometry.shape(f["geometry"]) for f in features]
    p, ids = geo.get_coordinates(lines, include_z=True, return_index=True)
    if not np.isfinite(p).all():
        raise ValueError(f"Invalid survey coordinates in {path}")
    p[:, :2] = np.column_stack(city.project(*p[:, :2].T))
    d = np.diff(p, axis=0)
    length = np.linalg.norm(d[:, :2], axis=1)
    keep = (
        (ids[:-1] == ids[1:]) & (length > 0.25) & (abs(d[:, 2]) < 0.25 * length + 0.2)
    )
    return np.stack((p[:-1][keep], p[1:][keep]), axis=1)


def observations(segments, points, ids, dem):
    """Require a pair of close, directionally consistent samples."""
    tree = geo.STRtree(geo.linestrings(segments[:, :, :2]))
    i, j = tree.query_nearest(geo.points(points), max_distance=3, all_matches=False)
    start = segments[j, 0]
    step = segments[j, 1] - start
    delta = step[:, :2]
    span = np.linalg.norm(delta, axis=1)
    d = np.sum((points[i] - start[:, :2]) * delta, axis=1) / span**2
    level = start[:, 2] + step[:, 2] * np.clip(d, 0, 1)
    direction = np.diff(points, axis=0) * (ids[:-1] == ids[1:])[:, None]
    tangent = np.pad(direction, ((0, 1), (0, 0))) + np.pad(direction, ((1, 0), (0, 0)))
    along = abs((tangent[i] * delta).sum(axis=1))
    ok = (along > 0.8 * np.linalg.norm(tangent[i], axis=1) * span) & (
        abs(level - dem[i]) < 35
    )
    matched = np.full(len(points), np.nan)
    matched[i[ok]] = level[ok]
    step = abs(np.diff(matched))
    pair = (ids[1:] == ids[:-1]) & (
        step < 0.35 + 0.25 * np.linalg.norm(direction, axis=1)
    )
    return np.where(np.r_[pair, False] | np.r_[False, pair], matched, np.nan)


def profile(points, ids, dem, measured, junctions):
    """Interpolate gaps along roads. Only real junctions join two profiles."""
    same = ids[1:] == ids[:-1]
    ends = np.flatnonzero(~np.r_[False, same] | ~np.r_[same, False])
    _, first, groups = np.unique(junctions, return_index=True, return_inverse=True)
    nodes = np.arange(len(points))
    nodes[ends] = ends[first[groups]]
    known = np.flatnonzero(np.isfinite(measured))
    counts = np.bincount(nodes[known], minlength=len(nodes))
    heights = np.bincount(nodes[known], measured[known], minlength=len(nodes))
    # Penalize a height jump more on a short segment than a long one.
    # A weak terrain prior lets ramps cross gaps in hillside surveys
    # without snapping back to a hillside tens of metres above the road.
    distance = np.linalg.norm(np.diff(points, axis=0)[same], axis=1)
    weight = 5 / np.maximum(distance, 0.2)
    a, b = nodes[:-1][same], nodes[1:][same]
    links = sparse.coo_matrix((weight, (a, b)), shape=(len(nodes), len(nodes)))
    links = links + links.T
    prior = 0.0005
    matrix = sparse.diags(links.sum(axis=1).A1 + counts + prior) - links
    level, support = spsolve(matrix, np.column_stack([heights + prior * dem, counts]))[
        nodes
    ].T
    return level, np.clip(support, 0, 1)


def fit(terrain, segments, points, ids, h, edges, selected, structures):
    measured = observations(segments, points, ids, h + terrain.datum) - terrain.datum
    ground = np.array([edges[i].layer == 0 for i in selected])[ids]
    measured[~ground] = np.nan
    if not np.isfinite(measured).any():
        return h, 1
    junctions = [n for i in selected for n in (edges[i].a, edges[i].b)]
    level, support = profile(points, ids, h, measured, junctions)
    support[~ground] = 0
    if len(structures):
        # Keep the DEM fit at both bridgeheads and the underlying roads.
        (i, _), distance = geo.STRtree(structures).query_nearest(
            geo.points(points), max_distance=85, all_matches=False, return_distance=True
        )
        support[i] *= np.clip((distance - 30) / 55, 0, 1)
    shift = (level - h) * support
    # Carry part of the correction onto the shoulder. Otherwise a valley
    # missed by the DEM leaves a near-vertical step beside the pavement.
    u, v = np.rint((points + terrain.radius) / terrain.step).astype(int).T
    weights = np.zeros_like(terrain.grid)
    offsets = np.zeros_like(terrain.grid)
    np.add.at(weights, (v, u), 1)
    np.add.at(offsets, (v, u), shift)
    terrain.grid += ndimage.gaussian_filter(offsets, 5) / np.maximum(
        0.1, ndimage.gaussian_filter(weights, 5)
    )
    # Count arc length, not dense vertices on a nearby hillside switchback.
    ds = np.linalg.norm(np.diff(points, axis=0), axis=1) * (ids[1:] == ids[:-1])
    length = np.maximum(0.1, (np.r_[ds, 0] + np.r_[0, ds]) / 4)
    through = {"primary", "secondary", "tertiary", "motorway", "trunk"}
    width = np.array([2 if edges[i].highway in through else 1 for i in selected])
    return h + shift, 1 + support * (length * width[ids] - 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("city", nargs="+", help="Lombardy survey target(s), e.g. @como")
    parser.add_argument("--out", type=Path, required=True, help="Survey directory")
    parser.add_argument(
        "--source", type=Path, help="Local DBGT 54 export with Z for one city"
    )
    parser.add_argument("--config", type=Path)
    args = parser.parse_args()
    targets = select(args.city, args.config)
    if args.source and len(targets) != 1:
        parser.error("Use one target with a local export")
    for city in targets:
        print(stage(city, args.out, args.source), flush=True)


if __name__ == "__main__":
    main()
