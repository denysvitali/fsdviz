"""Stage city-sized canopy-height rasters from a local or remote GeoTIFF.

The source is a single-band vegetation height model above ground with
buildings masked out. The WRI/Meta global satellite estimates and Swiss NFI
survey adapters read intersecting COG windows. NFI coverage changes by year.
"""

import argparse
import csv
from pathlib import Path

import numpy as np
import rasterio
import shapely as geo
from city import RADIUS, select
from rasterio.warp import Resampling, reproject
from scipy import ndimage
from scipy.spatial import cKDTree


def nfi(year):
    name = f"landesforstinventar-vegetationshoehenmodell_{year}"
    return (
        "https://data.geo.admin.ch/ch.bafu.landesforstinventar-vegetationshoehenmodell/"
        f"{name}/{name}_stereo_2056.tif"
    )


def meta_tiles(city):
    """WRI and Meta CHMv2 use one zoom-10 Web Mercator quadkey per COG."""
    center = np.array([np.pi + np.deg2rad(city.lon), np.pi - city.origin])
    margin = (city.radius + 12) / city.scale
    lo = np.floor((center - margin) * 1024 / (2 * np.pi)).astype(int)
    hi = np.floor((center + margin) * 1024 / (2 * np.pi)).astype(int)
    if (lo < 0).any() or (hi >= 1024).any():
        raise ValueError("Split canopy regions at the Mercator boundary")
    for y in range(lo[1], hi[1] + 1):
        for x in range(lo[0], hi[0] + 1):
            key = "".join(
                str(((x >> bit) & 1) + 2 * ((y >> bit) & 1))
                for bit in reversed(range(10))
            )
            yield (
                "https://dataforgood-fb-data.s3.amazonaws.com/forests/v2/global/"
                f"dinov3_global_chm_v2_ml3/chm/{key}.tif"
            )


def meta(city):
    """Join adjacent windows in the same metre grid, preserving masked gaps."""
    urls = iter(meta_tiles(city))
    values = sample(next(urls), city)
    for url in urls:
        np.maximum(values, sample(url, city), out=values)
    return values


def transform(city, radius):
    # The scene uses ground metres at its central latitude, arranged in the
    # Mercator direction. This still produces a georeferenced GeoTIFF.
    k = RADIUS / city.scale
    x = RADIUS * np.deg2rad(city.lon) - radius * k
    y = RADIUS * city.origin + radius * k
    return rasterio.transform.from_origin(x, y, k, k)


def sample(source, city):
    """Reproject one metre pixels. A small overlap protects outermost peaks."""
    r = city.radius + 12
    if 2 * r > 8192:
        raise ValueError("Split the canopy source into smaller city regions")
    pixels = np.full((2 * r, 2 * r), -1.0, np.float32)
    with (
        rasterio.Env(
            GDAL_CACHEMAX=32 * 1024 * 1024,
            GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR",
            GDAL_HTTP_TIMEOUT="60",
            GDAL_HTTP_MAX_RETRY="3",
            GDAL_HTTP_RETRY_DELAY="1",
        ),
        rasterio.open(source) as dataset,
    ):
        if dataset.count != 1 or not dataset.crs:
            raise ValueError("Expected a georeferenced, single-band height raster")
        reproject(
            rasterio.band(dataset, 1),
            pixels,
            dst_crs="EPSG:3857",
            dst_transform=transform(city, r),
            dst_nodata=-1,
            resampling=Resampling.bilinear,
            num_threads=1,
            warp_mem_limit=24,
        )
    pixels[~np.isfinite(pixels) | (pixels < 0)] = -1
    return pixels


def write(city, folder, values, *, estimated_canopy=None, filled=None):
    """Save a sampled city window or a mosaic on the same metre grid."""
    if values.shape != (2 * city.radius + 24,) * 2:
        raise ValueError("Incorrect vegetation height extent")
    coverage = np.mean(values >= 0)
    if coverage == 0:
        raise ValueError(f"No vegetation height coverage in {city.id}")
    print(
        f"{city.id} {coverage:.1%} coverage, {np.mean(values > 4):.1%} above 4 m",
        flush=True,
    )
    folder.mkdir(exist_ok=True, parents=True)
    destination = folder / f"{city.id}.tif"
    pending = destination.with_suffix(".tmp")
    with rasterio.open(
        pending,
        "w",
        driver="GTiff",
        width=values.shape[1],
        height=values.shape[0],
        crs="EPSG:3857",
        transform=transform(city, values.shape[0] // 2),
        dtype="float32",
        count=2 if filled is not None else 1,
        nodata=-1,
        compress="DEFLATE",
        predictor=3,
        tiled=True,
        interleave="band",
    ) as dataset:
        dataset.write(values, 1)
        dataset.set_band_unit(1, "m")
        if estimated_canopy:
            dataset.update_tags(estimated_canopy=estimated_canopy)
        if filled is not None:
            # Keep provenance in the same atomic file as the heights. The
            # compiler only aligns satellite estimates to mapped trunks.
            dataset.update_tags(canopy_fill="CHMv2")
            dataset.set_band_description(2, "CHMv2 estimate (1) or original (0)")
            for _, window in dataset.block_windows(2):
                dataset.write(filled[window.toslices()], 2, window=window)
    pending.replace(destination)


def stage(source, city, folder, scale=1.0, *, fill_meta=False):
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("The source height scale must be a positive multiplier")
    if Path(source).is_dir():
        source = Path(source) / f"{city.id}.tif"
    heights = sample(source, city)
    if scale != 1:
        np.multiply(heights, scale, out=heights, where=heights >= 0)
    if fill_meta and heights.min() < 0:
        estimates = meta(city)
        # Zero is a surveyed absence of trees. Only nodata may be filled.
        filled = (heights < 0) & (estimates >= 0)
        np.copyto(heights, estimates, where=filled)
        del estimates
        if filled.any():
            print(f"{city.id} {filled.mean():.1%} filled by CHMv2", flush=True)
            if filled.all():
                write(city, folder, heights, estimated_canopy="CHMv2")
            else:
                write(city, folder, heights, filled=filled)
            return
    write(city, folder, heights)


def peaks(pixels):
    """Find local maxima with support from surrounding crown pixels.

    Process overlapping strips so the blur and neighbourhood searches are
    continuous across boundaries and stay within a city worker's memory.
    """
    radius = len(pixels) // 2
    padding = 12
    for row in range(0, len(pixels), 256):
        first = max(row - padding, 0)
        values = pixels[first : row + 256 + padding]
        h = np.where((values >= 1.0) & (values <= 45), values, 0)
        weight = ndimage.gaussian_filter(h, 1.15)
        apex = (weight >= 3.2) & (weight == ndimage.maximum_filter(weight, size=9))
        # A flat plateau in a classified raster should contribute a single
        # site. Reject broad, flat patches with no identifiable crown.
        labels, _ = ndimage.label(apex)
        coords = [
            ((v.start + v.stop - 1) // 2, (u.start + u.stop - 1) // 2)
            for v, u in ndimage.find_objects(labels)
            if v.stop - v.start <= 7 and u.stop - u.start <= 7
        ]
        if not coords:
            continue
        v, u = np.asarray(coords).T
        # Use the maximum near the smoothed peak as the measured height.
        top = ndimage.maximum_filter(h, size=3)[v, u]
        good = (
            (v + first >= row)
            & (v + first < row + 256)
            & (top >= 4)
            & (weight[v, u] >= top * 0.45)
        )
        for j, i, height in zip(v[good], u[good], top[good]):
            yield i + 0.5 - radius, j + first + 0.5 - radius, float(height)


def inventory(path, city):
    """Survey points are WGS84 lon,lat,height CSV, with optional metre heights."""
    with path.open(encoding="utf-8-sig", newline="") as source:
        records = csv.DictReader(source)
        if not {"lon", "lat"} <= set(records.fieldnames or []):
            raise ValueError("Expected tree inventory columns lon,lat")
        for ident, row in enumerate(records):
            lon, lat = float(row["lon"]), float(row["lat"])
            if not -180 <= lon <= 180 or not -85 <= lat <= 85:
                raise ValueError(
                    f"Invalid coordinates in tree inventory row {ident + 2}"
                )
            x, z = city.project(lon, lat)
            if abs(x) > city.radius + 12 or abs(z) > city.radius + 12:
                continue
            height = float(row.get("height") or 0)
            yield (
                (float(x), float(z)),
                "tree",
                ident,
                str(height) if 0 < height <= 60 else None,
            )


def register(crowns, trees, radius, extra=None):
    """Align satellite crown positions to surveyed or OSM trunks in place.

    Nearby crown/trunk pairs vote for a shift in metres. Different image
    strips can have different offsets, so blend neighbourhood estimates.
    """
    pairs = trees.sparse_distance_matrix(
        cKDTree(crowns[:, :2]), 12, output_type="coo_matrix"
    )
    if pairs.nnz < 80:
        return
    offsets = trees.data[pairs.row] - crowns[pairs.col, :2]

    def shift(votes, fallback):
        if len(votes) < 80:
            return fallback
        bins = np.histogram2d(*votes.T, bins=21, range=[(-10.5, 10.5)] * 2)[0]
        density = ndimage.gaussian_filter(bins, 1, mode="constant")
        # Require both an absolute count and a distinct mode above background.
        if density.max() < max(1.5, 3 * density.mean()):
            return fallback
        return np.array(np.unravel_index(density.argmax(), density.shape)) - 10

    fallback = shift(offsets, np.zeros(2))
    n = max(1, round(2 * radius / 1024))
    grid = np.zeros((n, n, 2))
    pos = (crowns[:, :2] + radius) * (n / (2 * radius)) - 0.5
    sites = pos[pairs.col]
    for cell in np.ndindex((n, n)):
        within = (abs(sites - cell) < 0.65).all(axis=1)
        grid[cell] = shift(offsets[within], fallback)
    # Only observed peaks may vote. Apply their displacement field to the
    # additional sites in the same image without letting them bias the fit.
    for group in (crowns, extra):
        if group is None or not len(group):
            continue
        pos = (group[:, :2] + radius) * (n / (2 * radius)) - 0.5
        for axis in range(2):
            group[:, axis] += ndimage.map_coordinates(
                grid[:, :, axis], pos.T, order=1, mode="nearest"
            )


def dense_sites(pixels):
    """Sample broad canopy where connected crowns have no distinct peaks."""
    radius = len(pixels) // 2
    row, col = np.mgrid[4 : len(pixels) - 7 : 7, 4 : len(pixels) - 7 : 7]
    col[1::2] += 3
    height = pixels[row, col]
    keep = (height >= 6) & (height <= 40)
    for dx, dz in [(2, 0), (-2, 0), (0, 2), (0, -2)]:
        sample = pixels[row + dz, col + dx]
        keep &= (sample >= 4.5) & (sample <= 40)
        np.maximum(height, sample, out=height)
    return np.column_stack(
        [col[keep] + 0.5 - radius, row[keep] + 0.5 - radius, height[keep]]
    )


def fill(candidates, points, woods, paths):
    """Retain only gaps inside mapped woodland or parks, clear of paths."""
    if not len(candidates):
        return
    sites = geo.points(candidates[:, :2])
    keep = np.zeros(len(sites), bool)
    keep[geo.STRtree(woods).query(sites, predicate="within")[0]] = True
    keep[geo.STRtree(paths).query(sites, predicate="dwithin", distance=1.9)[0]] = False
    trees = [p for p, kind, *_ in points if kind == "tree"]
    if trees:
        distance, _ = cKDTree(trees).query(candidates[:, :2])
        keep &= distance > np.clip(candidates[:, 2] * 0.55, 6.5, 11)
    points.extend(
        ((x, z), "tree", i, f"{h:.2f}") for i, (x, z, h) in enumerate(candidates[keep])
    )


def sites(pixels, woods):
    detected = np.array(list(peaks(pixels))).reshape(-1, 3)
    extra = dense_sites(pixels) if len(woods) else None
    return detected, extra


def blended_sites(data, city, nearby, woods):
    """Process the two sources independently on the exact staging grid.

    A satellite peak across a seam must neither suppress a survey maximum
    nor shift a measured tree. Reuse one height buffer for both passes.
    """
    radius = city.radius + 12
    if (
        data.count != 2
        or data.shape != (2 * radius, 2 * radius)
        or data.crs != "EPSG:3857"
        or data.transform != transform(city, radius)
    ):
        raise ValueError(f"Misregistered blended canopy for {city.id}")
    pixels = data.read(1)
    filled = data.read(2, out_dtype="uint8").view(bool)
    valid = pixels >= 0
    pixels[~filled] = -1
    estimates, dense = sites(pixels, woods)
    if nearby and len(estimates):
        register(estimates, nearby, city.radius, dense)
    data.read(1, out=pixels)
    pixels[filled] = -1
    observed, extra = sites(pixels, woods)

    def merge(original, interpolated):
        # A displaced estimate can fall back onto the measured side.
        col, row = np.floor(interpolated[:, :2] + radius).astype(int).T
        inside = (col >= 0) & (row >= 0) & (col < len(filled)) & (row < len(filled))
        estimated = interpolated[inside][filled[row[inside], col[inside]]]
        return np.concatenate([original, estimated])

    if extra is not None:
        extra = merge(extra, dense)
    return pixels, valid, merge(observed, estimates), extra


def combine(
    city,
    folder,
    points,
    woods=(),
    paths=(),
    *,
    photos=None,
    walks=(),
    water=(),
    sidewalks=None,
):
    """Prefer surveyed trunks, retain independent OSM trees, then fill gaps.

    Survey and inferred sites still go through the road and building
    clearance checks in the context compiler. Only a direct height observation
    suppresses procedural park fill for an otherwise uncovered area.
    """
    stem = Path(folder) / city.id
    source = stem.with_suffix(".csv")
    if source.exists():
        survey = list(inventory(source, city))
        if not survey:
            raise ValueError(f"No matching survey trees in {source}")
        nearby = cKDTree([p[0] for p in survey])
        points[:] = [
            p for p in points if p[1] != "tree" or nearby.query(p[0])[0] > 2.75
        ]
        points.extend(survey)
    source = stem.with_suffix(".tif")
    if not source.exists():
        return None
    trees = [i for i, p in enumerate(points) if p[1] == "tree"]
    nearby = cKDTree([points[i][0] for i in trees]) if trees else None
    with rasterio.Env(GDAL_CACHEMAX=32 * 1024 * 1024), rasterio.open(source) as data:
        estimated = data.tags().get("estimated_canopy")
        if data.tags().get("canopy_fill") == "CHMv2":
            pixels, valid, detected, extra = blended_sites(data, city, nearby, woods)
        else:
            pixels = sample(source, city)
            valid = pixels >= 0
            detected, extra = sites(pixels, woods)
            if estimated == "CHMv2" and nearby and len(detected):
                register(detected, nearby, city.radius, extra)
    if not valid.any():
        raise ValueError(f"No matching height observations in {source}")
    keep = np.ones(len(detected), bool)
    if trees and len(detected):
        distance, index = nearby.query(detected[:, :2])
        keep = distance > np.clip(detected[:, 2] * 0.32, 3.5, 6.5)
        # Preserve an explicit height on a mapped tree where present.
        for j in np.argsort(distance):
            if keep[j]:
                continue
            k = trees[index[j]]
            if not points[k][3]:
                points[k] = (*points[k][:3], f"{detected[j, 2]:.2f}")
    points.extend(
        ((x, z), "tree", ident, f"{h:.2f}")
        for ident, (x, z, h) in enumerate(detected[keep])
    )
    if extra is not None:
        fill(extra, points, woods, paths)
    if not estimated and photos and walks and water and sidewalks:
        import promenade

        promenade.fill(city, photos, pixels, points, walks, water, sidewalks)
    return valid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cities", nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--config", type=Path)
    parser.add_argument(
        "--scale", type=float, default=1, help="Metres per source height unit"
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument(
        "--source", help="Local path, staged city directory or remote COG URL"
    )
    source.add_argument("--nfi", type=int, help="Swiss NFI stereo survey year")
    source.add_argument(
        "--meta", action="store_true", help="Global WRI and Meta canopy height v2"
    )
    parser.add_argument(
        "--fill-meta",
        action="store_true",
        help="Fill only missing source or NFI cells from WRI and Meta CHMv2",
    )
    args = parser.parse_args()
    if args.fill_meta and args.meta:
        parser.error("--fill-meta requires --source or --nfi")
    if not args.source and args.scale != 1:
        parser.error("--scale requires --source")
    for city in select(args.cities, args.config):
        if args.nfi is not None and city.country != "CH":
            parser.error("The NFI survey only covers Switzerland")
        if args.meta:
            write(city, args.out, meta(city), estimated_canopy="CHMv2")
        else:
            source = nfi(args.nfi) if args.nfi is not None else args.source
            stage(source, city, args.out, scale=args.scale, fill_meta=args.fill_meta)


if __name__ == "__main__":
    main()
