"""Cache regional OSM snapshots and prepare one complete-way extract at a time.

Requires osmconvert (osmctools) and the Python dependencies. Keep source and
cache outside the checkout. Reuse a pinned cache or pass --refresh to check
upstream. Repeated --source options override a city, @group, country, or the batch.
For a border, supply multiple --mosaic files from a single snapshot. This
also needs osmium-tool. Only local windows are clipped and merged.
"""

import argparse
import hashlib
import json
import re
import shutil
import subprocess
import tempfile
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import city
import osmium
import requests
import shapely as geo

GEOFABRIK = "https://download.geofabrik.de/"
BBBIKE = "https://download.bbbike.org/"
APRON = 512


@dataclass(frozen=True)
class Region:
    name: str
    url: str
    shape: geo.Geometry


@dataclass(frozen=True)
class Block:
    """The bounds of a shared clip, including each member's apron."""

    id: str
    places: list[city.City]

    def bounds(self, padding=0):
        west, south, east, north = zip(
            *(p.bounds(padding) for p in self.places), strict=True
        )
        return min(west), min(south), max(east), max(north)


def blocks(assignments):
    """Scan large inputs once per occupied 8 × 8 z14 block, sequentially."""
    groups = defaultdict(list)
    for place, path, _ in assignments:
        if place.core:
            x, y, _, _ = place.core
            groups[path, x // 8, y // 8].append(place)
    result = {}
    for (path, x, y), places in groups.items():
        if len(places) < 4:
            continue
        source = hashlib.sha256(bytes(path.resolve())).hexdigest()[:16]
        block = Block(f"{source}-{8 * x}-{8 * y}", places)
        result.update((p.id, block) for p in places)
    return result


def geofabrik(data, countries):
    """Keep country extracts and their subregions. Never select a continent."""
    items = {o["properties"]["id"]: o for o in json.loads(data)["features"]}
    for name, item in items.items():
        properties = item["properties"]
        url = properties.get("urls", {}).get("pbf", "")
        if not url.startswith(GEOFABRIK) or not item["geometry"]:
            continue
        parent = properties
        visited = set()
        while "iso3166-1:alpha2" not in parent:
            key = parent.get("parent")
            if key in visited or key not in items:
                break
            visited.add(key)
            parent = items[key]["properties"]
        if countries.intersection(parent.get("iso3166-1:alpha2", [])):
            key = name.replace("/", "-")
            if re.fullmatch("[a-zA-Z0-9_-]+", key):
                yield Region(key, url, geo.geometry.shape(item["geometry"]))


def bbbike(data, countries):
    """These city extracts publish rectangular footprints in a colon-separated list."""
    for line in data.decode("utf-8").splitlines():
        row = line.split(":")
        if len(row) < 7 or row[4] not in countries:
            continue
        name = row[0]
        if not re.fullmatch("[A-Za-z0-9_-]+", name):
            continue
        # The server rounds bounds to hundredths in the actual .poly.
        shape = geo.box(*(round(float(v), 2) for v in row[6].split()))
        url = f"{BBBIKE}osm/bbbike/{name}/{name}.osm.pbf"
        yield Region("bbbike-" + name, url, shape)


def write(path, data):
    pending = path.with_suffix(path.suffix + ".tmp")
    pending.write_bytes(data)
    pending.replace(path)


def catalog(folder, countries, refresh):
    for url, parse in [
        (GEOFABRIK + "index-v1.json", geofabrik),
        (BBBIKE + "bbbike/data-osm/cities.csv", bbbike),
    ]:
        path = folder / url.split("/")[-1]
        if path.is_file() and not refresh:
            yield from parse(path.read_bytes(), countries)
            continue
        response = requests.get(url, timeout=(15, 60))
        response.raise_for_status()
        regions = list(parse(response.content, countries))
        write(path, response.content)
        yield from regions


def overrides(places, sources):
    chosen = {}
    valid = {p.id for p in places} | {p.country for p in places}
    valid.update("@" + p.group for p in places if p.group)
    for value in sources:
        selector, _, filename = (
            value.partition("=") if "=" in value else ("", "", value)
        )
        if selector in chosen or (selector and selector not in valid):
            raise ValueError(f"Unknown or duplicate source selector {selector!r}")
        path = Path(filename).expanduser().resolve()
        if not path.is_file():
            raise ValueError(f"Missing source {path}")
        chosen[selector] = path
    return {
        p.id: chosen[k]
        for p in places
        for k in ("", p.country, f"@{p.group}", p.id)
        if k in chosen
    }


def plan(folder, places, local, refresh=False):
    """Choose the smallest containing region, reusing mandatory larger sources."""
    countries = {p.country for p in places if p.id not in local}
    regions = sorted(
        catalog(folder, countries, refresh) if countries else (),
        key=lambda r: (r.shape.area, r.name),
    )
    spatial = geo.STRtree([r.shape for r in regions])
    choices = {}
    for place in places:
        if place.id in local:
            continue
        box = geo.box(*place.bounds(APRON))
        matches = [
            regions[i] for i in sorted(spatial.query(box, predicate="covered_by"))
        ]
        if not matches:
            raise ValueError(
                f"No single PBF covers {place.id} plus its apron, supply --source"
            )
        choices[place.id] = matches
    # A required nationwide extract, e.g. one covering a border between
    # districts, can supply every other target inside its true footprint.
    selected = {}
    needed = set()
    for key in sorted(choices, key=lambda k: -choices[k][0].shape.area):
        matches = choices[key]
        reusable = [
            r
            for r in matches
            if r.name in needed
            or (not refresh and (folder / f"{r.name}.osm.pbf").is_file())
        ]
        region = (reusable or matches)[0]
        needed.add(region.name)
        selected[key] = region
    for place in places:
        if place.id in local:
            yield place, local[place.id], None
        else:
            region = selected[place.id]
            yield place, folder / f"{region.name}.osm.pbf", region.url


def identity(path):
    s = path.stat()
    return [s.st_size, s.st_mtime_ns, s.st_ctime_ns]


def metadata(path):
    try:
        result = json.loads(path.read_bytes())
        return result if isinstance(result, dict) else {}
    except (FileNotFoundError, ValueError):
        return {}


def extent(header):
    box = header.box()
    if box.valid():
        a, b = box.bottom_left, box.top_right
        return geo.box(a.lon, a.lat, b.lon, b.lat)
    return None


def verify(path, place):
    """Reject a wrong source before it can replace a working cached file."""
    with osmium.io.Reader(
        osmium.io.File(str(path), "pbf"), osmium.osm.NOTHING
    ) as reader:
        region = extent(reader.header())
        if region is not None and not region.buffer(1e-6).covers(
            geo.box(*place.bounds(APRON))
        ):
            raise ValueError(f"{path.name} does not cover {place.id} plus its apron")


class Highways(osmium.SimpleHandler):
    """Require a local way, even when an input PBF carries no header box."""

    def __init__(self, place):
        super().__init__()
        self.box = osmium.osm.Box(*place.bounds())
        self.found = False

    def way(self, way):
        if not self.found:
            self.found = any(self.box.contains(node.location) for node in way.nodes)


def check_ways(path, place):
    # A bitmap keyed by global node ID can exceed a gigabyte for a single
    # neighbourhood. A sorted sparse index uses 16 bytes per local node.
    storage = "sparse_mem_array"
    if path.stat().st_size > 64 << 20:
        storage = f"sparse_file_array,{path.parent / 'nodes.idx'}"
    lookup = osmium.NodeLocationsForWays(osmium.index.create_map(storage))
    highways = Highways(place)
    try:
        # Check node references on *all* ways, then filter the Python callback.
        osmium.apply(path, lookup, osmium.filter.KeyFilter("highway"), highways)
    except KeyError as error:
        raise ValueError(f"Incomplete ways in extract for {place.id}") from error
    if not highways.found:
        raise ValueError(f"No local highways in extract for {place.id}")


def fetch(path, url, place, refresh=False):
    """Stream to a resumable file. Never concatenate two different snapshots."""
    stamp = path.with_suffix(".http.json")
    previous = metadata(stamp)
    headers = {"Accept-Encoding": "identity"}
    valid = path.is_file() and (
        not stamp.exists()  # Existing Geofabrik cache predating HTTP metadata.
        or (previous.get("url") == url and previous.get("file") == identity(path))
    )
    if valid:
        if not refresh:
            return
        if previous.get("etag"):
            headers["If-None-Match"] = previous["etag"]
        elif previous.get("modified"):
            headers["If-Modified-Since"] = previous["modified"]

    part = path.with_suffix(".part")
    info = part.with_suffix(".part.json")
    progress = metadata(info)
    offset = part.stat().st_size if part.is_file() else 0
    validator = progress.get("etag") or progress.get("modified")
    if progress.get("url") == url and offset and validator:
        headers.update({"Range": f"bytes={offset}-", "If-Range": validator})

    with requests.get(url, stream=True, headers=headers, timeout=(15, 120)) as response:
        if response.status_code == 304 and valid:
            return
        if response.status_code == 416 and "Range" in headers:
            info.unlink(missing_ok=True)
            return fetch(path, url, place, refresh)
        response.raise_for_status()
        if response.status_code not in (200, 206):
            raise ValueError(f"Unexpected download response {response.status_code}")
        print("Downloading", response.url, flush=True)
        h = response.headers
        etag = h.get("ETag")
        modified = h.get("Last-Modified")
        state = {"url": url, "etag": etag, "modified": modified}
        total = int(h.get("Content-Length", "0"))
        mode = "wb"
        if response.status_code == 206:
            interval = re.fullmatch(
                r"bytes (\d+)-(\d+)/(\d+)", h.get("Content-Range", "")
            )
            if (
                "Range" not in headers
                or not interval
                or int(interval[1]) != offset
                or int(interval[2]) + 1 != int(interval[3])
                or (etag or modified) != validator
            ):
                info.unlink(missing_ok=True)
                raise ValueError(f"Inconsistent download range for {url}")
            total = int(interval[3])
            mode = "ab"
        with part.open(mode) as stream:
            write(info, json.dumps(state).encode())
            for chunk in response.iter_content(1024 * 1024):
                stream.write(chunk)
    if total and part.stat().st_size != total:
        raise ValueError(f"Incomplete PBF for {place.id}, run again to resume")
    verify(part, place)
    part.replace(path)
    write(stamp, json.dumps({**state, "file": identity(path)}).encode())
    info.unlink(missing_ok=True)


def convert(source, target, bounds, memory):
    subprocess.run(
        [
            "osmconvert",
            source,
            "--complete-ways",
            "--complete-multipolygons",
            f"--hash-memory={memory}",
            f"-b={bounds}",
            f"-o={target}",
        ],
        check=True,
        cwd=target.parent,
    )


def merge(folder, block, sources, timestamp, memory):
    """Clip sequentially before merging. Never materialize a whole-country union."""
    output = folder / f"{block.id}.osm.pbf"
    stamp = output.with_suffix(".json")
    bounds = block.bounds(APRON)
    key = {
        "version": 1,
        "inputs": {str(p): identity(p) for p in sources},
        "timestamp": timestamp,
        "memory": memory,
    }
    previous = metadata(stamp)
    stored_bounds = previous.get("bounds")
    if (
        output.is_file()
        and previous.get("file") == identity(output)
        and all(previous.get(k) == v for k, v in key.items())
        and isinstance(stored_bounds, list)
        and len(stored_bounds) == 4
        and all(isinstance(v, (float, int)) for v in stored_bounds)
        and geo.box(*stored_bounds).covers(geo.box(*bounds))
    ):
        return output
    folder.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        box = ",".join(f"{coord:.8f}" for coord in bounds)
        parts = []
        for i, src in enumerate(sources):
            part = Path(tmp) / f"{i}.osm.pbf"
            convert(src, part, box, memory)
            parts.append(part)
        merged = Path(tmp) / output.name
        subprocess.run(
            [
                "osmium",
                "merge",
                *parts,
                f"--output-header=osmosis_replication_timestamp={timestamp}",
                "-o",
                merged,
            ],
            check=True,
        )
        verify(merged, block)
        if any(identity(p) != key["inputs"][str(p)] for p in sources):
            raise ValueError(f"Source changed during merge of {block.id}")
        merged.replace(output)
        write(
            stamp,
            json.dumps({**key, "bounds": bounds, "file": identity(output)}).encode(),
        )
    return output


def mosaics(cache, places, paths, memory, dry=False):
    """Plan same-time regional snapshots. Sequence numbers vary by country."""
    sources = sorted({p.expanduser().resolve() for p in paths})
    if len(sources) < 2:
        raise ValueError("Use --mosaic once for each of at least two distinct PBFs")
    if any((cache / f"{p.id}.osm.pbf").resolve() in sources for p in places):
        raise ValueError("Mosaic inputs must differ from city outputs")
    times = set()
    regions = {}
    for path in sources:
        with osmium.io.Reader(str(path), osmium.osm.NOTHING) as reader:
            header = reader.header()
            timestamp = header.get("osmosis_replication_timestamp") or header.get(
                "timestamp"
            )
            if header.has_multiple_object_versions or not timestamp:
                raise ValueError(
                    f"Expected a timestamped, non-history snapshot for {path}"
                )
            times.add(timestamp)
            regions[path] = extent(header)
    if len(times) != 1:
        raise ValueError(f"Mosaic snapshot timestamps differ: {sorted(times)}")
    timestamp = times.pop()
    # The 32 × 32 z14 grid bounds the size of a mixed-country PBF. The
    # normal 8 × 8 block and final per-shard validation stages still apply.
    groups = defaultdict(list)
    for place in places:
        key = f"{place.core[0] // 32}-{place.core[1] // 32}" if place.core else place.id
        groups[key].append(place)
    for key, members in groups.items():
        block = Block(key, members)
        scope = geo.box(*block.bounds(APRON))
        local = [
            p for p in sources if regions[p] is None or regions[p].intersects(scope)
        ]
        if all(regions[p] is not None for p in local):
            coverage = geo.union_all([regions[p] for p in local]).buffer(1e-6)
            for place in members:
                if not coverage.covers(geo.box(*place.bounds(APRON))):
                    raise ValueError(f"Mosaic does not cover {place.id} plus its apron")
        if len(local) == 1:
            output = local[0]
        else:
            identifier = hashlib.sha256(b"\0".join(map(bytes, local))).hexdigest()[:16]
            block = Block(f"{identifier}-{key}", members)
            folder = cache / "mosaics"
            if dry:
                output = folder / f"{block.id}.osm.pbf"
                print("Merge", timestamp, *local, "into", output)
            else:
                output = merge(folder, block, local, timestamp, memory)
        for place in members:
            yield place, output, None


def extract(cache, place, source, memory=512, block=None):
    output = cache / f"{place.id}.osm.pbf"
    if source.resolve() == output.resolve():
        raise ValueError("The source must differ from the city output")
    bounds = ",".join(f"{coord:.8f}" for coord in place.bounds(APRON))
    stamp = output.with_suffix(".json")
    key = {
        "version": 2,
        "source": str(source.resolve()),
        "snapshot": identity(source),
        "bounds": bounds,
        "memory": memory,
    }
    if output.exists() and metadata(stamp) == {**key, "file": identity(output)}:
        return output
    # Always key the final shard to the original source. A single-shard
    # retry and a complete atlas rebuild can then reuse one another's work.
    clip = source
    if block is not None:
        folder = cache / "blocks"
        folder.mkdir(exist_ok=True)
        clip = extract(folder, block, source, memory)
    verify(clip, place)
    # Hash clipping limits RAM independently of the global node counter.
    # Isolated scratch directories also keep osmconvert's passes off /tmp.
    with tempfile.TemporaryDirectory(dir=cache) as tmp:
        part = Path(tmp) / output.name
        convert(clip, part, bounds, memory)
        verify(part, place)
        # Validate every final extract. Building a second node index over a
        # whole intermediate block would defeat the bounded-memory compiler.
        if not isinstance(place, Block):
            check_ways(part, place)
        if identity(source) != key["snapshot"]:
            raise ValueError(f"Source changed during extraction of {place.id}")
        part.replace(output)
        write(stamp, json.dumps({**key, "file": identity(output)}).encode())
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cities", nargs="+")
    parser.add_argument("--cache", required=True, type=Path)
    inputs = parser.add_mutually_exclusive_group()
    inputs.add_argument(
        "--source",
        action="append",
        default=[],
        metavar="[ID=]FILE",
        help="PBF for a city, @group, country or the batch. Repeat as needed.",
    )
    inputs.add_argument(
        "--mosaic",
        action="append",
        type=Path,
        metavar="PBF",
        help="Merge sorted, same-time extracts across borders. Repeat per input.",
    )
    parser.add_argument("--config", type=Path, help="JSON list of additional cities")
    parser.add_argument(
        "--refresh",
        action="store_true",
        help="Refresh catalogues and revalidate cached downloads",
    )
    parser.add_argument(
        "--plan",
        action="store_true",
        help="Resolve sources without downloading PBFs or clipping",
    )
    parser.add_argument(
        "--hash-memory", type=int, default=512, help="osmconvert hash table in MiB"
    )
    args = parser.parse_args()
    places = city.select(args.cities, args.config)
    if not 1 <= args.hash_memory <= 4000:
        parser.error("osmconvert accepts 1–4000 MiB of hash memory")
    if not args.plan and not shutil.which("osmconvert"):
        parser.error("Install osmconvert first")
    cache = args.cache.resolve()
    folder = cache / "source"
    folder.mkdir(parents=True, exist_ok=True)
    if args.mosaic:
        if not args.plan and not shutil.which("osmium"):
            parser.error("Install osmium-tool for --mosaic")
        assignments = list(
            mosaics(cache, places, args.mosaic, args.hash_memory, args.plan)
        )
    else:
        local = overrides(places, args.source)
        assignments = list(plan(folder, places, local, args.refresh))
    done = set()
    shared = blocks(assignments)
    for place, source, url in assignments:
        block = shared.get(place.id)
        if args.plan:
            via = [f"via blocks/{block.id}.osm.pbf"] if block else []
            print(place.id, source, url or "(local)", *via)
            continue
        if url and source not in done:
            fetch(source, url, place, args.refresh)
            done.add(source)
        print(extract(cache, place, source, args.hash_memory, block), flush=True)


if __name__ == "__main__":
    main()
