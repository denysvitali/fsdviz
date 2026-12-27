"""Prepare small complete-way city extracts from cached regional OSM PBFs.

Requires osmconvert (osmctools) and osmium (osmium-tool). Keep both cache
and source files outside the checkout. Reuse the same cache for a consistent
regional snapshot, or supply a dated local PBF with --source.
"""

import argparse
import json
import shutil
import subprocess
import tempfile
from pathlib import Path

import city
import osmium
import requests

COUNTRIES = {
    "AT": "austria",
    "CH": "switzerland",
    "DE": "germany",
    "FR": "france",
    "IT": "italy",
    "SI": "slovenia",
}
REGIONS = {
    "berlin": "germany/berlin",
    "como": "italy/nord-ovest",
    "paris": "france/ile-de-france",
    "stuttgart": "germany/baden-wuerttemberg/stuttgart-regbez",
}


def download(cache, place):
    region = REGIONS.get(place.id, COUNTRIES.get(place.country))
    if not region:
        raise ValueError(f"Supply --source for {place.country}")
    source = cache / "source" / (region.split("/")[-1] + ".osm.pbf")
    if source.exists():
        return source
    source.parent.mkdir(parents=True, exist_ok=True)
    url = f"https://download.geofabrik.de/europe/{region}-latest.osm.pbf"
    with tempfile.TemporaryDirectory(dir=source.parent) as tmp:
        part = Path(tmp) / source.name
        with requests.get(url, stream=True, timeout=(15, 120)) as response:
            response.raise_for_status()
            print("Downloading", response.url, flush=True)
            with part.open("wb") as out:
                for chunk in response.iter_content(1024 * 1024):
                    out.write(chunk)
        with osmium.io.Reader(str(part)) as reader:
            reader.header()
        part.replace(source)
    return source


def extract(cache, place, source):
    output = cache / f"{place.id}.osm.pbf"
    if source.resolve() == output.resolve():
        raise ValueError("The source must differ from the city output")
    bounds = ",".join(f"{coord:.8f}" for coord in place.bounds(512))
    stat = source.stat()
    stamp = output.with_suffix(".json")
    key = json.dumps([str(source.resolve()), stat.st_size, stat.st_mtime_ns, bounds])
    if output.exists() and stamp.exists() and stamp.read_text() == key:
        return output
    # Hash-based clipping bounds the working set independently of the global
    # OSM node counter. Read with the city's own spatial window afterwards.
    with tempfile.TemporaryDirectory(dir=cache) as tmp:
        part = Path(tmp) / output.name
        subprocess.run(
            [
                "osmconvert",
                source,
                "--complete-ways",
                "--complete-multipolygons",
                "--hash-memory=512",
                f"-b={bounds}",
                f"-o={part}",
            ],
            check=True,
            cwd=tmp,
        )
        subprocess.run(["osmium", "check-refs", part], check=True)
        part.replace(output)
        stamp.write_text(key)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cities", nargs="+")
    parser.add_argument("--cache", required=True, type=Path)
    parser.add_argument("--source", type=Path, help="Local regional .osm.pbf")
    parser.add_argument("--config", type=Path, help="JSON list of additional cities")
    args = parser.parse_args()
    places = city.select(args.cities, args.config)
    for tool in ("osmconvert", "osmium"):
        if not shutil.which(tool):
            parser.error(f"Install {tool} first")
    cache = args.cache.resolve()
    cache.mkdir(parents=True, exist_ok=True)
    for place in places:
        source = args.source.resolve() if args.source else download(cache, place)
        print(extract(cache, place, source), flush=True)


if __name__ == "__main__":
    main()
