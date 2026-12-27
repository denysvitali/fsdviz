"""Publish validated street packs from one or more staged directories.

Later inputs replace earlier versions of the same city without moving it in
the menu. Use --cities to choose an exact subset and menu order. To update a
running site incrementally, list its streets directory as the first input.
Older hashed files stay available to clients holding an earlier index.
Use --vectors-only with a separate output to install only the z14 car tiles.

    python publish_streets.py --out /srv/streets /tmp/west /tmp/east
    python publish_streets.py --out /srv/streets /srv/streets /tmp/refresh
    python publish_streets.py --vectors-only --out /srv/car /srv/streets
"""

import argparse
import errno
import json
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

import street_search
from check_streets import asset, catalog, check, check_coverage, check_vectors

# Keep in sync with the native regional reader in scenery/regional/mirror.rs.
MAX_VECTOR_INDEX = 8 << 20


def stage(source, target, hardlink):
    if hardlink and not source.is_symlink():
        try:
            target.hardlink_to(source)
            return
        except OSError as exc:
            if exc.errno != errno.EXDEV:
                raise
    shutil.copyfile(source, target)


def publish(sources, out, cities=None, hardlink=False, *, vectors_only=False):
    selected = {}
    for root in sources:
        for slug, city in catalog(root).items():
            selected[slug] = (city, root / slug)
    names = list(selected) if cities is None else cities
    if not names or len(names) != len(set(names)):
        raise ValueError("Specify a nonempty list of distinct cities")
    missing = set(names) - selected.keys()
    if missing:
        raise ValueError(f"Unknown cities: {', '.join(sorted(missing))}")
    # Search is derived from the final selection, including incremental
    # updates to a single block and releases with a different group owner.
    release = {slug: selected[slug][0].copy() for slug in names}
    for city in release.values():
        city.pop("search", None)
    if vectors_only:
        if out.is_symlink() or (out / "index.json").is_symlink():
            raise ValueError("The vector mirror cannot use symbolic links")
        if (out / "index.json").exists() and any(
            set(item) != {"id", "live"} for item in catalog(out).values()
        ):
            raise ValueError("Use a separate output for the vector mirror")
        # A local install may contain one endpoint of a published ride.
        release = {
            slug: {"id": slug, "live": city["live"]} for slug, city in release.items()
        }
    elif any(set(item) == {"id", "live"} for item in release.values()):
        raise ValueError("Vector-only sources require --vectors-only")
    check_coverage(release)

    def encode():
        data = {"version": 1, "cities": release}
        return json.dumps(data, separators=(",", ":"), allow_nan=False).encode() + b"\n"

    if vectors_only and len(encode()) > MAX_VECTOR_INDEX:
        raise ValueError("Oversized vector index, select a smaller set with --cities")

    out.mkdir(parents=True, exist_ok=True)
    # Use the destination filesystem so that each rename, including the
    # final index switch, is atomic even when the source is on another disk.
    with TemporaryDirectory(dir=out, prefix=".publish-") as directory:
        tmp = Path(directory)
        validate = check_vectors if vectors_only else check
        for slug in release:
            city, source = selected[slug]
            target = out / slug
            if target.is_symlink():
                raise ValueError(f"Expected a directory at {target}")
            (tmp / slug).mkdir()
            for digest, ext in validate(city, source):
                if ext == "bin" and digest == city.get("search"):
                    continue
                name = f"{digest}.{ext}"
                if vectors_only and (target / name).is_symlink():
                    raise ValueError(f"Unexpected symbolic link at {target / name}")
                if (target / name).exists():
                    asset(target, digest, ext)
                    continue
                stage(source / name, tmp / slug / name, hardlink)
                asset(tmp / slug, digest, ext)

        for owner, members in street_search.groups(release).items():
            from streets import compact, compressed
            from streets import publish as store

            rows = street_search.index(
                members, lambda key, digest: asset(selected[key][1], digest)
            )
            if rows:
                release[owner]["search"] = store(tmp / owner, compressed(compact(rows)))

        index = tmp / "index.json"
        index.write_bytes(encode())
        for slug in release:
            (out / slug).mkdir(exist_ok=True)
            for path in (tmp / slug).iterdir():
                path.replace(out / slug / path.name)
        index.replace(out / "index.json")
    return release


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "sources",
        type=Path,
        nargs="+",
        help="Staged streets directories, in priority order (last wins)",
    )
    parser.add_argument(
        "--out", type=Path, required=True, help="Destination streets directory"
    )
    parser.add_argument(
        "--cities", nargs="+", help="Only these city IDs, in menu order"
    )
    parser.add_argument(
        "--hardlink",
        action="store_true",
        help="Link immutable inputs on the same filesystem instead of copying",
    )
    parser.add_argument(
        "--vectors-only",
        action="store_true",
        help="Publish a compact z14 index and .zst tiles to a separate directory",
    )
    args = parser.parse_args()
    try:
        release = publish(
            args.sources,
            args.out,
            args.cities,
            args.hardlink,
            vectors_only=args.vectors_only,
        )
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(f"Published {', '.join(release)} in {args.out}")


if __name__ == "__main__":
    main()
