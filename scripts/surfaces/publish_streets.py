"""Publish validated street packs from one or more staged directories.

Later inputs replace earlier versions of the same city without moving it in
the menu. Use --cities to choose an exact subset and menu order. To update a
running site incrementally, list its streets directory as the first input.
Older hashed files stay available to clients holding an earlier index.

    python publish_streets.py --out /srv/streets /tmp/west /tmp/east
    python publish_streets.py --out /srv/streets /srv/streets /tmp/refresh
"""

import argparse
import errno
import json
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

from check_streets import asset, catalog, check, check_coverage


def stage(source, target, hardlink):
    if hardlink and not source.is_symlink():
        try:
            target.hardlink_to(source)
            return
        except OSError as exc:
            if exc.errno != errno.EXDEV:
                raise
    shutil.copyfile(source, target)


def publish(sources, out, cities=None, hardlink=False):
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
    release = {slug: selected[slug][0] for slug in names}
    check_coverage(release)

    out.mkdir(parents=True, exist_ok=True)
    # Use the destination filesystem so that each rename, including the
    # final index switch, is atomic even when the source is on another disk.
    with TemporaryDirectory(dir=out, prefix=".publish-") as directory:
        tmp = Path(directory)
        for slug, city in release.items():
            source = selected[slug][1]
            target = out / slug
            if target.is_symlink():
                raise ValueError(f"Expected a directory at {target}")
            (tmp / slug).mkdir()
            for digest, ext in check(city, source):
                name = f"{digest}.{ext}"
                if (target / name).exists():
                    asset(target, digest, ext)
                    continue
                stage(source / name, tmp / slug / name, hardlink)
                asset(tmp / slug, digest, ext)

        index = tmp / "index.json"
        data = {"version": 1, "cities": release}
        index.write_text(
            json.dumps(data, separators=(",", ":"), allow_nan=False) + "\n"
        )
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
    args = parser.parse_args()
    try:
        release = publish(args.sources, args.out, args.cities, args.hardlink)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(f"Published {', '.join(release)} in {args.out}")


if __name__ == "__main__":
    main()
