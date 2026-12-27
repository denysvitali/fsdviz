"""Fetch and read © OpenStreetMap contributors data around the street (ODbL)."""

import argparse
import json
from pathlib import Path

import numpy as np
import requests
from riva_scan import OX, OZ, K

QUERY = """[out:json][timeout:50][bbox:45.9985,8.9475,46.0050,8.9560];
(node[natural=tree]; nwr[amenity]; node[highway]; nwr[historic]; nwr[leisure=park];);
out tags geom;"""


def fetch(out):
    reply = requests.post(
        "https://overpass-api.de/api/interpreter",
        data={"data": QUERY},
        headers={"User-Agent": "street-compiler"},
        timeout=90,
    )
    reply.raise_for_status()
    out.write_bytes(reply.content)
    print(len(reply.json()["elements"]), "elements")


class Features:
    def __init__(self, path):
        self.items = []
        for element in json.loads(path.read_text())["elements"]:
            nodes = element.get("geometry") or [element]
            if all(n and "lat" in n for n in nodes):
                self.items.append((element.get("tags", {}), self.local(nodes)))

    @staticmethod
    def local(nodes):
        lon, lat = np.array([[n["lon"], n["lat"]] for n in nodes]).T
        north = np.arcsinh(np.tan(np.radians(lat))) / np.pi
        return np.column_stack(
            [
                ((lon + 180) / 360 * 2**26 - OX) * K,
                ((1 - north) / 2 * 2**26 - OZ) * K,
            ]
        )

    def shapes(self, **tags):
        """Outlines of the features that carry all these tags."""
        for found, shape in self.items:
            if all(found.get(key) == value for key, value in tags.items()):
                yield shape

    def spots(self, **tags):
        spots = [shape.mean(axis=0) for shape in self.shapes(**tags)]
        return np.array(spots).reshape(-1, 2)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    fetch(**vars(parser.parse_args()))
