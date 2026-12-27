"""A common local metre grid for the street compiler and web navigator."""

import json
import re
from dataclasses import asdict, dataclass, field

import numpy as np

RADIUS = 6378137.0
TILE = 256
Z14 = 1 << 14


@dataclass(frozen=True)
class City:
    id: str
    name: str
    country: str
    lat: float
    lon: float
    radius: int = 2048
    # Half-open z14 ownership. The compiler square extends past each side
    # for seamless driving, but only this shard supplies its live tiles.
    core: list[int] | None = field(default=None, hash=False)
    group: str | None = None

    def __post_init__(self):
        if self.radius <= 0 or self.radius % TILE or not -84 <= self.lat <= 84:
            raise ValueError(
                "City radius must be a positive multiple of 256 metres within Mercator coverage"
            )
        if self.group is not None and not re.fullmatch("[a-z][a-z0-9-]*", self.group):
            raise ValueError(f"Invalid group: {self.group}")
        if self.core is not None:
            if (
                not isinstance(self.core, list)
                or len(self.core) != 4
                or not all(type(v) is int and 0 <= v <= Z14 for v in self.core)
                or self.core[0] >= self.core[2]
                or self.core[1] >= self.core[3]
            ):
                raise ValueError(f"Invalid z14 core: {self.core}")
            side = 2 * np.pi * self.scale / Z14
            centre = (
                Z14
                * np.array([np.pi + np.deg2rad(self.lon), np.pi - self.origin])
                / (2 * np.pi)
            )
            corners = np.reshape(self.core, (2, 2))
            if np.max(np.abs(corners - centre)) * side > self.radius - TILE + 1e-6:
                raise ValueError(f"Insufficient overlap around z14 core of {self.id}")

    def metadata(self):
        return {k: v for k, v in asdict(self).items() if v is not None}

    @property
    def scale(self):
        return RADIUS * np.cos(np.deg2rad(self.lat))

    @property
    def origin(self):
        return np.arcsinh(np.tan(np.deg2rad(self.lat)))

    def project(self, lon, lat):
        x = self.scale * np.deg2rad(np.asarray(lon) - self.lon)
        z = self.scale * (self.origin - np.arcsinh(np.tan(np.deg2rad(lat))))
        return x, z

    def inverse(self, x, z):
        lon = self.lon + np.rad2deg(np.asarray(x) / self.scale)
        lat = np.rad2deg(np.arctan(np.sinh(self.origin - np.asarray(z) / self.scale)))
        return lon, lat

    def bounds(self, padding=0):
        d = self.radius + padding
        return (*self.inverse(-d, d), *self.inverse(d, -d))


cities = {
    place.id: place
    for place in [
        City("zurich", "Zurich", "CH", 47.3716, 8.5412),
        City("lugano", "Lugano", "CH", 46.0043, 8.9501),
        City("como", "Como", "IT", 45.8127, 9.0838),
        City("bern", "Bern", "CH", 46.9484, 7.4450),
        City("berlin", "Berlin", "DE", 52.5186, 13.3980),
        City("ljubljana", "Ljubljana", "SI", 46.0520, 14.5051),
        City("stuttgart", "Stuttgart", "DE", 48.7797, 9.1790),
        City("paris", "Paris", "FR", 48.8567, 2.3469),
        City("vienna", "Vienna", "AT", 48.2083, 16.3732),
    ]
}


def select(names, config=None):
    """Add regional build targets without changing the compiler or viewer."""
    available = cities.copy()
    if config:
        from pathlib import Path

        for values in json.loads(Path(config).read_text()):
            item = City(**values)
            if (
                not re.fullmatch("[a-z][a-z0-9-]*", item.id)
                or not re.fullmatch("[A-Z]{2}", item.country)
                or not -180 < item.lon < 180
                or not item.name.strip()
                or item.id in available
            ):
                raise ValueError(f"Invalid or duplicate city: {item.id}")
            available[item.id] = item
    if not names:
        return list(available.values())
    selected = {}
    for name in names:
        if name.startswith("@"):
            members = [c for c in available.values() if c.group == name[1:]]
            if not members:
                raise ValueError(f"Unknown group: {name}")
            selected.update((c.id, c) for c in members)
        else:
            selected[name] = available[name]
    return list(selected.values())
