"""A common local metre grid for the street compiler and web navigator."""

import json
import math
import re
from dataclasses import asdict, dataclass, field, replace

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
            if np.max(np.abs(self.core_bounds())) > self.radius - TILE + 1e-6:
                raise ValueError(f"Insufficient overlap around z14 core of {self.id}")

    def core_bounds(self):
        """Ownership rectangle in the local metre grid, excluding the apron."""
        if self.core is None:
            return None
        centre = (
            Z14
            * np.array([np.pi + np.deg2rad(self.lon), np.pi - self.origin])
            / (2 * np.pi)
        )
        corners = np.reshape(self.core, (2, 2))
        return ((corners - centre) * (2 * np.pi * self.scale / Z14)).ravel()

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


def block(group, name, country, x, y):
    """One 2 × 2 z14 core with at least one extra scenery cell per side."""
    latitude = math.atan(math.sinh(math.pi * (1 - 2 * (y + 1) / Z14)))
    side = 2 * math.pi * RADIUS * math.cos(latitude) / Z14
    return City(
        f"{group}-{x}-{y}",
        name,
        country,
        math.degrees(latitude),
        (x + 1) * 360 / Z14 - 180,
        math.ceil(side / TILE + 1) * TILE,
        core=[x, y, x + 2, y + 2],
        group=group,
    )


cities = {
    place.id: place
    for place in [
        City("zurich", "Zurich", "CH", 47.3716, 8.5412),
        City(
            "lugano",
            "Lugano",
            "CH",
            46.0043,
            8.9501,
            3072,
            [8598, 5828, 8600, 5830],
            "lugano",
        ),
        City(
            "como",
            "Como",
            "IT",
            45.8127,
            9.0838,
            2816,
            [8604, 5840, 8606, 5842],
            "como",
        ),
        City("bern", "Bern", "CH", 46.9484, 7.4450),
        City("berlin", "Berlin", "DE", 52.5186, 13.3980),
        City("ljubljana", "Ljubljana", "SI", 46.0520, 14.5051),
        City("stuttgart", "Stuttgart", "DE", 48.7797, 9.1790),
        City("paris", "Paris", "FR", 48.8567, 2.3469),
        City("vienna", "Vienna", "AT", 48.2083, 16.3732),
    ]
}

# Keep the public destination ID on the block containing its starting road.
# Other blocks use the same identifiers and core grid as atlas.py.
for _place, _left, _top, _home in (
    ("zurich", 8578, 5734, (8580, 5736)),
    ("bern", 8528, 5764, (8530, 5766)),
    ("berlin", 8798, 5370, (8800, 5374)),
):
    _centre = cities[_place]
    for _y in range(_top, _top + 6, 2):
        for _x in range(_left, _left + 6, 2):
            _p = block(_place, _centre.name, _centre.country, _x, _y)
            if (_x, _y) == _home:
                _p = replace(_p, id=_place)
            cities[_p.id] = _p

# The two original centres keep their camera origins, public links and wider
# overlap. These neighbours follow the lakeshore and the Mendrisiotto.
for _place, _rows in (
    (
        "lugano",
        {
            5826: (8598, 8600),
            5828: (8600,),
            5830: (8598, 8600),
            5832: (8598, 8600),
            5834: (8598, 8600),
            5836: (8600, 8602),
            5838: (8600, 8602),
            5840: (8600,),
        },
    ),
    ("como", {5838: (8604, 8606), 5840: (8602, 8606), 5842: (8604, 8606)}),
):
    for _y, _cols in _rows.items():
        for _x in _cols:
            _p = block(_place, cities[_place].name, cities[_place].country, _x, _y)
            cities[_p.id] = _p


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
