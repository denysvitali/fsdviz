"""Reconstruct real wall strips across cell seams using only staged data."""

import struct
import tempfile
import unittest
from collections import defaultdict
from pathlib import Path

import numpy as np
import shapely as geo
import skyline
from city import TILE
from city_buildings import building_mesh
from city_context import Block
from streets import compact, compressed, encode, publish


def sample(shape, pitch=0, colour="#459acc", height=17):
    block = Block(
        geo.orient_polygons(shape, exterior_cw=True),
        height,
        0,
        5,
        "office",
        "hipped" if pitch else "flat",
        pitch,
        "roof_metal",
        False,
        8,
        False,
        False,
        colour=colour,
    )
    layers = defaultdict(list)
    building_mesh(
        block,
        lambda points: np.full(len(points), 104),
        lambda name, v: layers[name].append(v),
        [],
    )
    batches, chunks = [], []
    for name, parts in layers.items():
        values = np.concatenate(parts)
        stride = 5 if name.startswith("wall_") or name == "roof_sampled" else 3
        size, data = encode(values, (0, 100, 0, 0, 0), stride)
        batches.append([name, len(values), size, stride])
        chunks.append(data)
    header = compact({"y": 100, "meshes": batches, "props": []})
    header += b" " * (-len(header) % 4)
    return (
        struct.pack("<I", len(header)) + header + bytes(33 * 33 * 2) + b"".join(chunks)
    )


class SkylineTests(unittest.TestCase):
    def test_seam_ownership_courtyard_and_sampled_colour(self):
        # The shell extends past its owner's eastern boundary.
        shape = geo.box(95, -25, 143, 25).difference(geo.box(105, -9, 119, 9))
        vertex, index = skyline.cell(sample(shape))
        points = vertex[:3].T / 4
        self.assertEqual(points[:, 0].max(), 143)
        self.assertEqual(points[:, 1].max(), 121)
        self.assertTrue((vertex[3] == 0x249C).all())
        roofs = points[index.reshape(-1, 3)]
        flat = roofs[(roofs[:, :, 1] == 121).all(axis=1)]
        caps = geo.polygons(flat[:, :, ::2])
        self.assertTrue(geo.union_all(caps).equals(shape))

    def test_pitch_peaks_preserved_and_sheds_skipped(self):
        tower = sample(geo.box(-8, -8, 8, 8), pitch=11, colour=None)
        vertex, index = skyline.cell(tower)
        self.assertEqual(vertex[1].max() / 4, 132)
        self.assertLess(index.max(), vertex.shape[1])
        site = geo.box(0, 0, 2, 3)
        # Tall thin towers survive even on the footprint of a shed.
        self.assertGreater(len(skyline.cell(sample(site))[1]), 0)
        self.assertEqual(len(skyline.cell(sample(site, height=2.8))[1]), 0)

    def test_envelope_round_trip_and_invalid_indices(self):
        data = compressed(sample(geo.box(-10, -6, 10, 6)))
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root)
            digest = publish(folder, data)
            wire = skyline.build(folder, {"-1,0": [digest, 0, len(data)]}, TILE)
        skyline.check(wire, TILE)
        self.assertEqual(struct.unpack_from("<4sIII", wire), (b"SKY1", 2, 8, 30))
        self.assertEqual(struct.unpack_from("<II", wire, 16 + 2 * 8), (8, 30))
        broken = bytearray(wire)
        broken[-60] = 210
        for invalid in (
            broken,
            wire[:5],
            wire[:18],
            wire[:-1],
            wire + b"x",
            b"bad!" + wire[4:],
        ):
            with self.assertRaises(ValueError):
                skyline.check(invalid, TILE)


if __name__ == "__main__":
    unittest.main()
