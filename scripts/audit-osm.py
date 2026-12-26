"""Clip local regional PBFs to the sampled areas for audit-map.mjs."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import osmium
from shapely.geometry import box, mapping
from shapely.ops import unary_union


class Features(osmium.SimpleHandler):
    def __init__(self):
        super().__init__()
        self.elements = {}
        self.ways = {}

    def add(self, obj, kind, **fields):
        self.elements[kind, obj.id] = dict(type=kind, id=obj.id, tags=dict(obj.tags), **fields)

    def node(self, node):
        if node.tags.get("highway") == "crossing":
            self.add(node, "node", lat=node.location.lat, lon=node.location.lon)

    def way(self, way):
        tags = way.tags
        # Simple extraction can cut a way at the edge. Never close the
        # remaining fragment across a road or fill a partial courtyard.
        geometry = [dict(lat=n.location.lat, lon=n.location.lon) for n in way.nodes if n.location.valid()]
        if len(geometry) != len(way.nodes):
            return
        self.ways[way.id] = geometry
        if ("building" in tags or tags.get("footway") == "crossing" or tags.get("path") == "crossing"
                or ("highway" in tags and ("tunnel" in tags or "covered" in tags))):
            self.add(way, "way", geometry=geometry)

    def relation(self, rel):
        if rel.tags.get("type") == "multipolygon" and "building" in rel.tags:
            self.add(rel, "relation", members=[
                dict(type="way", ref=m.ref, role=m.role, geometry=self.ways.get(m.ref))
                for m in rel.members if m.type == "w"
            ])


def extract():
    features = Features()
    # Match the rounded Overpass boxes with extra margin for clipped ways.
    bounds = json.load(sys.stdin)
    if bounds:
        area = unary_union([box(*b) for b in bounds])
        with tempfile.TemporaryDirectory(dir=sys.argv[1]) as temp:
            polygon = Path(temp) / "areas.geojson"
            polygon.write_text(json.dumps(dict(type="Feature", geometry=mapping(area), properties={})))
            for path in sys.argv[2:]:
                clip = Path(temp) / "clip.osm.pbf"
                subprocess.run(["osmium", "extract", "-s", "simple", "-p", polygon, path, "-o", clip], check=True)
                features.apply_file(str(clip), locations=True, idx="sparse_mem_array")
                features.ways.clear()
                clip.unlink()
    json.dump(dict(elements=list(features.elements.values())), sys.stdout)


if __name__ == "__main__":
    extract()
