"""Clip local regional PBFs to the sampled areas for audit-map.mjs."""
from itertools import groupby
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
        geometry = [dict(lat=n.location.lat, lon=n.location.lon) if n.location.valid() else None for n in way.nodes]
        if None in geometry:
            # Long tunnels often leave the clip. Keep contiguous segments
            # with both endpoints, never bridge a gap in their geometry.
            if "highway" in tags and ("tunnel" in tags or "covered" in tags):
                for i, (valid, nodes) in enumerate(groupby(geometry, bool)):
                    if valid and len(segment := list(nodes)) >= 2:
                        self.elements["way", way.id, i] = dict(type="way", id=way.id, tags=dict(tags), geometry=segment)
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
                locations = osmium.NodeLocationsForWays(osmium.index.create_map("sparse_mem_array"))
                locations.ignore_errors()
                osmium.apply(str(clip), locations, features)
                # Simple extraction can omit a whole tunnel when the first
                # node lies outside the clip. Reuse just the local nodes for
                # tagged ways so this pass needs no regional location index.
                with osmium.io.Reader(str(path), osmium.osm.WAY) as ways:
                    osmium.apply(ways, osmium.filter.KeyFilter("tunnel", "covered"), locations, features)
                features.ways.clear()
                clip.unlink()
    json.dump(dict(elements=list(features.elements.values())), sys.stdout)


def marked_crossings(regions):
    """Optional regional point index for the AP pane and local captures."""
    points = {}
    for region in regions:
        nodes = osmium.FileProcessor(region, osmium.osm.NODE)
        for node in nodes.with_filter(osmium.filter.TagFilter(("highway", "crossing"))):
            tags = node.tags
            if tags.get("crossing") == "unmarked":
                continue
            paint = tags.get("crossing:markings")
            if paint in (None, "yes"):
                marked = tags.get("crossing") in ("zebra", "marked", "uncontrolled") or tags.get("crossing_ref") == "zebra"
            else:
                marked = any(part.split(":")[0] == "zebra" for part in paint.split(";"))
            if marked:
                points[node.id] = (node.location.lat, node.location.lon)
    return list(points.values())


if __name__ == "__main__":
    if sys.argv[1:2] == ["--crossings"]:
        if len(sys.argv) < 3:
            sys.exit("Expected at least one regional PBF")
        json.dump(marked_crossings(sys.argv[2:]), sys.stdout)
    else:
        extract()
