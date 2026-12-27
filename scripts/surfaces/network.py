"""Read an OSM extract as a connected street graph for a local 3D scene.

Projection is in ground metres, X east and Z south. A two-way street is one
edge, a one-way street runs from a to b. Intersections are shared OSM nodes,
never inferred from a 2D crossing of lines. Negative IDs mark cut boundaries.
"""

from collections import Counter, defaultdict
from dataclasses import dataclass
from itertools import count, pairwise
from math import dist, isfinite

import numpy as np
import osmium
import shapely as geo
from traction import Track

Point = tuple[float, float]
Sides = tuple[bool, bool]  # left, right, looking along the edge
LANE_WIDTH = {
    "motorway": 3.6,
    "trunk": 3.4,
    "primary": 3.2,
    "secondary": 3.1,
    "tertiary": 3.0,
    "unclassified": 2.8,
    "residential": 2.65,
    "living_street": 2.5,
    "service": 2.5,
    "road": 2.8,
}


@dataclass(slots=True)
class Corridor:
    """Explorer track and lane offset in cm, leaving the kerb axis intact."""

    path: geo.LineString
    offset: int


@dataclass(slots=True)
class Edge:
    a: int
    b: int
    points: list[Point]
    width: float
    lanes: int
    oneway: bool
    name: str
    highway: str
    layer: int
    bridge: bool
    crossings: list[Point]
    islands: list[Point]
    tables: list[Point]
    chokers: list[Point]
    signals: list[Point]
    signal_directions: list[int]  # +1 along the edge, -1 against, 0 unspecified
    way: int
    divider: str
    sidewalk: Sides
    bus: Sides
    shared_bus: Sides
    cycle: Sides
    cycle_width: tuple[float, float]
    cycle_solid: Sides
    parking: Sides
    junction: str
    surface: str
    speed: int
    turn_lanes: tuple[str, ...]
    reverse_turns: tuple[str, ...]
    crossing_types: list[str]
    forward: int  # number of forward lanes, 0 where the split is unknown
    separate_bays: bool = False
    bay: geo.Polygon | None = None
    fixed_width: bool = False
    corridor: Corridor | None = None
    bridge_span: geo.LineString | None = None
    platforms: tuple[Point, ...] = ()
    trolley: Sides = (False, False)  # explicitly wired, against / along the edge


def surface_road(tags):
    """A physical carriageway can exist without permission to drive on it."""
    kind = tags.get("highway", "").removesuffix("_link")
    if kind not in LANE_WIDTH or tags.get("area") == "yes":
        return False
    if any(
        tags.get(k, "no") != "no" for k in ("tunnel", "indoor", "covered:underground")
    ):
        return False
    return tags.get("location") != "underground"


def street(tags):
    if not surface_road(tags) or tags.get("service") in {
        "driveway",
        "parking_aisle",
        "drive-through",
        "emergency_access",
    }:
        return False
    # The most specific access rule wins. Keep destination and delivery
    # streets, including the many restricted-access old-town lanes.
    for key in ("motorcar", "motor_vehicle", "vehicle", "access"):
        if key in tags:
            return tags[key] not in {
                "no",
                "private",
                "military",
                "agricultural",
                "forestry",
            }
    return True


def background_road(tags):
    # Do not project an overpass onto the ground, or replace a yard with
    # asphalt inferred solely from the presence of a driveway.
    if (
        not surface_road(tags)
        or tags.get("layer", "0") != "0"
        or tags.get("bridge", "no") != "no"
        or tags.get("covered", "no") != "no"
        or tags.get("access") in {"military", "forestry", "agricultural"}
    ):
        return False
    surface = tags.get("surface")
    if tags.get("highway") == "service":
        return surface in {"asphalt", "paved", "concrete", "concrete:plates"}
    return surface not in {"unpaved", "grass", "dirt", "ground", "sand", "gravel"}


def number(value, default=0):
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def metres(value, low=1.8, high=45):
    try:
        width = float(value.removesuffix("m").replace(",", "."))
        return width if isfinite(width) and low <= width <= high else None
    except ValueError:
        return None


def properties(tags, country=""):
    """Physical width, side-specific features and lane hints in travel order."""
    kind = tags["highway"].removesuffix("_link")
    implied = kind == "motorway" or tags.get("junction") == "roundabout"
    direction = tags.get("oneway", "yes" if implied else "no")
    reverse = direction in {"-1", "reverse"}
    oneway = reverse or direction in {"yes", "true", "1"}
    sides = ("right", "left") if reverse else ("left", "right")
    along, against = ("backward", "forward") if reverse else ("forward", "backward")

    def wired(direction):
        value = tags.get(f"trolley_wire:{direction}")
        if value is not None:
            return value == "yes"
        return tags.get("trolley_wire") in ("yes", direction)

    def side(key, name, default=""):
        return tags.get(f"{key}:{name}", tags.get(f"{key}:both", default))

    def columns(key, direction):
        value = tags.get(f"{key}:lanes:{direction}", "")
        if not value and direction == along and oneway:
            value = tags.get(f"{key}:lanes", "")
        return tuple(value.split("|")) if value else ()

    urban = kind not in ("motorway", "trunk", "service", "living_street")
    walk = "both" if urban and not tags["highway"].endswith("_link") else "no"
    path = tags.get("sidewalk", walk)
    sidewalk = tuple(
        side("sidewalk", s, path) in (s, "both", "yes", "separate") for s in sides
    )

    def parallel(name):
        # A two-metre strip only fits a parallel bay. Keep separately
        # surveyed parking polygons independent of the carriageway.
        kind = side("parking", name)
        orientation = tags.get(
            f"parking:{name}:orientation", tags.get("parking:both:orientation")
        )
        if kind:
            return (
                kind in ("lane", "street") and orientation in (None, "parallel")
            ) or (kind == "yes" and orientation == "parallel")
        return side("parking:lane", name) == "parallel"

    parking = tuple(parallel(s) for s in sides)

    def painted(key, side_name, index):
        generic = tags.get(key, "")
        if oneway and index != (0 if generic == "opposite_lane" else 1):
            generic = ""
        return side(key, side_name, generic)

    cycleway = [painted("cycleway", s, i) for i, s in enumerate(sides)]
    cycle = tuple(v in ("lane", "opposite_lane") for v in cycleway)
    shared_bus = tuple(v == "share_busway" for v in cycleway)

    def cycle_detail(side, key):
        return tags.get(
            f"cycleway:{side}:{key}",
            tags.get(f"cycleway:both:{key}", tags.get(f"cycleway:{key}", "")),
        )

    cycle_width = tuple(
        (metres(cycle_detail(s, "width"), 0.5, 4) or 1.37) if cycle[i] else 0.0
        for i, s in enumerate(sides)
    )
    cycle_solid = tuple(
        cycle[i] and cycle_detail(s, "lane") == "exclusive" for i, s in enumerate(sides)
    )
    reserved = any(tags.get(k) == "designated" for k in ("psv", "bus"))
    bus = [
        painted("busway", s, i) in ("lane", "opposite_lane")
        or shared_bus[i]
        or (reserved and (not oneway or i == 1))
        for i, s in enumerate(sides)
    ]
    for heading, index in [(along, -1), (against, 0)]:
        if heading == against and oneway:
            continue
        # Prefer a lane-specific map, including a possible reserved lane on
        # the left. Older data may only report the number in each direction.
        mapped = False
        for vehicle in ["bus", "psv"]:
            values = columns(vehicle, heading)
            if values:
                mapped = True
                bus[index] |= values[-1] in {"designated", "only"}
                if oneway and len(values) > 1:
                    bus[0] |= values[0] in {"designated", "only"}
        if not mapped:
            for vehicle in ["bus", "psv"]:
                key = f"lanes:{vehicle}"
                bus[index] |= number(tags.get(f"{key}:{heading}")) > 0
                bus[index] |= number(tags.get(key)) >= (1 if oneway else 2)

    def lane_count(name):
        n = number(tags.get(name))
        return n if 1 <= n <= 10 else 0

    forward = lane_count(f"lanes:{along}") or len(columns("turn", along))
    backward = lane_count(f"lanes:{against}") or len(columns("turn", against))
    lanes = lane_count("lanes")
    width = next(
        (
            w
            for key in ("width:carriageway", "width", "est_width")
            if (w := metres(tags.get(key, "")))
        ),
        None,
    )
    if lanes <= 0:
        lanes = (
            forward if oneway else forward + backward + lane_count("lanes:both_ways")
        )
        if not lanes:
            narrow = kind in ("service", "living_street") or (
                width is not None and width < 4.6
            )
            lanes = 1 if oneway or narrow else 2
        elif not oneway and not (forward and backward):
            lanes += 1
    lanes = min(10, lanes)
    if not forward and 0 < backward < lanes:
        forward = lanes - backward - lane_count("lanes:both_ways")
    # Some older French tags count two traffic lanes beside a pair of
    # bus/bicycle corridors. Only infer extra lanes when no explicit lane
    # allocation, reserved road or narrower measured width contradicts it.
    paired_bus = (
        country == "FR"
        and not oneway
        and lanes == 2
        and not (forward or backward or reserved)
        and all(shared_bus)
        and tags.get("busway") == "lane"
        and not any(k.startswith(("lanes:", "bus:lanes", "psv:lanes")) for k in tags)
        and (width is None or width >= 10)
    )
    if paired_bus:
        lanes = 4
        forward = 2
        width = width or 12
    if width is None:
        carriageway = (
            (3.4 if oneway else 4.1) if lanes == 1 else lanes * LANE_WIDTH[kind]
        )
        width = carriageway + 2.05 * sum(parking) + sum(cycle_width)
    elif width - sum(cycle_width) - 2 * sum(parking) < 2.3:
        # Do not park across a lane on staggered or ambiguously measured
        # streets. Preserve the mapped outer width.
        parking = (False, False)
    # A two-way local street being wide enough for two cars is not evidence
    # of a painted centreline.
    marked = (
        kind in ("motorway", "trunk", "primary", "secondary", "tertiary") or lanes > 2
    )
    divider = "dashed" if marked or tags.get("lane_markings") == "yes" else "none"
    if lanes < 2 or tags.get("lane_markings") == "no":
        divider = "none"
    elif not oneway and tags.get("overtaking") == "no" and marked:
        divider = "solid"
    elif paired_bus and "lane_markings" not in tags:
        divider = "bus"
    bridge = tags.get("bridge", "no") != "no"
    # Some low-speed residential streets report the kerb-to-kerb width.
    # Confirm against separately surveyed spaces before narrowing traffic.
    separate_bays = (
        kind == "residential"
        and 0 < number(tags.get("maxspeed")) <= 30
        and 9.7 <= width <= 11
        and "width" in tags
        and "width:carriageway" not in tags
        and not (oneway or bridge or any(cycle) or any(bus))
        and lanes == 2
        and all(side("parking", s) == "separate" for s in sides)
        and not any(k.startswith(("turn:", "shoulder", "parking:lane")) for k in tags)
    )
    return {
        "width": round(width, 2),
        "lanes": lanes,
        "oneway": oneway,
        "name": tags.get("name") or tags.get("ref", ""),
        "highway": tags["highway"],
        "layer": number(tags.get("layer"), int(bridge)),
        "bridge": bridge,
        "divider": divider,
        "sidewalk": sidewalk,
        "bus": tuple(bus),
        "shared_bus": shared_bus,
        "trolley": (not oneway and wired(against), wired(along)),
        "cycle": cycle,
        "cycle_width": cycle_width,
        "cycle_solid": cycle_solid,
        "parking": parking,
        "separate_bays": separate_bays,
        "junction": tags.get("junction", ""),
        "surface": tags.get("surface", ""),
        "speed": number(tags.get("maxspeed")),
        "turn_lanes": columns("turn", along),
        "reverse_turns": () if oneway else columns("turn", against),
        "forward": lanes if oneway else forward if 0 < forward < lanes else 0,
    }, reverse


def carriageway(edge):
    """Usable width for car lanes, signed offsets to the left and right."""
    return (
        -edge.width / 2 + 2 * edge.parking[0] + edge.cycle_width[0],
        edge.width / 2 - 2 * edge.parking[1] - edge.cycle_width[1],
    )


def clipped(a, b, radius, ids):
    """Liang–Barsky clipping, including segments crossing the entire window."""
    start, end = 0.0, 1.0
    for p, q in zip(a[1], b[1], strict=True):
        if p == q:
            if abs(p) > radius:
                return None
            continue
        low, high = (-radius - p) / (q - p), (radius - p) / (q - p)
        start = max(start, min(low, high))
        end = min(end, max(low, high))
        if start >= end:
            return None

    def at(t):
        if t == 0:
            return a
        if t == 1:
            return b
        x, z = (
            max(-radius, min(radius, p + t * (q - p)))
            for p, q in zip(a[1], b[1], strict=True)
        )
        return next(ids), (x, z)

    return at(start), at(end)


def sections(nodes, shared, radius, ids):
    """Cut at junctions and exits. Preserve separate runs on re-entry."""

    def emit(run):
        if not run:
            return
        if run[0][0] == run[-1][0]:
            # A dead-end loop or a roundabout with one entrance. Give the
            # navigator two distinct endpoints without moving the ring.
            split = max(range(len(run)), key=lambda i: dist(run[i][1], run[0][1]))
            if split:
                yield run[: split + 1]
                yield run[split:]
        else:
            yield run

    run = []
    for a, b in pairwise(nodes):
        line = clipped(a, b, radius, ids)
        if line is None:
            yield from emit(run)
            run = []
            continue
        first, last = line
        if not run:
            run.append(first)
        run.append(last)
        if last[0] in shared or last is not b:
            yield from emit(run)
            run = []
    yield from emit(run)


def road_sections(nodes, shared, radius, ids, bridge):
    """Keep real bridgeheads for grade fitting when the road crosses a cut.

    Split the source at the same junctions as an adjoining scene which sees
    the full bridge. The route itself still stops exactly at the scene edge.
    """
    if bridge and any(max(abs(x), abs(z)) > radius for _, (x, z) in nodes):
        for span in sections(nodes, shared, float("inf"), ids):
            profile = geo.LineString([point for _, point in span])
            for part in sections(span, shared, radius, ids):
                yield part, profile
    else:
        for part in sections(nodes, shared, radius, ids):
            yield part, None


def connected(edges, radius=None, core=None):
    """Keep the main network and roads that can rejoin in a neighbouring scene."""
    neighbors = defaultdict(list)
    for i, edge in enumerate(edges):
        neighbors[edge.a].append(i)
        neighbors[edge.b].append(i)
    best, continuing = set(), set()
    seam = geo.box(*core).boundary if core is not None else None
    length = 0
    while neighbors:
        pending = [next(iter(neighbors))]
        group = set()
        distance = 0
        crosses = False
        while pending:
            for i in neighbors.pop(pending.pop(), ()):
                if i in group:
                    continue
                group.add(i)
                edge = edges[i]
                distance += sum(dist(a, b) for a, b in pairwise(edge.points))
                if radius is not None and not crosses:
                    crosses = any(
                        max(abs(x), abs(z)) >= radius - 0.01
                        for x, z in (edge.points[0], edge.points[-1])
                    )
                pending.extend((edge.a, edge.b))
        if not crosses and seam is not None:
            # A short road can straddle ownership without reaching the
            # outer cut. Its opposite end must survive in both graphs.
            crosses = any(
                seam.intersects(geo.LineString(edges[i].points)) for i in group
            )
        if crosses:
            continuing.update(group)
        if distance > length:
            best = group
            length = distance
    return [edges[i] for i in sorted(best | continuing)]


def read(path, city, survey=None, background=None, cycleways=None):
    """Read a pre-clipped regional .osm.pbf with an apron around the city."""
    ways = []
    usage = Counter()
    crossings = {}
    islands = set()
    tables = set()
    chokers = set()
    lights = {}
    rows = []
    stops = []
    diagonal = []
    features = (
        osmium.FileProcessor(str(path))
        .with_locations()
        .with_filter(
            osmium.filter.KeyFilter(
                "highway",
                "crossing",
                "crossing:markings",
                "crossing:signals",
                "crossing_ref",
                "crossing:island",
                "traffic_calming",
                "orientation",
                *(["natural"] if survey is not None else []),
            )
        )
    )
    for feature in features:
        tags = feature.tags
        if feature.is_way() and tags.get("orientation") == "diagonal":
            area = parking_area(feature, city)
            if area and len(list(bay_places(*area))) >= 3:
                diagonal.append(area[0])
        if (
            survey is not None
            and feature.is_way()
            and tags.get("natural") == "tree_row"
        ):
            nodes = feature.nodes
            if len(nodes) >= 2 and all(n.location.valid() for n in nodes):
                rows.append(geo.LineString([city.project(n.lon, n.lat) for n in nodes]))
            continue
        if feature.is_node():
            highway = tags.get("highway")
            if highway == "bus_stop" and feature.location.valid():
                stops.append(
                    geo.Point(city.project(feature.location.lon, feature.location.lat))
                )
            # A bicycle-only signal crossing may share a vehicle lane and
            # sit immediately beside a pedestrian crossing. It provides no
            # evidence of a second zebra, island or pedestrian signal.
            if highway == "crossing" and tags.get("foot") == "no":
                continue
            if (
                tags.get("crossing:island") == "yes"
                or tags.get("traffic_calming") == "island"
                or tags.get("crossing") == "island"
            ):
                islands.add(feature.id)
            if tags.get("traffic_calming") == "table":
                tables.add(feature.id)
            if tags.get("traffic_calming") == "choker":
                chokers.add(feature.id)
            if (
                highway == "traffic_signals"
                or tags.get("crossing") == "traffic_signals"
                or tags.get("crossing:signals") == "yes"
            ):
                lights[feature.id] = {"forward": 1, "backward": -1}.get(
                    tags.get("traffic_signals:direction"), 0
                )
            if (
                highway == "crossing"
                or "crossing:markings" in tags
                or "crossing_ref" in tags
            ):
                crossing = tags.get("crossing:markings") or tags.get(
                    "crossing", "unknown"
                )
                if crossing not in {
                    "no",
                    "unmarked",
                    "informal",
                    "surface",
                    "pictograms",
                }:
                    crossings[feature.id] = (
                        "zebra" if tags.get("crossing_ref") == "zebra" else crossing
                    )
        if not feature.is_way() or len(feature.nodes) < 2:
            continue
        if (
            cycleways is not None
            and tags.get("highway") == "cycleway"
            and tags.get("area") != "yes"
            and tags.get("bridge", "no") == tags.get("tunnel", "no") == "no"
            and number(tags.get("layer")) == 0
        ):
            # Separate paths are background geometry only. Record the
            # location along the path, never a drivable graph edge.
            ids = [
                i
                for i, n in enumerate(feature.nodes)
                if crossings.get(n.ref) == "zebra"
            ]
            if ids and all(n.location.valid() for n in feature.nodes):
                xy = [city.project(n.lon, n.lat) for n in feature.nodes]
                line = geo.LineString(xy)
                if line.length > 1:
                    for i in ids:
                        if max(map(abs, xy[i])) <= city.radius:
                            cycleways.append((line, xy[i]))
            continue
        drive = street(tags)
        if not drive and (background is None or not background_road(tags)):
            continue
        refs = []
        lon = []
        lat = []
        for node in feature.nodes:
            if not node.location.valid():
                if not drive:
                    refs.clear()
                    break
                raise ValueError(
                    f"Way {feature.id} misses a node. Supply a complete-ways extract"
                )
            if not refs or node.ref != refs[-1]:
                refs.append(node.ref)
                lon.append(node.lon)
                lat.append(node.lat)
        if len(refs) < 2:
            continue
        xs, zs = city.project(lon, lat)
        if (
            min(xs) > city.radius
            or max(xs) < -city.radius
            or min(zs) > city.radius
            or max(zs) < -city.radius
        ):
            continue
        nodes = list(zip(refs, zip(xs.tolist(), zs.tolist(), strict=True), strict=True))
        values = dict(tags)
        info, reverse = properties(values, city.country)
        if not drive:
            # Keep only the footprint. Its nodes never split a routed way,
            # affect junction degree or appear in navigation/search.
            line = geo.LineString(np.column_stack([xs, zs]))
            if line.length > 0.15:
                background.append((line, info["width"]))
            continue
        if reverse:
            nodes.reverse()
        usage.update(refs)
        fixed_width = any(k in tags for k in ("width:carriageway", "width"))
        clear = "width:carriageway" not in values and not any(
            k.startswith(("parking", "shoulder", "turn:", "bus", "psv", "cycleway"))
            for k in values
        )
        ways.append((feature.id, nodes, info, reverse, fixed_width, clear))

    shared = {node for node, n in usage.items() if n > 1}
    ids = count(min(0, min(usage, default=0)) - 1, -1)
    edges = []
    rows = geo.STRtree(rows)
    stops = geo.STRtree(stops)
    diagonal = geo.STRtree(diagonal)
    for way, nodes, info, reverse, fixed_width, clear in ways:
        for section, span in road_sections(
            nodes, shared, city.radius, ids, info["bridge"]
        ):
            points = []
            for _, point in section:
                if not points or points[-1] != point:
                    points.append(point)
            if len(points) < 2:
                continue
            edges.append(
                Edge(
                    a=section[0][0],
                    b=section[-1][0],
                    points=points,
                    way=way,
                    bridge_span=span,
                    fixed_width=fixed_width,
                    crossings=[point for node, point in section if node in crossings],
                    islands=[point for node, point in section if node in islands],
                    tables=[point for node, point in section if node in tables],
                    chokers=[point for node, point in section if node in chokers],
                    crossing_types=[
                        crossings[node] for node, _ in section if node in crossings
                    ],
                    signals=[point for node, point in section if node in lights],
                    signal_directions=[
                        lights[node] * (-1 if reverse else 1)
                        for node, _ in section
                        if node in lights
                    ],
                    **info,
                )
            )
            if survey is not None and not fixed_width:
                survey.fit(edges[-1], rows if clear else None)
            elif fixed_width and clear and len(diagonal):
                fit_diagonal(edges[-1], diagonal, stops)
    if not edges:
        raise ValueError(f"No drivable streets in {city.id}")
    active = connected(edges, city.radius if city.core else None, city.core_bounds())
    if background is not None:
        selected = {id(e) for e in active}
        background.extend(
            (geo.LineString(e.points), e.width)
            for e in edges
            if id(e) not in selected and not e.bridge and e.layer == 0
        )
    edges = active
    if city.country == "SI" and len(stops):
        for edge in edges:
            if any(edge.bus):
                nearby = stops.query(
                    geo.LineString(edge.points),
                    predicate="dwithin",
                    distance=edge.width / 2 + 3,
                )
                edge.platforms = tuple(
                    stops.geometries[j].coords[0] for j in sorted(nearby)
                )
    if survey is not None:
        # Mapped diagonal spaces already have their own parking candidates.
        survey.bays = [e.bay for e in edges if e.bay is not None and e.corridor is None]
        survey.stops = stops
    wide = [e for e in edges if e.separate_bays]
    if wide:
        mapped = [geo.Point(p) for p, _ in parking_bays(path, city)]
        if survey is not None:
            for shape in survey.parking.geometries:
                mapped.extend(geo.Point(p) for p, _ in bay_places(shape))
        index = geo.STRtree(mapped)
        for e in wide:
            line = geo.LineString(e.points)
            half = e.width / 2
            # A row of mapped spaces in the outer two metres is positive
            # evidence that the reported width includes them on that side.
            e.parking = tuple(
                len(
                    index.query(
                        line.offset_curve(side * (half - 1)),
                        predicate="dwithin",
                        distance=1,
                    )
                )
                >= 3
                for side in (-1, 1)
            )
            e.separate_bays = any(e.parking)
    return edges


def signal_posts(edge):
    """Use directional stop points in preference to nearby crossing proxies."""
    controls = list(zip(edge.signals, edge.signal_directions, strict=True))
    for point, sign in controls:
        if sign:
            yield point, sign
            continue
        if point in edge.crossings and any(
            s and dist(point, p) < 8 for p, s in controls
        ):
            continue
        for side in (1,) if edge.oneway else (1, -1):
            yield point, side


def trams(path, city):
    """Read individual OSM tracks, preserving the surveyed gauge where known."""
    radius = city.radius + 8
    limit = geo.box(-radius, -radius, radius, radius)
    features = (
        osmium.FileProcessor(str(path))
        .with_locations()
        .with_filter(osmium.filter.TagFilter(("railway", "tram")))
    )
    tracks = []
    for feature in features:
        if not feature.is_way() or len(feature.nodes) < 2:
            continue
        tags = feature.tags
        if (
            tags.get("tunnel", "no") != "no"
            or tags.get("location") == "underground"
            or number(tags.get("layer")) < 0
        ):
            continue
        lon, lat = zip(*[(node.lon, node.lat) for node in feature.nodes], strict=True)
        path_xy = geo.LineString(list(zip(*city.project(lon, lat), strict=True)))
        gauge = number(tags.get("gauge", "").split(";")[0])
        if not 600 <= gauge <= 2000:
            gauge = 1000 if city.country == "CH" else 1435
        for line in geo.get_parts(path_xy.intersection(limit)):
            if line.length > 0.1:
                tracks.append(
                    Track(
                        line,
                        gauge / 1000,
                        tags.get("electrified") == "contact_line",
                        tags.get("bridge", "no") != "no",
                    )
                )
    return tracks


def fit_diagonal(edge, diagonal, stops):
    """Keep two travel lanes clear beside a mapped row inside a wide road."""
    if (
        edge.highway != "residential"
        or not 0 < edge.speed <= 30
        or edge.lanes != 2
        or edge.divider != "none"
        or edge.oneway
        or edge.bridge
        or edge.layer
        or edge.junction
        or not 8.2 <= edge.width <= 12
    ):
        return
    line = geo.LineString(edge.points)
    half = edge.width / 2
    ids = diagonal.query(line, predicate="dwithin", distance=half)
    if len(ids) != 1 or not line.is_simple:
        return
    bay = diagonal.geometries[ids[0]]
    vertices = geo.get_coordinates(bay)
    along = geo.line_locate_point(line, geo.points(vertices))
    start, end = along.min(), along.max()
    taper = 8
    if end - start < 12 or min(start, line.length - end) < taper + 4:
        return
    controls = edge.signals + edge.crossings + edge.chokers + edge.tables
    if any(start - taper < line.project(geo.Point(p)) < end + taper for p in controls):
        return
    if len(stops.query(bay, predicate="dwithin", distance=12)):
        return

    # Require a straight kerb and a row running all the way to it on one
    # side. Keep junctions, crossings and the measured asphalt axis fixed.
    a, b = geo.get_coordinates(geo.line_interpolate_point(line, [start, end]))
    normal = (b - a)[::-1] * [-1, 1] / np.linalg.norm(b - a)
    offsets = (vertices - a) @ normal
    sign = np.sign(offsets.mean())
    inner, outer = (offsets * sign).min(), (offsets * sign).max()
    if (
        not 0 <= inner < half
        or not half - 0.5 <= outer <= half + 1.75
        or half + inner < 4.8
    ):
        return
    stations = np.unique(
        np.r_[
            geo.line_locate_point(line, geo.points(edge.points)),
            np.linspace(start - taper, start, 9),
            np.linspace(end, end + taper, 9),
        ]
    )
    points = geo.get_coordinates(geo.line_interpolate_point(line, stations))
    t = np.clip(1 + np.minimum(stations - start, end - stations) / taper, 0, 1)
    if np.max(abs((points[t > 0] - a) @ normal)) > 0.18:
        return
    shift = sign * (inner - half) / 2
    path = geo.LineString(points + (shift * t**2 * (3 - 2 * t))[:, None] * normal)
    # Check the swept width through both transitions. Both directions
    # follow their own side of this path, including outside the bay.
    width = min(2.7, path.distance(bay), half - abs(shift))
    if width < 2.35 or not path.is_simple:
        return
    edge.corridor = Corridor(path, int(width * 50))
    edge.bay = bay


def parking_area(obj, city):
    if not obj.is_way() or not obj.is_closed() or len(obj.nodes) < 4:
        return
    tags = obj.tags
    kind = tags.get("parking")
    if (
        (
            kind not in ("lane", "street_side", "layby")
            and tags.get("amenity") != "parking_space"
            and not (
                kind == "surface"
                and tags.get("orientation") in ("parallel", "diagonal", "perpendicular")
            )
        )
        or kind in ("underground", "multi-storey")
        or tags.get("access") in ("private", "no")
        or tags.get("location") == "underground"
        or tags.get("parking_space", "normal") not in ("normal", "charging")
        or number(tags.get("level")) != 0
        or number(tags.get("layer")) != 0
    ):
        return
    if not all(n.location.valid() for n in obj.nodes):
        return
    lon, lat = zip(*[(n.lon, n.lat) for n in obj.nodes], strict=True)
    points = np.column_stack(city.project(lon, lat))
    return (
        geo.Polygon(points),
        tags.get("orientation"),
        number(tags.get("capacity"), 100),
    )


def parking_bays(path, city, measured=None):
    """Use the long axis of explicit OSM spaces and narrow kerbside polygons."""
    features = (
        osmium.FileProcessor(str(path))
        .with_locations()
        .with_filter(
            osmium.filter.TagFilter(
                ("amenity", "parking"),
                ("amenity", "parking_space"),
                ("parking", "surface"),
            )
        )
    )
    for obj in features:
        area = parking_area(obj, city)
        if area:
            polygon, orientation, capacity = area
            if measured and orientation == "diagonal" and polygon in measured:
                yield from measured[polygon][:capacity]
            else:
                yield from bay_places(*area)


def bay_places(poly, orientation=None, capacity=100):
    """Fit cars within the outline of a surveyed surface parking strip."""
    if not poly.is_valid or poly.area < 7:
        return
    box = geo.get_coordinates(poly.minimum_rotated_rectangle)
    vectors = np.diff(box[:3], axis=0)
    lengths = np.linalg.norm(vectors, axis=1)
    short, long = sorted(lengths)
    if short < 1.6 or short > 6.5 or long < 4.1 or long > 150:
        return
    axis = vectors[lengths.argmax()] / long
    across = axis[::-1] * [-1, 1]
    perpendicular = orientation == "perpendicular" or (
        orientation is None and short >= 4.4 and long > 8
    )
    if perpendicular and short < 4.1:
        return
    facing = across if perpendicular else axis
    step = 2.65 if perpendicular else 5.8
    if orientation == "diagonal":
        # Only a surveyed oblique end supplies a reliable angle.
        segments = np.diff(geo.get_coordinates(poly.exterior), axis=0)
        ends = segments[np.abs(segments @ across) >= 0.75 * short]
        if not len(ends):
            return
        facing = ends[0] / np.linalg.norm(ends[0])
        if not 0.25 < abs(facing @ axis) < 0.85:
            return
        step = 2.65 / abs(facing @ across)
    count = min(max(1, int(long / step)), capacity)
    if count < 1:
        return
    center = box[:4].mean(axis=0)
    envelope = poly.buffer(0.24)
    for i in range(count):
        p = center + axis * ((i + 0.5) * long / count - long / 2)
        # Reject bends and notches without enough room for a car.
        if envelope.covers(footprint(p, facing, 2.25, 0.9)):
            yield p, facing


def footprint(point, axis, length, width):
    """Oriented box with half extents in metres."""
    along = length * axis
    across = width * axis[::-1] * [-1, 1]
    return geo.Polygon(
        [
            point + along + across,
            point + along - across,
            point - along - across,
            point - along + across,
        ]
    )


def parked(path, city, edges, survey=None, measured=None):
    """Illustrative cars at mapped surface parking only. Heading from north, clockwise."""
    lines = np.array([geo.LineString(e.points) for e in edges])
    forbidden = []
    candidates = list(parking_bays(path, city, measured))
    if survey is not None:
        for shape in survey.parking.geometries:
            candidates.extend(bay_places(shape))
        for shape in survey.bays:
            for p, axis in bay_places(shape, "parallel"):
                if not len(
                    survey.stops.query(geo.Point(p), predicate="dwithin", distance=12)
                ):
                    candidates.append((p, axis))
    mapped = (
        geo.STRtree([geo.Point(p) for p, _ in candidates])
        if any(e.separate_bays for e in edges)
        else None
    )
    for line, e in zip(lines, edges, strict=True):
        half = e.width / 2
        if e.corridor is not None:
            forbidden.append(line.buffer(half).difference(e.bay))
            forbidden.append(e.corridor.path.buffer(e.corridor.offset / 50))
        elif not any(e.parking):
            forbidden.append(line.buffer(half, quad_segs=3))
        else:
            # Street parking shares the asphalt, never the through or cycle lanes.
            for k, side in enumerate((-1, 1)):
                width = max(half - 2 * e.parking[k], 1.4 if e.oneway else 2.25)
                forbidden.append(line.buffer(side * width, single_sided=True))
                if not e.parking[k] or half - width < 1.95:
                    continue
                for d in np.arange(8, line.length - 7, 5.9):
                    a, p, b = geo.get_coordinates(
                        geo.line_interpolate_point(line, d + np.array([-2.5, 0, 2.5]))
                    )
                    if np.linalg.norm(b - a) < 4.99:
                        continue
                    axis = (b - a) / np.linalg.norm(b - a)
                    point = p + axis[::-1] * [-1, 1] * side * (half - 1)
                    if e.separate_bays and len(
                        mapped.query(geo.Point(point), predicate="dwithin", distance=6)
                    ):
                        continue
                    candidates.append((point, axis if e.oneway else axis * side))
        for p in e.crossings + e.signals + e.chokers + e.tables:
            clear = 7 if e.separate_bays or e.bay is not None else 4.5
            forbidden.append(geo.Point(p).buffer(clear, quad_segs=3))
    if not candidates:
        return []
    placements = [footprint(p, axis, 2.5, 1.05) for p, axis in candidates]
    parking = geo.STRtree(placements)
    skip = np.zeros(len(candidates), bool)
    bodies = [footprint(p, axis, 2.25, 0.90) for p, axis in candidates]
    skip[geo.STRtree(forbidden).query(bodies, predicate="intersects")[0]] = True
    points = np.array([p for p, _ in candidates])
    far = np.ones(len(points), bool)
    far[
        geo.STRtree(lines).query(geo.points(points), predicate="dwithin", distance=13)[
            0
        ]
    ] = False
    skip |= far | (np.abs(points).max(axis=1) >= city.radius - 3)
    result = []
    for i, ((x, z), axis) in enumerate(candidates):
        # Coordinate-based occupancy stays stable when new source records arrive.
        if skip[i] or (round(x * 10) * 17 + round(z * 10) * 23) % 10 < 3:
            continue
        result.append((x, z, np.arctan2(axis[0], -axis[1])))
        skip[parking.query(placements[i], predicate="intersects")] = True
    return result
