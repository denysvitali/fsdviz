import type { GeoJSONSource, Map as MapView } from "maplibre-gl";
import { coordinates, degrees, link, project, region, type City, type Location } from "./catalog";
import { at, Journey, Network, type Graph } from "./network";
import { loadGraph } from "./stream";

// The coverage footprint is cheap to draw for the whole atlas. Real selectable
// roads come from the exact graph the viewer will use after the jump.
export function extent(city: City) {
  const grid = (x: number, y: number) => [
    (x * 360) / 16384 - 180,
    Math.atan(Math.sinh(Math.PI * (1 - y / 8192))) * degrees,
  ];
  const corner = (s: number) => {
    const { lat, lon } = coordinates(city, { x: s * city.radius, z: s * city.radius });
    return [lon, lat];
  };
  const b = city.core;
  const [l, t] = b ? grid(b[0], b[1]) : corner(-1);
  const [r, d] = b ? grid(b[2], b[3]) : corner(1);
  return [
    [l, t],
    [r, t],
    [r, d],
    [l, d],
    [l, t],
  ];
}

// Graphs overlap by several hundred metres to cover a moving camera.
// Draw only each owner's share, leaving no false exits at the atlas edge.
function clip(points: number[][], [[west, north], , [east, south]]: number[][]) {
  const parts: number[][][] = [];
  for (let i = 1; i < points.length; i++) {
    const [x, y] = points[i - 1],
      [u, v] = points[i];
    let start = 0,
      end = 1;
    for (const [p, d, lo, hi] of [
      [x, u - x, west, east],
      [y, v - y, south, north],
    ]) {
      if (!d) {
        if (p < lo || p > hi) end = 0;
        continue;
      }
      const a = (lo - p) / d,
        b = (hi - p) / d;
      start = Math.max(start, Math.min(a, b));
      end = Math.min(end, Math.max(a, b));
    }
    if (start >= end) continue;
    const along = (t: number) => [x + (u - x) * t, y + (v - y) * t];
    if (!start && parts.at(-1)?.at(-1) === points[i - 1])
      parts.at(-1)!.push(end === 1 ? points[i] : along(end));
    else parts.push([start ? along(start) : points[i - 1], end === 1 ? points[i] : along(end)]);
  }
  return parts;
}

export function roadLayer(city: City, graph: Graph) {
  const network = new Network(graph);
  const bounds = extent(city);
  const lines = network.edges.flatMap((edge) =>
    clip(
      edge.points.map((p) => {
        const { lat, lon } = coordinates(city, p);
        return [lon, lat];
      }),
      bounds,
    ),
  );
  function pick(where: Location, bearing: number, limit: number) {
    const target = project(city, where);
    const nearest = network.nearest(target, bearing);
    const onRoad = at(nearest, nearest.distance);
    const distance = Math.hypot(target.x - onRoad.x, target.z - onRoad.z);
    if (distance > limit) return;
    const location = coordinates(city, onRoad);
    const [[w, n], , [e, s]] = bounds;
    if (location.lon < w || location.lon > e || location.lat < s || location.lat > n) return;
    return { distance, href: link(city.id, location, new Journey(network, nearest).camera().bearing) };
  }
  return { lines, pick };
}

export function streetPicker(map: MapView, cities: City[], bar: HTMLElement, launch: HTMLButtonElement) {
  const label = bar.querySelector("span")!;
  const done = bar.querySelector("button")!;
  const outlines = cities.map((city) => ({ city, corners: extent(city) }));
  const cache = new Map<City, ReturnType<typeof roadLayer>>();
  const pending = new Map<City, AbortController>();
  const layers = ["street-zones", "street-frames", "street-casing", "street-lines"];
  let active = false;
  let mounted = false;
  const roads = () => ({
    type: "MultiLineString" as const,
    coordinates: [...cache.values()].flatMap((r) => r.lines),
  });
  function mount() {
    map.addSource("street-extents", {
      type: "geojson",
      data: { type: "MultiPolygon", coordinates: outlines.map(({ corners }) => [corners]) },
    });
    map.addLayer({
      id: layers[0],
      source: "street-extents",
      type: "fill",
      paint: {
        "fill-color": "#1684ed",
        "fill-opacity": ["interpolate", ["linear"], ["zoom"], 8, 0.5, 14, 0.11],
      },
    });
    map.addLayer({
      id: layers[1],
      source: "street-extents",
      type: "line",
      paint: { "line-color": "#75ceff", "line-width": 1.7, "line-opacity": 0.72 },
    });
    map.addSource("pick-streets", { type: "geojson", data: roads(), maxzoom: 17 });
    for (const [i, id] of layers.slice(2).entries())
      map.addLayer({
        id,
        source: "pick-streets",
        type: "line",
        layout: { "line-join": "round", "line-cap": "round" },
        paint: {
          "line-width": [
            "interpolate",
            ["linear"],
            ["zoom"],
            13,
            i ? 1.5 : 3.5,
            17,
            i ? 4 : 7,
            20,
            i ? 8 : 11,
          ],
          "line-color": i ? "#32bbff" : "#102d55",
          "line-opacity": i ? 0.96 : 0.7,
        },
      });
    mounted = true;
  }
  function draw(changed = true) {
    if (changed) map.getSource<GeoJSONSource>("pick-streets")?.setData(roads());
    label.textContent = cache.size
      ? "Tap a blue road to enter"
      : pending.size
        ? "Loading streets…"
        : "Zoom in on a blue area";
  }
  function refresh() {
    if (!active) return;
    const bounds = map.getBounds();
    const center = map.getCenter().wrap();
    const current = region(cities, { lat: center.lat, lon: center.lng });
    const wanted =
      map.getZoom() < 12.5
        ? []
        : outlines
            .filter(
              ({ corners: [a, , c] }) =>
                bounds.getWest() <= c[0] &&
                bounds.getEast() >= a[0] &&
                bounds.getNorth() >= c[1] &&
                bounds.getSouth() <= a[1],
            )
            .map(({ city }) => city)
            .sort((a, b) => {
              const dist = (c: City) =>
                c === current
                  ? 0
                  : Math.hypot((center.lng - c.lon) * Math.cos(c.lat / degrees), center.lat - c.lat);
              return dist(a) - dist(b);
            })
            .slice(0, 4);
    const previous = cache.size;
    for (const city of cache.keys()) if (!wanted.includes(city)) cache.delete(city);
    for (const [city, request] of pending)
      if (!wanted.includes(city)) {
        request.abort();
        pending.delete(city);
      }
    for (const city of wanted) {
      if (cache.has(city) || pending.has(city)) continue;
      const request = new AbortController();
      pending.set(city, request);
      loadGraph(city, request.signal)
        .then((graph) => {
          if (!request.signal.aborted) cache.set(city, roadLayer(city, graph));
        })
        .catch((error) => {
          if (!request.signal.aborted) console.warn("Street graph unavailable", city.id, error);
        })
        .finally(() => {
          if (pending.get(city) !== request) return;
          pending.delete(city);
          draw();
          if (!cache.size && !pending.size) label.textContent = "Streets unavailable · Move the map to retry";
        });
    }
    draw(previous !== cache.size);
  }
  function show(open: boolean) {
    if (active === open) return;
    active = open;
    bar.hidden = !open;
    const url = new URL(location.href);
    if (open) url.searchParams.set("pick", "");
    else url.searchParams.delete("pick");
    history.replaceState(history.state, "", url);
    if (!mounted) mount();
    for (const id of layers) map.setLayoutProperty(id, "visibility", open ? "visible" : "none");
    map.getCanvas().style.cursor = open ? "crosshair" : "";
    if (open) refresh();
    else {
      for (const request of pending.values()) request.abort();
      pending.clear();
      cache.clear();
      draw();
    }
  }
  map.on("moveend", refresh);
  map.on("click", ({ lngLat }) => {
    if (!active) return;
    const p = lngLat.wrap(),
      where = { lat: p.lat, lon: p.lng };
    if (map.getZoom() < 12.5) {
      map.easeTo({ center: p, zoom: 14, pitch: 0 });
      return;
    }
    // Keep a touch-friendly hit radius while rejecting distant roads
    // across water or outside the published coverage.
    const metres = (40075016.69 * Math.cos(p.lat / degrees)) / 2 ** (map.getZoom() + 9);
    const limit = Math.max(5, Math.min(45, metres * 21));
    const hit = [...cache.values()]
      .flatMap((layer) => layer.pick(where, map.getBearing(), limit) ?? [])
      .sort((a, b) => a.distance - b.distance)[0];
    if (hit) location.assign(hit.href);
    else if (!pending.size) label.textContent = "Move closer to a blue road";
  });
  done.onclick = () => show(false);
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape") show(false);
  });
  launch.disabled = false;
  return show;
}
