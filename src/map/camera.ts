import type { Map as MapView } from "maplibre-gl";

// Longitude, latitude, zoom, bearing. Public viewpoints, independent of recordings.
export const places: [string, number, number, number, number][] = [
  ["Lugano", 8.95214, 46.00353, 17.9, 39],
  ["Pura", 8.8678, 45.98735, 18.4, 120],
  ["Malcantone", 8.8572, 46.0218, 16.8, 114],
  ["Zurich", 8.5423, 47.3725, 16, 165],
  ["Milan", 9.188, 45.4642, 16, 32],
  ["Berlin", 13.403, 52.5205, 16, -32],
  ["Vienna", 16.366, 48.206, 16, 40],
  ["Paris", 2.345, 48.855, 16, -40],
];

export function viewpoint([, lng, lat, zoom, bearing]: typeof places[number]) {
  return { center: [lng, lat] as [number, number], zoom, bearing, pitch: 49 };
}

export function coordinates(value: string): [number, number] | undefined {
  const pair = value.trim().match(/^([+-]?\d+(?:\.\d+)?)(?:\s*,\s*|\s+)([+-]?\d+(?:\.\d+)?)$/);
  if (!pair) return;
  const [, lat, lng] = pair.map(Number);
  if (Math.abs(lat) <= 85 && Math.abs(lng) <= 180) return [lng, lat];
}

// Move in ground metres, scaled by zoom. Screen-space panning at high pitch
// would accelerate as the horizon approaches the centre of the viewport.
export function advance(lng: number, lat: number, bearing: number, metres: number): [number, number] {
  const angle = bearing * Math.PI / 180;
  const degrees = metres / 111320;
  return [lng + Math.sin(angle) * degrees / Math.cos(lat * Math.PI / 180),
    Math.max(-85, Math.min(85, lat + Math.cos(angle) * degrees))];
}

export function flight(map: MapView, button: HTMLButtonElement) {
  const down = new Set<string>();
  let cruising = false;
  let previous = 0;
  let frame = 0;
  const axis = (plus: string, minus: string) => Number(down.has(plus)) - Number(down.has(minus));
  const update = (time: number) => {
    frame = 0;
    if (!cruising && !down.size) return;
    const dt = Math.min(0.1, (time - previous) / 1000);
    previous = time;
    const { lng, lat } = map.getCenter();
    const bearing = map.getBearing() + axis("d", "a") * dt * 55;
    const pitch = map.getPitch() + axis("e", "q") * dt * 32;
    const speed = 19 * 2 ** (16 - map.getZoom());
    const movement = (axis("w", "s") || Number(cruising)) * speed * dt;
    map.jumpTo({ center: advance(lng, lat, bearing, movement), bearing, pitch });
    frame = requestAnimationFrame(update);
  };
  const start = () => {
    if (frame) return;
    previous = performance.now();
    frame = requestAnimationFrame(update);
  };
  const stop = () => {
    cruising = false;
    down.clear();
    cancelAnimationFrame(frame);
    frame = 0;
    button.setAttribute("aria-pressed", "false");
    button.textContent = "Fly";
  };
  button.onclick = () => {
    if (cruising) return stop();
    map.stop();
    cruising = true;
    button.setAttribute("aria-pressed", "true");
    button.textContent = "Pause";
    start();
  };
  window.addEventListener("keydown", event => {
    const key = event.key.toLowerCase();
    if (key === "escape") stop();
    if (event.ctrlKey || event.metaKey || event.altKey || event.target instanceof HTMLInputElement ||
        !["w", "s", "a", "d", "q", "e"].includes(key)) return;
    if (key === "s" && cruising) stop();
    down.add(key);
    start();
  });
  window.addEventListener("keyup", event => down.delete(event.key.toLowerCase()));
  window.addEventListener("blur", stop);
  document.addEventListener("visibilitychange", stop);
  map.on("dragstart", stop);
  map.on("zoomstart", stop);
  map.on("rotatestart", event => { if (event.originalEvent) stop(); });
  return stop;
}
