import {listRides} from "./street/ride";
import { streetPicker } from "./street/pick";
import { catalog as districts, destinations, link, region, starts, type City } from "./street/catalog";
import { architecture } from "./buildings";
import { aerial } from "./imagery";
import { trees } from "./trees";
import { MercatorCoordinate, LngLat, Map as MapView, NavigationControl, ScaleControl, addProtocol, setWorkerUrl } from "maplibre-gl";
import worker from "maplibre-gl/dist/maplibre-gl-worker.mjs?worker&url";
import "maplibre-gl/dist/maplibre-gl.css";
import { coordinates, keyboardControls, places, viewpoint } from "./camera";
import { buildings, labels, landscape, surveyLayers } from "./style";
import { loadCatalog, readSurface } from "./surfaces";
import { coverage, covers, explorerLink, toEye } from "../explore/coverage";
import "./explore.css";

document.title = "Map explorer · FSD Replay";
const root = document.getElementById("root")!;
const icon = (path: string) => `<svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="${path}"/></svg>`;
root.innerHTML = `
  <div id="terrain" aria-label="Interactive landscape"></div>
  <nav class="places glass" aria-label="Explore">
    <a href="./" title="Back to FSD Replay" aria-label="Back to FSD Replay">${icon("M20 12H4m7-7-7 7 7 7")}</a>
    <button id="places" aria-expanded="false" aria-controls="destinations">
      ${icon("M20 10c0 5-8 12-8 12S4 15 4 10a8 8 0 1116 0M15 10a3 3 0 11-6 0 3 3 0 016 0")}
      <span id="here">Explore</span>${icon("m7 10 5 5 5-5")}
    </button>
  </nav>
  <section class="glass panel" id="destinations" hidden>
    <h2>Jump to a place</h2>
    <div id="cities"></div>
    <a class="survey-link" href="?map&street#333">Lugano · Waterfront survey ↗</a>
    <form id="go"><label for="coords">Latitude, longitude</label>
      <div><input id="coords" placeholder="46.0034, 8.9521" autocomplete="off" required><button>Go</button></div>
    </form>
  </section>
  <div class="actions glass">
    <button id="street" title="Open a street" aria-expanded="false" aria-controls="streets">Street</button>
    <button id="layers" aria-label="Layers" aria-expanded="false" aria-controls="options">${icon("m2 7 10-5 10 5-10 5zM2 12l10 5 10-5M2 17l10 5 10-5")}</button>
    <button id="help" aria-label="Controls" aria-expanded="false" aria-controls="guide">${icon("M22 12a10 10 0 11-20 0 10 10 0 0120 0M9 9a3 3 0 116 0c0 2-3 2-3 5m0 3v.1")}</button>
  </div>
  <section class="glass panel" id="streets" hidden>
    <h2>Explore streets</h2>
    <button id="center-road" hidden>Enter at map centre</button>
    <button id="pick-road" disabled>Pick a road on the map</button>
    <div id="street-list"></div>
    <div id="map-rides"></div>
    <a class="survey-link" href="?map&street#333">Lugano · Waterfront survey ↗</a>
    <small id="streets-info">Loading street coverage…</small>
  </section>
  <div id="picking" class="glass" hidden>
    <span role="status">Loading streets…</span>
    <button title="Stop picking streets" aria-label="Stop picking streets">×</button>
  </div>
  <section class="glass panel" id="options" hidden>
    <h2>Map layers</h2>
    <label><input id="photo" type="checkbox" checked>Aerial imagery</label>
    <label><input id="heights" type="checkbox" checked>Terrain</label>
    <label><input id="buildings" type="checkbox" checked>3D buildings</label>
    <label><input id="trees" type="checkbox" checked>Lugano survey trees</label>
    <label><input id="labels" type="checkbox">Place and street names</label>
    <label><input id="survey" type="checkbox" checked>Regional surfaces</label>
    <small>With imagery, surveyed buildings appear at zoom 16+ in parts of Lugano, Pura and Malcantone. Facades are illustrative.</small>
    <small id="coverage"></small>
  </section>
  <section class="glass panel" id="guide" hidden>
    <h2>Explore the map</h2>
    <p>Drag to move. Scroll or pinch to zoom. Right-drag or use two fingers to tilt and rotate.</p>
    <p><b>Street</b> opens a connected road network. Pick a city or choose a blue road on the map. Zoom in for individual streets.</p>
    <p>Zoom in over a covered area to return to Explore.</p>
    <dl><dt>W / S</dt><dd>Forward / reverse</dd><dt>A / D</dt><dd>Turn</dd><dt>Q / E</dt><dd>Tilt</dd></dl>
    <small>Share the current viewpoint by copying the address bar. Map providers see the area in view.</small>
  </section>
  <div id="status" role="status" class="glass">Loading landscape…</div>
  <button id="tilt" class="glass" title="Switch perspective">2D</button>
`;
const el = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const status = el("status");
const catalog = loadCatalog().catch(() => undefined);
setWorkerUrl(worker);
addProtocol("ortho", async ({ url }, { signal }) => {
  const [, z, x, y] = url.match(/^ortho:\/\/tile\/(\d+)\/(\d+)\/(\d+)$/) ?? [];
  return { data: await aerial(Number(z), Number(x), Number(y), signal) };
});
addProtocol("surfaces", async ({ url }, { signal }) => {
  const [, x, y] = url.match(/^surfaces:\/\/tile\/14\/(\d+)\/(\d+)$/) ?? [];
  const path = (await catalog)?.(Number(x), Number(y));
  return { data: path ? await readSurface(path, signal) : new ArrayBuffer(0) };
});
const map = new MapView({
  attributionControl: { compact: true, customAttribution: "swissSURFACE3D © swisstopo" },
  container: "terrain", style: landscape(), ...viewpoint(places[0]), hash: true,
  canvasContextAttributes: { antialias: devicePixelRatio < 1.5 },
  pixelRatio: Math.min(devicePixelRatio, 2),
  maxPitch: 75, minZoom: 3, maxZoom: 20, maxTileCacheSize: 128,
  transformRequest: url => ({ url, referrerPolicy: "no-referrer" }),
});
map.addControl(new NavigationControl({ visualizePitch: true }), "bottom-right");
const tilt = el("tilt");
tilt.classList.add("maplibregl-ctrl");
map.addControl({ onAdd: () => tilt, onRemove: () => tilt.remove() }, "bottom-right");
map.addControl(new ScaleControl({ maxWidth: 100 }));
let streets: City[] = [];
// Where the new map covers a place, it draws the street.
let published = new Set<string>();
const ready = coverage().then(units => { published = units; });
function opened(city: City) {
  const [lat, lon, heading] = starts[city.id] ?? [city.lat, city.lon, 0];
  return covers(published, lat, lon) ? explorerLink({ lat, lon, heading }) : link(city.id);
}
/** To the new map with the view of this one, if it has the place. */
function takeOver(street: boolean) {
  const { lat, lng: lon } = map.getCenter().wrap();
  if (!covers(published, lat, lon)) return false;
  const eye = toEye({ lat, lon, zoom: map.getZoom(), bearing: map.getBearing(), pitch: map.getPitch() }, map.getContainer().clientHeight);
  if (!street && (eye.above > 1200 || !covers(published, eye.lat, eye.lon))) return false;
  const ground = map.queryTerrainElevation([eye.lon, eye.lat]);
  // The map's own terrain is as high as the ground. Without it, on the street.
  const url = explorerLink(eye, ground ?? undefined, street);
  if (street) location.assign(url);
  else location.replace(url);
  return true;
}
// Only switch on a deliberate zoom in. Leave shared views, the street picker
// and animated jumps to places alone.
let startZoom = map.getZoom();
let userZoom = false;
for (const type of ["wheel", "touchstart", "dblclick", "keydown", "click"]) {
  map.getContainer().addEventListener(type, () => { userZoom = true; }, { passive: true });
}
map.on("moveend", async () => {
  const closer = userZoom && map.getZoom() > startZoom;
  userZoom = false;
  startZoom = map.getZoom();
  if (!closer || !el("picking").hidden) return;
  await ready;
  if (!map.isMoving() && el("picking").hidden) takeOver(false);
});
let pick: ReturnType<typeof streetPicker> | undefined;
const styleReady = map.once("style.load");
void districts().then(list=>{
  streets=list;
  listRides(el("map-rides"),list);
  for(const place of destinations(list)){
    const button=document.createElement("button");
    button.textContent=place.name;
    button.onclick=()=>location.assign(opened(place));
    el("street-list").append(button);
    if(!places.some(([name])=>name===place.name))addPlace([place.name,place.lon,place.lat,16,0]);
  }
  el("streets-info").textContent="Choose an area, then ride, turn at junctions or tap the inset map to jump to another street.";
  refresh();
  void styleReady.then(()=>{
    const button=el<HTMLButtonElement>("pick-road");
    pick=streetPicker(map,streets,el("picking"),button);
    button.onclick=()=>{ closeMenus(); stop(); pick?.(true); };
    if(new URLSearchParams(location.search).has("pick")) button.click();
  });
}).catch(()=>{el("streets-info").textContent="Street coverage could not be loaded. The waterfront survey is still available.";});
const stop = keyboardControls(map);
const menus = ["places", "street", "layers", "help"].map(id => {
  const button = el(id);
  const panel = el(button.getAttribute("aria-controls")!);
  button.onclick = () => {
    pick?.(false);
    if (id === "street" && takeOver(true)) return;
    const open = panel.hidden;
    closeMenus();
    if (open) {
      stop();
      panel.hidden = false;
      refresh();
      button.setAttribute("aria-expanded", "true");
    }
  };
  return { button, panel };
});
function closeMenus() {
  for (const { button, panel } of menus) {
    panel.hidden = true;
    button.setAttribute("aria-expanded", "false");
  }
}
document.addEventListener("pointerdown", e => {
  if (!menus.some(m => m.button.contains(e.target as Node) || m.panel.contains(e.target as Node))) closeMenus();
});
document.addEventListener("keydown", e => {
  if (e.key === "Escape") closeMenus();
});
function visit(camera: ReturnType<typeof viewpoint>) {
  closeMenus();
  pick?.(false);
  stop();
  userZoom = false;
  map.flyTo({ ...camera, duration: 1800 });
}
function addPlace(place: typeof places[number]) {
  const button = document.createElement("button");
  button.textContent = place[0];
  button.onclick = () => visit(viewpoint(place));
  el("cities").appendChild(button);
}
for(const place of places)addPlace(place);
const input = el<HTMLInputElement>("coords");
input.oninput = () => input.setCustomValidity("");
el("go").onsubmit = e => {
  e.preventDefault();
  const center = coordinates(input.value);
  if (center) visit({ center, zoom: 16, pitch: 58, bearing: 0 });
  else {
    input.setCustomValidity("Enter latitude (−85 to 85) and longitude (−180 to 180).");
    input.reportValidity();
  }
};
const checked = (id: string) => el<HTMLInputElement>(id).checked;
let lookup: Awaited<typeof catalog>;
function refresh() {
  const center = map.getCenter().wrap();
  const local = places.find(place => center.distanceTo(new LngLat(place[1], place[2])) < 3400);
  const position={lat:center.lat,lon:center.lng};
  const here=region(streets,position);
  const name=here?.name ?? local?.[0] ?? "Explore";
  const enter=el("center-road");
  enter.hidden=!here;
  if(here){
    enter.textContent="Enter "+here.name+" at map centre";
    enter.onclick=()=>takeOver(true)||location.assign(link(here.id,position,map.getBearing()));
  }
  if (el("here").textContent !== name) el("here").textContent = name;
  const mode = map.getPitch() < 10 ? "3D" : "2D";
  if (tilt.textContent !== mode) tilt.textContent = mode;
  if (el("options").hidden) return;
  const point = MercatorCoordinate.fromLngLat(center);
  el("coverage").textContent = checked("photo") ? "Turn off imagery to see street surfaces." :
    !checked("survey") ? "Regional surfaces off." :
    map.getZoom() < 14 ? "Zoom in for street surfaces." :
    lookup?.(Math.floor(point.x * 16384), Math.floor(point.y * 16384)) ? "Regional surfaces at map centre." : "General street map in this area.";
}
tilt.onclick = () => {
  stop();
  map.easeTo(map.getPitch() < 10 ? { pitch: 60 } : { pitch: 0, bearing: 0 });
};
function layers() {
  const show = (ids: string[], on: boolean) => {
    for (const id of ids) map.setLayoutProperty(id, "visibility", on ? "visible" : "none");
  };
  show(["relief"], checked("heights"));
  show(["photo"], checked("photo"));
  show(surveyLayers, checked("survey") && !checked("photo"));
  show(buildings, checked("buildings") && !checked("photo"));
  const detailed = checked("buildings") && checked("photo") && checked("heights");
  el<HTMLInputElement>("buildings").disabled = checked("photo") && !checked("heights");
  if (detailed && !map.getLayer("architecture")) map.addLayer(architecture(map), "street-label");
  if (!detailed && map.getLayer("architecture")) map.removeLayer("architecture");
  if (checked("trees") && !map.getLayer("trees")) map.addLayer(trees(map), "street-label");
  if (!checked("trees") && map.getLayer("trees")) map.removeLayer("trees");
  show(labels, checked("labels"));
  el<HTMLInputElement>("survey").disabled = checked("photo");
  refresh();
}
map.once("style.load", () => {
  el("options").onchange = e => {
    if (e.target === el("heights")) map.setTerrain(checked("heights") ? { source: "elevation", exaggeration: 1 } : null);
    layers();
  };
  layers();
  void catalog.then(result => { lookup = result; refresh(); });
  map.on("moveend", refresh);
  map.on("idle", refresh);
});
map.on("error", e => {
  if (!map.loaded()) status.textContent = "Some map tiles are unavailable";
  console.warn("Map explorer", e.error.message);
});
map.once("load", () => { status.hidden = true; });
