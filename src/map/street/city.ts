import * as T from "three";
import {
  catalog,
  coordinates,
  degrees,
  destinations,
  link,
  neighbors,
  point,
  pose,
  project,
  radians,
  region,
  starts,
  type City,
  type Position,
} from "./catalog";
import { coverage, covers, explorerLink } from "../../explore/coverage";
import { dragView, panorama } from "./controls";
import { district, prepare } from "./district";
import { minimap } from "./minimap";
import { at, Journey, Network, turnAngle } from "./network";
import { listRides, loadRide, type Ride } from "./ride";
import { streetPicker } from "./search";
import { loadGraph, Stream } from "./stream";
import "../explore.css";
import "./view.css";
import "./city.css";

const root = document.getElementById("root")!;
root.className = "city";
root.innerHTML = `
  <canvas id="streetview" aria-label="Street explorer. Drag to look around, W and S to move."></canvas>
  <nav class="places glass" aria-label="Places">
    <a id="overview" href="?map">← Map</a>
    <button id="places" aria-controls="destinations" aria-expanded="false">Streets</button>
  </nav>
  <section class="glass panel" id="destinations" hidden>
    <h2>Explore streets</h2>
    <form id="go"><label for="find">Jump to a street</label>
      <div><input id="find" type="search" autocomplete="off" enterkeyhint="go" required
        role="combobox" aria-autocomplete="list" aria-controls="streets" aria-expanded="false"><button>Go</button></div>
    </form>
    <div id="streets" role="listbox" aria-label="Matching streets" hidden></div>
    <small id="search-status" role="status" hidden></small>
    <div id="cities"></div>
    <div id="rides"></div>
    <a class="survey-link" id="pick-map" href="?map&pick">Pick a road on the map ↗</a>
    <a class="survey-link" href="?map&street#333">Lugano · Waterfront survey ↗</a>
    <small id="extent"></small>
    <small>Drag to look around. W and S move, A and D select a turn. Space starts or stops the ride. Tap the inset map to jump.</small>
    <small>Roads and buildings are reconstructed from public data. Paint, lanes and facades are approximate. For exploration only.</small>
  </section>
  <div class="actions glass">
    <button id="turn" title="Reverse direction" aria-label="Reverse direction">↻ 180°</button>
    <button id="reset" title="Face the road">Ahead</button>
    <a id="explorer" title="The same place on the new map, up to a bird's eye view" hidden>New map</a>
  </div>
  <a id="compare" class="glass" target="_blank" rel="noopener noreferrer">Google Street View ↗</a>
  <aside id="radar" class="glass">
    <canvas id="mini" aria-label="Jump to a nearby street"></canvas>
    <button id="expand" aria-label="Show all streets" aria-expanded="false">⤢</button>
  </aside>
  <section id="drive" class="glass" aria-label="Street controls">
    <button id="tour" hidden title="Leave the route and explore freely"></button>
    <header><strong id="road"></strong><span id="distance"></span></header>
    <div id="choices" aria-label="Next turn"></div>
    <div class="motion">
      <button id="back" title="Move back (S)" aria-label="Move back">−</button>
      <button id="play">Ride</button>
      <button id="forward" title="Move forward (W)" aria-label="Move forward">+</button>
      <button id="speed" title="Change ride speed">1×</button>
    </div>
  </section>
  <div id="status" role="status" class="glass">Loading streets…</div>
  <button id="retry" class="glass" hidden>Retry missing tiles</button>
  <div id="credit">© <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener noreferrer">OpenStreetMap contributors</a> · <a href="https://mapterhorn.com/attribution/" target="_blank" rel="noopener noreferrer">Mapterhorn</a><span id="local-credits"></span> · <a href="https://github.com/denysvitali/fsdviz/blob/main/docs/surfaces.md#regional-data-credits" target="_blank" rel="noopener noreferrer">Sources</a></div>`;

const el = <E extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as E;
const canvas = el<HTMLCanvasElement>("streetview");
const status = el("status");
const params = new URLSearchParams(location.search);
const regions = await catalog();
const saved = !params.has("tour") && pose(location.hash);
// Bookmarks made before a city was subdivided still point at the original
// city ID. Load the block owning the saved position before snapping to a road.
let city = (saved ? region(regions, saved) : undefined) ??
  regions.find((c) => c.id === params.get("street")) ?? regions[0];
if (!city) throw Error("No streets available");
const localCredits: Record<string, string> = {
  bern: "Amtliche Vermessung vereinfacht © Amt für Geoinformation des Kantons Bern",
  zurich: "Amtliche Vermessung © GIS-ZH, Kanton Zürich",
  lugano: "Misurazione ufficiale © Cantone Ticino",
  paris: "Ville de Paris · Apur · ODbL",
  vienna: "Datenquelle: Stadt Wien – data.wien.gv.at · CC BY 4.0",
  berlin: "Geoportal Berlin",
  stuttgart: "LGL-BW (2026) Datenlizenz Deutschland - Namensnennung - Version 2.0, www.lgl-bw.de",
  como: "Regione Lombardia · DBGT 2.0 · MASAF / AgEA 2024 · CC BY 4.0",
};
function describe() {
  document.title = city.name + " streets · FSD Replay";
  el("places").textContent = city.name + " ▾";
  const countries = city.countries ?? [city.country];
  listRides(
    el("rides"),
    regions.filter((c) => (c.group ?? c.id) === (city.group ?? city.id)),
    true,
  );
  const sources = [
    localCredits[city.group ?? city.id],
    countries.includes("CH") && "© swisstopo · FSO GWR · WSL / FOEN",
    city.group === "lugano" && countries.includes("IT") && localCredits.como,
    city.group === "como" && countries.includes("CH") && localCredits.lugano,
    ["como", "lugano", "stuttgart", "ljubljana"].includes(city.group ?? city.id) &&
      "© Meta / WRI · CC BY 4.0",
  ];
  el("local-credits").textContent = sources
    .filter(Boolean)
    .map((c) => " · " + c)
    .join("");
  el("extent").textContent = city.group
    ? `${city.km.toFixed(1)} km in this section · Connecting streets load as you ride`
    : `${city.km.toFixed(1)} km of streets · ${((city.radius * 2) / 1000).toFixed(1)} km across`;
  for (const button of el("cities").querySelectorAll("button")) {
    button.setAttribute("aria-current", String(button.dataset.place === (city.group ?? city.id)));
  }
}
for (const region of destinations(regions)) {
  const choice = document.createElement("button");
  choice.textContent = region.name;
  choice.dataset.place = region.group ?? region.id;
  choice.onclick = () => location.assign(link(region.id));
  el("cities").append(choice);
}
describe();
status.textContent = "Loading " + city.name + "…";
const graph = await loadGraph(city);
let network = new Network(graph);
const scene = new T.Scene();
const camera = new T.PerspectiveCamera(62, 1, 0.13, 12000);
const renderer = new T.WebGLRenderer({ canvas, antialias: true, powerPreference: "high-performance" });
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = T.PCFShadowMap;
renderer.shadowMap.autoUpdate = false;
renderer.setPixelRatio(Math.min(1.6, devicePixelRatio));
const world = await district(scene, new Stream(city, graph), redraw);

const compare = el<HTMLAnchorElement>("compare"),
  overview = el<HTMLAnchorElement>("overview");
const play = el("play"),
  panel = el("destinations"),
  choices = el("choices");
const explorer = el<HTMLAnchorElement>("explorer");
let published = new Set<string>();
void coverage().then((units) => ((published = units), redraw()));
const search = el<HTMLInputElement>("find");
const tour = el("tour");
let guide: Ride | undefined;
let note = "";
const inset = () => minimap(city, network, el<HTMLCanvasElement>("mini"), (position) => jump(position));
let mini = inset();
const keys = new Set<string>();
let trip: Journey;
let previous = 0,
  frame = 0,
  pitch = -2 * radians,
  yaw = 0,
  speed = 1,
  held = 0,
  cruise = false,
  expanded = false,
  lastChoice = "",
  bookmark = "",
  savedAt = 0;
let ready = false;
let nearby = neighbors(regions, city);
type Crossing = {
  city: City;
  request: AbortController;
  data?: Awaited<ReturnType<typeof prepare>>;
  retryAt?: number;
};
let crossing: Crossing | undefined;
let jumping: AbortController | undefined;

function enter(target: City, data: Awaited<ReturnType<typeof prepare>>) {
  world.enter(data);
  city = target;
  network = data.network;
  crossing = undefined;
  nearby = neighbors(regions, city);
  lastChoice = bookmark = "";
  savedAt = -Infinity;
  mini = inset();
  describe();
  streetNames();
}

function crossBoundary() {
  if (!city.core) return;
  const p = at(trip.position, trip.position.distance);
  const neighbor = nearby(p);
  if (neighbor?.city !== crossing?.city) {
    crossing?.request.abort();
    crossing = undefined;
  }
  if (!neighbor) return;
  const target = neighbor.city;
  if (!crossing || (crossing.retryAt && Date.now() >= crossing.retryAt)) {
    const request = new AbortController();
    const stage: Crossing = { city: target, request };
    crossing = stage;
    prepare(target, coordinates(city, p), request.signal)
      .then((data) => {
        if (stage !== crossing) return;
        stage.data = data;
        redraw();
      })
      .catch((error) => {
        if (stage !== crossing) return;
        console.warn("Adjoining streets unavailable", target.id, error);
        request.abort();
        stage.retryAt = Date.now() + 10000;
        redraw();
      });
  }
  if (!neighbor.enter) return;
  if (!crossing.data) return !!guide || !crossing.retryAt;
  const data = crossing.data;
  const next = trip.transfer(data.network, (pos) => project(target, coordinates(city, pos)));
  if (!next) return;
  enter(target, data);
  trip = next;
}

function ride(active: boolean) {
  cruise = active;
  play.textContent = active ? "Pause" : "Ride";
  play.setAttribute("aria-pressed", String(active));
  redraw();
}
function stop() {
  keys.clear();
  held = 0;
  ride(false);
}

function leave(message = "") {
  guide = undefined;
  note = message;
  bookmark = "";
  redraw();
}
tour.onclick = () => leave();

function move(metres: number) {
  if (metres < 0) leave();
  if (!guide) {
    if (!trip.advance(metres)) stop();
    return;
  }
  const state = guide.advance(trip, city, metres);
  if (state !== "moving") {
    stop();
    leave(
      state === "arrived" ? "Arrived in " + guide.route.destination : "Route interrupted · Explore freely",
    );
  }
}

function showPanel(open: boolean) {
  panel.hidden = !open;
  el("places").setAttribute("aria-expanded", String(open));
  if (open) {
    stop();
    expand(false);
    streetNames();
  } else picker.close();
}

function expand(open: boolean) {
  expanded = open;
  if (expanded) {
    showPanel(false);
    stop();
  }
  el("radar").classList.toggle("expanded", open);
  el("expand").textContent = open ? "×" : "⤢";
  el("expand").setAttribute("aria-expanded", String(open));
  el("expand").setAttribute("aria-label", open ? "Shrink map" : "Show all streets");
  redraw();
}

function jump(position: Position, heading?: number, travel = heading) {
  jumping?.abort();
  jumping = undefined;
  leave();
  stop();
  showPanel(false);
  expand(false);
  trip = new Journey(network, network.nearest(position, travel));
  yaw = heading === undefined ? 0 : turnAngle((heading - trip.camera().bearing) * radians);
  pitch = -2 * radians;
  ready = false;
  previous = 0;
  redraw();
}

// Keep the current scene usable until the destination can be drawn. A newer
// jump, including a local one or the browser's back button, takes precedence.
async function jumpTo(target: City, position: Position, heading?: number, travel = heading): Promise<boolean> {
  if (target !== city) {
    stop();
    jumping?.abort();
    crossing?.request.abort();
    crossing = undefined;
    const request = (jumping = new AbortController());
    status.hidden = false;
    status.textContent = "Loading " + target.name + "…";
    try {
      const data = await prepare(target, coordinates(target, position), request.signal);
      if (jumping !== request) return false;
      enter(target, data);
    } catch (error) {
      if (request.signal.aborted) return false;
      console.warn("Street unavailable", error);
      request.abort();
      jumping = undefined;
      bookmark = "";
      leave("Street unavailable · Try again");
      redraw();
      return false;
    }
    jumping = undefined;
  }
  jump(position, heading, travel);
  return true;
}

function start() {
  const [lat, lon, bearing] = starts[city.id] ?? [city.lat, city.lon, 0];
  const target = pose(location.hash) ?? { lat, lon, bearing, travel: undefined };
  const owner = region(regions, target) ?? city;
  if (owner !== city) return jumpTo(owner, project(owner, target), target.bearing, target.travel);
  jump(project(owner, target), target.bearing, target.travel);
  if (params.has("ride")) {
    params.delete("ride");
    history.replaceState(null, "", link(city.id, target, target.bearing));
    ride(true);
  }
}

async function begin() {
  const id = params.get("tour");
  if (!id) return start();
  const item = city.rides?.find((r) => r.to === id || r.file === id);
  if (item) {
    try {
      const route = await loadRide(city, item);
      const [lat, lon, bearing] = route.route.start;
      jump(project(city, { lat, lon }), bearing);
      guide = route;
      ride(true);
      return;
    } catch (error) {
      console.warn("Ride unavailable", error);
    }
  }
  start();
  leave("Route unavailable · Explore freely");
}

const angleIcon = (angle: number) =>
  Math.abs(angle) < 0.46 ? "↑" : angle < 0 ? (angle < -1.1 ? "←" : "↖") : angle > 1.1 ? "→" : "↗";
function turns() {
  const decision = trip.junction();
  const road = trip.road;
  const banner = guide ? `To ${guide.route.destination} · ${guide.remaining.toFixed(1)} km` : note;
  tour.hidden = !banner;
  if (banner && tour.textContent !== banner) tour.textContent = banner;
  if (el("road").textContent !== road) el("road").textContent = road;
  const count = decision?.options.length ?? 0;
  let hint = "";
  if (decision) {
    hint = Math.ceil(decision.distance) + " m";
    if (!count) {
      const end = decision.target;
      const boundary = Math.max(Math.abs(end.x), Math.abs(end.z)) >= city.radius - 0.1;
      const label = boundary ? "Coverage edge" : "Street ends";
      hint = decision.distance > 1 ? label + " · " + hint : label + " · Turn around";
    }
  }
  if (el("distance").textContent !== hint) el("distance").textContent = hint;
  const key = decision
    ? [decision.at, decision.selected, trip.position.edge.a, trip.position.flip].join()
    : "";
  if (key === lastChoice) return;
  lastChoice = key;
  choices.replaceChildren();
  if (!decision) return;
  for (const [i, option] of decision.options.entries()) {
    const button = document.createElement("button");
    const angle = angleIcon(option.angle);
    button.title = angle + " " + (option.edge.name || "Unnamed street");
    button.setAttribute("aria-pressed", String(i === decision.selected));
    const symbol = document.createElement("b");
    symbol.textContent = angle;
    const name = document.createElement("span");
    name.textContent = option.edge.name || "Unnamed";
    button.append(symbol, name);
    button.onclick = () => {
      leave();
      trip.choose(i);
      redraw();
    };
    choices.append(button);
  }
}

function forward(distance: number) {
  move(distance);
  redraw();
}

function draw(time: number) {
  frame = 0;
  if (!trip || jumping) return;
  const elapsed = previous ? Math.min(0.1, (time - previous) / 1000) : 0;
  previous = time;
  const key = (name: string) => Number(keys.has(name));
  const moving = key("w") - key("s") + held;
  if (ready && (moving || cruise)) {
    move(elapsed * speed * (moving ? moving * 9 : 7));
  }
  const transitioning = crossBoundary();
  guide?.select(trip, city);
  const p = trip.camera();
  const heading = p.bearing * radians + yaw;
  camera.position.set(p.x, p.y + 2.35, p.z);
  camera.rotation.set(pitch, -heading, 0, "YXZ");
  const state = world.update(camera);
  ready = state.ready && !transitioning;
  el("retry").hidden = !state.errors && !crossing?.retryAt;
  status.hidden = !state.remaining && (!transitioning || !!crossing?.retryAt);
  status.classList.toggle("streaming", state.ready);
  status.textContent = state.ready ? "Loading nearby streets…" : "Loading " + city.name + "…";
  // During the first batch, draw as soon as the camera cell arrives. Avoid
  // recompiling shadows for every distant cell while the camera is stationary.
  if (state.ready) {
    if (state.update) renderer.shadowMap.needsUpdate = true;
    renderer.render(scene, camera);
  }
  turns();
  mini(trip, p, heading, expanded);
  // The offset camera can be closer to an indoor panorama than to the
  // road (e.g. Paris). Share and validate the same point on the centreline.
  const here = coordinates(city, at(trip.position, trip.position.distance));
  const bearing = heading * degrees;
  compare.href = panorama(here, camera);
  overview.href = `?map#17/${here.lat.toFixed(6)}/${here.lon.toFixed(6)}/${bearing.toFixed(1)}/55`;
  explorer.hidden = !covers(published, here.lat, here.lon);
  explorer.href = explorerLink({ ...here, heading: bearing });
  el<HTMLAnchorElement>("pick-map").href = `?map&pick#14/${here.lat.toFixed(6)}/${here.lon.toFixed(6)}/0/0`;
  if (!guide && ((!cruise && !moving) || time - savedAt > 800)) {
    const target = point(here, bearing, p.bearing);
    if (target !== bookmark) {
      history.replaceState(null, "", link(city.id) + "#" + target);
      bookmark = target;
      savedAt = time;
    }
  }
  if ((cruise || moving) && ready) redraw();
}

function redraw() {
  if (!frame) frame = requestAnimationFrame(draw);
}

function resize() {
  const { clientWidth, clientHeight } = canvas;
  renderer.setSize(clientWidth, clientHeight, false);
  camera.aspect = clientWidth / clientHeight;
  camera.fov = Math.min(88, Math.max(62, 2 * Math.atan(Math.tan(24 * radians) / camera.aspect) * degrees));
  camera.updateProjectionMatrix();
  redraw();
}

const picker = streetPicker(regions, search, el("streets"), el("search-status"), jumpTo);
function streetNames() {
  if (!panel.hidden) picker.open(city, network, at(trip.position, trip.position.distance));
}
el("places").onclick = () => showPanel(!!panel.hidden);
el("expand").onclick = () => expand(!expanded);
el("retry").onclick = () => {
  if (crossing?.retryAt) crossing = undefined;
  world.retry();
};
el("reset").onclick = () => {
  yaw = 0;
  pitch = -2 * radians;
  redraw();
};
el("turn").onclick = () => {
  stop();
  leave();
  trip.turnAround();
  yaw = 0;
  redraw();
};
el("speed").onclick = () => {
  speed = speed === 1 ? 2 : speed === 2 ? 4 : 1;
  el("speed").textContent = speed + "×";
};
play.onclick = () => ride(!cruise);
for (const [id, direction] of [
  ["forward", 1],
  ["back", -1],
] as const) {
  const button = el(id);
  button.onpointerdown = (e) => {
    button.setPointerCapture(e.pointerId);
    stop();
    held = direction;
    forward(2.5 * direction);
  };
  button.onlostpointercapture = () => {
    held = 0;
    redraw();
  };
  button.onclick = (e) => {
    if (e.detail === 0) forward(direction * 4);
  };
}
dragView(canvas, (dx, dy) => {
  yaw -= dx;
  pitch = T.MathUtils.clamp(pitch + dy, -1.3, 1.3);
  redraw();
});
canvas.onwheel = (e) => {
  stop();
  forward(-T.MathUtils.clamp(e.deltaY * 0.04, -30, 30));
};
canvas.addEventListener("pointerdown", () => {
  showPanel(false);
  expand(false);
});
window.onkeydown = (e) => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.key === "Escape") {
    jumping?.abort();
    jumping = undefined;
    stop();
    showPanel(false);
    expand(false);
    search.blur();
    return;
  }
  if (e.target === search) return;
  const k = e.key.toLowerCase();
  const mapped: Record<string, string> = { arrowup: "w", arrowdown: "s", arrowleft: "a", arrowright: "d" };
  const action = mapped[k] ?? k;
  if (action === " " && !(e.target instanceof HTMLButtonElement)) {
    e.preventDefault();
    if (!e.repeat) ride(!cruise);
  }
  if (action === "w" || action === "s") {
    e.preventDefault();
    ride(false);
    keys.add(action);
    if (!e.repeat) forward(action === "w" ? 1 : -1);
  }
  if ((action === "a" || action === "d") && !e.repeat) {
    leave();
    e.preventDefault();
    const turn = trip.junction();
    if (turn?.options.length)
      trip.choose(T.MathUtils.clamp(turn.selected + (action === "a" ? -1 : 1), 0, turn.options.length - 1));
    redraw();
  }
};
window.onkeyup = (e) => {
  const k = e.key.toLowerCase();
  keys.delete(k === "arrowup" ? "w" : k === "arrowdown" ? "s" : k);
  redraw();
};
window.onblur = stop;
window.onhashchange = start;
window.onresize = resize;
await begin();
resize();
