// The page around the map explorer (crates/map-explorer, docs/maps.md).
// `?explore` is for everyone, `?inspect` the same with the map's innards.
import type { Explorer } from "../../crates/map-explorer/pkg/map_explorer";
import { Gesture, type Point } from "./gesture";
import { storeUrl } from "./store";
import leaves from "../../assets/landscape/leaves.webp?url";
import bark from "../../assets/landscape/bark.webp?url";
import ground from "../../assets/landscape/ground.webp?url";
import rooms from "../../assets/landscape/facades.webp?url";
import turf from "../../assets/landscape/lawn.webp?url";
import relief from "../../assets/landscape/relief.webp?url";
import shops from "../../assets/landscape/shops.webp?url";
import sky from "../../assets/landscape/hills.webp?url";
import "./explore.css";

type Bindings = typeof import("../../crates/map-explorer/pkg/map_explorer");
/** In the order of PICTURES in crates/map-render. */
const pictures = Promise.all([leaves, bark, ground, rooms, turf, sky, relief, shops].map(async (url) => {
  const r = await fetch(url);
  if (!r.ok) throw Error(`${url}: ${r.status}`);
  return new Uint8Array(await r.arrayBuffer());
}));
pictures.catch(() => {});
const params = new URLSearchParams(location.search);
const inspecting = params.has("inspect");
const root = document.getElementById("root")!;
const TITLE = inspecting ? "FSDViz Map Inspector — Developer Tool" : "FSDViz — Explore Map";
document.title = TITLE;
document.documentElement.classList.add("explorer");
root.innerHTML = `
  <div id="stage"></div>
  <div id="labels" aria-hidden="true"></div>
  <div id="veil" role="status"><p>Loading the map…</p><progress aria-label="Tiles loaded"></progress></div>
  <header class="bar"><h1></h1><a href="./">Replay</a></header>
  <nav class="bar modes" aria-label="View">
    <button id="ride" title="Ride along the street, from any height (1 or Space)">Ride</button>
    <button id="street" title="Down to the street (2)">Street</button>
    <button id="bird" title="The city from above (4)">Bird's eye</button>
    <label class="light" title="Lighting">
      <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">
        <g class="day"><circle cx="12" cy="12" r="4.5"/><path d="M12 2v2m0 16v2M2 12h2m16 0h2M5 5l1.5 1.5m11 11L19 19M5 19l1.5-1.5m11-11L19 5"/></g>
        <path class="sunset" d="M2 16h20M5 20h14M7 16a5 5 0 0 1 10 0M12 4v3M3.5 8l2 2m13 0 2-2"/>
        <path class="night" d="M20.6 14.2A9 9 0 0 1 9.8 3.4a9 9 0 1 0 10.8 10.8Z"/>
      </svg>
      <select aria-label="Lighting">
        <option value="day">Daylight</option>
        <option value="sunset">Sunset</option>
        <option value="night">Night</option>
      </select>
    </label>
  </nav>
  <form class="bar go">
    <select aria-label="Region" hidden></select>
    <input aria-label="Coordinates" placeholder="46.0008, 8.9525" autocomplete="off" enterkeyhint="go" spellcheck="false">
    <button>Go</button>
    <button type="button" id="copy" title="Copy a link to this view">Copy link</button>
  </form>
  <div id="where" class="bar"></div>
  <div id="message" class="bar" role="status" hidden></div>
  <section id="absent" class="bar" role="status" hidden>
    <h2>No map here yet</h2>
    <p>The 3D map hasn't been published at this address. It will open by itself once it has.</p>
    <p><a href="./">Watch the replay</a><a href="./?map#13/46.00353/8.95214">Open the street map</a></p>
  </section>
  <div class="bar zoom" role="group" aria-label="Zoom">
    <button id="closer" aria-label="Zoom in">+</button>
    <button id="farther" aria-label="Zoom out">−</button>
  </div>
  <button id="forward" class="bar" aria-label="Move forward">▲</button>
  <details id="help" class="bar"><summary aria-label="Controls">?</summary>
    <dl class="touch"><dt>Pinch</dt><dd>zoom in or out</dd>
    <dt>Drag</dt><dd>look around on the street or pan from above</dd>
    <dt>Two fingers</dt><dd>twist to rotate or slide up and down to tilt</dd>
    <dt>▲</dt><dd>go ahead</dd><dt>Double-tap</dt><dd>a step closer</dd></dl>
    <dl class="keys"><dt>Wheel, pinch</dt><dd>zoom in or out</dd><dt>Drag</dt><dd>look around</dd>
    <dt>Right-drag</dt><dd>move the map, above the roofs</dd><dt>W A S D</dt><dd>move, or pick the turn on a ride</dd><dt>Q E</dt><dd>down, up</dd><dt>Shift</dt><dd>faster</dd>
    <dt>Double-click</dt><dd>a step closer</dd><dt>Space</dt><dd>ride, stop</dd><dt>R</dt><dd>usual view</dd><dt>1–4</dt><dd>ride, street, roofs, bird's eye</dd></dl></details>
  <footer id="credits"></footer>`;
const find = <E extends HTMLElement>(selector: string) => root.querySelector<E>(selector)!;
find("h1").textContent = TITLE;
const [stage, message, where, credits] = ["#stage", "#message", "#where", "#credits"].map((s) => find(s));
const absent = find("#absent");
const progress = find<HTMLProgressElement>("#veil progress");
const [coordinates, regions] = [find<HTMLInputElement>(".go input"), find<HTMLSelectElement>(".go select")];

function say(text: string, sticky = false) {
  message.textContent = text;
  message.hidden = !text;
  clearTimeout(silence);
  if (text && !sticky) silence = window.setTimeout(() => (message.hidden = true), 2500);
}
let silence = 0;

let canvas: HTMLCanvasElement | undefined;
let explorer: Explorer | undefined;
let inspector: ReturnType<typeof import("./inspect").panel> | undefined;
let requested = 0;
/** Device pixels per CSS pixel. Falls when frames take too long. */
const chosen = params.get("quality");
let sharp = Math.min(devicePixelRatio, 2);
let slowSince = 0;

// Keep the canvas busy until the last frame has actually been submitted.
// On slower GPUs the same intermediate view can stay on screen for seconds.
function wake() {
  if (stage.ariaBusy !== "true") stage.ariaBusy = "true";
  requested ||= requestAnimationFrame(tick);
}

function size() {
  if (!canvas) return;
  canvas.width = Math.max(1, Math.round(stage.clientWidth * sharp));
  canvas.height = Math.max(1, Math.round(stage.clientHeight * sharp));
  explorer?.resize(canvas.width, canvas.height);
}

// ------------------------------------------------------------------ input

const held = new Set<string>();
const axis = (plus: string[], minus: string[]) => Number(plus.some((k) => held.has(k))) - Number(minus.some((k) => held.has(k)));
function steer() {
  explorer?.steer(
    axis(["KeyD", "ArrowRight"], ["KeyA", "ArrowLeft"]),
    axis(["KeyE"], ["KeyQ"]),
    axis(["KeyW", "ArrowUp", "forward"], ["KeyS", "ArrowDown"]),
    held.has("ShiftLeft") || held.has("ShiftRight"),
  );
  wake();
}
/** The same camera goes there, it only moves by itself. */
const shortcuts = [
  () => {
    stopped = true;
    if (explorer && !explorer.ride(!riding())) say(explorer.status().loading ? "The streets are still loading" : "No street nearby");
  },
  () => ((stopped = true), explorer?.street()),
  () => explorer?.rise(60),
  () => explorer?.rise(0),
];
const riding = () => !!explorer?.status().riding;
const typing = (e: Event) => e.target instanceof HTMLElement && !!e.target.closest("input,select,textarea");
addEventListener("keydown", (e) => {
  if (!explorer || typing(e) || e.ctrlKey || e.metaKey || e.altKey) return;
  const digit = /^Digit([1-4])$/.exec(e.code);
  // Going back ends a ride.
  if (/^(KeyS|ArrowDown)$/.test(e.code)) stopped = true;
  if (digit) shortcuts[Number(digit[1]) - 1]();
  else if (e.code === "Space") {
    if (e.target instanceof HTMLElement && e.target.closest("button,summary,a")) return;
    if (!e.repeat) shortcuts[0]();
  } else if (e.code === "KeyR") explorer.level();
  else if (/^(Key[WASDQE]|Arrow\w+|Shift\w+)$/.test(e.code)) held.add(e.code);
  else return;
  e.preventDefault();
  steer();
});
addEventListener("keyup", (e) => held.delete(e.code) && steer());
const release = () => (held.clear(), steer());
addEventListener("blur", release);
document.addEventListener("visibilitychange", release);

/** A point of the page as the map counts: -1 to 1, right and up. */
const point = (e: { clientX: number; clientY: number }) => {
  const box = stage.getBoundingClientRect();
  return [((e.clientX - box.left) / box.width) * 2 - 1, 1 - ((e.clientY - box.top) / box.height) * 2] as const;
};

const fingers = new Map<number, Point>();
type Tap = Point & { at: number };
let pressed: Tap | undefined, tapped: Tap | undefined;
let drag: Point | undefined;
let pan = false;
let gesture: Gesture | undefined;
let moved = false;

const screen = (p: Point) => point({ clientX: p.x, clientY: p.y });
function flushGesture() {
  if (!gesture || !moved || !explorer) return;
  moved = false;
  const change = gesture.move([...fingers.values()]);
  if (!change) return;
  if (change.tilt !== undefined) explorer.look(0, change.tilt * 1.8 / stage.clientHeight);
  else explorer.pinch(...screen(change.from), ...screen(change.to), change.spread, change.rotation);
}

function beginDrag(from: Point, touch: boolean, right = false) {
  // Keep the same gesture for the whole drag, even across sloping ground.
  pan = right || (touch && !!explorer && !riding() && explorer.whereabouts()[2] >= 30);
  drag = from;
}

stage.addEventListener("contextmenu", (e) => e.preventDefault());
stage.addEventListener("pointerdown", (e) => {
  if ((e.button && e.button !== 2) || fingers.size >= 2) return;
  (document.activeElement as HTMLElement | null)?.blur();
  stage.setPointerCapture(e.pointerId);
  const at = { x: e.clientX, y: e.clientY };
  fingers.set(e.pointerId, at);
  if (fingers.size === 1) {
    pressed = e.button ? undefined : { ...at, at: e.timeStamp };
    beginDrag(at, e.pointerType === "touch", e.button === 2);
  } else {
    pressed = tapped = drag = undefined;
    gesture = new Gesture([...fingers.values()]);
  }
  explorer?.grab();
  wake();
});
stage.addEventListener("pointermove", (e) => {
  if (!fingers.has(e.pointerId) || !explorer) return;
  const to = { x: e.clientX, y: e.clientY };
  fingers.set(e.pointerId, to);
  if (gesture) {
    moved = true;
  } else if (drag) {
    const dx = to.x - drag.x, dy = to.y - drag.y;
    // A resting thumb or a second tap shouldn't nudge the map.
    if (pressed && e.pointerType === "touch" && Math.hypot(dx, dy) < 5) return;
    if (dx === 0 && dy === 0) return;
    pressed = undefined;
    if (pan) explorer.pinch(...screen(drag), ...screen(to), 1, 0);
    else explorer.look(-dx * 1.05 / stage.clientHeight, dy * 1.05 / stage.clientHeight);
    drag = to;
  }
  wake();
});
const lift = (e: PointerEvent) => {
  if (!fingers.has(e.pointerId)) return;
  flushGesture();
  fingers.delete(e.pointerId);
  gesture = undefined;
  if (fingers.size) {
    // Re-anchor on the remaining finger. Never continue zooming underneath it.
    explorer?.grab();
    beginDrag([...fingers.values()][0], true);
  } else {
    if (e.type !== "pointerup") explorer?.grab();
    explorer?.release();
    drag = undefined;
  }
  wake();
  const still = (p: Tap | undefined, ms: number) => p && e.timeStamp - p.at < ms && Math.hypot(e.clientX - p.x, e.clientY - p.y) < 12;
  if (e.type !== "pointerup" || !still(pressed, 350)) {
    tapped = undefined;
    return;
  }
  if (still(tapped, 420)) {
    tapped = undefined;
    if (!explorer?.approach(...point(e))) say("Nothing to stand on there");
  } else {
    tapped = { x: e.clientX, y: e.clientY, at: e.timeStamp };
    inspector?.pick(...point(e));
  }
};
for (const type of ["pointerup", "pointercancel", "lostpointercapture"] as const) stage.addEventListener(type, lift);
stage.addEventListener("wheel", (e) => {
  e.preventDefault();
  if (fingers.size) return;
  // A trackpad's pinch comes as a wheel with Ctrl, in small steps.
  const turn = Math.max(-120, Math.min(120, e.deltaY * (e.deltaMode ? 30 : 1)));
  explorer?.wheel(...point(e), turn * (e.ctrlKey ? 0.01 : 0.0022));
  wake();
}, { passive: false });
for (const [id, step] of [["#closer", -1], ["#farther", 1]] as const) {
  find(id).onclick = () => {
    explorer?.wheel(0, 0, step * Math.log(2));
    wake();
  };
}
const forward = find("#forward");
forward.addEventListener("pointerdown", (e) => {
  forward.setPointerCapture(e.pointerId);
  held.add("forward");
  steer();
});
for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) forward.addEventListener(type, () => held.delete("forward") && steer());

// --------------------------------------------------------------- controls

for (const [id, i] of [["#ride", 0], ["#street", 1], ["#bird", 3]] as const) {
  const button = find(id);
  button.onclick = () => (shortcuts[i](), button.blur(), describe(performance.now(), true), wake());
}
const light = find<HTMLSelectElement>(".light select");
const initial = params.get("light");
if (initial === "sunset" || initial === "night") light.value = initial;
light.onchange = () => {
  if (light.value === "day") params.delete("light");
  else params.set("light", light.value);
  history.replaceState(null, "", `?${params}${location.hash}`.replace("explore=", "explore"));
  explorer?.setLight(light.value);
  light.blur();
  wake();
};

function go(link: string) {
  if (!explorer?.go(link)) return say("Enter latitude and longitude, like 46.0008, 8.9525");
  coordinates.blur();
  wake();
}
find<HTMLFormElement>(".go").onsubmit = (e) => (e.preventDefault(), go(coordinates.value));
regions.onchange = () => (go(regions.value), regions.blur());
find("#copy").onclick = async () => {
  if (!explorer) return;
  const url = new URL(location.href);
  url.hash = explorer.link();
  const copied = await navigator.clipboard?.writeText(url.href).then(() => true, () => false);
  say(copied ? "Link copied" : "Copying was refused. The address bar has the link.");
  history.replaceState(null, "", url);
};
addEventListener("hashchange", () => (explorer?.go(location.hash), wake()));

// ------------------------------------------------------------------ status

let linked = 0;
let shownAt = 0;
let informed = false;
let [rode, stopped] = [false, false];

/** Fills in what the snapshot says, once it is there. */
function introduce() {
  if (!explorer || informed) return;
  const [places, sources] = [explorer.regions(), explorer.credits()] as [{ name: string; link: string }[], { text: string; url: string }[]];
  if (!places.length && !sources.length) return;
  informed = true;
  regions.replaceChildren(new Option("Places", "", true, true), ...places.map((p) => new Option(p.name, p.link)));
  regions.options[0].disabled = true;
  regions.hidden = !places.length;
  credits.replaceChildren("Map data: ", ...sources.flatMap(({ text, url }, i) => {
    const link = document.createElement(/^https:/.test(url) ? "a" : "span");
    link.textContent = text;
    if (link instanceof HTMLAnchorElement) [link.href, link.target, link.rel] = [url, "_blank", "noopener noreferrer"];
    return i ? [" · ", link] : [link];
  }), ". Reconstructed from open data, partly guessed. Not for navigation.");
  if (!location.hash && places.length) {
    explorer.go(places[0].link);
    wake();
  } else if (params.has("street")) {
    // From the flat map: down from the same view.
    params.delete("street");
    history.replaceState(null, "", `?${params}${location.hash}`.replace("explore=", "explore"));
    explorer.street();
    wake();
  }
}

function describe(now: number, always = false) {
  if (!explorer || (!always && now - shownAt < 150)) return;
  shownAt = now;
  introduce();
  const s = explorer.status();
  const [lat, lon, above, heading, speed] = explorer.whereabouts();
  const metres = (v: number) => (v < 1000 ? `${v.toFixed(v < 10 ? 1 : 0)} m` : `${(v / 1000).toFixed(1)} km`);
  where.textContent = `${lat.toFixed(5)}, ${lon.toFixed(5)} · ${metres(above)} up · ${Math.round(heading) % 360}°${s.riding ? ` · ${Math.round(speed * 3.6)} km/h` : ""}`;
  if (rode && !s.riding && !stopped) say("The street ends here");
  [rode, stopped] = [s.riding, false];
  find("#ride").textContent = s.riding ? "Stop" : "Ride";
  find("#ride").setAttribute("aria-pressed", String(s.riding));
  find("#street").setAttribute("aria-pressed", String(!s.riding && above < 5));
  find("#bird").setAttribute("aria-pressed", String(above > 300));
  // Nothing half-made: bare land would look like a broken map.
  root.classList.toggle("shown", s.shown);
  if (!s.shown && s.needed) {
    find("#veil p").textContent = `Loading the map… ${s.loaded} of ${s.needed} tiles`;
    [progress.max, progress.value] = [s.needed, s.loaded];
  }
  where.dataset.loading = s.loading && s.needed > s.loaded ? ` · loading ${s.loaded} of ${s.needed}` : "";
  absent.hidden = s.state !== "absent";
  root.classList.toggle("empty", !absent.hidden);
  if (!absent.hidden) say("");
  else if (s.state === "unavailable") say("The map can't be reached. Trying again…", true);
  else if (s.state === "incompatible") say("This map needs a newer page. Reload to update.", true);
  else if (s.outside) say("There is no map here yet. Pick one of the places.", true);
  else if (message.textContent && /^(The map|There is)/.test(message.textContent)) say("");
  root.classList.toggle("loading", s.loading);
  stage.dataset.tiles = s.tiles;
  // One heavy tile or the first frame after a pause shouldn't permanently
  // turn off the shadows. Give each step a second of motion to settle.
  if (!chosen && requested && !s.loading && s.high && s.pace > 30) {
    slowSince ||= now;
    if (now - slowSince > 1000) {
      if (sharp > 1) { sharp = Math.max(1, sharp * 0.75); size(); }
      else explorer.lowerQuality();
      slowSince = 0;
    }
  } else slowSince = 0;
  inspector?.show();
}

function remember() {
  clearTimeout(linked);
  linked = window.setTimeout(() => explorer && informed && !explorer.status().loading && history.replaceState(null, "", explorer.link()), 500);
}

function tick(now: number) {
  requested = 0;
  if (!explorer) return;
  if (explorer.lost()) return void open(explorer.link());
  flushGesture();
  const busy = explorer.frame(now);
  inspector?.label();
  if (busy) wake();
  else shownAt = 0;
  describe(now);
  if (!requested) stage.ariaBusy = "false";
  remember();
}

// A lost graphics device takes its canvas along, so each start gets a new one.
let bindings: Bindings;
async function open(link: string) {
  explorer?.free();
  explorer = undefined;
  canvas = document.createElement("canvas");
  canvas.setAttribute("aria-label", "Map. Drag to look around, W A S D to move.");
  stage.replaceChildren(canvas);
  size();
  explorer = await bindings.Explorer.open(canvas, storeUrl(params.get("maps"), location.href), link, chosen === "low", new Worker(new URL("./decoder.ts", import.meta.url), { type: "module" }), await pictures);
  explorer.setLight(light.value);
  if (chosen === "high") explorer.setQuality(true);
  if (explorer.status().software && !chosen) sharp = Math.min(sharp, 0.75);
  informed = false;
  size();
  if (inspecting) inspector = (await import("./inspect")).panel(root, () => explorer, wake);
  wake();
}

new ResizeObserver(() => (size(), wake())).observe(stage);
// The page can't draw while the tab was asleep.
addEventListener("focus", wake);
setInterval(() => /^(absent|unavailable)$/.test(explorer?.status().state) && wake(), 2000);
// A crash in WebAssembly reaches no promise.
addEventListener("error", (e) => explorer || say(`The map can't be shown: ${e.message}`, true));
if (inspecting) bindings = (await import("../../crates/map-explorer/pkg/inspector/map_explorer")) as unknown as Bindings;
else bindings = await import("../../crates/map-explorer/pkg/map_explorer");
await bindings.default(
  inspecting
    ? { module_or_path: (await import("../../crates/map-explorer/pkg/inspector/map_explorer_bg.wasm?url")).default }
    : { module_or_path: (await import("../../crates/map-explorer/pkg/map_explorer_bg.wasm?url")).default },
);
try {
  await open(location.hash);
} catch (error) {
  say(`The map can't be shown: ${error}`, true);
  throw error;
}
