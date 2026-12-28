// The page around the map explorer (crates/map-explorer, docs/maps.md).
// `?explore` is for everyone, `?inspect` the same with the map's innards.
import type { Explorer } from "../../crates/map-explorer/pkg/map_explorer";
import { flatLink, toFlat } from "./coverage";
import { storeUrl } from "./store";
import leaves from "../../assets/landscape/leaves.webp?url";
import bark from "../../assets/landscape/bark.webp?url";
import rooms from "../../assets/landscape/facades.webp?url";
import turf from "../../assets/landscape/turf.webp?url";
import sky from "../../assets/landscape/hills.webp?url";
import "./explore.css";

type Bindings = typeof import("../../crates/map-explorer/pkg/map_explorer");
/** In the order of PICTURES in crates/map-render. */
const pictures = Promise.all([leaves, bark, "./riva/asphalt.webp", rooms, turf, sky].map(async (url) => {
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
  <button id="forward" class="bar" aria-label="Move forward">▲</button>
  <details id="help" class="bar"><summary aria-label="Controls">?</summary>
    <dl class="touch"><dt>Pinch</dt><dd>zoom out past the rooftops to the aerial map, or in to the street</dd>
    <dt>One finger</dt><dd>look around</dd><dt>Two fingers</dt><dd>above the roofs: move and turn the map</dd>
    <dt>▲</dt><dd>go ahead</dd><dt>Double-tap</dt><dd>a step closer</dd></dl>
    <dl class="keys"><dt>Wheel, pinch</dt><dd>zoom out past the rooftops to the aerial map, or in to the street</dd><dt>Drag</dt><dd>look around</dd>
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

const wake = () => (requested ||= requestAnimationFrame(tick));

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

type Point = { x: number; y: number };
const fingers = new Map<number, Point>();
let pressed = { x: 0, y: 0, at: 0 };
let tapped = { x: 0, y: 0, at: 0 };
/** After a pinch the finger that stays doesn't turn the view. */
let pinched = false;
/** Radians the fingers must turn before the map does. */
const TWIST = 0.14;
let twisted = 0;

// Only a zoom gesture can leave Explore, never a high starting position,
// a ride or a keyboard move. Allow for the camera easing after the gesture.
let zoomingOutUntil = 0;
function zoomDirection(out: boolean) {
  zoomingOutUntil = out && !inspecting ? performance.now() + 1000 : 0;
}

stage.addEventListener("contextmenu", (e) => e.preventDefault());
stage.addEventListener("pointerdown", (e) => {
  if (e.button && e.button !== 2) return;
  (document.activeElement as HTMLElement | null)?.blur();
  stage.setPointerCapture(e.pointerId);
  fingers.set(e.pointerId, { x: e.clientX, y: e.clientY });
  pressed = fingers.size === 1 ? { x: e.clientX, y: e.clientY, at: e.timeStamp } : { ...pressed, at: 0 };
  pinched = fingers.size > 1 || e.button === 2;
  twisted = 0;
  explorer?.grab();
  wake();
});
/** What two points of the page do to the map: middle, spread and angle. */
function pair([a, b]: Point[]) {
  const [x, y] = point({ clientX: (a.x + b.x) / 2, clientY: (a.y + b.y) / 2 });
  return { x, y, spread: Math.max(24, Math.hypot(a.x - b.x, a.y - b.y)), angle: Math.atan2(a.y - b.y, a.x - b.x) };
}
stage.addEventListener("pointermove", (e) => {
  const from = fingers.get(e.pointerId);
  if (!from || !explorer) return;
  const to = { x: e.clientX, y: e.clientY };
  if (fingers.size > 1) {
    const before = pair([...fingers.values()]);
    fingers.set(e.pointerId, to);
    if (![...fingers.keys()].slice(0, 2).includes(e.pointerId)) return;
    const after = pair([...fingers.values()]);
    const turn = Math.atan2(Math.sin(after.angle - before.angle), Math.cos(after.angle - before.angle));
    // Fingers never pinch quite straight.
    const free = Math.abs(twisted) > TWIST;
    if (!free) twisted += turn;
    zoomDirection(after.spread < before.spread);
    explorer.pinch(before.x, before.y, after.x, after.y, after.spread / before.spread, free ? turn : 0);
  } else if (e.buttons & 2) {
    const [a, b] = [point({ clientX: from.x, clientY: from.y }), point(e)];
    explorer.pinch(...a, ...b, 1, 0);
  } else if (!pinched) {
    // The world follows the finger: a drag over the height turns by the view.
    const turn = 1.05 / stage.clientHeight;
    explorer.look(-(to.x - from.x) * turn, (to.y - from.y) * turn);
  }
  fingers.set(e.pointerId, to);
  wake();
});
const lift = (e: PointerEvent) => {
  if (!fingers.delete(e.pointerId)) return;
  // The second last ends a pinch.
  if (fingers.size === (pinched && e.pointerType === "touch" ? 1 : 0)) explorer?.release();
  wake();
  if (e.type !== "pointerup" || e.button) return;
  const still = (p: typeof pressed, ms: number) => e.timeStamp - p.at < ms && Math.hypot(e.clientX - p.x, e.clientY - p.y) < 12;
  if (!still(pressed, 350)) return;
  if (still(tapped, 420)) {
    tapped.at = 0;
    if (!explorer?.approach(...point(e))) say("Nothing to stand on there");
  } else {
    tapped = { x: e.clientX, y: e.clientY, at: e.timeStamp };
    inspector?.pick(...point(e));
  }
};
for (const type of ["pointerup", "pointercancel"] as const) stage.addEventListener(type, lift);
stage.addEventListener("wheel", (e) => {
  e.preventDefault();
  if (fingers.size) return;
  // A trackpad's pinch comes as a wheel with Ctrl, in small steps.
  const turn = Math.max(-120, Math.min(120, e.deltaY * (e.deltaMode ? 30 : 1)));
  zoomDirection(turn > 0);
  explorer?.wheel(...point(e), turn * (e.ctrlKey ? 0.01 : 0.0022));
  wake();
}, { passive: false });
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
  if (s.shown && above >= 2500 && now < zoomingOutUntil) {
    zoomingOutUntil = 0;
    const pitch = Number(explorer.link().split(",")[4]);
    location.replace(flatLink(toFlat({ lat, lon, above, heading, pitch }, stage.clientHeight)));
  }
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
  // Slow while everything is there: fewer pixels first, then no shadows.
  if (!chosen && !s.loading && s.pace > 30) {
    if (sharp > 1) { sharp = Math.max(1, sharp * 0.75); size(); }
    else if (s.high) explorer.setQuality(false);
  }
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
  const busy = explorer.frame(now);
  inspector?.label();
  if (busy) wake();
  else shownAt = 0;
  describe(now);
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
