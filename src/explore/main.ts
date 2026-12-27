// The page around the map explorer (crates/map-explorer, docs/maps.md).
// `?explore` is for everyone, `?inspect` the same with the map's innards.
import type { Explorer } from "../../crates/map-explorer/pkg/map_explorer";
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
  <header class="bar"><h1></h1><a href="./">Replay</a></header>
  <nav class="bar modes" aria-label="View">
    <button data-mode="1" title="Drive along the roads (1)">Drive</button>
    <button data-mode="2" title="Walk (2)">Street</button>
    <button data-mode="3" title="Fly (3)">Fly</button>
    <button data-mode="4" title="From above (4)">Aerial</button>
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
    <p><a href="./">Watch the replay</a><a href="./?map">Open the street map</a></p>
  </section>
  <button id="forward" class="bar" aria-label="Move forward">▲</button>
  <details id="help" class="bar"><summary aria-label="Controls">?</summary>
    <dl class="touch"><dt>One finger</dt><dd>look around</dd><dt>Two fingers</dt><dd>move, pinch to come closer</dd>
    <dt>▲</dt><dd>go ahead</dd><dt>Double-tap</dt><dd>go there</dd></dl>
    <dl class="keys"><dt>Drag</dt><dd>look around</dd><dt>W A S D</dt><dd>move</dd><dt>Q E</dt><dd>down, up</dd><dt>Shift</dt><dd>faster</dd>
    <dt>Wheel</dt><dd>speed, or zoom from above</dd><dt>Double-click</dt><dd>go there</dd><dt>Space</dt><dd>stay at eye height, on or off</dd>
    <dt>R</dt><dd>level the view</dd><dt>1–4</dt><dd>drive, street, fly, aerial</dd></dl></details>
  <footer id="credits"></footer>`;
const find = <E extends HTMLElement>(selector: string) => root.querySelector<E>(selector)!;
find("h1").textContent = TITLE;
const [stage, message, where, credits] = ["#stage", "#message", "#where", "#credits"].map((s) => find(s));
const absent = find("#absent");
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
const typing = (e: Event) => e.target instanceof HTMLElement && !!e.target.closest("input,select,textarea");
addEventListener("keydown", (e) => {
  if (!explorer || typing(e) || e.ctrlKey || e.metaKey || e.altKey) return;
  const digit = /^Digit([1-4])$/.exec(e.code);
  if (digit) explorer.setMode(Number(digit[1]));
  else if (e.code === "Space") {
    if (e.target instanceof HTMLElement && e.target.closest("button,summary,a")) return;
    if (!e.repeat) explorer.follow();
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

const fingers = new Map<number, { x: number; y: number }>();
let pressed = { x: 0, y: 0, at: 0 };
let tapped = { x: 0, y: 0, at: 0 };
stage.addEventListener("pointerdown", (e) => {
  if (e.button) return;
  (document.activeElement as HTMLElement | null)?.blur();
  stage.setPointerCapture(e.pointerId);
  fingers.set(e.pointerId, { x: e.clientX, y: e.clientY });
  pressed = fingers.size === 1 ? { x: e.clientX, y: e.clientY, at: e.timeStamp } : { ...pressed, at: 0 };
});
stage.addEventListener("pointermove", (e) => {
  const from = fingers.get(e.pointerId);
  if (!from || !explorer) return;
  const [dx, dy] = [e.clientX - from.x, e.clientY - from.y];
  const other = [...fingers].find(([id]) => id !== e.pointerId)?.[1];
  if (other) {
    // Two fingers move the map and pinch. Each brings half.
    const spread = (p: { x: number; y: number }) => Math.max(20, Math.hypot(p.x - other.x, p.y - other.y));
    explorer.drag(-dx / 2 / stage.clientHeight, dy / 2 / stage.clientHeight);
    // Only the aerial view zooms. Elsewhere spreading them goes ahead.
    const closer = spread(from) / spread({ x: e.clientX, y: e.clientY });
    if (explorer.status().mode === 4) explorer.zoom(closer);
    else explorer.drag(0, -Math.log(closer));
  } else {
    // The world follows the finger: a drag over the height turns by the view.
    const turn = 1.05 / stage.clientHeight;
    explorer.look(-dx * turn, dy * turn);
  }
  fingers.set(e.pointerId, { x: e.clientX, y: e.clientY });
  wake();
});
const lift = (e: PointerEvent) => {
  if (!fingers.delete(e.pointerId) || e.type !== "pointerup") return;
  const still = (p: typeof pressed, ms: number) => e.timeStamp - p.at < ms && Math.hypot(e.clientX - p.x, e.clientY - p.y) < 12;
  if (!still(pressed, 350)) return;
  if (still(tapped, 420)) {
    tapped.at = 0;
    if (!explorer?.approach(...point(e))) say("Nothing to stand on there");
  } else {
    tapped = { x: e.clientX, y: e.clientY, at: e.timeStamp };
    inspector?.pick(...point(e));
  }
  wake();
};
for (const type of ["pointerup", "pointercancel"] as const) stage.addEventListener(type, lift);
stage.addEventListener("wheel", (e) => {
  e.preventDefault();
  explorer?.zoom(Math.exp(Math.max(-120, Math.min(120, e.deltaY * (e.deltaMode ? 30 : 1))) * 0.0016));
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

for (const button of root.querySelectorAll<HTMLElement>("[data-mode]"))
  button.onclick = () => (explorer?.setMode(Number(button.dataset.mode)), button.blur(), wake());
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

/** Fills in what the snapshot says, once it is there. */
function introduce() {
  if (!explorer || informed) return;
  const [places, sources] = [explorer.regions(), explorer.credits()] as [{ name: string; link: string; heading: number }[], { text: string; url: string }[]];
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
    // The third number is a height, which only the ground knows.
    explorer.go(places[0].link);
    explorer.look((places[0].heading * Math.PI) / 180, 0);
    wake();
  }
}

function describe(now: number) {
  if (!explorer || now - shownAt < 150) return;
  shownAt = now;
  introduce();
  const s = explorer.status();
  const [lat, lon, above, heading, speed] = explorer.whereabouts();
  const metres = (v: number) => (v < 1000 ? `${v.toFixed(v < 10 ? 1 : 0)} m` : `${(v / 1000).toFixed(1)} km`);
  where.textContent = `${lat.toFixed(5)}, ${lon.toFixed(5)} · ${metres(above)} up · ${Math.round(heading) % 360}° · ${speed < 30 ? `${speed.toFixed(1)} m/s` : `${metres(speed)}/s`}${s.follow ? "" : " · free height"}`;
  for (const button of root.querySelectorAll<HTMLElement>("[data-mode]")) button.setAttribute("aria-pressed", String(Number(button.dataset.mode) === s.mode));
  absent.hidden = s.state !== "absent";
  root.classList.toggle("empty", !absent.hidden);
  if (!absent.hidden) say("");
  else if (s.state === "unavailable") say("The map can't be reached. Trying again…", true);
  else if (s.state === "incompatible") say("This map needs a newer page. Reload to update.", true);
  else if (s.state === "loading") say("Loading the map…", true);
  else if (s.outside) say("There is no map here yet. Pick one of the places.", true);
  else if (message.textContent && /^(Loading|The map|There is)/.test(message.textContent)) say("");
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
say("Loading the map…", true);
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
