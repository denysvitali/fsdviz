import * as T from "three";
import { link } from "./catalog";
import { coverage, covers, explorerLink } from "../../explore/coverage";
import { panorama, dragView } from "./controls";
import { loadScene } from "./scene";
import { toTile } from "../riva";
import "../explore.css";
import "./view.css";

document.title = "Riva Vincenzo Vela · FSD Replay";
const root = document.getElementById("root")!;
root.innerHTML = `
  <canvas id="streetview" aria-label="Lugano waterfront. Drag to look around. W and S move."></canvas>
  <div id="status" class="glass" role="status">Loading Riva Vincenzo Vela…</div>
  <nav class="places glass"><a href="?map" title="Back to map">← Map</a><strong>Riva Vincenzo Vela</strong></nav>
  <a class="glass" id="more-roads">Explore roads →</a>
  <div class="glass actions"><button id="turn" title="Look the other way">↻ 180°</button><a id="explorer" title="The same place on the new map, up to a bird's eye view" hidden>New map</a></div>
  <div class="glass ride">
    <button id="play">Ride</button>
    <input type="range" step="0.1" aria-label="Position on the waterfront">
    <button id="reset">Ahead</button>
  </div>
  <a id="compare" class="glass" target="_blank" rel="noopener noreferrer">Google Street View ↗</a>
  <div id="credit">© swisstopo · Mapterhorn · MU Cantone Ticino · UST, Registro federale degli edifici e delle abitazioni · OpenStreetMap contributors</div>`;
const canvas = document.querySelector("canvas")!;
const renderer = new T.WebGLRenderer({ canvas, antialias: true });
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = T.PCFShadowMap;
renderer.toneMapping = T.NeutralToneMapping;
renderer.setPixelRatio(Math.min(1.6, devicePixelRatio));
const camera = new T.PerspectiveCamera(62, 1, 0.08, 8000);
const scene = new T.Scene();
const slider = document.querySelector("input")!;
const compare = document.getElementById("compare") as HTMLAnchorElement;
const play = document.getElementById("play")!;
const status = document.getElementById("status")!;
const keys = new Set<string>();
let yaw = 0,
  pitch = -0.035,
  riding = false,
  last = 0,
  moved = 0,
  frame = 0;
const explorer = document.getElementById("explorer") as HTMLAnchorElement;
let published = new Set<string>();
void coverage().then((units) => ((published = units), request()));
const more = document.getElementById("more-roads") as HTMLAnchorElement;
function continueOnRoads() {
  // Continue along the nearest published road when the survey runs out.
  const destination = new URL(more.href);
  if (riding) destination.searchParams.set("ride", "");
  location.assign(destination);
}
const { route, update, populate } = await loadScene(scene);
slider.min = "8";
slider.max = String(route.length - 2);
slider.value = String(Number(location.hash.slice(1)) || 181);
status.hidden = true;
function draw(time: number) {
  frame = 0;
  const dt = Math.min(0.1, (time - last) / 1000);
  last = time;
  const axis = (a: string, b: string) => Number(keys.has(a)) - Number(keys.has(b));
  const speed = axis("w", "s") * 7 + (riding ? 5 : 0);
  const movement = Number(slider.value) + dt * speed;
  if (speed) slider.value = String(movement);
  yaw += axis("a", "d") * dt;
  const f = Number(slider.value),
    i = Math.floor(f);
  const [x, y, z, nx, nz] = route[i].map((v, k) => T.MathUtils.lerp(v, route[i + 1][k], f - i));
  // The compiled camera path already follows the through lane.
  camera.position.set(x, y + 2.35, z);
  camera.rotation.set(pitch, Math.atan2(-nz, nx) + yaw, 0, "YXZ");
  const [u, v] = toTile(camera.position.x, camera.position.z);
  const lng = (u / 65536) * 360 - 180;
  const lat = (Math.atan(Math.sinh(Math.PI * (1 - (2 * v) / 65536))) * 180) / Math.PI;
  const bearing = Math.round((-camera.rotation.y * 180) / Math.PI + 360) % 360;
  more.href = link("lugano", { lat, lon: lng }, bearing);
  explorer.hidden = !covers(published, lat, lng);
  explorer.href = explorerLink({ lat, lon: lng, heading: bearing });
  compare.href = panorama({ lat, lon: lng }, camera);
  if (movement > Number(slider.max) || movement < Number(slider.min)) return continueOnRoads();
  // Traffic and waves stand still while the view does, like in a photo.
  if (riding || keys.size) moved += dt;
  update(camera, f, moved);
  renderer.render(scene, camera);
  if (riding || keys.size) request();
}
function request() {
  if (!frame) frame = requestAnimationFrame(draw);
}
function ride(active: boolean) {
  riding = active;
  play.textContent = active ? "Pause" : "Ride";
  request();
}
function resize() {
  // CSS sizes the canvas. A pixel size here would widen the page on phones, and innerWidth with it.
  const { clientWidth, clientHeight } = canvas;
  renderer.setSize(clientWidth, clientHeight, false);
  camera.aspect = clientWidth / clientHeight;
  camera.updateProjectionMatrix();
  request();
}
slider.oninput = () => ride(false);
slider.onchange = () => history.replaceState(null, "", "#" + slider.value);
play.onclick = () => {
  if (slider.value === slider.max) {
    ride(true);
    return continueOnRoads();
  }
  ride(!riding);
};
document.getElementById("turn")!.onclick = () => {
  yaw += Math.PI;
  request();
};
document.getElementById("reset")!.onclick = () => {
  yaw = 0;
  pitch = -0.035;
  request();
};
dragView(canvas, (dx, dy) => {
  yaw += dx;
  pitch = T.MathUtils.clamp(pitch + dy, -1.3, 1.3);
  request();
});
canvas.onwheel = (e) => {
  const next = Number(slider.value) - e.deltaY * 0.035;
  if (next > Number(slider.max) || next < Number(slider.min)) return continueOnRoads();
  slider.value = String(next);
  ride(false);
};
window.onkeydown = (e) => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  const key = e.key.toLowerCase();
  if (key === "escape") ride(false);
  if (["w", "a", "s", "d"].includes(key)) {
    keys.add(key);
    ride(false);
  }
};
window.onkeyup = (e) => keys.delete(e.key.toLowerCase());
window.onblur = () => {
  keys.clear();
  ride(false);
};
window.onresize = resize;
resize();
populate().then(request, (error) => console.warn("Street without traffic", error));
