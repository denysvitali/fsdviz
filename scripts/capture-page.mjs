// The entry point of the CLI's in-memory page. Only this browser has the
// File. Copy the scene synchronously, before WebGL discards its back buffer.
import { start } from "../src/car";
import { fileLoader } from "../src/viewer";
import { map } from "../src/mapHost";
import car from "../assets/models/car.glb?url";
import pedestrian from "../assets/models/pedestrian.glb?url";
import { Capture } from "../viewer/pkg/fsd_viewer.js";

const sleep = (ms) => new Promise((done) => setTimeout(done, ms));
const image = (canvas, type) => canvas.toDataURL("image/" + type, 0.95).split(",")[1];

window.openCapture = async ({ width, height, roadcam, view, driven, background, detail, night, hills, weather, offline, maps, links, crossings }) => {
  if (maps) Object.assign(globalThis, { __FSDVIZ_MAPS__: "/maps", __FSDVIZ_MAP__: map });
  globalThis.__FSDVIZ_MODEL__ = fileLoader({ Generic: car, walking_ped: pedestrian });
  await start();
  const canvas = (width, height) => Object.assign(document.createElement("canvas"), { width, height });
  const scene = canvas(width, height), overlay = canvas(width, height);
  document.body.append(scene, overlay);
  const live = await Capture.open(document.querySelector("input").files[0], scene, overlay, background, detail, night, offline);
  if (crossings !== undefined) live.crossings(new TextEncoder().encode(crossings));
  if (hills) live.hills();
  if (weather) live.weather(weather);
  if (view === "overview") live.overview(driven);
  const frame = canvas(width, height), ctx = frame.getContext("2d");
  const sample = canvas(64, 40).getContext("2d", { willReadFrequently: true });
  let last, previous = -Infinity;
  let pending = 0;
  // The map and camera use the display clock for easing, even on a stop.
  const realNow = performance.now.bind(performance);
  let display = 0;
  Performance.prototype.now = () => display;
  const fetch = window.fetch.bind(window);
  window.fetch = async (...args) => {
    pending++;
    try { return await fetch(...args); } finally { pending--; }
  };

  // Don't advance the feed while a slow tile fetch is pending. The renderer
  // itself collects the results and schedules the next tiles on each draw.
  async function settle() {
    const until = realNow() + 3000;
    do { await sleep(4); } while (pending && realNow() < until);
  }
  async function draw(present) {
    const until = realNow() + 120000;
    while (live.draw(display, present) === false) {
      if (realNow() > until) throw Error("Timed out loading traffic models, a surface scan or the map");
      await sleep(5);
    }
    if (present) {
      ctx.drawImage(scene, 0, 0, width, height);
      ctx.drawImage(overlay, 0, 0, width, height);
      if (driven) {
        // Keep the distinction visible even on a detached still or movie.
        ctx.save();
        const px = Math.min(26, Math.max(10, Math.round(Math.min(width, height) / 47)));
        const title = live.hasPath() ? "Replay · driven path" : "Replay · no path";
        ctx.font = "600 " + px + "px system-ui";
        ctx.fillStyle = "rgba(11, 21, 36, .76)";
        ctx.beginPath();
        ctx.roundRect(px, px, ctx.measureText(title).width + 1.6 * px, 2.15 * px, 1.1 * px);
        ctx.fill();
        ctx.fillStyle = "#f5faff";
        ctx.fillText(title, 1.8 * px, 2.42 * px);
        ctx.restore();
      }
    }
  }
  window.capture = async ({ time, png, video }) => {
    // Warm the rolling geometry, models and map before a discontinuous shot.
    // The synthetic display clock also lets a first frame at zero settle.
    // Sparse camera pictures still belong to a continuous drive. Skipping
    // a long stop between them can discard the accumulated street fit.
    const span = roadcam && Number.isFinite(previous) ? time - previous : Math.min(2.4, time - previous);
    const count = Math.ceil(span * 20 - 1e-9);
    for (let i = count - 1; i > 0; i--) {
      const t = time - span * i / count;
      await live.advance(Math.max(0, t));
      display = 3000 + t * 1000;
      await draw(false);
      await settle();
    }
    await live.advance(time);
    display = 3000 + time * 1000;
    await draw(true);
    const result = { map: live.mapState() };
    if (png) result.png = image(frame, "png");
    if (video) {
      result.jpeg = image(frame, "jpeg");
      sample.drawImage(frame, 0, 0, 64, 40);
      const pixels = sample.getImageData(0, 0, 64, 40).data;
      let change = 0;
      if (last) for (let i = 0; i < pixels.length; i++) change += Math.abs(pixels[i] - last[i]);
      last = pixels;
      result.change = change / (64 * 40 * 3);
    }
    if (links) result.location = Array.from(live.location(time));
    previous = time;
    await settle();
    return result;
  };
  return { duration: live.duration(), startNs: roadcam ? live.startNs() : undefined };
};
