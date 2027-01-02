import { existsSync, lstatSync, mkdirSync, mkdtempSync, readdirSync, readFileSync, realpathSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve, sep } from "node:path";
import { fileURLToPath } from "node:url";
import { parseArgs } from "node:util";

export const help = `pnpm run capture <recording> [options]

Without --at or --video, capture nine frames across an FSDLOG v2 file.
  --at 5,12.75       PNGs at these seconds (can repeat --at)
  --video 10:20      WebM for [10, 20) seconds, or "all" for the whole drive
  --fps 10           Video frames per second, 1 to 60
  --size 714x1080    Even dimensions from 200 to 4096, up to 2,304,000 pixels
  --view camera      car (default) or overview for a higher view of turns
  --path style       forecast (default) or driven for the actual path in overview
  --background mode  satellite (default), map (default with --maps), hybrid or osm (open vector tiles only)
  --detail level     full (default), compact, unshadowed or fast
  --weather kind     sun, rain or snow (default: what the recording's host told)
  --hills            Raise the ground beside the road (terrain tiles from Mapterhorn)
  --day, --night     Force a theme (default: estimate from GPS and clock)
  --offline          Disable all map requests
  --maps directory   Draw the map of a local store (docs/map.md), also with --offline. Waits for it
  --links            Include GPS-based Street View and satellite links in index.html
  --roadcam file     Pair each RoadSnapshots MP4 frame by UTC (offline, requires ffmpeg)
  --streetview       Send still positions to Google for side-by-side camera views
  --out directory    Empty directory outside this checkout (default: private temp folder)

Example
  pnpm run capture public/examples/zurich.fsdv2 --at 30,32 --video 29:34 --offline

Map providers see the area unless --offline is set. Keep exports private.`;

/** Check the real destination before creating anything, even with a custom TMPDIR. */
export function directory(out) {
  const root = realpathSync(fileURLToPath(new URL("../", import.meta.url))) + sep;
  const path = resolve(out ?? tmpdir());
  let parent = path;
  while (!existsSync(parent)) parent = dirname(parent);
  if ((realpathSync(parent) + sep).startsWith(root))
    throw Error("Choose an output directory outside the public checkout");
  if (!out) return mkdtempSync(join(path, "fsdviz-"));
  mkdirSync(path, { recursive: true, mode: 0o700 });
  if (readdirSync(path).length) throw Error("Choose a new or empty output directory");
  return path;
}

/** A file of a local map store by its address below `/maps/`, else undefined. */
export function mapFile(root, path) {
  if (!/^(channels\/[a-z0-9-]+\.pb|snapshots\/[0-9a-f]{20}\.pb|objects\/[0-9a-f]{2}\/[0-9a-f]{64})$/.test(path)) return;
  const parts = path.split("/");
  for (let i = 1; i <= parts.length; i++) {
    const at = lstatSync(join(root, ...parts.slice(0, i)), { throwIfNoEntry: false });
    if (!at || (i < parts.length ? !at.isDirectory() : !at.isFile())) return;
  }
  return readFileSync(join(root, path));
}

function seconds(value) {
  if (!/^\d+(?:\.\d{1,9})?$/.test(value) || !Number.isFinite(Number(value))) throw Error("Use non-negative seconds, e.g. 12.75");
  return Number(value);
}

export function parse(args) {
  const { values, positionals } = parseArgs({ args, allowPositionals: true, options: {
    at: { type: "string", multiple: true }, video: { type: "string" },
    fps: { type: "string", default: "10" }, size: { type: "string", default: "714x1080" },
    view: { type: "string" }, path: { type: "string", default: "forecast" },
    background: { type: "string" }, out: { type: "string" },
    detail: { type: "string", default: "full" },
    offline: { type: "boolean" }, night: { type: "boolean" }, day: { type: "boolean" }, links: { type: "boolean" },
    roadcam: { type: "string" }, streetview: { type: "boolean" }, hills: { type: "boolean" }, weather: { type: "string" }, maps: { type: "string" },
  } });
  if (positionals.length !== 1) throw Error(help);
  const at = [...new Set(values.at?.flatMap((s) => s.split(",").map(seconds)))].sort((a, b) => a - b);
  let video;
  if (values.video === "all") video = [0, Infinity];
  else if (values.video != null) {
    video = values.video.split(":").map(seconds);
    if (video.length !== 2 || video[0] >= video[1]) throw Error("Use --video START:END with END after START, or --video all");
  }
  const fps = Number(values.fps);
  if (!Number.isInteger(fps) || fps < 1 || fps > 60) throw Error("Use an integer --fps from 1 to 60");
  const [width, height] = values.size.split("x").map(Number);
  if (!/^\d+x\d+$/.test(values.size) || ![width, height].every((n) => n >= 200 && n <= 4096 && n % 2 === 0) || width * height > 2304000)
    throw Error("Use even dimensions from 200 to 4096 with at most 2,304,000 pixels, e.g. --size 714x1080");
  values.background ??= values.maps != null || values.roadcam != null ? "map" : "satellite";
  if (!["satellite", "map", "hybrid", "osm"].includes(values.background)) throw Error("Choose --background satellite, map, hybrid or osm");
  if (!["forecast", "driven"].includes(values.path)) throw Error("Choose --path forecast or driven");
  values.view ??= values.path === "driven" ? "overview" : "car";
  if (values.view === "car" && values.path === "driven") throw Error("The driven path is for replay. Use --view overview or omit --view.");
  if (!["car", "overview"].includes(values.view)) throw Error("Choose --view car or overview");
  if (values.weather && !["sun", "rain", "snow"].includes(values.weather)) throw Error("Choose --weather sun, rain or snow");
  if (!["full", "compact", "unshadowed", "fast"].includes(values.detail)) throw Error("Choose --detail full, compact, unshadowed or fast");
  if (values.night && values.day) throw Error("Choose one of --day and --night");
  if (values.roadcam != null) {
    if (!values.roadcam || values.streetview) throw Error("Use --roadcam with an MP4 instead of --streetview");
    values.offline = true;
  }
  if (values.streetview && values.offline) throw Error("--streetview needs network access. Remove --offline or use --links instead.");
  if (values.maps != null && values.background === "satellite") throw Error("--maps needs --background map, hybrid or osm");
  if (values.maps != null && !existsSync(join(values.maps, "channels"))) throw Error("Use --maps with a map store, a directory with channels in it");
  if (values.out === "") throw Error("Use --out with a directory");
  const night = values.day ? false : values.night;
  // Match LiveDetail::scenery. Only an explicit --offline also rules out
  // requesting separate Street View comparisons.
  const scenery = !values.offline && values.detail !== "fast" && !(values.detail === "unshadowed" && values.background === "satellite");
  return { ...values, recording: positionals[0], at, video, fps, width, height, night, scenery };
}

// Merge the stills and video in time order. Step from the origin for each
// frame to avoid accumulating floating-point error in a long movie.
export function plan({ at, video, fps }, duration, snapshots) {
  if (snapshots) at = [...new Set([...at, ...snapshots])].sort((a, b) => a - b);
  if (!at.length && !video)
    at = [...new Set(Array.from({ length: 9 }, (_, i) => Math.floor((i + 0.5) * duration * 1000 / 9) / 1000))];
  const limit = Number(duration.toFixed(9));
  const [start, to] = video ?? [0, 0];
  const end = to === Infinity ? limit : to;
  if (end > limit || at.some((t) => t > limit)) throw Error(`Requested time exceeds the ${limit} s recording`);
  const frames = video ? Math.ceil((end - start) * fps - 1e-9) : 0;
  if (video && frames < 1) throw Error("The video interval is empty");
  const count = Math.min(12, frames);
  const cells = new Set(Array.from({ length: count }, (_, i) => Math.round(i * (frames - 1) / Math.max(1, count - 1))));
  function* steps() {
    let i = 0, j = 0;
    while (i < frames || j < at.length) {
      // FSDLOG timestamps have nanosecond precision. A shot at 0.3 must
      // coincide with a video tick at 0.1 + 2/10, down to the file name.
      const t = i < frames ? Number((start + i / fps).toFixed(9)) : Infinity;
      const time = Math.min(t, at[j] ?? Infinity);
      const video = t === time, png = at[j] === time;
      yield { time, video, png, review: png || cells.has(i) };
      if (video) i++;
      if (png) j++;
    }
  }
  return { start, frames, stills: at.length, steps };
}

// A camera move or a tile popping in can dominate several adjacent frames.
// Leave room in the shortlist for other parts of the drive.
export function addChange(jumps, time, change, duration) {
  if (!(change > 0)) return;
  const spacing = Math.min(5, duration / 10);
  const near = (jump) => Math.abs(jump.time - time) < spacing;
  if (jumps.some((j) => near(j) && j.change >= change)) return;
  for (let i = jumps.length - 1; i >= 0; i--) if (near(jumps[i])) jumps.splice(i, 1);
  jumps.push({ time, change });
  jumps.sort((a, b) => b.change - a.change);
  if (jumps.length > 5) jumps.pop();
}

// Metres in the requested camera frame. A panorama on a side street
// may be closer to the fix than the next one on this carriageway.
export function offset([lat, lon, heading], [cameraLat, cameraLon]) {
  const rad = Math.PI / 180, metres = rad * 6371000;
  const north = (cameraLat - lat) * metres;
  const east = ((cameraLon - lon + 540) % 360 - 180) * metres * Math.cos(lat * rad);
  const c = Math.cos(heading * rad), s = Math.sin(heading * rad);
  const forward = Math.round(north * c + east * s);
  const right = Math.round(east * c - north * s);
  const parts = [];
  if (forward) parts.push(Math.abs(forward) + (forward > 0 ? " m ahead" : " m behind"));
  if (right) parts.push(Math.abs(right) + (right > 0 ? " m right" : " m left"));
  return parts.join(", ") || "within 1 m";
}

export function mapLinks([lat, lon, heading] = [], { cameraFix, pano, compare = true } = {}) {
  if (!Number.isFinite(lat) || !Number.isFinite(lon) || Math.abs(lat) > 90 || Math.abs(lon) > 180 || (lat === 0 && lon === 0)) return "";
  const point = [lat, lon].map((v) => v.toFixed(7)).join(",");
  const link = (label, params) => {
    const query = new URLSearchParams({ api: "1", ...params }).toString().replaceAll("&", "&amp;");
    return `<a href="https://www.google.com/maps/@?${query}" target="_blank" rel="noreferrer">${label}</a>`;
  };
  const street = { map_action: "pano", viewpoint: point };
  if (pano) street.pano = pano;
  if (Number.isFinite(heading)) street.heading = heading.toFixed(1);
  const fix = point + (Number.isFinite(heading) ? "," + heading.toFixed(2) : "");
  const camera = cameraFix?.length === 2 && cameraFix.every(Number.isFinite)
    ? ` data-camera="${cameraFix.map((v) => v.toFixed(7)).join(",")}"` : "";
  const links = link("Street View", street) + " · " + link("Satellite", { map_action: "map", center: point, zoom: 19, basemap: "satellite" });
  return !compare ? links : links + ` <button type="button" data-point="${fix}"${camera} title="Load imagery from Esri for this frame">Compare satellite</button>`;
}
