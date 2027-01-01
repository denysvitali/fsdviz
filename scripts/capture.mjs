// Local, serverless capture of the AP view. Run pnpm run capture --help.
import { execFileSync, spawnSync } from "node:child_process";
import { existsSync, readFileSync, mkdtempSync, renameSync, rmSync, statSync, writeFileSync } from "node:fs";
import { extname, join } from "node:path";
import { fileURLToPath } from "node:url";
import pwCore from "playwright-core/lib/coreBundle";
import sharp from "sharp";
import { build } from "vite";
import { launch } from "./replay-page.mjs";
import { addChange, directory, help, mapFile, mapLinks, offset, parse, plan } from "./capture-plan.mjs";
import { reviewPage } from "./capture-review.mjs";
import { roadcam } from "./roadcam.mjs";
import { webm } from "./webm.mjs";

const root = fileURLToPath(new URL("../", import.meta.url));
const origin = "http://localhost";
const write = (path, data) => writeFileSync(path, data, { flag: "wx", mode: 0o600 });

async function bundle(video) {
  const tools = ["chromium-headless-shell", ...(video ? ["ffmpeg"] : [])];
  const missing = tools.filter((tool) => !existsSync(pwCore.registry.registry.findExecutable(tool).executablePath()));
  if (missing.length) execFileSync(process.execPath, ["node_modules/playwright/cli.js", "install", ...missing], { stdio: "inherit" });
  execFileSync(process.execPath, ["scripts/wasm.mjs", "--capture"], { stdio: "inherit" });
  const { output } = await build({
    configFile: false, publicDir: false, base: "./", logLevel: "warn",
    resolve: { alias: { "../viewer/pkg": join(root, "viewer/target/capture") } },
    worker: { format: "es" },
    build: {
      target: "es2022", write: false, assetsInlineLimit: 0, modulePreload: false,
      rollupOptions: { input: "scripts/capture-page.mjs", output: { entryFileNames: "capture.js" } },
    },
  });
  const assets = new Map([["/", {
    contentType: "text/html", body: '<!doctype html><style>body{margin:0}canvas{position:absolute;inset:0}</style><input type=file hidden><script type=module src="/capture.js"></script>',
  }]]);
  for (const file of output) {
    const contentType = { ".js": "text/javascript", ".wasm": "application/wasm" }[extname(file.fileName)] ?? "application/octet-stream";
    assets.set("/" + file.fileName, { contentType, body: file.type === "chunk" ? file.code : Buffer.from(file.source) });
  }
  return assets;
}

// Only explicit comparisons use the Go utility. Keep its coordinates and
// panorama URLs out of the terminal and of reviews without --links.
function streetView(out, shots, stills) {
  const targets = shots.filter((s) => !stills || s.file);
  const dir = mkdtempSync(join(out, ".tool-"));
  try {
    const tool = join(dir, process.platform === "win32" ? "streetview.exe" : "streetview");
    const build = ["build", "-o", tool, "scripts/streetview.go"];
    if (!spawnSync("go", ["version"]).error) execFileSync("go", build, { stdio: "inherit" });
    else execFileSync("mise", ["exec", "go@1", "--", "go", ...build], { stdio: "inherit" });
    for (const shot of targets) {
      const { time, location } = shot;
      if (!mapLinks(location) || !Number.isFinite(location[2])) {
        shot.camera = "No recent GPS fix or heading";
        continue;
      }
      const file = `street-${time}.jpg`;
      const result = spawnSync(tool, [
        "-at", location.slice(0, 2).join(","), "-heading", String(Math.round(location[2])),
        "-radius", "25", "-image", join(out, file),
      ], { encoding: "utf8" });
      if (result.status === 0) {
        const match = /Street View camera at (\S+),(\S+)/.exec(result.stderr);
        if (match) shot.cameraFix = match.slice(1).map(Number);
        // The first line is the utility's Google Maps link to the exact match.
        shot.pano = URL.parse(result.stdout.split("\n", 1)[0])?.searchParams.get("pano");
        shot.camera = match ? offset(location, shot.cameraFix) : "Unknown offset";
        shot.street = file;
      } else {
        shot.camera = result.stderr?.includes("no Street View panorama") ? "No panorama within 25 m" : "Camera unavailable";
      }
      console.log(`${time} s · ${shot.camera}`);
    }
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}

async function review(out, o, schedule, shots, jumps, points) {
  if (o.streetview) {
    try { streetView(out, shots, schedule.stills); }
    catch { console.warn("Could not build the Street View utility. Install Go or mise to enable comparisons."); }
  }
  const w = Math.min(o.width, 360), h = Math.round(o.height * w / o.width);
  const count = Math.min(16, shots.length);
  const cols = Math.ceil(Math.sqrt(count));
  const rows = Math.ceil(count / cols);
  const tiles = [];
  for (let i = 0; i < count; i++) {
    const { time, thumbnail } = shots[Math.round(i * (shots.length - 1) / Math.max(1, count - 1))];
    const left = (i % cols) * w, top = Math.floor(i / cols) * (h + 30);
    const title = `<svg xmlns="http://www.w3.org/2000/svg" width="${w}" height="30"><text x="10" y="21" fill="white" font-size="15" font-family="sans-serif">${time.toFixed(3)} s</text></svg>`;
    tiles.push({ input: thumbnail, left, top }, { input: Buffer.from(title), left, top: top + h });
  }
  const sheet = sharp({ create: { width: cols * w, height: rows * (h + 30), channels: 3, background: "#14181f" } });
  write(join(out, "sheet.jpg"), await sheet.composite(tiles).jpeg({ quality: 90 }).toBuffer());
  write(join(out, "index.html"), reviewPage(o, schedule, shots, jumps, points));
}

async function capture(o) {
  const { recording, video, width, height, fps, scenery } = o;
  if (!statSync(recording).isFile()) throw Error("Choose a local FSDLOG v2 file");
  process.umask(0o077);
  const out = directory(o.out);
  console.log(`Writing to ${out}`);
  if (scenery && o.background === "osm") console.log(`OpenFreeMap${o.hills ? " and Mapterhorn" : ""} can see the area.`);
  else if (scenery) console.log("Map providers can see the area. Use --offline to disable map requests.");
  else if (!o.offline) console.log("This detail level omits online scenery.");
  if (o.path === "driven") console.log("Replay overview with the driven path from subsequent local poses.");
  if (o.links) console.log("The review page will contain private GPS locations.");
  if (o.streetview) console.log("Street View comparisons send the sampled still positions to Google.");
  const assets = await bundle(video);
  const browser = await launch(true);
  let encoder;
  try {
    const page = await browser.newPage({ viewport: { width, height } });
    let failure, tiles = 0, vectors = 0;
    page.on("pageerror", (e) => { failure ??= e; });
    page.on("console", (line) => {
      if (/^wgpu error|Error while parsing WGSL|GPUValidationError|panicked at/.test(line.text())) failure ??= Error(line.text());
    });
    page.on("response", (r) => {
      if (r.ok() && r.url().startsWith("https://tiles.openfreemap.org/") && r.url().endsWith(".pbf")) vectors++;
      if (!r.url().startsWith(origin + "/") && r.ok() && r.headers()["content-type"]?.startsWith("image/")) tiles++;
    });
    // No listening socket, static file server or copy of the recording in a build.
    await page.route("**/*", (route) => {
      const url = new URL(route.request().url());
      if (url.origin !== origin) {
        const open = ["https://tiles.openfreemap.org", ...(o.hills ? ["https://tiles.mapterhorn.com"] : [])];
        const allowed = scenery && (o.background !== "osm" || open.includes(url.origin));
        return allowed ? route.continue() : route.abort();
      }
      if (o.maps && url.pathname.startsWith("/maps/")) {
        const body = mapFile(o.maps, url.pathname.slice(6));
        return route.fulfill(body ? { contentType: "application/octet-stream", body } : { status: 404 });
      }
      const asset = assets.get(url.pathname);
      return asset ? route.fulfill(asset) : route.abort();
    });
    await page.goto(origin);
    if (failure) throw failure;
    await page.setInputFiles("input", recording);
    const { duration, startNs } = await page.evaluate((opts) => window.openCapture(opts), {
      crossings: scenery && process.env.FSDVIZ_CROSSINGS ? readFileSync(process.env.FSDVIZ_CROSSINGS, "utf8") : undefined,
      width, height, roadcam: !!o.roadcam, view: o.view, driven: o.path === "driven", background: o.background, detail: o.detail, night: o.night, hills: !!o.hills, offline: !scenery, maps: !!o.maps, links: !!(o.links || o.streetview),
    });
    const photos = o.roadcam && roadcam(o.roadcam, out, startNs, duration);
    const schedule = plan(photos ? { ...o, at: [...photos.keys()] } : o, duration);
    console.log(`${duration.toFixed(3)} s recording · ${schedule.stills} PNGs · ${schedule.frames} video frames`);
    const partial = join(out, "clip.partial.webm");
    const shots = [], jumps = [], points = [];
    const missing = { none: [], late: [] }, list = (times) => times.slice(0, 6).map((t) => `${t.toFixed(2)} s`).join(", ") + (times.length > 6 ? ` and ${times.length - 6} more` : "");
    let frames = 0;
    let progress = performance.now();
    for (const step of schedule.steps()) {
      const result = await page.evaluate((step) => window.capture(step), step);
      if (failure) throw failure;
      const { time } = step;
      missing[result.map]?.push(time);
      const png = step.png && Buffer.from(result.png, "base64");
      const jpeg = step.video && Buffer.from(result.jpeg, "base64");
      if (jpeg) {
        if (o.links) points.push(result.location);
        encoder ??= webm(partial, fps);
        await encoder.write(jpeg);
        addChange(jumps, time, result.change, schedule.frames / fps);
        if (++frames === schedule.frames) {
          await encoder.finish();
          encoder = undefined;
          renameSync(partial, join(out, "clip.webm"));
        }
      }
      const file = png ? `frame-${time}.png` : null;
      if (png) write(join(out, file), png);
      if (step.review) {
        const thumbnail = await sharp(png || jpeg).resize({ width: Math.min(width, 360) }).jpeg({ quality: 92 }).toBuffer();
        shots.push({ time, file, snapshot: photos?.get(time), location: result.location, thumbnail });
      }
      if (png || performance.now() - progress > 10000) {
        console.log(`${time.toFixed(3)} s${file ? " · " + file : ""}${video ? " · " + frames + "/" + schedule.frames : ""}`);
        progress = performance.now();
      }
    }
    if (jumps.length) console.log("Largest changes at", jumps.map(({ time }) => time.toFixed(3) + " s").join(", "));
    if (o.maps && missing.none.length) console.warn(`No map around the car at ${list(missing.none)}. Those pictures show the old streets.`);
    if (o.maps && missing.late.length) console.warn(`The map took more than a minute at ${list(missing.late)}. Those pictures show the old streets.`);
    if (scenery && o.background === "osm" && !vectors) console.warn("No open map tiles received. Check GPS, coverage or the network.");
    if (scenery && ["hybrid", "satellite"].includes(o.background) && !tiles) console.warn("No aerial imagery received. Check GPS, coverage or the network.");
    await review(out, o, schedule, shots, jumps, points);
    console.log(`Review ${join(out, "index.html")}`);
  } finally {
    await encoder?.abort();
    await browser.close();
  }
}

const args = process.argv.slice(2);
if (args.includes("--help") || args.includes("-h")) console.log(help);
else {
  try { await capture(parse(args)); }
  catch (e) { console.error(e.message ?? e); process.exitCode = 1; }
}
