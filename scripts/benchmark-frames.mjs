// Main-thread cost or WebGL frame intervals during Car mode playback.
//
//   node scripts/benchmark-frames.mjs http://localhost:4173/ drive.fsdv2 [--hybrid] [--fast] [--layers=Label,…] [--realtime|--hz=N] [--thread-time] [--load-memory] [--idle=N] [--zoom=N] [--wooded] [--tiles=DIR] [--stages] [--profile] [--json] [--max-p95=MS] [--max=MS] [--min-fps=N] [--max-mb=N] [start] [seconds]
//
// Virtual playback advances one refresh at a time (default 60 Hz) and
// counts WebGL calls without running the draws. --realtime leaves WebGL
// intact and measures the interval between frames that issued draws.
// --thread-time uses Chromium's thread clock during virtual playback.
// --load-memory samples the renderer's resident memory during file open.
// --idle=N measures N extra seconds paused before starting playback.
// --layers ticks extra Layers checkboxes by label, "-Label" unticks one.
// --max-p95 and --max fail the run above a limit, --min-fps when the slowest
// second falls below one, --max-mb when the page's memory peaks above one.
// --zoom scrolls the camera out N wheel steps.
// --wooded plants a made-up wood over the whole map, between houses and roads.
// --tiles answers map requests from a folder, which it fills on the way: runs
// that share one load the same map at the same speed.
// --stages adds the time in each layer and part of the renderer.
// --json prints one JSON object, stages included, for benchmark-compare.mjs.
// --profile adds the costliest functions, by name
// in a build without wasm-opt (docs/performance.md).
import { execFile, execFileSync } from "node:child_process";
import { createHash } from "node:crypto";
import { existsSync, mkdirSync, readFileSync, renameSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { promisify } from "node:util";
import { deflateSync } from "node:zlib";
import pwCore from "playwright-core/lib/coreBundle";
import { chromium } from "playwright";
import { watchModels, zoom } from "./replay-page.mjs";

const args = process.argv.slice(2);
const limit = (name) => {
  const text = args.find((a) => a.startsWith(`--${name}=`))?.split("=")[1];
  if (text != null && !(Number(text) > 0)) throw Error(`--${name} needs a positive number`);
  return text == null ? Infinity : Number(text);
};
const [maxP95, max, maxMB] = [limit("max-p95"), limit("max"), limit("max-mb")];
const minFps = args.some((a) => a.startsWith("--min-fps")) ? limit("min-fps") : 0;
const extra = args.find((a) => a.startsWith("--layers="))?.slice(9).split(",") ?? [];
const realtime = args.includes("--realtime");
const threadTime = args.includes("--thread-time");
const stages = args.includes("--stages");
const idleSeconds = Number(args.find((a) => a.startsWith("--idle="))?.slice(7) ?? (args.includes("--idle") ? 5 : 0));
if (!Number.isInteger(idleSeconds) || idleSeconds < 0 || idleSeconds > 120) throw Error("Use --idle=0..120");
const json = args.includes("--json");
const steps = Number(args.find((a) => a.startsWith("--zoom="))?.slice(7) ?? 0);
if (!Number.isInteger(steps)) throw Error("--zoom needs a whole number of wheel steps");
const tiles = args.find((a) => a.startsWith("--tiles="))?.slice(8);
if (threadTime && realtime) throw Error("--thread-time requires virtual playback");
const hz = Number(args.find((a) => a.startsWith("--hz="))?.slice(5) ?? 60);
if (!Number.isInteger(hz) || hz < 1 || hz > 240 || (realtime && args.some((a) => a.startsWith("--hz="))))
  throw Error("Use --realtime or --hz=1..240");
const [url, recording, start = 30, seconds = 12] = args.filter((a) => !a.startsWith("--")).map((a, i) => (i < 2 ? a : Number(a)));
if (!url || !recording || !(start >= 0) || !(seconds > 0 && seconds <= 120))
  throw Error("Expected http://localhost:4173/ recording.fsdv2 [--hybrid] [--fast] [--layers=Label,…] [--realtime|--hz=N] [--thread-time] [--load-memory] [--idle=N] [--zoom=N] [--wooded] [--tiles=DIR] [--stages] [--profile] [--json] [--max-p95=MS] [--max=MS] [--min-fps=N] [--max-mb=N] [start] [seconds up to 120]");
const executablePath = pwCore.registry.registry.findExecutable("chromium-headless-shell").executablePath();
const env = { ...process.env };
if (process.platform === "linux") {
  const libs = new URL("./browser-libs.sh", import.meta.url).pathname;
  env.LD_LIBRARY_PATH = execFileSync("bash", [libs, executablePath], { stdio: ["ignore", "pipe", "inherit"], encoding: "utf8" }).trim().split("\n").pop();
}
// CPU and resident memory of the page ("renderer", with its workers) and of
// the GPU process, by default twice a second until the returned function is called.
const sampleUsage = async (browser, intervalMs = 500) => {
  const cdp = await browser.newBrowserCDPSession();
  const samples = [];
  const take = async () => {
    const { processInfo } = await cdp.send("SystemInfo.getProcessInfo");
    const at = performance.now();
    const { stdout } = await promisify(execFile)("ps", ["-o", "pid=,rss=", "-p", processInfo.map(({ id }) => id).join()]);
    const rss = new Map(stdout.trim().split("\n").map((line) => line.trim().split(/\s+/).map(Number)));
    const sum = (type, value) => processInfo.filter((p) => p.type === type).reduce((n, p) => n + value(p), 0);
    samples.push({ at, ...Object.fromEntries(["renderer", "GPU"].map((type) =>
      [type, { cpu: sum(type, (p) => p.cpuTime), mb: sum(type, (p) => rss.get(p.id) ?? 0) / 1024 }])) });
  };
  await take();
  let running = true;
  const loop = (async () => {
    while (running) {
      await new Promise((done) => setTimeout(done, intervalMs));
      await take();
    }
  })();
  // Reported by the final await. A failure must not end the process first.
  loop.catch(() => {});
  return async () => {
    running = false;
    await loop;
    const [first, last] = [samples[0], samples.at(-1)];
    const memory = (type) => ({
      startMB: Math.round(first[type].mb), endMB: Math.round(last[type].mb),
      peakMB: Math.round(Math.max(...samples.map((s) => s[type].mb))),
    });
    // Software rendering stretches virtual playback, so CPU counts against the
    // time played, not the time taken. 100% is one core. Without the draws,
    // the GPU process only burns CPU on emulating a GPU.
    return (frames) => {
      const played = realtime || !frames ? (last.at - first.at) / 1000 : frames / hz;
      const cpu = (type) => ({
        cpuPercent: Number((100 * (last[type].cpu - first[type].cpu) / played).toFixed(frames ? 0 : 2)),
        ...(frames && { cpuMsPerFrame: Number((1000 * (last[type].cpu - first[type].cpu) / frames).toFixed(2)) }),
      });
      return {
        samples: samples.length,
        page: { ...cpu("renderer"), ...memory("renderer") },
        gpuProcess: { ...(realtime && cpu("GPU")), ...memory("GPU") },
      };
    };
  };
};
// On a busy host a frame can spend most of its elapsed time waiting
// to run. Chromium's trace includes a thread timestamp (µs) for each
// user timing mark. Sum every callback sharing a refresh, even if the
// trace delivers the marks in separate batches or out of order.
async function traceCallbacks(page) {
  const session = await page.context().newCDPSession(page);
  const frames = [];
  session.on("Tracing.dataCollected", ({ value }) => {
    for (const event of value) {
      const match = /^fsdviz-(start|end)-(\d+)$/.exec(event.name);
      if (!match) continue;
      const sign = match[1] === "end" ? 1 : -1;
      const frame = frames[Number(match[2])] ??= { us: 0, balance: 0 };
      frame.us += sign * event.tts;
      frame.balance += sign;
    }
  });
  await session.send("Tracing.start", { categories: "-*,blink.user_timing" });
  return async (count) => {
    const done = new Promise((resolve) => session.once("Tracing.tracingComplete", resolve));
    await session.send("Tracing.end");
    await done;
    await session.detach();
    return Array.from({ length: count }, (_, i) => {
      const frame = frames[i];
      if (!frame || frame.balance || !(frame.us > 0))
        throw Error("Missing callback CPU timestamps. Try Chromium on Linux or omit --thread-time.");
      return frame.us / 1000;
    });
  };
}

// Map servers differ from minute to minute. Failures aren't kept.
async function replayTiles(page, dir) {
  mkdirSync(dir, { recursive: true });
  const local = new URL(url).origin;
  await page.route((to) => to.protocol.startsWith("http") && to.origin !== local, async (route) => {
    const request = route.request();
    const range = request.headers().range ?? "";
    const file = join(dir, createHash("sha256").update(`${request.method()} ${request.url()} ${range}`).digest("hex"));
    if (!existsSync(`${file}.json`)) {
      const response = await route.fetch().catch(() => null);
      if (!response) return route.abort();
      const body = await response.body();
      const headers = Object.fromEntries(Object.entries(response.headers()).filter(([name]) => !/^(content-encoding|transfer-encoding|content-length)$/.test(name)));
      const head = { status: response.status(), headers: { ...headers, "content-length": String(body.length) } };
      if (!response.ok() && response.status() !== 404) return route.fulfill({ ...head, body });
      writeFileSync(file, body);
      // Written last and whole: its presence says the answer is complete.
      writeFileSync(`${file}.part`, JSON.stringify(head));
      renameSync(`${file}.part`, `${file}.json`);
    }
    await route.fulfill({ ...JSON.parse(readFileSync(`${file}.json`, "utf8")), body: readFileSync(file) });
  });
}

/** Tree heights all over (viewer/src/scenery/canopy.js): crowns up to 24 m high, 6.5 m apart. */
async function plantWood(page) {
  const [side, index, body] = [512, 128, 40960];
  const heights = Uint8Array.from({ length: side * side }, (_, i) => {
    const [x, y] = [i % side, Math.floor(i / side)];
    const tree = Math.imul((x >> 3) * 73856093 ^ (y >> 3) * 19349663, 0x9e3779b1) >>> 0;
    return 12 + tree % 13 - Math.hypot(x % 8 - 3.5, y % 8 - 3.5);
  });
  // A GeoTIFF whose blocks are all this one.
  const block = deflateSync(heights);
  const file = Buffer.alloc(body + block.length);
  const blocks = 64 * 64;
  const tags = [[256, 32768], [257, 32768], [258, 8], [259, 8], [317, 1], [322, side], [323, side], [324, index], [325, index + 4 * blocks]];
  file.writeUInt32LE(0x002a4949, 0);
  file.writeUInt32LE(8, 4);
  file.writeUInt16LE(tags.length, 8);
  tags.forEach(([tag, value], i) => {
    file.writeUInt16LE(tag, 10 + 12 * i);
    file.writeUInt16LE(4, 12 + 12 * i);
    file.writeUInt32LE(value, 18 + 12 * i);
  });
  for (let i = 0; i < blocks; i++) {
    file.writeUInt32LE(body, index + 4 * i);
    file.writeUInt32LE(block.length, index + 4 * (blocks + i));
  }
  block.copy(file, body);
  await page.route("https://data.source.coop/**/chm/*.tif", (route) => {
    const [from, to] = route.request().headers().range.slice(6).split("-").map(Number);
    const part = file.subarray(from, to + 1);
    return route.fulfill({ status: 206, headers: { "access-control-allow-origin": "*", "content-length": String(part.length) }, body: part });
  });
}

const browser = await chromium.launch({ executablePath, env, args: [
  "--disable-webgpu", "--enable-unsafe-swiftshader", ...(realtime ? [] : ["--use-angle=swiftshader"]),
] });
try {
  // Keep the same portrait viewport in both modes.
  const viewport = { width: 360, height: 560 };
  const page = await browser.newPage({ viewport, isMobile: true, hasTouch: true });
  page.setDefaultTimeout(120000);
  let failure;
  page.on("pageerror", (e) => (failure ??= e));
  watchModels(page, (e) => (failure ??= e));
  let [mapTiles, overtureRanges] = [0, 0];
  page.on("response", (r) => {
    mapTiles += Number(r.status() === 200 && r.url().includes("openfreemap") && r.url().endsWith(".pbf"));
    overtureRanges += Number(r.status() === 206 && r.url().includes("overturemaps"));
  });
  if (tiles) await replayTiles(page, tiles);
  if (args.includes("--wooded")) await plantWood(page);
  const count = Math.ceil(seconds * hz);
  await page.addInitScript(({ realtime, hz, threadTime, stages, count }) => {
    const real = performance.now.bind(performance);
    const raf = requestAnimationFrame.bind(window);
    let clock = null;
    let ticked = null;
    const held = [];
    performance.now = () => clock ?? real();
    // A software GPU starts the viewer in Fast rendering, and Full after it
    // would compile everything twice. Start like a phone.
    const { getParameter } = WebGL2RenderingContext.prototype;
    WebGL2RenderingContext.prototype.getParameter = function (name) {
      const value = getParameter.call(this, name);
      if (window.realAdapter || typeof value !== "string") return value;
      return value.replace(/swiftshader|llvmpipe|softpipe/gi, "GPU");
    };
    // Warm the scene and link shaders without queueing software raster
    // work that can still be draining when the virtual clock starts.
    const gl = WebGL2RenderingContext.prototype;
    const draws = /^draw(Arrays|Elements)/;
    if (!realtime) {
      for (const name of Object.getOwnPropertyNames(gl)) {
        if (draws.test(name)) gl[name] = () => {};
      }
    }
    // During loading, count one drawing refresh even if several callbacks
    // issue draws. An unchanged paused view can have hundreds of callbacks.
    let refresh = 0;
    let lastDraw;
    window.loadingFrames = 0;
    addEventListener("change", (e) => { if (e.target.type === "file") window.opened = real(); }, true);
    for (const name of Object.getOwnPropertyNames(gl).filter((name) => draws.test(name))) {
      const draw = gl[name];
      gl[name] = function (...given) {
        if (window.opened && lastDraw !== refresh) {
          window.firstDraw ??= real();
          window.loadingFrames++;
          lastDraw = refresh;
        }
        return draw.apply(this, given);
      };
    }
    window.measure = () => {
      window.gl = { calls: 0, draws: 0, uploads: 0, vertices: 0, names: {} };
      window.samples = [];
      window.submitted = [];
      for (const name of Object.getOwnPropertyNames(gl)) {
        const { value } = Object.getOwnPropertyDescriptor(gl, name);
        // Anything returning a value still runs, and programs still link.
        if (typeof value !== "function" || /^(create|get|is|check|fence|client|constructor|shaderSource|compile|attach|detach|link|bindAttrib|transformFeedback)/.test(name)) continue;
        const draw = draws.test(name);
        if (realtime && !draw) continue;
        const upload = /^(buffer|tex|compressedTex)(Sub)?(Data|Image)/.test(name);
        gl[name] = function (...given) {
          if (draw) {
            window.gl.draws++;
            window.gl.vertices += given[name.startsWith("drawArrays") ? 2 : 1] * (name.endsWith("Instanced") ? given.at(-1) : 1);
          }
          if (realtime) return value.apply(this, given);
          window.gl.calls++;
          window.gl.names[name] = (window.gl.names[name] ?? 0) + 1;
          if (upload) window.gl.uploads += given.reduce((n, a) => Math.max(n, a?.byteLength ?? 0), 0);
        };
      }
      if (stages) window.traceFrames(true, real);
      if (!realtime) clock = real();
    };
    // Work in time slices only stops for a clock that runs.
    window.resume = () => {
      clock = null;
      held.splice(0).forEach((callback) => requestAnimationFrame(callback));
    };
    window.requestAnimationFrame = (callback) =>
      raf((time) => {
        // Callbacks of one frame share its real timestamp.
        if (!window.samples) {
          refresh = time;
          return callback(time);
        }
        if (ticked !== time) {
          // Finish every callback of the last refresh, then freeze while
          // the driver collects memory samples and trace events.
          if (clock !== null && window.samples.length >= count) return void held.push(callback);
          ticked = time;
          if (clock !== null) clock += 1000 / hz;
          window.samples.push(0);
        }
        const draws = window.gl.draws;
        const index = window.samples.length - 1;
        if (threadTime) performance.mark(`fsdviz-start-${index}`);
        const before = real();
        callback(clock ?? time);
        window.samples[index] += real() - before;
        if (threadTime) performance.mark(`fsdviz-end-${index}`);
        if (draws !== window.gl.draws && window.submitted.at(-1) !== time) {
          if (!realtime && !window.submitted.length) window.gl.resumeWrites = window.gl.names.bufferSubData ?? 0;
          window.submitted.push(time);
        }
      });
  }, { realtime, hz, threadTime, stages, count });
  await page.goto(new URL("?pin-detail", url).href);
  await page.waitForSelector('input[accept=".fsdv2"]', { state: "attached" });
  const pageMs = await page.evaluate(() => performance.now());
  const stopLoad = args.includes("--load-memory") && await sampleUsage(browser, 200);
  await page.setInputFiles('input[accept=".fsdv2"]', recording);
  const loaded = await page.waitForFunction(() => window.firstDraw && document.querySelector('[aria-label="Replay time"]')?.max > 0
    && !document.querySelector(".rp-stop, .rp-loading") && {
      firstFrameMs: window.firstDraw - window.opened, loadedMs: performance.now() - window.opened, drawnFrames: window.loadingFrames,
    });
  const load = { pageMs, ...await loaded.jsonValue() };
  if (stopLoad) {
    const usage = await stopLoad();
    load.peakMB = usage().page.peakMB;
  }
  const layers = page.getByRole("button", { name: /Layers/ });
  await layers.click();
  for (const [name, on] of [["Fast rendering", args.includes("--fast")], ...extra.map((l) => [l.replace(/^-/, ""), !l.startsWith("-")])]) {
    const box = page.getByLabel(name, { exact: true });
    await box.evaluate((el) => { const group = el.closest("details"); if (group) group.open = true; });
    await box.setChecked(on);
  }
  if (args.includes("--hybrid"))
    await page.getByRole("group", { name: "Display mode" }).getByRole("button", { name: "Hybrid", exact: true }).click();
  await layers.click();
  const renderer = await page.evaluate(({ time, seconds }) => {
    const slider = document.querySelector('[aria-label="Replay time"]');
    if (time + seconds > Number(slider.max)) throw Error(`The recording ends at ${slider.max} s`);
    Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value").set.call(slider, time);
    slider.dispatchEvent(new Event("input", { bubbles: true }));
    const gl = document.querySelector('canvas[aria-label="Recorded driving scene"]').getContext("webgl2");
    if (!gl) throw Error("The benchmark requires a WebGL2 scene");
    const ext = gl.getExtension("WEBGL_debug_renderer_info");
    window.realAdapter = true;
    return gl.getParameter(ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER);
  }, { time: start, seconds });
  if (steps) await zoom(page, page.locator('canvas[aria-label="Recorded driving scene"]'), steps);
  // A software GPU paints the panels on every core, for longer than a frame.
  // Their callbacks are timed all the same.
  if (!realtime) await page.addStyleTag({ content: "html { visibility: hidden }" });
  // Map tiles and models arrive while paused. Houses and trees go up over many
  // frames: a software GPU draws those in a low window, or it starts without.
  if (realtime) await page.setViewportSize({ ...viewport, height: viewport.height / 2 });
  await page.waitForTimeout(6000);
  if (realtime) {
    await page.setViewportSize(viewport);
    await page.waitForTimeout(3000);
  }
  if (failure) throw failure;
  let idle;
  if (idleSeconds) {
    const snapshot = () => page.evaluate(() => [performance.now(), window.loadingFrames]);
    const stop = await sampleUsage(browser);
    const [start, first] = await snapshot();
    await page.waitForTimeout(idleSeconds * 1000);
    const usage = await stop();
    const [end, last] = await snapshot();
    idle = { ms: Math.round(end - start), drawnFrames: last - first, usage: usage() };
    if (failure) throw failure;
  }
  const cdp = args.includes("--profile") ? await page.context().newCDPSession(page) : null;
  await cdp?.send("Profiler.enable");
  await cdp?.send("Profiler.setSamplingInterval", { interval: 500 });
  await cdp?.send("Profiler.start");
  const threadTimes = threadTime && await traceCallbacks(page);
  const stopSampling = await sampleUsage(browser);
  // Start the clock and playback together. A round trip to the driver
  // between them can skip a different stretch of the drive on every run.
  await page.locator(".rp-play").evaluate((button) => {
    window.measure();
    button.click();
  });
  if (realtime) await page.waitForTimeout(seconds * 1000);
  else await page.waitForFunction((n) => window.samples.length >= n, count, { polling: 50, timeout: 120000 + count * 50 });
  const usage = await stopSampling();
  const { samples, submitted, gl, trace, canTrace, wasmMB } = await page.evaluate((stages) => ({
    samples: window.samples, submitted: window.submitted, gl: window.gl, trace: stages && JSON.parse(window.takeTrace()),
    canTrace: typeof window.traceFrames === "function" && typeof window.takeTrace === "function",
    wasmMB: window.wasmMemory && Math.round(window.wasmMemory() / 1048576),
  }), stages);
  // Each seek starts again at callback zero. Stop both profilers before
  // it can add work to the first frames of playback.
  const profile = cdp && (await cdp.send("Profiler.stop")).profile;
  const frames = realtime ? submitted.slice(1).map((time, i) => time - submitted[i])
    : threadTimes ? await threadTimes(samples.length) : samples;
  // Paused, to places whose map is loaded: what a tap on the timeline costs.
  const seeks = [];
  if (!realtime) {
    await page.evaluate(() => { window.resume(); document.querySelector(".rp-play").click(); });
    for (const time of [start + 2, start + seconds - 1, start + seconds / 2]) {
      await page.waitForTimeout(700);
      await page.evaluate((time) => {
        window.samples = [];
        const slider = document.querySelector('[aria-label="Replay time"]');
        Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value").set.call(slider, time);
        slider.dispatchEvent(new Event("input", { bubbles: true }));
      }, time);
      await page.waitForTimeout(700);
      seeks.push(await page.evaluate(() => window.samples));
    }
  }
  const seekTrace = stages && !realtime && await page.evaluate(() => JSON.parse(window.takeTrace()));
  if (failure) throw failure;
  if (submitted.length < 2) throw Error("Fewer than two WebGL frames submitted");
  // The first submission contributes work but has no preceding interval.
  const each = (n) => Math.round(n / (realtime ? submitted.length : samples.length));
  const sorted = frames.toSorted((a, b) => a - b);
  const at = (q) => Number(sorted[Math.ceil(q * sorted.length) - 1].toFixed(2));
  // The frame rate that the slowest second's worth of frames could sustain.
  const second = Math.min(realtime ? 60 : hz, frames.length);
  let slowest = 0;
  for (let i = 0; i + second <= frames.length; i++)
    slowest = Math.max(slowest, frames.slice(i, i + second).reduce((a, b) => a + b));
  const result = {
    start, seconds, quality: args.includes("--fast") ? "fast" : "full", hybrid: args.includes("--hybrid"), ...(extra.length && { layers: extra }), ...(steps && { zoom: steps }), mapTiles, overtureRanges,
    load: Object.fromEntries(Object.entries(load).map(([name, value]) => [name, Math.round(value)])),
    ...(idle && { idle: { ...idle, resumeWrites: gl.resumeWrites } }),
    frames: submitted.length, callbacks: samples.length, wasmMB,
    ...(realtime ? { metric: "WebGL frame interval", renderer, fps: Number((1000 * frames.length / (submitted.at(-1) - submitted[0])).toFixed(2)) }
      : { metric: threadTime ? "callback thread CPU" : "callback CPU", hz }),
    meanMs: Number((sorted.reduce((a, b) => a + b) / sorted.length).toFixed(2)),
    slowestFps: Number((1000 * second / slowest).toFixed(1)),
    p50Ms: at(0.5), p95Ms: at(0.95), p99Ms: at(0.99), maxMs: at(1),
    over8Ms: sorted.filter((ms) => ms > 8).length, over16Ms: sorted.filter((ms) => ms > 1000 / 60).length,
    ...(!realtime && { seek: {
      meanMs: Number((seeks.flat().reduce((a, b) => a + b, 0) / seeks.length).toFixed(2)), maxMs: Number(Math.max(...seeks.flat()).toFixed(2)),
    } }),
    draws: each(gl.draws), vertices: each(gl.vertices),
    ...(!realtime && { glCalls: each(gl.calls), uploadKB: each(gl.uploads / 1024) }),
    usage: usage(realtime ? submitted.length : samples.length),
  };
  if (json) {
    result.canTrace = canTrace;
    const perFrame = (ms) => Number((ms / trace.frames).toFixed(4));
    if (trace) result.stages = Object.fromEntries(trace.stages.map(({ name, ms }) => [name, perFrame(ms)]));
    if (seekTrace) result.seek.worst = Object.fromEntries(seekTrace.stages.map(({ name, worst }) => [name, worst]));
    console.log(JSON.stringify(result));
  } else console.log(JSON.stringify(result, null, 2));
  if (trace && !json) {
    console.log("Stage ms per frame, and the longest");
    for (const { name, ms, worst } of trace.stages.toSorted((a, b) => b.ms - a.ms))
      console.log(`${(ms / trace.frames).toFixed(3).padStart(8)} ${worst.toFixed(2).padStart(7)}  ${name}`);
  }
  if (profile) {
    console.log("WebGL calls per frame");
    for (const [name, count] of Object.entries(gl.names).sort((a, b) => b[1] - a[1]).slice(0, 15))
      console.log(`${String(each(count)).padStart(8)}  ${name}`);
    const nodes = new Map(profile.nodes.map((n) => [n.id, n]));
    const parents = new Map(profile.nodes.flatMap((n) => (n.children ?? []).map((child) => [child, n.id])));
    const stacks = new Map(profile.nodes.map(({ id }) => {
      const names = [];
      for (let at = id; at !== undefined; at = parents.get(at))
        names.push((nodes.get(at).callFrame.functionName || "(anonymous)").replace(/::h[0-9a-f]{16}$/, ""));
      return [id, names];
    }));
    // Samples between two idle ones are one main-thread task. Averages hide the slow ones.
    const tasks = [];
    let task = null;
    profile.samples.forEach((id, i) => {
      const names = stacks.get(id);
      if (names[0] === "(idle)") return void (task = null);
      if (!task) tasks.push(task = { ms: 0, samples: new Map() });
      const ms = (profile.timeDeltas[i + 1] ?? 0) / 1000;
      task.ms += ms;
      task.samples.set(id, (task.samples.get(id) ?? 0) + ms);
    });
    const report = (label, chosen, count) => {
      const [own, total] = [{}, {}];
      for (const { samples } of chosen) for (const [id, ms] of samples) {
        const names = stacks.get(id);
        own[names[0]] = (own[names[0]] ?? 0) + ms / count;
        for (const name of new Set(names)) total[name] = (total[name] ?? 0) + ms / count;
      }
      for (const [title, table] of [["Own", own], ["With callees", total]]) {
        console.log(`${title} ms per ${label}`);
        for (const [name, ms] of Object.entries(table).sort((a, b) => b[1] - a[1]).slice(0, 40))
          console.log(`${ms.toFixed(3).padStart(8)}  ${name}`);
      }
    };
    report("frame", tasks, submitted.length);
    const slow = tasks.filter(({ ms, samples }) => ms > 1000 / 60
      && [...samples.keys()].some((id) => stacks.get(id).some((name) => name.includes("SceneLayer"))));
    console.log(`${slow.length} slow frames, mean ${(slow.reduce((sum, { ms }) => sum + ms, 0) / (slow.length || 1)).toFixed(1)} ms`);
    if (slow.length) report("slow frame", slow, slow.length);
  }
  if (result.p95Ms > maxP95 || result.maxMs > max) throw Error(`Over the limit: p95 ${result.p95Ms} ms, max ${result.maxMs} ms`);
  if (result.slowestFps < minFps) throw Error(`The slowest second sustains ${result.slowestFps} fps, below ${minFps}`);
  if (result.usage.page.peakMB > maxMB) throw Error(`The page peaks at ${result.usage.page.peakMB} MB, above ${maxMB}`);
} finally {
  await browser.close();
}
