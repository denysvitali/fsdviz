// Main-thread time per frame in Car mode while a recording plays.
//
//   node scripts/benchmark-frames.mjs http://localhost:4173/ drive.fsdv2 [--fast] [--profile] [--max-p95=MS] [--max=MS] [start] [seconds]
//
// Playback runs on a virtual 60 Hz clock: every animation frame advances the
// drive by 1/60 s, so every machine rebuilds the same things on the same
// frames. WebGL calls are counted and dropped: a software renderer would
// block them for longer than the viewer works. The driver's share grows with
// `glCalls` and `uploadKB`.
// --max-p95 and --max fail the run above a limit. --profile adds the costliest
// functions, by name in a build without wasm-opt (docs/performance.md).
import { execFileSync } from "node:child_process";
import pwCore from "playwright-core/lib/coreBundle";
import { chromium } from "playwright";

const args = process.argv.slice(2);
const limit = (name) => {
  const text = args.find((a) => a.startsWith(`--${name}=`))?.split("=")[1];
  if (text != null && !(Number(text) > 0)) throw Error(`--${name} needs milliseconds`);
  return text == null ? Infinity : Number(text);
};
const [maxP95, max] = [limit("max-p95"), limit("max")];
const [url, recording, start = 30, seconds = 12] = args.filter((a) => !a.startsWith("--")).map((a, i) => (i < 2 ? a : Number(a)));
if (!url || !recording || !(start >= 0) || !(seconds > 0 && seconds <= 120))
  throw Error("Expected http://localhost:4173/ recording.fsdv2 [--fast] [--profile] [--max-p95=MS] [--max=MS] [start] [seconds up to 120]");
const executablePath = pwCore.registry.registry.findExecutable("chromium-headless-shell").executablePath();
const env = { ...process.env };
if (process.platform === "linux") {
  const libs = new URL("./browser-libs.sh", import.meta.url).pathname;
  env.LD_LIBRARY_PATH = execFileSync("bash", [libs, executablePath], { stdio: ["ignore", "pipe", "inherit"], encoding: "utf8" }).trim().split("\n").pop();
}
const browser = await chromium.launch({ executablePath, env, args: ["--enable-unsafe-swiftshader", "--use-angle=swiftshader"] });
try {
  // Few pixels: only the main thread counts.
  const page = await browser.newPage({ viewport: { width: 360, height: 560 }, isMobile: true, hasTouch: true });
  page.setDefaultTimeout(120000);
  let failure;
  page.on("pageerror", (e) => (failure ??= e));
  let mapTiles = 0;
  page.on("response", (r) => (mapTiles += Number(r.status() === 200 && r.url().includes("openfreemap") && r.url().endsWith(".pbf"))));
  await page.addInitScript(() => {
    const real = performance.now.bind(performance);
    const raf = requestAnimationFrame.bind(window);
    let clock = null;
    let ticked = null;
    performance.now = () => clock ?? real();
    window.frames = null;
    window.runVirtual = () => {
      const gl = WebGL2RenderingContext.prototype;
      window.gl = { calls: 0, draws: 0, uploads: 0, names: {} };
      for (const name of Object.getOwnPropertyNames(gl)) {
        const { value } = Object.getOwnPropertyDescriptor(gl, name);
        // Anything returning a value still runs, and programs still link.
        if (typeof value !== "function" || /^(create|get|is|check|fence|client|constructor|shaderSource|compile|attach|detach|link|bindAttrib|transformFeedback)/.test(name)) continue;
        const draw = /^draw(Arrays|Elements)/.test(name);
        const upload = /^(buffer|tex|compressedTex)(Sub)?(Data|Image)/.test(name);
        gl[name] = (...given) => {
          window.gl.calls++;
          window.gl.names[name] = (window.gl.names[name] ?? 0) + 1;
          if (draw) window.gl.draws++;
          if (upload) window.gl.uploads += given.reduce((n, a) => Math.max(n, a?.byteLength ?? 0), 0);
        };
      }
      clock = real();
      window.frames = [];
    };
    window.requestAnimationFrame = (callback) =>
      raf((time) => {
        // Callbacks of one frame share its real timestamp.
        if (clock != null && ticked !== time) {
          ticked = time;
          clock += 1000 / 60;
          window.frames.push(0);
        }
        const before = real();
        callback(clock ?? time);
        if (clock != null) window.frames[window.frames.length - 1] += real() - before;
      });
  });
  await page.goto(new URL("?pin-detail", url).href);
  await page.setInputFiles('input[accept=".fsdv2"]', recording);
  await page.waitForFunction(
    () => document.querySelector('[aria-label="Replay time"]')?.max > 0 && !document.querySelector(".rp-stop, .rp-loading"),
  );
  const layers = page.getByRole("button", { name: /Layers/ });
  await layers.click();
  const fast = page.getByLabel("Fast rendering", { exact: true });
  await fast.evaluate((el) => { const group = el.closest("details"); if (group) group.open = true; });
  await fast.setChecked(args.includes("--fast"));
  await layers.click();
  await page.evaluate((time) => {
    const slider = document.querySelector('[aria-label="Replay time"]');
    if (time >= Number(slider.max)) throw Error(`The recording ends at ${slider.max} s`);
    Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value").set.call(slider, time);
    slider.dispatchEvent(new Event("input", { bubbles: true }));
  }, start);
  // Map tiles and models arrive while paused.
  await page.waitForTimeout(6000);
  const cdp = args.includes("--profile") ? await page.context().newCDPSession(page) : null;
  await cdp?.send("Profiler.enable");
  await cdp?.send("Profiler.setSamplingInterval", { interval: 500 });
  await cdp?.send("Profiler.start");
  await page.locator(".rp-play").click();
  await page.evaluate(() => window.runVirtual());
  await page.waitForFunction((n) => window.frames.length > n, seconds * 60, { timeout: 120000 });
  const frames = (await page.evaluate(() => window.frames)).slice(1, seconds * 60 + 1);
  if (failure) throw failure;
  const gl = await page.evaluate(() => window.gl);
  const each = (n) => Math.round(n / frames.length);
  const sorted = frames.toSorted((a, b) => a - b);
  const at = (q) => Number(sorted[Math.ceil(q * sorted.length) - 1].toFixed(2));
  const result = {
    start, seconds, quality: args.includes("--fast") ? "fast" : "full", mapTiles, frames: frames.length,
    meanMs: Number((sorted.reduce((a, b) => a + b) / sorted.length).toFixed(2)),
    p50Ms: at(0.5), p95Ms: at(0.95), p99Ms: at(0.99), maxMs: at(1),
    over8Ms: sorted.filter((ms) => ms > 8).length, over16Ms: sorted.filter((ms) => ms > 1000 / 60).length,
    glCalls: each(gl.calls), draws: each(gl.draws), uploadKB: each(gl.uploads / 1024),
  };
  console.log(JSON.stringify(result, null, 2));
  if (cdp) {
    console.log("WebGL calls per frame");
    for (const [name, count] of Object.entries(gl.names).sort((a, b) => b[1] - a[1]).slice(0, 15))
      console.log(`${String(each(count)).padStart(8)}  ${name}`);
    const { profile } = await cdp.send("Profiler.stop");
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
    report("frame", tasks, frames.length);
    const slow = tasks.filter(({ ms, samples }) => ms > 1000 / 60
      && [...samples.keys()].some((id) => stacks.get(id).some((name) => name.includes("SceneLayer"))));
    console.log(`${slow.length} slow frames, mean ${(slow.reduce((sum, { ms }) => sum + ms, 0) / (slow.length || 1)).toFixed(1)} ms`);
    if (slow.length) report("slow frame", slow, slow.length);
  }
  if (result.p95Ms > maxP95 || result.maxMs > max) throw Error(`Over the limit: p95 ${result.p95Ms} ms, max ${result.maxMs} ms`);
} finally {
  await browser.close();
}
