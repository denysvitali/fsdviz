// replay-page: opens the site in headless SwiftShader Chromium with
// a recording loaded and its view set up. Shared by the replay-*, capture and
// benchmark scripts. Parses the flags of the first.
import { execFileSync } from "node:child_process";
import pwCore from "playwright-core/lib/coreBundle";
import { chromium } from "playwright";

/** The view flags both scripts take. */
export const VIEW_FLAGS = "[--auto] [--google] [--phone] [--scale=N] [--full] [--hybrid|--satellite|--signals-only] [--imagery=N] [--light=Day] [--weather=Rain] [--view=Car] [--zoom=N] [--layers=A,B]";

/** Reads the values of `--name=value` flags. */
export const flags = (args) => (name) => args.find((a) => a.startsWith(`--${name}=`))?.slice(name.length + 3);

export function options(args) {
  const flag = flags(args);
  const modes = [["--hybrid", "Hybrid"], ["--satellite", "Satellite"], ["--signals-only", "Signals only"]]
    .filter(([name]) => args.includes(name));
  if (modes.length > 1) throw Error("Choose one display mode");
  const mode = modes[0]?.[1];
  const scale = Number(flag("scale") ?? 2);
  if (!(scale >= 0.5 && scale <= 3)) throw Error("Use --scale=0.5 to 3");
  const imagery = flag("imagery");
  if (args.includes("--google") && !["Hybrid", "Satellite"].includes(mode)) throw Error("Use --google with --hybrid or --satellite");
  if (imagery != null && (mode !== "Hybrid" || !/^(100|[1-9]?\d)$/.test(imagery)))
    throw Error("Use --hybrid with --imagery=0 to 100");
  return {
    flag, mode, scale, imagery,
    auto: args.includes("--auto"),
    google: args.includes("--google"),
    phone: args.includes("--phone"),
    full: args.includes("--full"),
    view: flag("view") ?? "Car",
    layers: flag("layers")?.split(",") ?? [],
    light: flag("light"),
    weather: flag("weather"),
    zoom: Number(flag("zoom") ?? 0),
  };
}

/** SwiftShader with WebGPU, or WebGL2 as well with `auto`. */
export const launch = (auto) => launchWith([
  ...(auto ? [] : ["--disable-webgl"]),
  "--enable-unsafe-swiftshader",
  "--use-angle=swiftshader",
  "--enable-unsafe-webgpu",
  "--use-vulkan=swiftshader",
  "--enable-features=Vulkan",
  "--use-webgpu-adapter=swiftshader",
]);

/** Headless Chromium with `args` and the libraries it needs. */
export async function launchWith(args) {
  const exe = pwCore.registry.registry.findExecutable("chromium-headless-shell").executablePath();
  const env = { ...process.env };
  if (process.platform === "linux") {
    const script = new URL("./browser-libs.sh", import.meta.url).pathname;
    const ld = execFileSync("bash", [script, exe], { stdio: ["ignore", "pipe", "inherit"], encoding: "utf8" })
      .replace(/\n$/, "")
      .split("\n")
      .pop();
    if (ld) env.LD_LIBRARY_PATH = [ld, env.LD_LIBRARY_PATH].filter(Boolean).join(":");
  }
  return chromium.launch({ executablePath: exe, env, args });
}

// A failed download can leave perfectly playable traffic made of boxes.
// Reject those measurements and pictures without logging request URLs.
export function watchModels(page, fail) {
  const missing = (request) => {
    if (new URL(request.url()).pathname.endsWith(".glb")) fail(Error("A scene model failed to load"));
  };
  page.on("requestfailed", missing);
  page.on("response", (r) => { if (r.status() >= 400) missing(r.request()); });
}

// A slow software renderer can still be drawing the first map when a
// fixed delay expires. Count actual submissions, including refinements.
function watchScene() {
  const work = window.__replayWork = { draws: 0, pending: 0, quiet: 0 };
  const activity = () => { work.quiet = 0; work.since = Date.now(); };
  const fetch = window.fetch.bind(window);
  window.fetch = async (...args) => {
    work.pending++;
    try {
      return await fetch(...args);
    } finally {
      work.pending--;
      activity();
    }
  };
  const mark = (proto, names) => {
    for (const name of names) {
      const f = proto?.[name];
      if (f) proto[name] = function (...args) {
        work.draws++;
        activity();
        return f.apply(this, args);
      };
    }
  };
  mark(window.WebGL2RenderingContext?.prototype, ["drawArrays", "drawElements", "drawArraysInstanced", "drawElementsInstanced"]);
  mark(window.GPUQueue?.prototype, ["submit"]);
}

/**
 * Opens the site at `url` with `recording` loaded and the view from `options` applied.
 * `init` runs in the page before its scripts. `check()` throws the first
 * renderer or imagery failure, so call it before trusting a picture.
 */
export async function openReplay(url, recording, o, { init, viewport = { width: 1280, height: 800 } } = {}) {
  const browser = await launch(o.auto);
  try {
    const page = await browser.newPage(
      o.phone
        ? { viewport: { width: 432, height: 812 }, deviceScaleFactor: o.scale, isMobile: true, hasTouch: true }
        : { viewport },
    );
    page.setDefaultTimeout(180000);
    // Cached tiles can cover several adjacent frames. Reject a mixed run
    // and never print request URLs, which include the key and session.
    let failure, rendering;
    watchModels(page, (e) => (failure ??= e));
    const stats = { tiles: 0, overtureRanges: 0 };
    let satelliteSession = false;
    if (o.google) {
      page.on("response", (response) => {
        const { hostname, pathname } = new URL(response.url());
        if (response.status() === 206 && hostname === "overturemaps-extras-us-west-2.s3.us-west-2.amazonaws.com"
          && pathname.endsWith(".pmtiles")) stats.overtureRanges++;
        if (response.status() !== 200) return;
        if (hostname === "wmts.geo.admin.ch" || hostname === "server.arcgisonline.com")
          failure ??= Error(`Unexpected fallback imagery from ${hostname}`);
        if (hostname !== "tile.googleapis.com") return;
        if (pathname === "/v1/createSession" && response.request().method() === "POST")
          satelliteSession = response.request().postDataJSON()?.mapType === "satellite";
        if (satelliteSession && pathname.startsWith("/v1/2dtiles/") && response.headers()["content-type"]?.startsWith("image/")) stats.tiles++;
      });
    }
    // Dawn reports shader and pipeline failures as console warnings. The
    // controls can still load normally on top of a completely blank scene.
    page.on("pageerror", (e) => {
      // A crash while loading would otherwise look like a timeout.
      if (!failure) console.error(`Page error: ${e.message}`);
      failure ??= e;
    });
    page.on("console", (line) => {
      if (rendering || !["warning", "error"].includes(line.type())) return;
      if (line.text().includes("panicked at")) console.error(line.text().slice(0, 600));
      if (/^wgpu error|Error while parsing WGSL|GPUValidationError|\[Invalid (ShaderModule|RenderPipeline|CommandBuffer)/.test(line.text()))
        rendering = Error(line.text());
    });
    if (o.google) {
      const key = process.env.FSDVIZ_GOOGLE_TILES_KEY;
      if (!key) throw Error("--google needs a key in FSDVIZ_GOOGLE_TILES_KEY");
      await page.addInitScript((key) => { globalThis.__FSDVIZ_GOOGLE_KEY__ = key; }, key);
    }
    await page.addInitScript(watchScene);
    if (init) await page.addInitScript(init);
    // Car mode keeps its top live detail (`?pin-detail`): SwiftShader frames
    // would otherwise make its adaptive budget drop real scenery and shadows.
    await page.goto(new URL("?pin-detail", url).href);
    await page.setInputFiles('input[accept=".fsdv2"]', recording);
    await page.waitForFunction(() => document.querySelector('[aria-label="Replay time"]')?.max > 0);
    await page.waitForFunction(() => !document.querySelector(".rp-stop") && !document.querySelector(".rp-loading"));
    // Once the scene is bound, getContext returns null for any other API.
    const expected = o.auto ? "webgl2" : "webgpu";
    const scene = page.locator('canvas[aria-label="Recorded driving scene"]');
    if (!(await scene.evaluate((canvas, type) => !!canvas.getContext(type), expected)))
      throw Error(`Expected a SwiftShader ${expected} scene`);
    await applyView(page, scene, o);
    return {
      browser, page, scene, stats,
      /** Wait for 30 quiet animation frames after a seek or a gesture. */
      async settle() {
        // SwiftShader can take seconds per draw. Give a busy renderer time
        // to finish, without waiting forever on a stuck tile or redraw loop.
        await page.evaluate(() => {
          window.__replayWork.quiet = 0;
          window.__replayWork.since = Date.now();
        });
        await page.waitForFunction(() => {
          const work = window.__replayWork;
          if (!work.pending && ++work.quiet > 30) return true;
          if (Date.now() - work.since > 90_000)
            throw Error(`Paused renderer stalled with ${work.pending} pending requests`);
          return false;
        }, null, { timeout: 360_000 }).catch((e) => {
          if (e.name !== "TimeoutError") throw e;
          throw Error("Paused renderer still busy after 6 minutes", { cause: e });
        });
      },
      check() {
        if (failure ?? rendering) throw failure ?? rendering;
      },
      /** Drops renderer errors so far, but never a crash of the page. */
      forgive() {
        rendering = undefined;
      },
    };
  } catch (e) {
    await browser.close();
    throw e;
  }
}

/** Ticks checkboxes of the open Layers panel by label. "-Label" unticks one. */
export async function setLayers(page, labels) {
  for (const label of labels) {
    const input = page.getByLabel(label.replace(/^-/, ""), { exact: true });
    await input.evaluate((el) => {
      const group = el.closest("details");
      if (group) group.open = true;
    });
    await input.setChecked(!label.startsWith("-"));
  }
}

async function applyView(page, scene, o) {
  const panel = page.getByRole("button", { name: /Layers/ });
  if (o.mode || o.light || o.weather || o.full || o.layers.length) {
    await panel.click();
    await setLayers(page, [...(o.full ? ["-Fast rendering"] : []), ...o.layers]);
    for (const [name, choice] of [["Light", o.light], ["Weather", o.weather]]) {
      if (!choice) continue;
      const button = page.getByRole("group", { name, exact: true }).getByRole("button", { name: choice, exact: true });
      await button.click();
      if (await button.getAttribute("aria-pressed") !== "true") throw Error(`Failed to select ${choice} for ${name}`);
    }
    if (o.mode) {
      const selector = page.getByRole("group", { name: "Display mode" });
      if (await selector.evaluate((el) => el.scrollWidth > el.clientWidth + 1)) throw Error("Display modes overflow the panel");
      const button = selector.getByRole("button", { name: o.mode, exact: true });
      await button.click();
      if (await button.getAttribute("aria-pressed") !== "true") throw Error(`Failed to select ${o.mode}`);
    }
    if (o.imagery != null) {
      const slider = page.getByRole("slider", { name: "Satellite imagery", exact: true });
      await slider.evaluate((el, value) => {
        if (el.disabled) throw Error("Aerial imagery is disabled");
        el.value = value;
        el.dispatchEvent(new Event("input", { bubbles: true }));
      }, o.imagery);
      if (await page.locator(".rp-imagery-mix output").innerText() !== o.imagery + "%") throw Error("Wrong satellite percentage");
    }
    await panel.click();
  }
  // Zoom after seeking. The recording may start in the Park studio.
  await frameCamera(page, scene, { ...o, zoom: 0 });
}

/** Start at the preset, so a series of seeks never accumulates wheel steps. */
export async function frameCamera(page, scene, o) {
  const camera = page.getByRole("button", { name: "Camera view", exact: true });
  if (await camera.isVisible()) await camera.click();
  await page.getByRole("button", { name: o.view, exact: true }).click();
  if (!o.zoom) return;
  // The player applies the choice on the next frame.
  await page.evaluate(() => new Promise((done) => requestAnimationFrame(() => requestAnimationFrame(done))));
  await zoom(page, scene, o.zoom);
}

/** Scrolls the view out by `steps`, or in when negative. */
export async function zoom(page, scene, steps) {
  const box = await scene.boundingBox();
  for (let i = 0; i < Math.abs(steps); i++) {
    await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
    await page.mouse.wheel(0, Math.sign(steps) * 200);
    await page.waitForTimeout(100);
  }
  await page.mouse.move(0, 0);
}

/** Moves the playhead like the timeline does. */
export async function seek(page, time) {
  await page.evaluate((time) => {
    const slider = document.querySelector('[aria-label="Replay time"]');
    if (time > Number(slider.max)) throw Error(`Requested frame at ${time}s exceeds recording duration`);
    Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value").set.call(slider, time);
    slider.dispatchEvent(new Event("input", { bubbles: true }));
  }, time);
}

/** Prepare one paused screenshot, including assets requested by a camera change. */
export async function prepareFrame({ page, scene, stats, check, settle }, time, o) {
  await seek(page, time);
  // Allow on-demand assets and the camera to settle.
  await page.waitForTimeout(o.google ? (stats.tiles ? 5200 : 8800) : 2500);
  check();
  await page.waitForFunction(() => !document.querySelector(".rp-loading"));
  if (o.zoom) await frameCamera(page, scene, o);
  await settle();
  check();
}
