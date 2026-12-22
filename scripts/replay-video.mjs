// replay-video: plays part of a recording in the replay and saves
// it as a video, with a contact sheet to look at first.
//
//   node scripts/replay-video.mjs http://localhost:4173/ drive.fsdv2 out.webm start end [--fps=N] [--size=WxH] [view flags]
//
// Runs the real playback path on a fake clock that moves 1/fps per frame, so
// a slow software renderer drops nothing and two runs can be compared. Each
// frame waits for map tiles in flight (bounded). View flags are those of
// replay-frames.mjs. Also writes out.jpg (16 frames) and lists the moments
// where the picture changed most from one frame to the next: a layer popping
// in or out shows up there. Needs `npx playwright install chromium-headless-shell ffmpeg`.
import { spawn } from "node:child_process";
import { once } from "node:events";
import { writeFileSync } from "node:fs";
import pwCore from "playwright-core/lib/coreBundle";
import { openReplay, options, seek, VIEW_FLAGS } from "./replay-page.mjs";

const args = process.argv.slice(2);
const o = options(args);
const [url, recording, out, ...range] = args.filter((a) => !a.startsWith("--"));
const [start, end] = range.map(Number);
const fps = Number(o.flag("fps") ?? 10);
const size = /^(\d{2,4})x(\d{2,4})$/.exec(o.flag("size") ?? "960x600");
if (!url || !recording || !out?.endsWith(".webm") || range.length !== 2 || !(start >= 0 && end > start) || !(fps >= 1 && fps <= 60) || !size)
  throw Error(`Expected http://localhost:4173/ recording.fsdv2 out.webm start end [--fps=10] [--size=960x600] ${VIEW_FLAGS}`);
const frames = Math.round((end - start) * fps);
if (frames > 3600) throw Error("At most 3600 frames per video: shorten the range or lower --fps");

/** Installed before the page's scripts: a clock that can be taken over. */
function fakeClock() {
  const realNow = performance.now.bind(performance);
  const realRaf = window.requestAnimationFrame.bind(window);
  const realFetch = window.fetch.bind(window);
  let time = null;
  let queue = new Map();
  let id = 0;
  let inflight = 0;
  let drawn = false;
  Performance.prototype.now = () => time ?? realNow();
  // One queue all along: nothing is left behind in the browser's own when
  // the clock is taken over.
  window.requestAnimationFrame = (f) => {
    queue.set(++id, f);
    return id;
  };
  window.cancelAnimationFrame = (i) => queue.delete(i);
  const flush = (now) => {
    const due = queue;
    queue = new Map();
    for (const f of due.values()) f(now);
  };
  realRaf(function pump(now) {
    if (time != null) return;
    realRaf(pump);
    flush(now);
  });
  window.fetch = async (...a) => {
    inflight++;
    try {
      return await realFetch(...a);
    } finally {
      inflight--;
    }
  };
  // The drawing buffer is only readable in the task that drew it.
  const mark = (proto, names) => {
    for (const name of names) {
      const f = proto?.[name];
      if (f) proto[name] = function (...a) { drawn = true; return f.apply(this, a); };
    }
  };
  mark(window.WebGL2RenderingContext?.prototype, ["drawArrays", "drawElements", "drawArraysInstanced", "drawElementsInstanced"]);
  mark(window.GPUQueue?.prototype, ["submit"]);
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  let canvas, small, last, sheet;
  window.__video = {
    take() { time = realNow(); },
    async settle(ms) {
      const until = realNow() + ms;
      do await sleep(4); while (inflight && realNow() < until);
    },
    setup(columns, rows, width) {
      const scene = document.querySelector('canvas[aria-label="Recorded driving scene"]');
      canvas = Object.assign(document.createElement("canvas"), { width: scene.width & ~1, height: scene.height & ~1 });
      small = Object.assign(document.createElement("canvas"), { width: 64, height: 40 });
      sheet = Object.assign(document.createElement("canvas"), { width: columns * width, height: rows * Math.round(width * canvas.height / canvas.width) });
      return [canvas.width, canvas.height];
    },
    /** One frame, `ms` later: a JPEG, the playhead and how much changed. */
    step(ms, cell, columns, rows, encode) {
      drawn = false;
      // The player skips time beyond 250 ms between two frames.
      for (let left = ms; left > 0; left -= 200) {
        time += Math.min(left, 200);
        flush(time);
      }
      const c = canvas.getContext("2d");
      const at = Number(document.querySelector('[aria-label="Replay time"]').value);
      if (drawn) {
        c.drawImage(document.querySelector('canvas[aria-label="Recorded driving scene"]'), 0, 0, canvas.width, canvas.height);
        c.drawImage(document.querySelector("canvas.rp-overlay"), 0, 0, canvas.width, canvas.height);
        c.font = "16px monospace";
        c.fillStyle = "#000a";
        c.fillRect(4, 4, 84, 22);
        c.fillStyle = "#fff";
        c.fillText(at.toFixed(2).padStart(7), 8, 20);
      }
      if (!encode) return { at, drawn };
      const s = small.getContext("2d", { willReadFrequently: true });
      s.drawImage(canvas, 0, 0, 64, 40);
      const pixels = s.getImageData(0, 0, 64, 40).data;
      let change = 0;
      if (last) for (let i = 0; i < pixels.length; i++) change += Math.abs(pixels[i] - last[i]);
      last = pixels;
      if (cell >= 0) {
        const [w, h] = [sheet.width / columns, sheet.height / rows];
        sheet.getContext("2d").drawImage(canvas, (cell % columns) * w, Math.floor(cell / columns) * h, w, h);
      }
      return { at, change: change / (64 * 40 * 3), jpeg: canvas.toDataURL("image/jpeg", 0.9).split(",")[1] };
    },
    sheet: () => sheet.toDataURL("image/jpeg", 0.85).split(",")[1],
  };
}

const cells = Math.min(16, frames);
const [columns, rows] = [Math.min(4, cells), Math.ceil(cells / 4)];
const began = performance.now();
const { browser, page, stats, check } = await openReplay(url, recording, o, {
  init: fakeClock,
  viewport: { width: Number(size[1]), height: Number(size[2]) },
});
try {
  // Fetch the neighbourhood in real time first, as a viewer pausing would.
  await seek(page, start);
  await page.waitForTimeout(o.google ? 8800 : 5000);
  check();
  const step = (cell, encode, ms = 1000 / fps) => page.evaluate(
    ([ms, cell, columns, rows, encode]) => window.__video.step(ms, cell, columns, rows, encode),
    [ms, cell, columns, rows, encode],
  );
  await page.evaluate(() => window.__video.take());
  const [width, height] = await page.evaluate(([c, r]) => window.__video.setup(c, r, 480), [columns, rows]);
  for (let i = 0; i < fps; i++) await step(-1, false);
  await page.locator(".rp-play").evaluate((b) => b.click());
  // A paused scene may not have drawn since the takeover.
  for (let i = 0; !(await step(-1, false, 1)).drawn; i++) if (i === 60) throw Error("The scene never drew");

  const ffmpeg = spawn(pwCore.registry.registry.findExecutable("ffmpeg").executablePath(), [
    "-loglevel", "error", "-f", "image2pipe", "-c:v", "mjpeg", "-r", String(fps), "-i", "pipe:0",
    "-y", "-an", "-c:v", "libvpx-vp9", "-crf", "24", "-b:v", "0", "-deadline", "realtime", "-cpu-used", "6", "-row-mt", "1", "-threads", "4", out,
  ], { stdio: ["pipe", "ignore", "inherit"] });
  const closed = once(ffmpeg, "close");
  // A dead encoder is reported by its exit code below.
  ffmpeg.stdin.on("error", () => {});
  const changes = [];
  const playing = performance.now();
  let waited = 0;
  for (let i = 0; i < frames; i++) {
    const cell = Array.from({ length: cells }, (_, k) => Math.round(k * (frames - 1) / Math.max(1, cells - 1))).indexOf(i);
    const frame = await step(cell, true);
    check();
    changes.push([frame.at, frame.change]);
    // Wait for the pipe, so an encoder that died stops the run right away.
    const failed = await new Promise((done) => ffmpeg.stdin.write(Buffer.from(frame.jpeg, "base64"), done));
    if (failed) throw Error(`ffmpeg stopped: ${failed.message}`);
    const settling = performance.now();
    await page.evaluate(() => window.__video.settle(3000));
    waited += performance.now() - settling;
  }
  ffmpeg.stdin.end();
  const [code] = await closed;
  if (code) throw Error(`ffmpeg exited with ${code}`);
  const at = changes.at(-1)[0];
  // The first frame shows `start` itself, and the readout trails by one.
  if (at < end - 3 / fps) throw Error(`Playback stopped at ${at}s instead of ${end}s`);
  if (o.google && !stats.tiles) throw Error("No successful Google satellite tile responses");
  const sheet = out.replace(/webm$/, "jpg");
  writeFileSync(sheet, Buffer.from(await page.evaluate(() => window.__video.sheet()), "base64"));
  console.log(`${out} (${width}×${height}, ${frames} frames at ${fps} fps${o.google ? `, ${stats.tiles} Google tiles` : ""})\n${sheet}`);
  // A pop stands out from the motion around it.
  const typical = changes.map((c) => c[1]).sort((a, b) => a - b)[changes.length >> 1];
  const jumps = changes.slice(1).filter((c) => c[1] > 3 * typical + 1).sort((a, b) => b[1] - a[1]).slice(0, 8);
  console.log(`Loaded in ${((playing - began) / 1000).toFixed(0)} s, then ${((performance.now() - playing) / frames).toFixed(0)} ms per frame (${(waited / frames).toFixed(0)} ms waiting for tiles)`);
  console.log(`Typical change ${typical.toFixed(2)}. Jumps: ${jumps.map(([t, c]) => `${t.toFixed(2)}s (${c.toFixed(1)})`).join(", ") || "none"}`);
} finally {
  await browser.close();
}
