// replay-frames: screenshots of the replay at given times, to check
// a recording's rendering without a GPU (headless SwiftShader).
//
//   node scripts/replay-frames.mjs http://localhost:4173/ drive.fsdv2 outDir [--auto] [--google] [--phone] [--scale=N] [--full] [--hybrid|--satellite|--signals-only] [--imagery=N] [--light=Day] [--shots=N] [--playing] [--idle] [--view=Follow] [--zoom=N] [--layers=Label,…] t1 t2 …
//
// Serve the site with `npm run preview` first. Writes
// outDir/<view>-<t>.png per time (1280 × 800, or 432 × 812 with --phone, at 2×
// unless --scale says otherwise: 1 renders about four times faster).
// --auto offers both APIs and verifies the viewer selects WebGL2 on SwiftShader.
// --hybrid adds satellite detail to the 3D map. --imagery sets its percentage.
// --shots repeats each paused capture to check that the scene holds still.
// --full turns Fast rendering off. --light picks Day, Dusk or Night instead of
// the light recorded with the drive.
// --google requires Google satellite tiles and rejects fallback imagery.
// --view picks a camera (default Car mode, or a preset such as Wide); --layers ticks extra Layers
// checkboxes by label (e.g. "Fast rendering"); "-Label" unticks one. --zoom scrolls the view out N wheel
// steps (negative: in), e.g. a top-down Overhead over a whole car park. Paused frames keep the paused
// quality budget; --playing plays ~1.5 s from each time and shoots mid-motion
// (playback-quality path; the playhead lands wherever SwiftShader gets to).
// --idle plays until Car mode's overlays have faded (ui/chrome.rs) and shoots.
import { mkdirSync } from "node:fs";
import { join } from "node:path";
import { openReplay, options, seek, VIEW_FLAGS, zoom } from "./replay-page.mjs";

const args = process.argv.slice(2);
const o = options(args);
const [url, recording, out, ...rest] = args.filter((a) => !a.startsWith("--"));
const times = rest.map(Number);
if (!url || !recording || !out || !times.length || times.some((t) => !Number.isFinite(t) || t < 0))
  throw Error(`Expected http://localhost:4173/ recording.fsdv2 outDir ${VIEW_FLAGS} [--shots=N] [--playing] [--idle] t1 t2 …`);
const idle = args.includes("--idle");
const playing = idle || args.includes("--playing");
const shots = Number(o.flag("shots") ?? 1);
if (!Number.isInteger(shots) || shots < 1 || shots > 10 || (playing && shots > 1))
  throw Error("Use --shots=1 to 10 on paused frames");
mkdirSync(out, { recursive: true });

const { browser, page, scene, stats, check } = await openReplay(url, recording, o);
try {
  for (const time of times) {
    await seek(page, time);
    // Allow on-demand assets and the camera to settle.
    await page.waitForTimeout(o.google ? (stats.tiles ? 5200 : 8800) : 2500);
    check();
    await page.waitForFunction(() => !document.querySelector(".rp-loading"));
    // Car mode frames each gear anew, which undoes an earlier zoom.
    if (o.zoom && o.view === "Car") {
      await zoom(page, scene, o.zoom);
      await page.waitForTimeout(1000);
    }
    if (playing) {
      await page.locator(".rp-play").click();
      if (idle) {
        await page.waitForSelector(".rp-chrome.rp-hidden", { state: "attached", timeout: 20000 });
        await page.waitForTimeout(800);
      } else await page.waitForTimeout(1500);
    }
    // Adjacent frames at 60 Hz can share a tenth of a second. Keep the
    // supplied precision and preserve the old suffix for whole seconds.
    const stamp = Number.isInteger(time) ? time.toFixed(1) : String(time);
    check();
    if (o.google && !stats.tiles) throw Error("No successful Google satellite tile responses");
    for (let i = 1; i <= shots; i++) {
      if (i > 1) await page.waitForTimeout(700);
      const file = join(out, `${o.view}-${stamp}${shots > 1 ? "-" + i : ""}.png`);
      await page.screenshot({ path: file });
      check();
      console.log(o.google ? `${file} (Google satellite, ${stats.tiles} tiles, ${stats.overtureRanges} Overture ranges so far)` : file);
    }
    if (playing) await page.locator(".rp-play").click();
  }
} finally {
  await browser.close();
}
