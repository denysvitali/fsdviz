// replay-recovery: crashes the browser's GPU process while a recording
// plays and requires playback to carry on with a picture.
//
//   node scripts/replay-recovery.mjs http://localhost:4173/ drive.fsdv2 [--auto]
//
// WebGPU, or WebGL2 with --auto (replay-frames.mjs).
import { openReplay, options, prepareFrame, seek } from "./replay-page.mjs";

const args = process.argv.slice(2);
const [url, recording] = args.filter((a) => !a.startsWith("--"));
if (!url || !recording) throw Error("Expected http://localhost:4173/ recording.fsdv2 [--auto]");
const view = options(args);
// Every pixel is drawn in software. A small scene crashes and recovers the same.
const replay = await openReplay(url, recording, view, { viewport: { width: 640, height: 400 } });
const { browser, page, scene, check, forgive } = replay;

async function checkPicture() {
  // One flat colour compresses to almost nothing.
  const picture = (await scene.screenshot()).length;
  check();
  console.log(`The picture takes ${picture} bytes`);
  if (picture < 25_000) throw Error(`The scene stayed blank (${picture} bytes)`);
}

try {
  if (view.auto) {
    await prepareFrame(replay, 30, view);
    await checkPicture();
  } else await seek(page, 30);
  await page.locator(".rp-play").evaluate((b) => b.click());
  const plays = (from) => page.waitForFunction((t) => Number(document.querySelector('[aria-label="Replay time"]').value) > t, from, { timeout: 60000 });
  await plays(30.2);
  await scene.evaluate((canvas) => { canvas.dataset.lost = "true"; });
  const cdp = await browser.newBrowserCDPSession();
  check();
  await cdp.send("Browser.crashGpuProcess");
  await page.waitForSelector('canvas[aria-label="Recorded driving scene"]:not([data-lost])', { timeout: 20000 });
  await page.waitForFunction(() => !document.querySelector(".rp-loading"), null, { timeout: 60000 });
  // The crash itself may interrupt WebGL2 calls. Later errors count.
  forgive();
  const at = Number(await page.getByLabel("Replay time").inputValue());
  if (at < 30.2) throw Error(`Playback went back to ${at}s`);
  await plays(at + 0.5);
  check();
  await checkPicture();
  console.log(`Recovered from a GPU crash at ${at.toFixed(1)}s`);
} finally {
  await browser.close();
}
