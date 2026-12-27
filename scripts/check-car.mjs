// check-car: opens the car's bundle the way its dashboard does. The page may
// only ask for files that docs/car.md names, and the dashboard's CSP holds.
//
//   node scripts/check-car.mjs [dist-car/files]
import { readdirSync, readFileSync } from "node:fs";
import { createServer } from "node:http";
import { extname, join } from "node:path";
import { launch, watchModels } from "./replay-page.mjs";

const dir = process.argv[2] ?? "dist-car/files";
// The contract (docs/car.md § Contents). A new file needs a controller that serves it.
const FILES = ["contract", "fsd-apviz.gz", "fsd_viewer.d.ts", "fsd_viewer_bg.wasm", "viewer.css", "viewer.d.ts", "viewer.js", "worker.js",
  ...["ambulance", "bus", "construction", "fire", "garbage", "minivan", "pickup", "police", "schoolbus", "sedan", "suv", "sweeper", "truck", "van"].map((m) => `${m}.glb`)].sort();
const built = readdirSync(dir).sort();
const [extra, missing] = [built.filter((f) => !FILES.includes(f)), FILES.filter((f) => !built.includes(f))];
if (extra.length || missing.length) throw Error(`The bundle breaks its contract. Not in it: ${extra}. Missing: ${missing}`);

const CSP = "default-src 'self'; script-src 'self' 'wasm-unsafe-eval'; style-src 'self'; img-src 'self' data: blob:; connect-src 'self' https:; worker-src 'self' blob:";
const HOST = `import { LiveScene, start } from "/viewer/viewer.js";
const model = async (name) => (await fetch(name === "walking_ped" ? "/pedestrian.glb" : "/car.glb")).arrayBuffer();
globalThis.__FSDVIZ_MODEL__ = model;
if (typeof LiveScene !== "function") throw Error("No LiveScene");
const mount = await start();
mount(document.getElementById("root"), { url: "/drive.fsdv2" });`;
const page = `<!doctype html><link rel="stylesheet" href="/viewer/viewer.css"><link rel="stylesheet" href="/host.css"><div id="root"></div><script type="module" src="/host.js"></script>`;
const routes = {
  "/": () => page, "/host.js": () => HOST, "/host.css": () => "html, body, #root { height: 100%; margin: 0 }",
  "/car.glb": () => readFileSync("assets/models/car.glb"), "/pedestrian.glb": () => readFileSync("assets/models/pedestrian.glb"),
  "/drive.fsdv2": () => readFileSync("public/examples/zurich.fsdv2"),
  ...Object.fromEntries(FILES.map((f) => [`/viewer/${f}`, () => readFileSync(join(dir, f))])),
};
const TYPES = { "": "text/html", ".js": "text/javascript", ".css": "text/css", ".wasm": "application/wasm" };
const problems = [];
const server = createServer((request, response) => {
  const { pathname } = new URL(request.url, "http://localhost");
  const body = routes[pathname];
  if (!body && pathname !== "/favicon.ico") problems.push(`Asked for ${pathname}, which no host serves`);
  response.writeHead(body ? 200 : 404, { "content-type": TYPES[extname(pathname)] ?? "application/octet-stream", "content-security-policy": CSP });
  response.end(body?.());
});
await new Promise((ready) => server.listen(0, "127.0.0.1", ready));
const url = `http://127.0.0.1:${server.address().port}/`;
const browser = await launch(true);
try {
  const tab = await browser.newPage({ viewport: { width: 640, height: 400 } });
  tab.setDefaultTimeout(120_000);
  // The bundle has to work without a network. Its host answers everything else.
  await tab.route((to) => !to.href.startsWith(url) && !/^(blob|data):/.test(to.protocol), (route) => route.abort());
  await tab.addInitScript(() => {
    addEventListener("securitypolicyviolation", (e) => console.error(`CSP blocks ${e.effectiveDirective} (${e.blockedURI}) ${e.sourceFile}:${e.lineNumber}`));
  });
  tab.on("pageerror", (e) => problems.push(e.message));
  tab.on("console", (line) => { if (/^CSP blocks|panicked at|wgpu error/.test(line.text())) problems.push(line.text().slice(0, 600)); });
  watchModels(tab, (e) => problems.push(e.message));
  await tab.goto(url);
  const scene = tab.locator('canvas[aria-label="Recorded driving scene"]');
  await tab.waitForFunction(() => document.querySelector('[aria-label="Replay time"]')?.max > 100 && !document.querySelector(".rp-loading"), null, { timeout: 90_000 })
    .catch((e) => { problems.push(`The replay never opened: ${e.message.split("\n")[0]}`); });
  await tab.locator(".rp-play").click({ timeout: 5000 }).catch(() => problems.push("No play button"));
  await tab.waitForTimeout(3000);
  // A software GPU has no time for a picture while it plays.
  await tab.locator(".rp-play").evaluate((button) => button.click()).catch(() => {});
  // One flat colour compresses to almost nothing.
  if (!problems.length && (await scene.screenshot()).length < 30_000) problems.push("The scene stayed blank");
} finally {
  await browser.close();
  server.close();
}
if (problems.length) throw Error([...new Set(problems)].join("\n"));
console.log(`The car's bundle opens a drive from its ${FILES.length} files, under the dashboard's CSP`);
