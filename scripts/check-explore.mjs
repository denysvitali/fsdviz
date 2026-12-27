// Opens `?explore` and `?inspect` in real Chromium, without a map and with
// the made-up town of `map-builder fixture` (docs/maps.md § Look at it).
//   node scripts/check-explore.mjs STORE [--site=URL]
import assert from "node:assert/strict";
import { mkdtemp } from "node:fs/promises";
import { createServer } from "node:http";
import { tmpdir } from "node:os";
import { join } from "node:path";
import sharp from "sharp";
import { preview } from "vite";
import { mapFile } from "./capture-plan.mjs";
import { flags, launchWith } from "./replay-page.mjs";

const [store] = process.argv.slice(2).filter((a) => !a.startsWith("--"));
if (!store) throw Error("Usage: node scripts/check-explore.mjs STORE [--site=URL]");
const at = flags(process.argv)("site");
const server = at ? undefined : await preview({ preview: { host: "127.0.0.1", port: 0 } });
const site = at ?? server.resolvedUrls.local[0];
const shots = await mkdtemp(join(tmpdir(), "fsdviz-explore-"));
console.log("Screenshots:", shots);
const browser = await launchWith(["--enable-unsafe-swiftshader", "--use-angle=swiftshader", "--disable-dev-shm-usage"]);
let published = false;
let errors = [];

async function open(query, options) {
  const page = await browser.newPage(options);
  page.setDefaultTimeout(30_000);
  page.on("pageerror", (error) => errors.push(String(error)));
  page.on("console", (message) => {
    // Chromium itself logs each missing file.
    const missing = !published && /^Failed to load resource/.test(message.text());
    if (!missing && (message.type() === "error" || /^wgpu|map tile/.test(message.text()))) errors.push(message.text());
  });
  await page.route((url) => url.pathname.startsWith(`${new URL(site).pathname}maps/`), (route) => {
    const body = published && mapFile(store, new URL(route.request().url()).pathname.split("/maps/")[1]);
    return route.fulfill(body ? { body, contentType: "application/octet-stream" } : { status: 404 });
  });
  await page.goto(new URL(query, site).href);
  return page;
}

async function shoot(page, name) {
  const path = join(shots, `${name}.png`);
  await page.screenshot({ path });
  assert.deepEqual(errors, [], `Errors on ${name}`);
  return path;
}

/** Waits until all is drawn, then checks that it isn't one flat colour. */
async function drawn(page, name) {
  await page.waitForFunction(() => Number(document.querySelector("#stage")?.dataset.tiles) > 0 && !document.querySelector("#root.loading"));
  await page.waitForTimeout(300);
  const { width, height } = page.viewportSize();
  const ground = await sharp(await shoot(page, name)).extract({ left: width >> 2, top: height >> 1, width: width >> 1, height: height >> 2 }).stats();
  assert(ground.entropy > 2, `${name} is nearly empty: entropy ${ground.entropy.toFixed(2)}`);
}

const place = (page) => page.locator("#where").textContent();

try {
  // As on a site whose map isn't published. It appears without a reload.
  const page = await open("?explore", { viewport: { width: 640, height: 400 } });
  await page.getByText("No map here yet").waitFor();
  assert(!(await page.locator("#message").isVisible()) && !(await page.locator(".modes").isVisible()));
  await shoot(page, "absent");
  published = true;
  await page.locator("#absent").waitFor({ state: "hidden", timeout: 45_000 });
  await drawn(page, "town");
  assert.equal(page.workers().length, 1, "Tiles are decoded in a worker");

  const before = await place(page);
  await page.keyboard.down("w");
  await page.waitForFunction((was) => document.querySelector("#where").textContent.split(" · ")[0] !== was, before.split(" · ")[0]);
  await page.keyboard.up("w");
  await page.keyboard.press("Space");
  await page.getByText("free height").waitFor();
  await page.keyboard.press("4");
  await page.locator("[data-mode='4'][aria-pressed=true]").waitFor();
  await page.waitForTimeout(1200);
  await drawn(page, "aerial");
  await page.close();

  const phone = await open("?explore&quality=low", { viewport: { width: 390, height: 700 }, hasTouch: true, isMobile: true });
  await drawn(phone, "phone");
  const was = await place(phone);
  const { x, y } = await phone.locator("#forward").boundingBox();
  const touch = await phone.context().newCDPSession(phone);
  const send = (type, ...touchPoints) => touch.send("Input.dispatchTouchEvent", { type, touchPoints });
  await send("touchStart", { x: x + 20, y: y + 20 });
  await phone.waitForFunction((was) => document.querySelector("#where").textContent.split(" · ")[0] !== was, was.split(" · ")[0]);
  await send("touchEnd");
  // A finger to the left turns to the right.
  await send("touchStart", { x: 200, y: 400 });
  for (const x of [180, 140, 100]) await send("touchMove", { x, y: 400 });
  await send("touchEnd");
  await phone.waitForFunction((was) => Number(/(\d+)°/.exec(document.querySelector("#where").textContent)[1]) > was, Number(/(\d+)°/.exec(was)[1]));
  await phone.locator("#help summary").tap();
  await phone.getByText("Double-tap").waitFor();
  await shoot(phone, "touch");
  await phone.close();

  const inspector = await open("?inspect&quality=low", { viewport: { width: 900, height: 600 } });
  await inspector.getByText("Tile borders and ids").click();
  await inspector.locator("#labels span").first().waitFor();
  await drawn(inspector, "inspector");
  await inspector.close();

  // A plain host that says nothing about caching (docs/hosting.md). Routes
  // like the one above would turn the browser's cache off.
  let asked = [];
  const host = createServer((request, response) => {
    asked.push(request.url.slice(1));
    const body = mapFile(store, request.url.slice(1));
    response.writeHead(body ? 200 : 404, { "Access-Control-Allow-Origin": "*" }).end(body);
  });
  await new Promise((ready) => host.listen(0, "127.0.0.1", ready));
  const visitor = await browser.newPage({ viewport: { width: 640, height: 400 } });
  const address = new URL(`?explore&maps=http://127.0.0.1:${host.address().port}`, site).href;
  await visitor.goto(address);
  await drawn(visitor, "elsewhere");
  assert(asked.some((path) => path.startsWith("objects/")));
  asked = [];
  await visitor.goto(address);
  await drawn(visitor, "again");
  assert.deepEqual([...new Set(asked)], ["channels/rolling.pb"], "The browser keeps what never changes");
  await visitor.close();
  host.close();
  console.log("The explorer and the inspector work.");
} finally {
  await browser.close();
  await server?.close();
}
