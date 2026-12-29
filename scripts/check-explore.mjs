// Opens `?explore` and `?inspect` in real Chromium, without a map and with
// the made-up town of `map-builder fixture` (docs/maps.md § Look at it).
//   node scripts/check-explore.mjs STORE [--site=URL] [--only=desktop|phone|inspector|cache]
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
if (!store) throw Error("Usage: node scripts/check-explore.mjs STORE [--site=URL] [--only=PART]");
const PARTS = ["desktop", "phone", "inspector", "cache"], only = flags(process.argv)("only");
if (only && !PARTS.includes(only)) throw Error(`--only is one of ${PARTS.join(", ")}`);
const part = (name) => !only || only === name;
const at = flags(process.argv)("site");
const server = at ? undefined : await preview({ preview: { host: "127.0.0.1", port: 0 } });
const site = at ?? server.resolvedUrls.local[0];
// The Pages build can default to a remote .fsdmap via VITE_MAPS_URL.
// Both the intercepted pages and the plain cache host serve the fixture here.
const fixture = `?maps=${encodeURIComponent("./maps/")}`;
const explore = `${fixture}&explore`;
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
  await page.screenshot({ path, timeout: 90_000 });
  assert.deepEqual(errors, [], `Errors on ${name}`);
  return path;
}

/** Waits until all is drawn, then checks that it isn't one flat colour. */
async function drawn(page, name) {
  await page.waitForFunction(() => Number(document.querySelector("#stage")?.dataset.tiles) > 0 && document.querySelector("#root.shown:not(.loading)"));
  await page.waitForTimeout(700);
  const { width, height } = page.viewportSize();
  const ground = await sharp(await shoot(page, name)).extract({ left: width >> 2, top: height >> 1, width: width >> 1, height: height >> 2 }).stats();
  assert(ground.entropy > 2, `${name} is nearly empty: entropy ${ground.entropy.toFixed(2)}`);
}

// A published snapshot can combine several regions' survey credits.
async function checkAttribution(page) {
  await page.locator("#credits").evaluate((credits) => {
    const extra = document.createTextNode(" · Regional survey and aerial photography".repeat(14));
    credits.append(extra);
    try {
      const top = credits.getBoundingClientRect().top;
      for (const item of document.querySelectorAll("#where, #help, #forward, .zoom")) {
        if (item.getBoundingClientRect().bottom > top) throw Error("Map controls cover attribution");
      }
    } finally {
      extra.remove();
    }
  });
}

const place = (page) => page.locator("#where").textContent();

/** Metres above the ground, as shown. */
const height = async (page) => {
  const [, value, unit] = / · ([\d.]+) (k?m) up/.exec(await place(page));
  return value * (unit === "km" ? 1000 : 1);
};

/** Several identical readings can be just one slow frame in software. */
async function settled(page) {
  await page.locator('#stage[aria-busy="false"]').waitFor({ timeout: 180_000 });
}

async function rests(page, least, most) {
  await settled(page);
  const up = await height(page);
  assert(up >= least && up <= most, `The camera didn't come to ${least} to ${most} m: ${await place(page)}`);
}

try {
  if (part("desktop")) {
    // As on a site whose map isn't published. It appears without a reload.
    const page = await open(`${fixture}&map`, { viewport: { width: 640, height: 400 } });
    await page.getByText("No map here yet").waitFor();
    assert.equal(new URL(page.url()).search, explore);
    assert(!(await page.locator("#message").isVisible()) && !(await page.locator(".modes").isVisible()));
    await shoot(page, "absent");
    published = true;
    await page.locator("#absent").waitFor({ state: "hidden", timeout: 45_000 });
    await drawn(page, "town");
    await checkAttribution(page);
    // It began above and came down by itself.
    await rests(page, 1.4, 1.8);
    assert.equal(page.workers().length, 1, "Tiles are decoded in a worker");

    // The first frame can still be above the town. Compare light at street level.
    await drawn(page, "day");
    const before = await place(page);
    const lighting = page.getByLabel("Lighting");
    const brightness = async (name) => {
      const capture = await sharp(join(shots, `${name}.png`)).extract({ left: 160, top: 128, width: 320, height: 168 }).greyscale().raw().toBuffer();
      return capture.reduce((sum, x) => sum + x, 0) / capture.length;
    };
    await lighting.selectOption("night");
    await settled(page);
    await drawn(page, "night");
    assert.equal(new URL(page.url()).searchParams.get("light"), "night");
    assert.equal(await place(page), before);
    assert((await brightness("night")) < (await brightness("day")) * 0.85, "Even a resting view should switch to night");
    await lighting.selectOption("day");
    await settled(page);
    await page.keyboard.down("w");
    await page.waitForFunction((was) => document.querySelector("#where").textContent.split(" · ")[0] !== was, before.split(" · ")[0]);
    await page.keyboard.up("w");
    await page.keyboard.press("4");
    await rests(page, 500, 1000);
    await drawn(page, "bird");
    // A trackpad's pinch comes down on a street, and a ride goes on up there.
    await page.mouse.move(320, 230);
    await page.keyboard.down("Control");
    for (let i = 0; i < 8; i++) await page.mouse.wheel(0, -80);
    await page.keyboard.up("Control");
    await rests(page, 1.4, 1.8);
    await page.keyboard.press("Space");
    await page.locator("#ride[aria-pressed=true]").waitFor();
    await page.keyboard.press("3");
    // A ride never rests. Wait for the ascent even with a software GPU.
    await page.waitForFunction(() => Number(/ · (\d+)[\d.]* m up/.exec(document.querySelector("#where").textContent)?.[1]) > 40, null, { timeout: 90_000 });
    await page.locator("#ride[aria-pressed=true]").waitFor();
    await drawn(page, "ride");
    if (await page.locator("#ride[aria-pressed=true]").count()) await page.keyboard.press("Space");
    // Keep aerial imagery offline. The fixture supplies the street coverage.
    await page.route(url => url.origin !== new URL(site).origin, route => route.fulfill({ status: 204 }));
    const [lat, lon] = before.split(" · ")[0].split(", ");

    await page.keyboard.press("4");
    await rests(page, 500, 1000);
    await page.keyboard.down("Control");
    for (let i = 0; i < 3; i++) await page.mouse.wheel(0, 80);
    await page.keyboard.up("Control");
    await rests(page, 2600, Infinity);
    assert.equal(new URL(page.url()).search, explore);
    // A saved aerial view stays there until the user zooms in.
    await page.goto(new URL(`${fixture}&map#16/${lat}/${lon}/0/0`, site).href);
    await page.locator("#terrain canvas").first().waitFor();
    await page.mouse.move(320, 200);
    await page.mouse.wheel(0, -180);
    await page.waitForURL(url => url.searchParams.has("explore") && url.searchParams.get("maps") === "./maps/" && url.hash.includes(","));
    await page.close();
  }

  published = true;
  if (part("phone")) {
    const phone = await open(`${explore}&quality=low&light=sunset`, { viewport: { width: 390, height: 700 }, hasTouch: true, isMobile: true });
    await phone.getByText("Loading the map…").waitFor();
    await drawn(phone, "phone");
    await checkAttribution(phone);
    assert.equal(await phone.getByLabel("Lighting").inputValue(), "sunset");
    await rests(phone, 1.4, 1.8);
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

    // One zoom from the street to a bird's view and back, with two fingers.
    const pinch = async (from, to) => {
      const at = (d) => [{ x: 195 - d / 2, y: 330 - d / 4, id: 1 }, { x: 195 + d / 2, y: 330 + d / 4, id: 2 }];
      await send("touchStart", ...at(from));
      for (let i = 1; i <= 8; i++) await send("touchMove", ...at(from + ((to - from) * i) / 8));
      await send("touchEnd");
      await settled(phone);
    };
    await rests(phone, 1.4, 1.8);
    let up = 1.6;
    for (let i = 0; i < 12 && up < 500; i++) {
      await pinch(300, up < 150 ? 100 : 200);
      const now = await height(phone);
      assert(now > up, `A pinch went from ${up} to ${now} m`);
      up = now;
    }
    assert(up >= 500, `Only ${up} m up`);
    await drawn(phone, "bird-touch");
    for (let i = 0; i < 16 && up > 2; i++) {
      await pinch(100, 300);
      up = await height(phone);
    }
    await rests(phone, 1.4, 1.8);
    await drawn(phone, "landed");
    // With one hand, zoom out and pan without turning the map.
    await phone.getByRole("button", { name: "Zoom out" }).tap();
    await rests(phone, 6, 14);
    await phone.getByRole("button", { name: "Zoom in" }).tap();
    await rests(phone, 1.4, 1.8);
    await phone.locator("#bird").tap();
    await rests(phone, 600, 800);
    const above = await place(phone);
    await send("touchStart", { x: 180, y: 320 });
    await send("touchMove", { x: 235, y: 320 });
    await send("touchEnd");
    await phone.waitForFunction((was) => document.querySelector("#where").textContent.split(" · ")[0] !== was, above.split(" · ")[0]);
    assert.equal((await place(phone)).split(" · ")[2], above.split(" · ")[2]);
    await phone.locator("#help summary").tap();
    await phone.getByText("Double-tap").waitFor();
    await shoot(phone, "touch");
    await phone.close();
  }

  if (part("inspector")) {
    const inspector = await open(`${fixture}&inspect&quality=low`, { viewport: { width: 900, height: 600 } });
    await inspector.getByText("Tile borders and ids").click();
    await inspector.locator("#labels span").first().waitFor();
    await drawn(inspector, "inspector");
    await inspector.close();
  }

  if (part("cache")) {
    // A plain host that says nothing about caching (docs/hosting.md). Routes
    // like the one above would turn the browser's cache off.
    let asked = [];
    const { origin, pathname } = new URL(site);
    const host = createServer(async (request, response) => {
      const { pathname: path } = new URL(request.url, origin);
      if (path.startsWith(`${pathname}maps/`)) {
        const file = path.slice(pathname.length + 5);
        asked.push(file);
        const body = mapFile(store, file);
        return response.writeHead(body ? 200 : 404).end(body);
      }
      const page = await fetch(origin + request.url);
      response.writeHead(page.status, { "Content-Type": page.headers.get("Content-Type") ?? "" }).end(Buffer.from(await page.arrayBuffer()));
    });
    await new Promise((ready) => host.listen(0, "127.0.0.1", ready));
    const visitor = await browser.newPage({ viewport: { width: 640, height: 400 } });
    const kept = new Set();
    visitor.on("requestfinished", (request) => kept.add(new URL(request.url()).pathname.split("/maps/")[1]));
    const address = `http://127.0.0.1:${host.address().port}${pathname}${explore}`;
    await visitor.goto(address);
    await drawn(visitor, "elsewhere");
    await rests(visitor, 1.4, 1.8);
    // Which tiles a visit gets to depends on its pace, so only those it had count.
    const had = new Set([...kept].filter((path) => path?.startsWith("objects/")));
    assert(had.size && asked.some((path) => had.has(path)));
    asked = [];
    await visitor.goto(address);
    await drawn(visitor, "again");
    await rests(visitor, 1.4, 1.8);
    assert(asked.includes("channels/rolling.pb"));
    assert.deepEqual(asked.filter((path) => had.has(path)), [], "The browser keeps what never changes");
    await visitor.close();
    host.close();
  }
  console.log("The explorer and the inspector work.");
} finally {
  await browser.close();
  await server?.close();
}
