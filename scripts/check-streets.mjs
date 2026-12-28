// Run a built explorer in real Chromium. Optional public viewpoints produce
// clean images and matching Street View links for human review.
import assert from "node:assert/strict";
import { mkdtemp, readFile } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { preview } from "vite";
import { pose as cameraPose, region } from "../src/map/street/catalog.ts";
import { flags, launchWith } from "./replay-page.mjs";

const args = process.argv.slice(2);
const flag = flags(args);
const views = args.filter((v) => !v.startsWith("--"));
const expected = JSON.parse(await readFile(join(flag("source") ?? "public/streets", "index.json"), "utf8"));
const server = flag("site") ? undefined : await preview({ preview: { host: "127.0.0.1", port: 0 } });
const site = new URL(flag("site") ?? server.resolvedUrls.local[0]);
let browser;
try {
  const catalog = await (await fetch(new URL("streets/index.json", site))).json();
  assert.equal(catalog.version, expected.version);
  for (const [id, city] of Object.entries(expected.cities)) {
    assert.deepEqual(catalog.cities[id], city, "Stale or incomplete street map for " + id);
  }
  browser = await launchWith([
    "--enable-unsafe-swiftshader",
    "--use-angle=swiftshader",
    "--disable-dev-shm-usage",
  ]);
  const page = await browser.newPage({ viewport: { width: 1120, height: 710 } });
  page.setDefaultTimeout(120000);
  const loaded = new Set();
  const errors = [];
  let ranges = 0;
  let failNext = false;
  let blocked = "";
  let failures = 0;
  page.on("pageerror", (error) => errors.push(error.message));
  page.on("console", (message) => {
    if (/GL_INVALID|shader error|VALIDATE_STATUS/i.test(message.text())) errors.push(message.text());
  });
  page.on("response", (response) => {
    if (response.ok()) loaded.add(response.url());
  });
  await page.route("**/*", (route) => {
    const request = route.request();
    const url = request.url();
    if (url.startsWith("http") && !url.startsWith(site.href)) return route.abort();
    if (blocked && url.endsWith(blocked)) {
      failures++;
      return route.fulfill({ status: 503, body: "Retry test" });
    }
    if (url.includes("/streets/") && request.headers().range) {
      ranges++;
      if (failNext) {
        failNext = false;
        return route.fulfill({ status: 503, body: "Retry test" });
      }
    }
    return route.continue();
  });
  const tick = () =>
    page.evaluate(
      () => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve))),
    );
  async function settled(id) {
    await page.waitForSelector("#compare[href]");
    await page.waitForSelector("#status", { state: "hidden" });
    await page.waitForSelector("#retry", { state: "hidden" });
    await tick();
    const city = expected.cities[id];
    const graph = new URL("streets/" + id + "/" + city.graph + ".bin", site);
    assert.ok(loaded.has(graph.href), "Browser did not load expected graph for " + id);
    assert.equal(new URL(page.url()).searchParams.get("street"), id);
    assert.deepEqual(errors, []);
  }

  async function picker() {
    await page.goto(new URL("?map&pick#17/46.00221/8.95028/20/0", site).href);
    const picking = page.locator("#picking");
    const ready = picking.getByText("Tap a blue road to enter");
    await ready.waitFor();
    await page.keyboard.press("Escape");
    await picking.waitFor({ state: "hidden" });
    assert.ok(!new URL(page.url()).searchParams.has("pick"));
    await page.locator("#street").click();
    await page.locator("#pick-road").click();
    await ready.waitFor();
    await tick();
    const { width, height } = page.viewportSize();
    await page.mouse.click(width / 2, height / 2);
    await page.waitForURL(/street=lugano/);
    await settled("lugano");
    assert.equal(await page.locator("#road").textContent(), "Riva Vincenzo Vela");
    console.log("Opened the waterfront directly from a selectable map road.");
  }

  async function rides() {
    const reverse = expected.cities.como?.rides?.find((r) => r.to === "lugano");
    if (!reverse) return;
    await page.setViewportSize({ width: 680, height: 422 });
    await page.goto(new URL("?map&street=como&tour=lugano", site).href);
    const tour = page.locator("#tour");
    await tour.waitFor({ state: "visible" });
    assert.equal(await tour.textContent(), "To Lugano · " + reverse.km.toFixed(1) + " km");
    await page.locator("#play[aria-pressed=true]").evaluate((el) => el.click());
    await settled("como");
    const choice = page.locator("#choices button[aria-pressed=false]").first();
    const exit = await choice.getAttribute("title");
    await choice.click();
    await tour.waitFor({ state: "hidden" });
    assert.equal(await page.locator("#choices button[aria-pressed=true]").getAttribute("title"), exit);
    assert.ok(!new URL(page.url()).searchParams.has("tour"));
    console.log("Chose a different turn in Como and resumed free exploration.");

    // A failed itinerary must not prevent the normal controls from working.
    const ride = expected.cities.lugano.rides.find((r) => r.to === "como");
    blocked = ride.file + ".bin";
    await page.goto(new URL("?map&street=lugano&tour=como", site).href);
    await settled("lugano");
    assert.match(await tour.textContent(), /Route unavailable/);
    assert.equal(await page.locator("#play").getAttribute("aria-pressed"), "false");
    assert.equal(failures, 1);

    // Approach the first handoff on Riva Paradiso. Retry on the current
    // page, cross into the next region, then turn round and come back.
    const other = "lugano-8598-5830";
    blocked = expected.cities[other].graph + ".bin";
    await page.goto(new URL("?map&street=lugano#45.981685,8.954843,173", site).href);
    await page.locator("#retry:visible").waitFor();
    let reloads = 0;
    page.on("load", () => reloads++);
    assert.ok(failures >= 2);
    blocked = "";
    await page.locator("#retry").click();
    await settled("lugano");
    await page.locator("#speed").evaluate((el) => {
      el.click();
      el.click();
    });
    for (const id of [other, "lugano"]) {
      if (id === "lugano") await page.locator("#turn").click();
      await page.locator("#play").evaluate((el) => el.click());
      await page.waitForURL((url) => url.searchParams.get("street") === id);
      await page.locator("#play[aria-pressed=true]").evaluate((el) => el.click());
      await settled(id);
      assert.equal(await page.locator("#road").textContent(), "Riva Paradiso");
    }
    assert.equal(reloads, 0);
    console.log("Recovered from two 503s and rode across the boundary in both directions.");
  }
  if (views.length) {
    const out = await mkdtemp(join(tmpdir(), "fsdviz-streets-"));
    for (const [i, view] of views.entries()) {
      const [id, ...pose] = view.split(",");
      const target = pose.length ? cameraPose(pose.join(",")) : undefined;
      assert.ok(
        expected.cities[id] && (!pose.length || (pose.length >= 3 && target)),
        "Expected city or city,lat,lon,heading[,travel]",
      );
      const city = (target && region(Object.values(expected.cities), target)) ?? expected.cities[id];
      await page.goto(new URL("?map&street=" + id + "#" + pose.join(","), site).href);
      await settled(city.id);
      const link = await page.locator("#compare").getAttribute("href");
      const path = join(out, i + "-" + city.id + ".png");
      await page.addStyleTag({ content: "#root > :not(#streetview){opacity:0!important}" });
      await page.screenshot({ path });
      console.log(path, city.graph, await page.locator("#road").textContent(), link);
    }
  } else if (args.includes("--pick")) {
    await picker();
  } else if (args.includes("--rides")) {
    await rides();
  } else {
    await page.goto(new URL("?map#17.9/46.00353/8.95214/39/49", site).href);
    const list = page.locator("#street-list button");
    await list.first().waitFor({ state: "attached" });
    await page.locator("#street").click();
    const names = Object.values(expected.cities).map((c) => c.name);
    for (const name of new Set(names))
      assert.equal((await list.allTextContents()).filter((n) => n === name).length, 1);
    failNext = true;
    await page.locator("#street-list").getByRole("button", { name: "Lugano", exact: true }).click();
    await page.locator("#retry:visible").click();
    await settled("lugano");
    assert.ok(ranges > 1);
    const heading = async () =>
      Number(new URL(await page.locator("#compare").getAttribute("href")).searchParams.get("heading"));
    const first = await heading();
    await page.mouse.move(430, 270);
    await page.mouse.down();
    await page.mouse.move(580, 270, { steps: 2 });
    await page.mouse.up();
    await tick();
    const angle = await heading();
    assert.ok(Math.abs(first - angle) > 10);
    const before = ranges;
    await page.reload();
    await settled("lugano");
    assert.ok(Math.abs((await heading()) - angle) < 0.11);
    assert.ok(ranges - before < before / 2, "Reload should reuse street tiles");
    await page.locator("#reset").click();
    await tick();
    const direction = await heading();
    await page.locator("#turn").click();
    await tick();
    assert.ok(Math.abs(direction - (await heading())) > 150);
    // The first fork is on the northward approach.
    await page.locator("#turn").click();
    await tick();
    const choice = page.locator("#choices button[aria-pressed=false]").first();
    await choice.click();
    await page.locator("#speed").click();
    assert.equal(await page.locator("#speed").textContent(), "2×");
    const position = () => new URL(page.url()).hash.split(",").slice(0, 2).join(",");
    const start = position();
    await page.locator("#play").click();
    await tick();
    await page.locator("#play").click();
    await tick();
    assert.notEqual(start, position());
    await page.locator("#expand").click();
    await page.locator("#mini").click();
    await settled("lugano");
    assert.equal(await page.locator("#expand").getAttribute("aria-expanded"), "false");
    await page.setViewportSize({ width: 390, height: 844 });
    await page.locator("#places").click();
    await page.locator("#find").fill("Riva Vincenzo Vela");
    await page.locator("#find").press("Enter");
    await settled("lugano");
    assert.equal(await page.locator("#road").textContent(), "Riva Vincenzo Vela");
    await page.locator("#places").click();
    await page.locator("#cities").getByRole("button", { name: "Bern", exact: true }).click();
    await page.waitForURL(/street=bern/);
    await settled("bern");
    assert.equal(await page.evaluate(() => document.body.scrollWidth <= innerWidth), true);
    console.log("Street controls and retry passed.", before, "initial ranges.", ranges, "total.");
    await picker();
    await page.setViewportSize({ width: 890, height: 580 });
    for (const end of ["max", "min"]) {
      await page.goto(new URL("?map&street#333", site).href);
      await page.waitForSelector("#more-roads[href]");
      await page.locator("input[type=range]").evaluate((slider, end) => {
        slider.value = slider[end];
        slider.dispatchEvent(new Event("input"));
      }, end);
      await tick();
      if (end === "max") await page.locator("#play").click();
      else await page.keyboard.down("s");
      await page.waitForURL(/street=lugano/);
      await page.keyboard.up("s");
      await page.waitForSelector("#compare[href]");
      await page.keyboard.press("Escape");
      await settled("lugano");
      console.log("Waterfront exit", end, await page.locator("#road").textContent());
    }
    await rides();
  }
} finally {
  await browser?.close();
  await server?.close();
}
