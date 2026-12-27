// Run a built explorer in real Chromium. Optional public viewpoints produce
// clean images and matching Street View links for human review.
import assert from "node:assert/strict";
import { mkdtemp, readFile } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { preview } from "vite";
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
  if (views.length) {
    const out = await mkdtemp(join(tmpdir(), "fsdviz-streets-"));
    for (const [i, view] of views.entries()) {
      const [id, ...pose] = view.split(",");
      const city = expected.cities[id];
      assert.ok(
        city && (!pose.length || (pose.length === 3 && pose.every((x) => x && Number.isFinite(+x)))),
        "Expected city or city,lat,lon,heading",
      );
      await page.goto(new URL("?map&street=" + id + "#" + pose.join(","), site).href);
      await settled(id);
      const link = await page.locator("#compare").getAttribute("href");
      const path = join(out, i + "-" + id + ".png");
      await page.addStyleTag({ content: "#root > :not(#streetview){opacity:0!important}" });
      await page.screenshot({ path });
      console.log(path, city.graph, await page.locator("#road").textContent(), link);
    }
  } else {
    await page.goto(new URL("?map", site).href);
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
    await page.locator("#mini").click({ position: { x: 69, y: 106 } });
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
  }
} finally {
  await browser?.close();
  await server?.close();
}
