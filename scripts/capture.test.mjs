import { spawnSync } from "node:child_process";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, symlinkSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { expect, test } from "vitest";
import { addChange, directory, mapFile, mapLinks, offset, parse, plan } from "./capture-plan.mjs";
import { reviewPage } from "./capture-review.mjs";
import { snapshotTimes } from "./roadcam.mjs";
import { detail, project } from "./capture-map.mjs";

const options = (...args) => parse(["zurich.fsdv2", ...args]);

test("a single path produces a contact sheet across the whole recording", () => {
  const o = options();
  expect(o.view).toBe("car");
  expect(o.path).toBe("forecast");
  expect([o.width, o.height, o.background, o.night, o.links]).toEqual([714, 1080, "satellite", undefined, undefined]);
  const schedule = plan(o, 90);
  expect(schedule.frames).toBe(0);
  expect([...schedule.steps()].map((s) => s.time)).toEqual([5, 15, 25, 35, 45, 55, 65, 75, 85]);
  expect([...plan(o, 0).steps()]).toHaveLength(1);
});

test("the driven path is explicitly a replay, never the car camera", () => {
  const o = options("--path", "driven");
  expect(o.view).toBe("overview");
  const html = reviewPage(o, { start: 0, frames: 0 }, [{ time: 1, file: "frame-1.png" }], [], []);
  expect(html).toContain("<h1>Overview · driven path</h1>");
  expect(() => options("--view", "car", "--path", "driven")).toThrow(/replay/);
  expect(() => options("--path", "unknown")).toThrow(/--path/);
});

test("a map store serves its own files and nothing else", () => {
  const root = mkdtempSync(join(tmpdir(), "fsdviz-store-"));
  try {
    expect(() => options("--maps", root)).toThrow(/--maps/);
    mkdirSync(join(root, "channels"));
    writeFileSync(join(root, "channels/rolling.pb"), "x");
    writeFileSync(join(root, "secret"), "x");
    symlinkSync(join(root, "secret"), join(root, "channels/stable.pb"));
    expect(options("--maps", root, "--offline")).toMatchObject({ scenery: false, background: "map" });
    expect(options("--offline").background).toBe("satellite");
    expect(mapFile(root, "channels/rolling.pb")?.toString()).toBe("x");
    for (const path of ["channels/stable.pb", "channels/none.pb", "secret", "channels/../secret", "../secret", "channels", `objects/ab/${"0".repeat(64)}`])
      expect(mapFile(root, path)).toBeUndefined();
  } finally {
    rmSync(root, { recursive: true, force: true });
  }
});

test("an overview capture labels the alternate camera", () => {
  const o = options("--view", "overview");
  const html = reviewPage(o, { start: 0, frames: 0 }, [{ time: 1, file: "frame-1.png" }], [], []);
  expect(html).toContain("<h1>Overview</h1>");
  expect(html).toContain('alt="Overview at 1 s"');
  expect(html).not.toContain("Car view");
  expect(() => options("--view", "other")).toThrow(/--view/);
});

test("a vector-only review needs no imagery or comparison links", () => {
  const o = options("--background", "osm");
  expect(o.scenery).toBe(true);
  const html = reviewPage(o, { start: 0, frames: 0 }, [{ time: 1, file: "frame-1.png" }], [], []);
  expect(html).toContain("OpenFreeMap");
  expect(html).not.toContain("Esri");
  expect(html).not.toContain("Google");
  expect(html).not.toContain("Mapterhorn");
  expect(o.hills).toBeUndefined();
  expect(reviewPage(options("--hills"), { start: 0, frames: 0 }, [], [], [])).toContain("Mapterhorn");
});

test("merge ordered stills with a half-open video interval at nanosecond precision", () => {
  const schedule = plan(options("--at", "0.4,0,0.3", "--at", "0.3,0.25", "--video", "0.1:0.4"), 0.4);
  expect([schedule.frames, schedule.stills]).toEqual([3, 4]);
  const steps = [...schedule.steps()];
  expect(steps.map((s) => s.time)).toEqual([0, 0.1, 0.2, 0.25, 0.3, 0.4]);
  expect(steps.filter((s) => s.png && s.video).map((s) => s.time)).toEqual([0.3]);
  expect(steps.filter((s) => s.video).map((s) => s.time)).toEqual([0.1, 0.2, 0.3]);
});

test("whole videos use a fixed cadence and include the final fractional interval", () => {
  const schedule = plan(options("--video", "all", "--fps", "30"), 120.01);
  expect(schedule.frames).toBe(3601);
  const shots = [...schedule.steps()].filter((s) => s.review);
  expect(shots).toHaveLength(12);
  expect(shots[0].time).toBe(0);
  expect(shots.at(-1).time).toBe(120);
  expect(shots.every((s) => !s.png)).toBe(true);
});

test("only lighting levels with map scenery need tile requests", () => {
  expect(options().detail).toBe("full");
  expect(options("--detail", "compact").scenery).toBe(true);
  expect(options("--detail", "unshadowed").scenery).toBe(false);
  expect(options("--detail", "unshadowed", "--background", "map").scenery).toBe(true);
  expect(options("--detail", "fast", "--background", "hybrid").scenery).toBe(false);
  expect(options("--offline", "--background", "map").scenery).toBe(false);
});

test("the review highlights distinct changes without filling up on one transition", () => {
  const jumps = [];
  for (const [t, delta] of [[0, 0], [1, 30], [2, 50], [2.1, 34], [7, 2], [13, 3], [21, 4], [30, 5], [45, 6]])
    addChange(jumps, t, delta, 120);
  expect(jumps.map((j) => j.time)).toEqual([2, 45, 30, 21, 13]);
});

test("reject malformed ranges, impossible dimensions and conflicting options", () => {
  for (const args of [
    ["--at", "1,,2"], ["--at", "-2"], ["--video", "0:0"], ["--video", "10:7"], ["--video", "2"],
    ["--size", "511x600"], ["--size", "4096x4096"], ["--fps", "0"], ["--fps", "1.2"],
    ["--fps", "61"], ["--background", "other"], ["--day", "--night"], ["--out", ""],
    ["--streetview", "--offline"], ["--detail", "other"],
  ]) expect(() => options(...args)).toThrow();
  expect(() => plan(options("--at", "2.01"), 2)).toThrow(/exceeds/);
  expect(() => plan(options("--video", "0:2.01"), 2)).toThrow(/exceeds/);
  expect(() => plan(options("--video", "all"), 0)).toThrow(/empty/);
});

test("GPS links use the heading when available and skip missing locations", () => {
  expect(mapLinks()).toBe("");
  expect(mapLinks([])).toBe("");
  expect(mapLinks([0, 0])).toBe("");
  const links = mapLinks([47.377, 8.54, 92.25]);
  expect(links).toContain("map_action=pano&amp;viewpoint=47.3770000%2C8.5400000&amp;heading=92.3");
  expect(links).toContain("map_action=map&amp;center=47.3770000%2C8.5400000&amp;zoom=19&amp;basemap=satellite");
  expect(links).toContain('data-point="47.3770000,8.5400000,92.25"');
  expect(mapLinks([47.377, 8.54])).not.toContain("heading=");
});

test("satellite comparison centres the same Web Mercator tile as the viewer", () => {
  const { x, y, metres } = project(47.377, 8.54, 17);
  expect([Math.floor(x), Math.floor(y)]).toEqual([68645, 45899]);
  const wider = project(47.377, 8.54, 16);
  expect(wider.x).toBe(x / 2);
  expect(wider.y).toBe(y / 2);
  expect(metres).toBeCloseTo(0.81, 2);
  expect(wider.metres).toBe(metres * 2);
});

test("satellite detail keeps the same scale in both hemispheres", () => {
  for (let lat = 0; lat <= 85; lat++) {
    const z = detail(lat, false);
    const span = 320 * project(lat, 0, z).metres;
    expect(z).toBe(detail(-lat, false));
    expect(detail(lat, true)).toBe(z - 1);
    expect(span).toBeGreaterThan(47);
    expect(span).toBeLessThan(96);
  }
});

test("Street View labels the camera relative to travel without publishing coordinates", () => {
  const location = [47.377, 8.54, 90];
  const camera = [47.37709, 8.54004];
  expect(offset(location, camera)).toBe("3 m ahead, 10 m left");
  expect(offset([47.377, 8.54, 180], camera)).toBe("10 m behind, 3 m left");
  expect(offset(location, location)).toBe("within 1 m");
  const o = options("--at", "4", "--streetview");
  const shot = { time: 4, location, file: "frame-4.png", street: "street-4.jpg", camera: offset(location, camera), cameraFix: camera, pano: "demo&id" };
  const html = reviewPage(o, plan(o, 10), [shot], [], []);
  expect(html).toContain('src="street-4.jpg"');
  expect(html).toContain('id="cameras"');
  expect(html).not.toContain('id="satellite"');
  expect(html).toContain("Street View © Google · 3 m ahead, 10 m left");
  expect(html).not.toContain("47.377");
  expect(html).not.toContain("google.com");
  expect(html).not.toContain("wmts.geo.admin.ch");
  expect(html).not.toContain("demo%26id");
  const linked = reviewPage({ ...o, links: true }, plan(o, 10), [shot], [], []);
  expect(linked).toContain('data-camera="47.3770900,8.5400400"');
  expect(linked).toContain('id="panorama"');
  expect(linked).toContain("pano=demo%26id");
  expect(linked).toContain("wmts.geo.admin.ch");
  expect(mapLinks(location)).not.toContain("data-camera");
});

test("review jumps are clip-relative, GPS and source names stay private by default", () => {
  const o = options("--at", "3", "--video", "2:4", "--fps", "5");
  const location = [47.377, 8.54, 90];
  const shots = [{ time: 3, file: "frame-3.png", location }];
  const review = (links) => reviewPage({ ...o, links }, plan(o, 10), shots, [{ time: 3.4 }], [location]);
  const html = review(false);
  expect(html).toContain('data-frame="7"');
  expect(html).toContain('data-frame="5">Seek');
  expect(html).toContain('href="frame-3.png"');
  expect(html).not.toContain("zurich.fsdv2");
  expect(html).not.toContain("47.377");
  expect(html).not.toContain("google.com");
  expect(html).not.toContain("server.arcgisonline.com");
  expect(html).not.toContain("<dialog");
  expect(review(true)).toContain("map_action=pano");
  expect(review(true)).toContain("[47.377,8.54,90]");
  expect(review(true)).toContain("<dialog");
  expect(review(true)).toContain('id="satellite"');
  expect(review(true)).not.toContain('id="cameras"');
});

test("missing panoramas keep their stills and video thumbnails stay separate", () => {
  const o = options("--at", "1,3", "--video", "2:4", "--streetview");
  const shots = [
    { time: 1, file: "frame-1.png", camera: "No recent GPS fix or heading" },
    { time: 2, thumbnail: Buffer.from("preview") },
    { time: 3, file: "frame-3.png", street: "street-3.jpg", camera: "within 1 m" },
  ];
  const html = reviewPage(o, plan(o, 6), shots, [], []);
  expect(html).toContain("No recent GPS fix or heading");
  expect(html).toContain('src="frame-1.png"');
  expect(html).not.toContain("street-1.jpg");
  expect(html).toContain('class="samples"');
  expect(html).not.toContain('data-frame="-');
  expect(html).toContain('data-frame="0"');
  expect(html).toContain('data-frame="10">Seek');
});

test("the publication check catches both browser clip formats", () => {
  const folder = mkdtempSync(join(tmpdir(), "fsdviz-test-"));
  try {
    const clips = ["replay-0.0s.webm", "replay-12.3s (1).mp4"];
    for (const name of [...clips, "demo.webm"]) writeFileSync(join(folder, name), "");
    const check = spawnSync(process.execPath, ["scripts/check-private.mjs", folder], { encoding: "utf8" });
    expect(check.status).toBe(1);
    for (const clip of clips) expect(check.stderr).toContain(clip);
    expect(check.stderr).not.toContain("demo.webm");
  } finally {
    rmSync(folder, { recursive: true, force: true });
  }
});

test("exports stay outside the checkout and never overwrite another review", () => {
  const folder = mkdtempSync(join(tmpdir(), "fsdviz-test-"));
  try {
    expect(() => directory(resolve("public", "captures"))).toThrow(/outside/);
    symlinkSync(resolve("."), join(folder, "repo"), "junction");
    expect(() => directory(join(folder, "repo", "dist", "captures"))).toThrow(/outside/);
    const out = directory(join(folder, "local"));
    writeFileSync(join(out, "frame.png"), "original");
    expect(() => directory(out)).toThrow(/empty/);
    expect(readFileSync(join(out, "frame.png"), "utf8")).toBe("original");
  } finally {
    rmSync(folder, { recursive: true, force: true });
  }
});

test("front-camera pairs use individual UTC clocks across gaps and omit source paths", () => {
  const dir = mkdtempSync(join(tmpdir(), "roadcam-"));
  try {
    const path = join(dir, "private.mp4");
    const box = (name, bytes) => {
      const b = Buffer.alloc(bytes);
      b.writeUInt32BE(bytes);
      b.write(name, 4);
      return b;
    };
    const picture = (s, fraction) => {
      const clock = box("prft", 32);
      clock[8] = 1;
      clock.writeUInt32BE(2_208_988_800 + s, 16);
      clock.writeUInt32BE(fraction, 20);
      return Buffer.concat([clock, box("moof", 8), box("mdat", 24)]);
    };
    const a = picture(10, 0x80000000), b = picture(26, 0x40000000);
    writeFileSync(path, Buffer.concat([a, b]));
    expect(snapshotTimes(path, 10_000_000_001n)).toEqual([0.499999999, 16.249999999]);
    const o = options("--roadcam", path);
    expect(o.offline && !o.scenery && o.background === "map").toBe(true);
    expect(() => options("--roadcam", path, "--streetview")).toThrow();
    const extra = options("--roadcam", path, "--at", "4,0.5,0");
    const times = snapshotTimes(path, 10_000_000_000n);
    expect([...plan(extra, 30, times).steps()].map((s) => s.time)).toEqual([0, 0.5, 4, 16.25]);
    const shot = { time: 0.5, file: "frame-0.5.png", snapshot: { number: 1, file: "roadcam-1.jpg" } };
    const html = reviewPage(o, plan(o, 30), [shot], [], []);
    expect(html).toContain('src="roadcam-1.jpg"');
    expect(html).toContain('id="cameras"');
    expect(html).not.toContain("Street View");
    expect(html).not.toContain("private.mp4");
    for (const invalid of [a.subarray(0, 31), a.subarray(32), Buffer.concat([b, a]), Buffer.concat([a, a])]) {
      writeFileSync(path, invalid);
      expect(() => snapshotTimes(path, 0n)).toThrow();
    }
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
});
