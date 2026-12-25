// Compares the frames of two builds of the site on one machine.
//
//   node scripts/benchmark-compare.mjs baseDist headDist out.json [--scenario=map] [--runs=6]
//   node scripts/benchmark-compare.mjs --report [--no-limits] a.json b.json …
//
// Alternates between the builds, since a machine's speed drifts. Both play the
// synthetic demo with the same map tiles, kept from a first run that doesn't
// count. --report prints Markdown (also to GITHUB_STEP_SUMMARY) and fails when
// a limit in METRICS is exceeded beyond noise, unless --no-limits. docs/performance.md explains it.
import { execFile } from "node:child_process";
import { appendFileSync, mkdtempSync, readdirSync, readFileSync, rmSync, statSync, writeFileSync } from "node:fs";
import { cpus, tmpdir } from "node:os";
import { join } from "node:path";
import { fileURLToPath } from "node:url";
import { promisify } from "node:util";

const args = process.argv.slice(2);
/** Label, options and the second of the demo it starts at, 30 by default. The first streets have no room for a wood. */
const SCENARIOS = {
  map: ["3D map", []],
  "map-far": ["3D map, zoomed out", ["--zoom=4"]],
  hybrid: ["Hybrid", ["--hybrid"]],
  "hybrid-far": ["Hybrid, zoomed out", ["--hybrid", "--zoom=4"]],
  gpu: ["3D map on a software GPU", ["--realtime"]],
  wooded: ["3D map in a wood on a software GPU", ["--realtime", "--wooded"], 75],
};
/** Label, value in a run, and by how many percent it may grow. */
const METRICS = [
  ["Main thread, mean ms", (r) => r.meanMs, 10],
  ["Main thread, p95 ms", (r) => r.p95Ms, 20],
  ["Main thread, max ms", (r) => r.maxMs],
  ["Slowest second, ms per frame", (r) => 1000 / r.slowestFps, 15],
  ["Seek, main thread ms", (r) => r.seek.meanMs, 25],
  ["Seek, longest frame ms", (r) => r.seek.maxMs],
  ["Draws per frame", (r) => r.draws, 25],
  ["Vertices per frame", (r) => r.vertices, 25],
  ["GL calls per frame", (r) => r.glCalls, 25],
  ["Uploads per frame, KB", (r) => r.uploadKB, 25],
  ["Page memory, peak MB", (r) => r.usage.page.peakMB, 15],
  ["Main WebAssembly memory, MB", (r) => r.wasmMB, 15],
  ["Page ready, ms", (r) => r.load.pageMs],
  ["Recording to first frame, ms", (r) => r.load.firstFrameMs, 25],
  ["Recording fully loaded, ms", (r) => r.load.loadedMs, 25],
  ["Map tiles", (r) => r.mapTiles],
  ["Overture ranges", (r) => r.overtureRanges],
];
const GPU_METRICS = [
  ["Frame interval, mean ms", (r) => r.meanMs, 15],
  ["Frame interval, p95 ms", (r) => r.p95Ms],
  ["Draws per frame", (r) => r.draws],
  ["Vertices per frame", (r) => r.vertices],
  ["GPU process CPU, ms per frame", (r) => r.usage.gpuProcess.cpuMsPerFrame, 15],
];

const median = (values) => {
  const v = values.toSorted((a, b) => a - b), i = v.length >> 1;
  return v.length % 2 ? v[i] : (v[i - 1] + v[i]) / 2;
};
const round = (x) => Number(x.toPrecision(Math.abs(x) >= 100 ? Math.ceil(Math.log10(Math.abs(x) + 1)) : 3));

/** Medians, ranges and whether the ranges are apart. Noise does that once in 460 tries with six runs each. */
function compare(base, head, limit) {
  const [from, to] = [median(base), median(head)];
  const change = to === from ? 0 : from ? 100 * (to - from) / from : Infinity;
  // Fewer runs, or less than half a percent, say nothing.
  const enough = Math.min(base.length, head.length) >= 4 && Math.abs(change) >= 0.5;
  const up = enough && Math.min(...head) > Math.max(...base), down = enough && Math.max(...head) < Math.min(...base);
  return { base: from, head: to, baseRange: [Math.min(...base), Math.max(...base)], headRange: [Math.min(...head), Math.max(...head)],
    change, clear: up || down, failed: up && limit != null && change > limit };
}

function rows({ scenario, base, head }) {
  const metrics = (SCENARIOS[scenario][1].includes("--realtime") ? GPU_METRICS : METRICS)
    .map(([name, of, limit]) => ({ name, limit, ...compare(base.map(of), head.map(of), limit) }));
  const byStage = (of, least) => [...new Set([...base, ...head].flatMap((r) => Object.keys(of(r) ?? {})))]
    .map((name) => ({ name, ...compare(...[base, head].map((runs) => runs.map((r) => of(r)?.[name] ?? 0))) }))
    .filter((s) => Math.max(s.base, s.head) >= least)
    .toSorted((a, b) => Math.max(b.base, b.head) - Math.max(a.base, a.head));
  return { metrics, stages: byStage((r) => r.stages, 0.005), seeks: byStage((r) => r.seek?.worst, 1) };
}

function table(title, list) {
  const range = ([a, b]) => a === b ? "" : ` (${round(a)}–${round(b)})`;
  return [`| ${title} | Base | Head | Change | |`, "|---|--:|--:|--:|---|", ...list.map((m) => {
    const change = m.change === 0 ? "0" : Number.isFinite(m.change) ? `${m.change > 0 ? "+" : ""}${m.change.toFixed(1)} %` : "new";
    const verdict = m.failed ? `❌ over +${m.limit} %` : !m.clear ? "" : m.change > 0 ? "🔺 more" : "🟢 less";
    return `| ${m.name} | ${round(m.base)}${range(m.baseRange)} | ${round(m.head)}${range(m.headRange)} | ${change} | ${verdict} |`;
  })].join("\n");
}

function report(results) {
  const order = Object.keys(SCENARIOS);
  results.sort((a, b) => order.indexOf(a.scenario) - order.indexOf(b.scenario));
  // The same bytes on every runner.
  const { base, head } = results[0].wasm;
  const size = compare(Array(4).fill(base), Array(4).fill(head), 5);
  const out = ["## Performance, before and after", "",
    "Medians and ranges. 🔺 and 🟢 mark ranges that don't overlap, the rest is within noise. Less is better everywhere.", "",
    table("Build", [{ name: "WebAssembly, KB", limit: 5, ...size }])];
  let failed = size.failed;
  for (const result of results) {
    const { metrics, stages, seeks } = rows(result);
    failed ||= metrics.some((m) => m.failed);
    const label = SCENARIOS[result.scenario][0];
    out.push("", `### ${label}`, "", `${result.base.length} runs each on ${result.machine}.`);
    const loads = [...result.base, ...result.head].map((r) => r.mapTiles + r.overtureRanges);
    if (!Math.min(...loads)) out.push("", "⚠️ A run got no map: don't compare these numbers.");
    else if (Math.max(...loads) > 1.1 * Math.min(...loads)) out.push("", "⚠️ The runs loaded different amounts of map.");
    out.push("", table("Metric", metrics));
    for (const [title, list] of [["Stages, mean ms per frame", stages], ["Stages, longest ms in a frame of a seek", seeks]])
      if (list.length) out.push("", `<details><summary>${title}</summary>`, "", table("Stage", list), "", "</details>");
  }
  const text = out.join("\n") + "\n";
  console.log(text);
  if (process.env.GITHUB_STEP_SUMMARY) appendFileSync(process.env.GITHUB_STEP_SUMMARY, text);
  if (failed && !args.includes("--no-limits")) {
    console.error("Slower or heavier than the base beyond noise and its limit (❌ above)");
    process.exitCode = 1;
  }
}

const wasmKB = (dist) => {
  const assets = join(dist, "assets");
  const file = readdirSync(assets).find((f) => /^fsd_viewer_bg.*\.wasm$/.test(f));
  if (!file) throw Error(`${dist} holds no built site`);
  return statSync(join(assets, file)).size / 1024;
};

async function measure(baseDist, headDist, out, scenario, runs) {
  if (!SCENARIOS[scenario]) throw Error(`Scenarios: ${Object.keys(SCENARIOS).join(", ")}`);
  const [, options, start = 30] = SCENARIOS[scenario];
  if (!Number.isInteger(runs) || runs < 1) throw Error("--runs needs a positive number");
  const { preview } = await import("vite");
  const root = fileURLToPath(new URL("..", import.meta.url));
  const tiles = mkdtempSync(join(tmpdir(), "fsdviz-tiles-"));
  const servers = [];
  const result = { scenario, machine: `${cpus()[0]?.model} × ${cpus().length}`, wasm: { base: wasmKB(baseDist), head: wasmKB(headDist) }, base: [], head: [] };
  try {
    const urls = {};
    for (const [name, outDir] of [["base", baseDist], ["head", headDist]]) {
      const server = await preview({ root, logLevel: "warn", build: { outDir }, preview: { port: 4180 + servers.length, open: false } });
      servers.push(server);
      urls[name] = server.resolvedUrls.local[0];
    }
    const run = async (name, stages = false) => {
      const { stdout } = await promisify(execFile)(process.execPath, [join(root, "scripts/benchmark-frames.mjs"), urls[name],
        join(root, "public/examples/zurich.fsdv2"), `${start}`, "10", ...options, ...(stages ? ["--stages"] : []), `--tiles=${tiles}`, "--json"],
      { maxBuffer: 16 << 20 });
      const r = JSON.parse(stdout.trim().split("\n").pop());
      console.log(`${name}: ${r.meanMs} ms mean, ${r.p95Ms} p95, ${r.draws} draws, ${r.mapTiles} + ${r.overtureRanges} map requests`);
      return r;
    };
    // Warm each build's tiles. When comparing with a build from before
    // frame tracing, keep its overhead out of both sets of measurements.
    const base = await run("base");
    const head = await run("head");
    const stages = base.canTrace && head.canTrace;
    for (let i = 0; i < runs; i++)
      for (const name of i % 2 ? ["head", "base"] : ["base", "head"]) result[name].push(await run(name, stages));
  } finally {
    await Promise.all(servers.map((s) => s.close()));
    rmSync(tiles, { recursive: true });
  }
  writeFileSync(out, JSON.stringify(result));
}

const flag = (name) => args.find((a) => a.startsWith(`--${name}=`))?.slice(name.length + 3);
const files = args.filter((a) => !a.startsWith("--"));
if (args.includes("--report") && files.length) report(files.map((f) => JSON.parse(readFileSync(f, "utf8"))));
else if (files.length === 3) await measure(...files, flag("scenario") ?? "map", Number(flag("runs") ?? 6));
else throw Error("Expected baseDist headDist out.json [--scenario=map] [--runs=6], or --report result.json …");
